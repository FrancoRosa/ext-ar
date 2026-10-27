"""depthai pipeline: undistorted color video, IMU orientation and BasaltVIO 6-DoF poses.

Every video frame is paired with the camera pose at its capture time:
  - "ok":          interpolated between the two VIO poses around the frame (6-DoF)
  - "limited":     VIO is late or stale; nearest VIO pose
  - "orientation": 3-DoF mode (--imu); orientation from the IMU's game rotation vector
  - "lost":        nothing available (e.g. VIO still starting)
"""
import bisect
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable

import depthai as dai
import numpy as np

from .tracking import PoseTracker, slerp

WIDTH, HEIGHT, FPS = 1280, 720, 30
JPEG_QUALITY = 80
IMU_RATE = 200         # Hz
STEREO_SIZE, STEREO_FPS = (640, 400), 60
MAX_POSE_AGE = 0.03    # s; nearest sample further than this from the frame -> "limited"
MAX_FRAME_WAIT = 0.08  # s; how long a frame may wait for the VIO pose after it
VIO_TIMEOUT = 1.0      # s; no VIO pose for this long -> fall back to IMU orientation


@dataclass
class Frame:
    seq: int
    ts: float    # device timestamp, host-synced steady clock (s)
    wall: float  # estimated capture time on the host wall clock (s, unix epoch)
    jpeg: bytes
    pose: dict   # {"p": [x, y, z], "q": [x, y, z, w]} in the Three.js world
    tracking: str
    imu_dt: float  # frame ts - pose sample ts (s); 0 when interpolated


@dataclass
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


class TimedBuffer:
    """Recent (timestamp, value) samples in time order."""

    def __init__(self, size: int = 400):
        self.ts: deque[float] = deque(maxlen=size)
        self.val: deque = deque(maxlen=size)

    def add(self, ts: float, value) -> None:
        if self.ts and ts <= self.ts[-1]:
            return
        self.ts.append(ts)
        self.val.append(value)

    def latest_ts(self) -> float | None:
        return self.ts[-1] if self.ts else None

    def nearest(self, ts: float):
        if not self.ts:
            return None, None
        ts_list = list(self.ts)
        i = bisect.bisect_left(ts_list, ts)
        if i == len(ts_list) or (i > 0 and ts - ts_list[i - 1] < ts_list[i] - ts):
            i -= 1
        return ts_list[i], self.val[i]

    def around(self, ts: float):
        """The samples just before and at/after ts, or None if ts is outside the buffer."""
        ts_list = list(self.ts)
        i = bisect.bisect_left(ts_list, ts)
        if i == 0 or i == len(ts_list):
            return None
        return (ts_list[i - 1], self.val[i - 1]), (ts_list[i], self.val[i])


class CameraPipeline:
    """Runs the device in a background thread and calls `on_frame` for every encoded frame."""

    def __init__(self, on_frame: Callable[[Frame], None], use_vio: bool = True):
        self.on_frame = on_frame
        self.use_vio = use_vio
        self.intrinsics: Intrinsics | None = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._error: BaseException | None = None
        self._thread = threading.Thread(target=self._run, name="depthai", daemon=True)

    def start(self, timeout: float = 30.0) -> None:
        self._thread.start()
        if not self._ready.wait(timeout):
            raise TimeoutError("camera did not start")
        if self._error:
            raise self._error

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=5)

    def _run(self) -> None:
        try:
            with dai.Pipeline() as p:
                cam = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
                # Undistort on device so the browser can use a plain pinhole projection.
                nv12 = cam.requestOutput(
                    (WIDTH, HEIGHT), dai.ImgFrame.Type.NV12, fps=FPS, enableUndistortion=True
                )
                enc = p.create(dai.node.VideoEncoder).build(
                    nv12, frameRate=FPS, profile=dai.VideoEncoderProperties.Profile.MJPEG
                )
                enc.setQuality(JPEG_QUALITY)
                q_video = enc.out.createOutputQueue(maxSize=8, blocking=False)

                # 3-DoF mode: game rotation vector (fused on the BNO086). VIO mode: accel/gyro only —
                # with them enabled the BNO086 stops updating the rotation vector.
                imu = p.create(dai.node.IMU)
                if not self.use_vio:
                    imu.enableIMUSensor(dai.IMUSensor.GAME_ROTATION_VECTOR, IMU_RATE)
                imu.setBatchReportThreshold(1)
                imu.setMaxBatchReports(20)
                q_imu = None if self.use_vio else imu.out.createOutputQueue(maxSize=50, blocking=False)

                q_vio = q_pass = None
                if self.use_vio:
                    # CALIBRATED, not RAW (as in Luxonis' example): on this OAK-D the raw axes are
                    # rotated 90° about z from the axes the factory IMU extrinsics refer to, which
                    # makes Basalt's IMU and cameras disagree.
                    imu.enableIMUSensor(
                        [dai.IMUSensor.ACCELEROMETER_CALIBRATED, dai.IMUSensor.GYROSCOPE_CALIBRATED], IMU_RATE
                    )
                    left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
                    right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
                    vio = p.create(dai.node.BasaltVIO)
                    left.requestOutput(STEREO_SIZE, fps=STEREO_FPS).link(vio.left)
                    right.requestOutput(STEREO_SIZE, fps=STEREO_FPS).link(vio.right)
                    imu.out.link(vio.imu)
                    # Transforms carry no timestamp; the passthrough (the left frame the pose was
                    # computed from) does, and they come out one-to-one, so pair them in order.
                    q_vio = vio.transform.createOutputQueue(maxSize=50, blocking=False)
                    q_pass = vio.passthrough.createOutputQueue(maxSize=50, blocking=False)

                calib = p.getDefaultDevice().readCalibration()
                tracker = PoseTracker(
                    np.array(calib.getImuToCameraExtrinsics(dai.CameraBoardSocket.CAM_A, True)),
                    np.array(calib.getCameraExtrinsics(dai.CameraBoardSocket.CAM_A, dai.CameraBoardSocket.CAM_B)),
                )
                rv_buf, vio_buf = TimedBuffer(), TimedBuffer(200)
                vio_pending, pass_ts = deque(), deque()
                frames: deque = deque()  # (arrival time, encoded frame)

                p.start()
                # Take intrinsics from the frame itself: it accounts for the ISP crop/scale
                # from the 4:3 sensor, which readCalibration().getCameraIntrinsics() does not.
                first = q_video.get()
                K = first.getTransformation().getIntrinsicMatrix()
                self.intrinsics = Intrinsics(WIDTH, HEIGHT, K[0][0], K[1][1], K[0][2], K[1][2])
                self._ready.set()

                while p.isRunning() and not self._stop.is_set():
                    busy = False
                    while q_imu is not None and (m := q_imu.tryGet()) is not None:
                        busy = True
                        for pk in m.packets:
                            rv = pk.rotationVector
                            rv_buf.add(rv.getTimestamp().total_seconds(), (rv.i, rv.j, rv.k, rv.real))
                    if q_vio is not None:
                        while (m := q_vio.tryGet()) is not None:
                            busy = True
                            vio_pending.append(m)
                        while (f := q_pass.tryGet()) is not None:
                            busy = True
                            pass_ts.append(f.getTimestamp().total_seconds())
                        while vio_pending and pass_ts:
                            m, ts = vio_pending.popleft(), pass_ts.popleft()
                            t, r = m.getTranslation(), m.getQuaternion()
                            vio_buf.add(ts, (np.array([t.x, t.y, t.z]), np.array([r.qx, r.qy, r.qz, r.qw])))
                    while (msg := q_video.tryGet()) is not None:
                        busy = True
                        frames.append((time.monotonic(), msg))

                    # Emit frames once the VIO pose after them has arrived (or they waited too long).
                    while frames:
                        arrived, msg = frames[0]
                        ts = msg.getTimestamp().total_seconds()
                        latest = vio_buf.latest_ts()
                        vio_live = latest is not None and ts - latest < VIO_TIMEOUT
                        if vio_live and latest < ts and time.monotonic() - arrived < MAX_FRAME_WAIT:
                            break
                        frames.popleft()
                        self._emit(msg, ts, tracker, rv_buf, vio_buf, vio_live)

                    if not busy:
                        time.sleep(0.001)
        except BaseException as e:  # surface startup errors to start()
            self._error = e
            self._ready.set()
            raise

    def _emit(self, msg, ts, tracker, rv_buf, vio_buf, vio_live) -> None:
        pose, tracking, dt = {"p": [0, 0, 0], "q": [0, 0, 0, 1]}, "lost", 0.0
        pair = vio_buf.around(ts) if vio_live else None
        if pair:
            (t0, (p0, q0)), (t1, (p1, q1)) = pair
            u = (ts - t0) / (t1 - t0)
            pos, quat = tracker.camera_pose_vio(p0 + u * (p1 - p0), slerp(q0, q1, u))
            pose, tracking = {"p": pos, "q": quat}, "ok"
        elif vio_live:
            t_v, (p_v, q_v) = vio_buf.nearest(ts)
            pos, quat = tracker.camera_pose_vio(p_v, q_v)
            dt = ts - t_v
            pose, tracking = {"p": pos, "q": quat}, "limited"
        else:
            t_r, rv = rv_buf.nearest(ts)
            if rv is not None:
                dt = ts - t_r
                pose = {"p": [0, 0, 0], "q": tracker.camera_quat(rv)}
                tracking = "orientation" if abs(dt) <= MAX_POSE_AGE else "limited"

        ts_td = msg.getTimestamp()
        age = (dai.Clock.now() - ts_td).total_seconds()
        self.on_frame(Frame(
            seq=msg.getSequenceNum(),
            ts=ts,
            wall=time.time() - age,
            jpeg=bytes(msg.getData()),
            pose=pose,
            tracking=tracking,
            imu_dt=dt,
        ))
