"""depthai pipeline: undistorted color video and IMU orientation.

Every video frame is paired with the IMU's game rotation vector nearest its capture time:
  - "orientation": orientation from the IMU (position comes from the GNSS, see geo.py)
  - "limited":     the nearest IMU sample is further than MAX_POSE_AGE from the frame
  - "lost":        no IMU sample yet
"""
import bisect
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable

import depthai as dai
import numpy as np

from .tracking import PoseTracker

WIDTH, HEIGHT, FPS = 1280, 720, 30
JPEG_QUALITY = 80
# Used when the device EEPROM has no IMU extrinsics (typical OAK-D layout; unverified on your unit).
DEFAULT_IMU_TO_CAMERA = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
IMU_RATE = 200         # Hz, game rotation vector
MAX_POSE_AGE = 0.03    # s; nearest sample further than this from the frame -> "limited"


@dataclass
class Frame:
    seq: int
    ts: float    # device timestamp, host-synced steady clock (s)
    wall: float  # estimated capture time on the host wall clock (s, unix epoch)
    jpeg: bytes
    pose: dict   # {"p": [x, y, z], "q": [x, y, z, w]} in the Three.js world
    tracking: str
    imu_dt: float  # frame ts - IMU sample ts (s)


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

    def nearest(self, ts: float):
        if not self.ts:
            return None, None
        ts_list = list(self.ts)
        i = bisect.bisect_left(ts_list, ts)
        if i == len(ts_list) or (i > 0 and ts - ts_list[i - 1] < ts_list[i] - ts):
            i -= 1
        return ts_list[i], self.val[i]


class CameraPipeline:
    """Runs the device in a background thread and calls `on_frame` for every encoded frame."""

    def __init__(self, on_frame: Callable[[Frame], None]):
        self.on_frame = on_frame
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

                # Game rotation vector, fused on the BNO086 (gyro + accel, no magnetometer).
                imu = p.create(dai.node.IMU)
                c = dai.IMUSensorConfig()
                c.sensorId = dai.IMUSensor.GAME_ROTATION_VECTOR
                c.reportRate = IMU_RATE
                imu.enableIMUSensor([c])
                imu.setBatchReportThreshold(1)
                imu.setMaxBatchReports(20)
                q_imu = imu.out.createOutputQueue(maxSize=50, blocking=False)

                calib = p.getDefaultDevice().readCalibration()
                try:
                    imu_ext = np.array(calib.getImuToCameraExtrinsics(dai.CameraBoardSocket.CAM_A, True))
                except RuntimeError as e:
                    # Some units ship without IMU extrinsics in the EEPROM.
                    print(f"[pipeline] {e}; using the default OAK-D IMU->camera rotation. "
                          "Verify with tools/imu_convention.py.")
                    imu_ext = np.eye(4)
                    imu_ext[:3, :3] = DEFAULT_IMU_TO_CAMERA
                tracker = PoseTracker(imu_ext)
                rv_buf = TimedBuffer()

                p.start()
                # Take intrinsics from the frame itself: it accounts for the ISP crop/scale
                # from the 4:3 sensor, which readCalibration().getCameraIntrinsics() does not.
                first = q_video.get()
                K = first.getTransformation().getIntrinsicMatrix()
                self.intrinsics = Intrinsics(WIDTH, HEIGHT, K[0][0], K[1][1], K[0][2], K[1][2])
                self._ready.set()

                while p.isRunning() and not self._stop.is_set():
                    busy = False
                    while (m := q_imu.tryGet()) is not None:
                        busy = True
                        for pk in m.packets:
                            rv = pk.rotationVector
                            rv_buf.add(rv.getTimestamp().total_seconds(), (rv.i, rv.j, rv.k, rv.real))
                    while (msg := q_video.tryGet()) is not None:
                        busy = True
                        self._emit(msg, tracker, rv_buf)
                    if not busy:
                        time.sleep(0.001)
        except BaseException as e:  # surface startup errors to start()
            self._error = e
            self._ready.set()
            raise

    def _emit(self, msg, tracker, rv_buf) -> None:
        ts = msg.getTimestamp().total_seconds()
        pose, tracking, dt = {"p": [0, 0, 0], "q": [0, 0, 0, 1]}, "lost", 0.0
        t_r, rv = rv_buf.nearest(ts)
        if rv is not None:
            dt = ts - t_r
            pose["q"] = tracker.camera_quat(rv)
            tracking = "orientation" if abs(dt) <= MAX_POSE_AGE else "limited"
        age = (dai.Clock.now() - msg.getTimestamp()).total_seconds()
        self.on_frame(Frame(
            seq=msg.getSequenceNum(),
            ts=ts,
            wall=time.time() - age,
            jpeg=bytes(msg.getData()),
            pose=pose,
            tracking=tracking,
            imu_dt=dt,
        ))
