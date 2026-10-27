"""depthai pipeline: undistorted color -> on-device MJPEG encoder, plus IMU orientation."""
import bisect
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable

import depthai as dai
import numpy as np

from .tracking import OrientationTracker

WIDTH, HEIGHT, FPS = 1280, 720, 30
JPEG_QUALITY = 80
IMU_RATE = 200       # Hz
MAX_POSE_AGE = 0.03  # s; a frame whose nearest IMU sample is older than this is "limited"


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


class ImuBuffer:
    """Recent (timestamp, quaternion) samples, looked up by nearest timestamp."""

    def __init__(self, size: int = 400):
        self.ts: deque[float] = deque(maxlen=size)
        self.q: deque[tuple] = deque(maxlen=size)

    def add(self, ts: float, q: tuple) -> None:
        self.ts.append(ts)
        self.q.append(q)

    def nearest(self, ts: float):
        if not self.ts:
            return None, None
        ts_list = list(self.ts)
        i = bisect.bisect_left(ts_list, ts)
        if i == len(ts_list) or (i > 0 and ts - ts_list[i - 1] < ts_list[i] - ts):
            i -= 1
        return ts_list[i], self.q[i]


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
                q_video = enc.out.createOutputQueue(maxSize=4, blocking=False)

                # Game rotation vector: gyro + accel fused on the BNO086, no magnetometer.
                imu = p.create(dai.node.IMU)
                imu.enableIMUSensor(dai.IMUSensor.GAME_ROTATION_VECTOR, IMU_RATE)
                imu.setBatchReportThreshold(1)
                imu.setMaxBatchReports(20)
                q_imu = imu.out.createOutputQueue(maxSize=50, blocking=False)

                calib = p.getDefaultDevice().readCalibration()
                tracker = OrientationTracker(
                    np.array(calib.getImuToCameraExtrinsics(dai.CameraBoardSocket.CAM_A, True))
                )
                imu_buf = ImuBuffer()

                p.start()
                # Take intrinsics from the frame itself: it accounts for the ISP crop/scale
                # from the 4:3 sensor, which readCalibration().getCameraIntrinsics() does not.
                first = q_video.get()
                K = first.getTransformation().getIntrinsicMatrix()
                self.intrinsics = Intrinsics(WIDTH, HEIGHT, K[0][0], K[1][1], K[0][2], K[1][2])
                self._ready.set()

                while p.isRunning() and not self._stop.is_set():
                    while (m := q_imu.tryGet()) is not None:
                        for pk in m.packets:
                            rv = pk.rotationVector
                            imu_buf.add(rv.getTimestamp().total_seconds(), (rv.i, rv.j, rv.k, rv.real))

                    msg = q_video.tryGet()
                    if msg is None:
                        time.sleep(0.002)
                        continue
                    ts_td = msg.getTimestamp()
                    ts = ts_td.total_seconds()
                    age = (dai.Clock.now() - ts_td).total_seconds()

                    imu_ts, rv = imu_buf.nearest(ts)
                    if rv is None:
                        pose, tracking, imu_dt = {"p": [0, 0, 0], "q": [0, 0, 0, 1]}, "lost", 0.0
                    else:
                        imu_dt = ts - imu_ts
                        pose = {"p": [0, 0, 0], "q": tracker.camera_quat(rv)}
                        tracking = "ok" if abs(imu_dt) <= MAX_POSE_AGE else "limited"

                    self.on_frame(Frame(
                        seq=msg.getSequenceNum(),
                        ts=ts,
                        wall=time.time() - age,
                        jpeg=bytes(msg.getData()),
                        pose=pose,
                        tracking=tracking,
                        imu_dt=imu_dt,
                    ))
        except BaseException as e:  # surface startup errors to start()
            self._error = e
            self._ready.set()
            raise
