"""depthai pipeline: color camera -> on-device MJPEG encoder -> host."""
import threading
import time
from dataclasses import dataclass
from typing import Callable

import depthai as dai

WIDTH, HEIGHT, FPS = 1280, 720, 30
JPEG_QUALITY = 80


@dataclass
class Frame:
    seq: int
    ts: float    # device timestamp, host-synced steady clock (s)
    wall: float  # estimated capture time on the host wall clock (s, unix epoch)
    jpeg: bytes


@dataclass
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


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
                q = enc.out.createOutputQueue(maxSize=4, blocking=False)

                p.start()
                # Take intrinsics from the frame itself: it accounts for the ISP crop/scale
                # from the 4:3 sensor, which readCalibration().getCameraIntrinsics() does not.
                first = q.get()
                K = first.getTransformation().getIntrinsicMatrix()
                self.intrinsics = Intrinsics(WIDTH, HEIGHT, K[0][0], K[1][1], K[0][2], K[1][2])
                self._ready.set()
                while p.isRunning() and not self._stop.is_set():
                    msg = q.tryGet()
                    if msg is None:
                        time.sleep(0.002)
                        continue
                    ts = msg.getTimestamp()
                    age = (dai.Clock.now() - ts).total_seconds()
                    self.on_frame(Frame(
                        seq=msg.getSequenceNum(),
                        ts=ts.total_seconds(),
                        wall=time.time() - age,
                        jpeg=bytes(msg.getData()),
                    ))
        except BaseException as e:  # surface startup errors to start()
            self._error = e
            self._ready.set()
            raise
