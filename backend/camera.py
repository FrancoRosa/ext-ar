"""The camera in a worker process, so a camera failure never takes the GNSS side down.

The OAK-D can drop off USB (e.g. a power brown-out), which kills the depthai pipeline and can't be
recovered in-process: the worker exits and is started again.

Kinds:
  oak   the OAK-D: undistorted color video + IMU orientation (pipeline.py)
  fake  a test card with a slowly panning orientation, for working on a UI without the camera
  off   no camera (GNSS only)
"""
import math
import multiprocessing as mp
import threading
import time
from dataclasses import asdict
from pathlib import Path

TESTCARD = Path(__file__).parent / "assets" / "testcard.jpg"


def _oak_worker(conn) -> None:
    from .pipeline import CameraPipeline

    # one line instead of a traceback every retry while the camera is unplugged
    threading.excepthook = lambda a: print(f"[camera] {a.exc_type.__name__}: {a.exc_value}", flush=True)

    def on_frame(f):
        try:
            conn.send(("frame", f))
        except (BrokenPipeError, OSError):  # the server is gone
            import os
            os._exit(0)

    cam = CameraPipeline(on_frame)
    try:
        cam.start()
    except Exception:  # noqa: BLE001 - already printed by the hook above
        raise SystemExit(1)
    conn.send(("intrinsics", asdict(cam.intrinsics)))
    cam._thread.join()  # runs until the device fails
    raise SystemExit(1)


def _fake_worker(conn) -> None:
    from .pipeline import Frame, HEIGHT, WIDTH, Intrinsics
    fx = (WIDTH / 2) / math.tan(math.radians(65 / 2))  # about the OAK-D's color FOV
    conn.send(("intrinsics", asdict(Intrinsics(WIDTH, HEIGHT, fx, fx, (WIDTH - 1) / 2, (HEIGHT - 1) / 2))))
    jpeg = TESTCARD.read_bytes()
    t0, seq = time.monotonic(), 0
    pitch = math.radians(-25)  # looking down at the ground ahead
    while True:
        t = time.monotonic() - t0
        yaw = math.radians(20) * math.sin(2 * math.pi * t / 20)
        cy, sy, cx, sx = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
        q = [cy * sx, cx * sy, -sy * sx, cy * cx]  # R_y(yaw) * R_x(pitch), Three.js camera
        conn.send(("frame", Frame(seq=seq, ts=t, wall=time.time(), jpeg=jpeg, pose={"p": [0, 0, 0], "q": q},
                                  tracking="orientation", imu_dt=0.0)))
        seq += 1
        time.sleep(max(0.0, t0 + seq / 30 - time.monotonic()))


class CameraProcess:
    """Runs the camera worker and restarts it when it dies. Callbacks run on the reader thread:
         on_intrinsics(dict), on_frame(Frame), on_status(str)"""

    def __init__(self, kind: str, on_frame, on_intrinsics, on_status):
        if kind not in ("oak", "fake"):
            raise ValueError(f"unknown camera {kind!r}: use oak, fake or off")
        self.kind = kind
        self.on_frame, self.on_intrinsics, self.on_status = on_frame, on_intrinsics, on_status
        self._stop = threading.Event()
        self._proc = None
        self._thread = threading.Thread(target=self._run, name="camera", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._proc and self._proc.is_alive():
            self._proc.terminate()
            self._proc.join(3)
            if self._proc.is_alive():
                self._proc.kill()

    def _run(self) -> None:
        ctx = mp.get_context("spawn")
        target = _oak_worker if self.kind == "oak" else _fake_worker
        while not self._stop.is_set():
            self.on_status("starting")
            parent, child = ctx.Pipe(duplex=False)
            self._proc = ctx.Process(target=target, args=(child,), name=f"camera-{self.kind}", daemon=True)
            started = time.monotonic()
            self._proc.start()
            child.close()
            running = False
            try:
                while True:
                    # poll so a worker that hangs on startup is still noticed when it dies
                    if not parent.poll(1.0):
                        if not self._proc.is_alive() or self._stop.is_set():
                            break
                        continue
                    kind, body = parent.recv()
                    if kind == "frame":
                        if not running:
                            running = True
                            self.on_status("ok")
                        self.on_frame(body)
                    elif kind == "intrinsics":
                        self.on_intrinsics(body)
            except (EOFError, OSError):
                pass
            parent.close()
            self._proc.join(3)
            if self._stop.is_set():
                break
            code = self._proc.exitcode
            # A quick failure usually means the camera isn't there (yet): wait longer.
            delay = 1 if time.monotonic() - started > 30 else 5
            print(f"[camera] worker exited with code {code}, restarting in {delay} s", flush=True)
            self.on_status("no camera" if not running else "restarting")
            self._stop.wait(delay)
