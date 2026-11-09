"""FastAPI app: serves the web client and streams camera frames (and GNSS fixes) over a WebSocket.

Run:  .venv/bin/python -m backend.main

Tracking: orientation from the OAK-D's IMU, position from the GNSS receiver.

GNSS georeferencing (survey points shown as cubes on the ground):
  --gnss URL              receiver bridge (WebSocket, apiws.js), default ws://localhost:10000; "off" disables
  --points PATH           survey points, EPSG:5387 northing/easting, default backend/points.json
  --lines PATH            guide line (points joined in order), same format, default backend/lines.json
  --heading-offset DEG    camera heading minus the receiver's (main->aux antenna) heading
  --antenna X,Y,Z         antenna position in camera axes (right, up, back), m
"""
import asyncio
import json
import os
import struct
import sys
from contextlib import asynccontextmanager
from dataclasses import asdict
from pathlib import Path

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from .geo import GnssClient, Georef
from .pipeline import CameraPipeline, Frame

WEB_DIR = Path(__file__).resolve().parent.parent / "web"
SESSION = os.urandom(4).hex()  # changes on every (re)start, so the browser can tell


def arg(name: str, default: str) -> str:
    argv = sys.argv[1:]
    return argv[argv.index(name) + 1] if name in argv else default


class Mailbox:
    """Per-client outbox: only the newest frame and the newest GNSS fix are kept, so slow clients
    drop messages instead of lagging."""

    def __init__(self):
        self.frame: Frame | None = None
        self.gnss: dict | None = None
        self.ready = asyncio.Event()


clients: set[Mailbox] = set()
georef: Georef | None = None


def encode_frame(f: Frame) -> bytes:
    """Binary message: uint32 BE header length, JSON header, JPEG bytes."""
    header = json.dumps({
        "type": "frame", "seq": f.seq, "ts": f.ts, "wall": f.wall,
        "pose": f.pose, "tracking": f.tracking, "imu_dt": f.imu_dt,
    }).encode()
    return struct.pack(">I", len(header)) + header + f.jpeg


def publish(frame: Frame) -> None:
    """Runs on the event loop."""
    if georef:
        georef.on_frame(frame.wall, frame.pose, frame.tracking)
    for box in clients:
        box.frame = frame
        box.ready.set()


def publish_gnss(msg: dict) -> None:
    """Runs on the event loop."""
    for box in clients:
        box.gnss = msg
        box.ready.set()


@asynccontextmanager
async def lifespan(app: FastAPI):
    global georef
    loop = asyncio.get_running_loop()
    gnss_task = None
    if arg("--gnss", "ws://localhost:10000") != "off":
        georef = Georef(Path(arg("--points", str(Path(__file__).parent / "points.json"))), publish_gnss,
                        heading_offset=float(arg("--heading-offset", "0")),
                        lever=[float(v) for v in arg("--antenna", "0,0,0").split(",")],
                        lines_path=Path(arg("--lines", str(Path(__file__).parent / "lines.json"))))
        gnss_task = asyncio.create_task(GnssClient(arg("--gnss", "ws://localhost:10000"), georef.on_data).run())
    camera = CameraPipeline(lambda f: loop.call_soon_threadsafe(publish, f))
    await asyncio.to_thread(camera.start)
    app.state.camera = camera
    yield
    if gnss_task:
        gnss_task.cancel()
    await asyncio.to_thread(camera.stop)


app = FastAPI(lifespan=lifespan)


@app.websocket("/ws")
async def ws(websocket: WebSocket):
    await websocket.accept()
    await websocket.send_text(json.dumps({"type": "intrinsics", **asdict(app.state.camera.intrinsics)}))
    await websocket.send_text(json.dumps({"type": "hello", "session": SESSION}))
    if georef:
        await websocket.send_text(json.dumps(georef.points_message()))
        await websocket.send_text(json.dumps(georef.line_message()))
    box = Mailbox()
    box.gnss = georef.last if georef else None
    clients.add(box)

    async def receive():
        # client -> server commands
        while True:
            msg = json.loads(await websocket.receive_text())
            if msg.get("type") == "geo_config" and georef:
                georef.configure(msg)

    async def send():
        while True:
            await box.ready.wait()
            box.ready.clear()
            if box.gnss is not None:
                gnss, box.gnss = box.gnss, None
                await websocket.send_text(json.dumps(gnss))
            if box.frame is not None:
                frame, box.frame = box.frame, None
                await websocket.send_bytes(encode_frame(frame))

    tasks = [asyncio.create_task(receive()), asyncio.create_task(send())]
    try:
        await asyncio.wait(tasks, return_when=asyncio.FIRST_EXCEPTION)
    except WebSocketDisconnect:
        pass
    finally:
        for t in tasks:
            t.cancel()
        clients.discard(box)


app.mount("/", StaticFiles(directory=WEB_DIR, html=True), name="web")

def supervise() -> None:
    """Run the server in a child process and restart it if it crashes.

    The camera can drop off USB (e.g. a power brown-out), which kills the depthai pipeline, so the
    restart has to happen from outside the process."""
    import signal
    import subprocess
    import time

    child = None
    stopping = False

    def stop(signum, _frame):
        nonlocal stopping
        stopping = True  # never restart after a stop request
        if child and child.poll() is None:
            child.send_signal(signum)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    while not stopping:
        env = dict(os.environ, EXT_AR_CHILD="1")
        started = time.monotonic()
        print("[supervisor] starting server", flush=True)
        child = subprocess.Popen([sys.executable, "-m", "backend.main", *sys.argv[1:]], env=env)
        code = child.wait()
        if code == 0 or stopping:
            break
        # A quick failure usually means the camera isn't back yet (e.g. after a USB reset): wait longer.
        delay = 1 if time.monotonic() - started > 30 else 5
        print(f"[supervisor] server exited with code {code}, restarting in {delay} s", flush=True)
        time.sleep(delay)


if __name__ == "__main__":
    if os.environ.get("EXT_AR_CHILD"):
        uvicorn.run(app, host="127.0.0.1", port=8000)
    else:
        supervise()
