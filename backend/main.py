"""FastAPI app: serves the web client and streams camera frames over a WebSocket.

Run:  .venv/bin/python -m backend.main          (6-DoF: BasaltVIO)
      .venv/bin/python -m backend.main --imu    (3-DoF: IMU orientation only)
"""
import asyncio
import json
import struct
import sys
from contextlib import asynccontextmanager
from dataclasses import asdict
from pathlib import Path

import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles

from .pipeline import CameraPipeline, Frame

WEB_DIR = Path(__file__).resolve().parent.parent / "web"

clients: set[asyncio.Queue[Frame]] = set()


def encode_frame(f: Frame) -> bytes:
    """Binary message: uint32 BE header length, JSON header, JPEG bytes."""
    header = json.dumps({
        "type": "frame", "seq": f.seq, "ts": f.ts, "wall": f.wall,
        "pose": f.pose, "tracking": f.tracking, "imu_dt": f.imu_dt,
    }).encode()
    return struct.pack(">I", len(header)) + header + f.jpeg


def publish(frame: Frame) -> None:
    """Runs on the event loop. Keeps only the newest frame per client so slow clients drop frames instead of lagging."""
    for q in clients:
        if q.full():
            q.get_nowait()
        q.put_nowait(frame)


@asynccontextmanager
async def lifespan(app: FastAPI):
    loop = asyncio.get_running_loop()
    camera = CameraPipeline(lambda f: loop.call_soon_threadsafe(publish, f), use_vio="--imu" not in sys.argv)
    await asyncio.to_thread(camera.start)
    app.state.camera = camera
    yield
    await asyncio.to_thread(camera.stop)


app = FastAPI(lifespan=lifespan)


@app.websocket("/ws")
async def ws(websocket: WebSocket):
    await websocket.accept()
    await websocket.send_text(json.dumps({"type": "intrinsics", **asdict(app.state.camera.intrinsics)}))
    q: asyncio.Queue[Frame] = asyncio.Queue(maxsize=1)
    clients.add(q)
    try:
        while True:
            await websocket.send_bytes(encode_frame(await q.get()))
    except WebSocketDisconnect:
        pass
    finally:
        clients.discard(q)


app.mount("/", StaticFiles(directory=WEB_DIR, html=True), name="web")

if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=8000)
