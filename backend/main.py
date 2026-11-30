"""ext-ar backend: GNSS receiver + camera/IMU + AR georeferencing, in one server.

Run:  .venv/bin/python -m backend.main [options]

Two ports, one process:
  10000 (--port, the same as the old apiws.js bridge)
    GET /            status page: receiver, NTRIP, camera, calibration (status/)
    ws  /            GNSS stream, protocol of mosaic_hc05/apiws.js (also /gnss, /ws); existing UIs work as is
  8080 (--debug-port)
    GET /            the debug AR page (web/)
  both
    ws  /ar          AR stream: video frames + orientation, GNSS fixes, alignment, layers
    GET/PUT /api/layers        points and lines to show (JSON, see readme)
    GET/PUT /api/calibration   camera position relative to the antenna, camera height, heading offset
    GET /api/calibration/schema        its JSON schema; /api/calibration/diagram.svg a drawing of it
    GET /api/state             source, camera, last fixes
    GET /api/status            camera and AR status for the status page (fps, frame age, alignment)
    GET /api/camera/frame.jpg  the latest camera frame
    POST /api/source           {"source": "receiver" | "sim"}
    GET|PUT /api/ntrip         {"url": "wss://rtkflow.site/iowa" | "off"}: RTCM corrections source
    POST /api/sim              {"lat", "lon", "height"?, "heading"?}: simulated GNSS position

Options:
  --receiver KIND      mosaic (default) | antarx | bridge:ws://host:port | off
  --serial PATH        receiver serial port, instead of searching for it
  --ntrip URL          Socket.IO RTCM relay (default: settings.json "ntrip"); "off" disables
  --camera KIND        oak (default) | fake (test card, no hardware) | off
  --source SRC         receiver (default) | sim: where the AR position comes from at startup
  --points PATH        load points at startup ([{"lat", "lon"}])
  --lines PATH         load one line at startup (its points joined in order, same format)
  --camera-offset X,Y,Z  camera minus main antenna, m (right, forward, up)  } override calibration.json
  --camera-height M      camera above the ground, m                         } for this run
  --heading-offset DEG   camera heading minus the receiver's (main->aux) heading }
  --host, --port       default 0.0.0.0:10000
  --debug-port         default 8080; 0 disables the debug page
"""
import argparse
import asyncio
import json
import os
import struct
import time
from collections import deque
from pathlib import Path

import uvicorn
from fastapi import Body, FastAPI, HTTPException, Response, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from . import calibration as cal
from .geo import SIM_RATE, Georef, load_layer_files, parse_layers
from .gnss.hub import GnssHub

ROOT = Path(__file__).resolve().parent.parent
WEB_DIR = ROOT / "web"
STATUS_DIR = ROOT / "status"
SETTINGS = ROOT / "settings.json"
CALIBRATION = ROOT / "calibration.json"
SESSION = os.urandom(4).hex()


def parse_args(argv=None) -> argparse.Namespace:
    settings = json.loads(SETTINGS.read_text()) if SETTINGS.exists() else {}
    p = argparse.ArgumentParser(prog="backend.main", description="ext-ar backend")
    p.add_argument("--receiver", default=settings.get("receiver", "mosaic"))
    p.add_argument("--serial", default=settings.get("serial"))
    p.add_argument("--ntrip", default=settings.get("ntrip", "off"))
    p.add_argument("--camera", default=settings.get("camera", "oak"), choices=["oak", "fake", "off"])
    p.add_argument("--source", default=settings.get("source", "receiver"), choices=["receiver", "sim"])
    p.add_argument("--points", type=Path)
    p.add_argument("--lines", type=Path)
    p.add_argument("--camera-offset", help="X,Y,Z: camera minus main antenna, m (right, forward, up)")
    p.add_argument("--camera-height", type=float, help="camera above the ground, m")
    p.add_argument("--heading-offset", type=float, help="camera heading minus the receiver's heading, deg")
    p.add_argument("--host", default=settings.get("host", "0.0.0.0"))
    p.add_argument("--port", type=int, default=int(settings.get("port", 10000)))
    p.add_argument("--debug-port", type=int, default=int(settings.get("debug_port", 8080)))
    return p.parse_args(argv)


def load_calibration(args: argparse.Namespace) -> cal.Calibration:
    """calibration.json, with the command line's values on top (not saved until changed)."""
    c = cal.Calibration.load(CALIBRATION)
    patch = {}
    if args.camera_offset:
        x, y, z = (float(v) for v in args.camera_offset.split(","))
        patch["camera_offset"] = {"x": x, "y": y, "z": z}
    if args.camera_height is not None:
        patch["camera_height"] = args.camera_height
    if args.heading_offset is not None:
        patch["heading_offset"] = args.heading_offset
    c.update(patch, save=False)
    return c


class Mailbox:
    """Per-client outbox for /ar: only the newest frame and the newest fix are kept, so slow
    clients drop them instead of lagging; other messages are queued."""

    def __init__(self):
        self.frame = None
        self.gnss: dict | None = None
        self.events: list[dict] = []
        self.ready = asyncio.Event()


class Server:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.clients: set[Mailbox] = set()
        self.intrinsics: dict | None = None
        self.camera_status = "off" if args.camera == "off" else "starting"
        self.camera_epoch = 0
        self.camera = None
        self.started = time.time()
        self.camera_restarts = 0
        self.frame_walls: deque = deque(maxlen=120)  # capture times of the last frames, for fps
        self.last_frame = None
        self.calibration = load_calibration(args)
        self.georef = Georef(self.publish, source=args.source, heading_offset=self.calibration.heading_offset, lever=self.calibration.lever())
        ntrip = None if str(args.ntrip).lower() in ("off", "none", "") else args.ntrip
        self.gnss = GnssHub(args.receiver, ntrip, self.georef.on_receiver_fix, port=args.serial)
        if args.points or args.lines:
            self.georef.set_layers(load_layer_files(args.points, args.lines))

    # --- fan-out to /ar clients (event loop) ---
    def publish(self, msg: dict) -> None:
        for box in self.clients:
            if msg["type"] == "gnss":
                box.gnss = msg
            else:
                box.events.append(msg)
            box.ready.set()

    def on_frame(self, frame) -> None:
        self.georef.on_frame(frame.wall, frame.pose, frame.tracking)
        self.frame_walls.append(time.time())
        self.last_frame = frame
        for box in self.clients:
            box.frame = frame
            box.ready.set()

    def on_intrinsics(self, k: dict) -> None:
        self.intrinsics = k
        self.publish({"type": "intrinsics", **k})

    def on_camera_status(self, status: str) -> None:
        if status == "starting":
            self.camera_epoch += 1
            if self.camera_epoch > 1:
                self.camera_restarts += 1
                # a new IMU world (arbitrary heading): the old alignment no longer applies
                self.georef.reset_alignment()
        self.camera_status = status
        self.publish(self.camera_message())

    def camera_message(self) -> dict:
        # `session` changes whenever the IMU world does: clients drop their alignment then
        return {"type": "camera", "kind": self.args.camera, "status": self.camera_status,
                "session": f"{SESSION}-{self.camera_epoch}"}

    def camera_status_report(self) -> dict:
        """For the status page: the camera message plus rates and the last frame's details."""
        now = time.time()
        f = self.last_frame
        return {**self.camera_message(), "restarts": self.camera_restarts,
                "fps": sum(1 for t in self.frame_walls if now - t <= 1.0),
                "frame_age": now - self.frame_walls[-1] if self.frame_walls else None,
                "seq": f.seq if f else None, "tracking": f.tracking if f else None,
                "imu_dt": f.imu_dt if f else None, "latency": now - f.wall if f else None,
                "jpeg_bytes": len(f.jpeg) if f else None, "intrinsics": self.intrinsics}

    def set_ntrip(self, url) -> dict:
        """Change the RTCM corrections source and save it to settings.json."""
        url = normalize_ntrip(url)
        self.gnss.set_ntrip(url)
        settings = json.loads(SETTINGS.read_text()) if SETTINGS.exists() else {}
        settings["ntrip"] = url or "off"
        SETTINGS.write_text(json.dumps(settings, indent=2) + "\n")
        return self.ntrip_message()

    def ntrip_message(self) -> dict:
        g = self.gnss
        return {**g.ntrip_status, "url": g.ntrip.url if g.ntrip else None, "kbps": g.ntrip_kbps,
                "available": g.receiver is not None}

    def set_calibration(self, patch: dict) -> dict:
        values = self.calibration.update(patch)
        self.georef.configure({"heading_offset": self.calibration.heading_offset,
                               "lever": self.calibration.lever()})
        self.publish(self.calibration.message())
        self.publish(self.georef.state_message())
        return values

    # --- lifecycle ---
    async def start(self) -> list[asyncio.Task]:
        loop = asyncio.get_running_loop()
        tasks = [asyncio.create_task(c) for c in self.gnss.tasks()]
        tasks.append(asyncio.create_task(self._sim_clock()))
        if self.args.camera != "off":
            from .camera import CameraProcess
            th = loop.call_soon_threadsafe
            self.camera = CameraProcess(self.args.camera, lambda f: th(self.on_frame, f),
                                        lambda k: th(self.on_intrinsics, k), lambda s: th(self.on_camera_status, s))
            self.camera.start()
        return tasks

    async def stop(self, tasks) -> None:
        for t in tasks:
            t.cancel()
        if self.camera:
            await asyncio.to_thread(self.camera.stop)

    async def _sim_clock(self) -> None:
        while True:
            await asyncio.sleep(1 / SIM_RATE)
            self.georef.tick_sim()

    def handle(self, msg: dict) -> None:
        """A command from an /ar client (or the REST API). Raises ValueError on bad input."""
        kind = msg.get("type")
        g = self.georef
        if kind == "calibration":
            self.set_calibration(msg)
        elif kind == "geo_config":  # older form: heading offset, lever arm in camera axes, reset
            patch = {}
            if "heading_offset" in msg:
                patch["heading_offset"] = msg["heading_offset"]
            if "lever" in msg:
                patch["camera_offset"] = cal.Calibration.offset_from_lever(msg["lever"])
            if patch:
                self.set_calibration(patch)
            if msg.get("reset"):
                g.configure({"reset": True})
                self.publish(g.state_message())
        elif kind == "set_layers":
            g.set_layers(parse_layers(msg))
        elif kind == "set_source":
            g.set_source(msg.get("source"))
        elif kind == "sim":
            g.set_sim(msg)
        elif kind == "set_ntrip":
            self.set_ntrip(msg.get("url"))
        else:
            raise ValueError(f"unknown message type {kind!r}")


def normalize_ntrip(url) -> str | None:
    """"rtkflow.site/iowa" -> "wss://rtkflow.site/iowa"; "", "off", None -> None."""
    from urllib.parse import urlsplit
    url = (url or "").strip()
    if url.lower() in ("", "off", "none"):
        return None
    if "://" not in url:
        url = "wss://" + url
    u = urlsplit(url)
    if u.scheme not in ("ws", "wss", "http", "https") or not u.netloc:
        raise ValueError(f"not a corrections URL: {url!r}")
    return url


def encode_frame(f) -> bytes:
    """Binary message: uint32 BE header length, JSON header, JPEG bytes."""
    header = json.dumps({
        "type": "frame", "seq": f.seq, "ts": f.ts, "wall": f.wall,
        "pose": f.pose, "tracking": f.tracking, "imu_dt": f.imu_dt,
    }).encode()
    return struct.pack(">I", len(header)) + header + f.jpeg


def create_app(server: Server, kind: str) -> FastAPI:
    """kind "status": the status page and the GNSS stream (port 10000); "debug": the debug AR page
    (port 8080). Both have the AR stream and the REST API, sharing one Server."""
    app = FastAPI()
    app.state.server = server
    app.add_middleware(CORSMiddleware, allow_origins=["*"], allow_methods=["*"], allow_headers=["*"])
    args = server.args

    async def gnss_ws(websocket: WebSocket):
        await websocket.accept()
        box = server.gnss.connect()
        try:
            # client -> server traffic is ignored, as in apiws.js
            receive = asyncio.create_task(_drain_incoming(websocket))
            send = asyncio.create_task(box.drain(websocket))
            await asyncio.wait([receive, send], return_when=asyncio.FIRST_COMPLETED)
            for t in (receive, send):
                t.cancel()
        except WebSocketDisconnect:
            pass
        finally:
            server.gnss.disconnect(box)

    async def ar_ws(websocket: WebSocket):
        await websocket.accept()
        g = server.georef
        await websocket.send_text(json.dumps({"type": "hello", "session": SESSION, "receiver": args.receiver,
                                              "camera": args.camera}))
        await websocket.send_text(json.dumps(server.camera_message()))
        if server.intrinsics:
            await websocket.send_text(json.dumps({"type": "intrinsics", **server.intrinsics}))
        await websocket.send_text(json.dumps(g.state_message()))
        await websocket.send_text(json.dumps(server.calibration.message()))
        await websocket.send_text(json.dumps(g.layers_message()))
        box = Mailbox()
        box.gnss = g.last
        box.ready.set()
        server.clients.add(box)

        async def receive():
            while True:
                text = await websocket.receive_text()
                try:
                    msg = json.loads(text)
                    server.handle(msg)
                except (ValueError, TypeError, KeyError) as e:
                    box.events.append({"type": "error", "request": _type_of(text), "message": str(e)})
                    box.ready.set()

        async def send():
            while True:
                await box.ready.wait()
                box.ready.clear()
                while box.events:
                    await websocket.send_text(json.dumps(box.events.pop(0)))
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
            server.clients.discard(box)

    if kind == "status":
        # apiws.js answers on any path; its page (indexws.html) uses /ws
        for path in ("/", "/gnss", "/ws"):
            app.add_api_websocket_route(path, gnss_ws)
    app.add_api_websocket_route("/ar", ar_ws)

    def command(msg: dict):
        try:
            server.handle(msg)
        except (ValueError, TypeError, KeyError) as e:
            raise HTTPException(400, str(e))

    @app.get("/api/layers")
    def get_layers():
        return server.georef.layers_message()

    @app.put("/api/layers")
    def put_layers(body: dict = Body(...)):
        command({**body, "type": "set_layers"})
        return server.georef.layers_message()

    @app.get("/api/calibration")
    def get_calibration():
        return server.calibration.values

    @app.api_route("/api/calibration", methods=["PUT", "PATCH"])
    def put_calibration(body: dict = Body(...)):
        """Any subset of the fields; the others keep their values. Saved to calibration.json."""
        try:
            return server.set_calibration(body)
        except ValueError as e:
            raise HTTPException(400, str(e))

    @app.get("/api/calibration/schema")
    def get_calibration_schema():
        return cal.SCHEMA

    @app.get("/api/calibration/diagram.svg")
    def get_calibration_diagram():
        return FileResponse(cal.DIAGRAM, media_type="image/svg+xml")

    @app.get("/api/state")
    def get_state():
        g = server.georef
        return {"state": g.state_message(), "camera": server.camera_message(), "intrinsics": server.intrinsics,
                "calibration": server.calibration.values, "gnss": g.last, "receiver": g.last_receiver}

    @app.get("/api/status")
    def get_status():
        g = server.georef
        return {"uptime": time.time() - server.started, "receiver": args.receiver, "debug_port": args.debug_port,
                "camera": server.camera_status_report(), "source": g.source, "gnss": g.last,
                "layers": {"points": len(g.layers["points"]), "lines": len(g.layers["lines"])},
                "calibration": server.calibration.values, "ar_clients": len(server.clients),
                "gnss_clients": len(server.gnss.clients)}

    @app.get("/api/camera/frame.jpg")
    def get_frame():
        f = server.last_frame
        if f is None:
            raise HTTPException(503, "no camera frame yet")
        return Response(f.jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/api/ntrip")
    def get_ntrip():
        return server.ntrip_message()

    @app.put("/api/ntrip")
    def put_ntrip(body: dict = Body(...)):
        """{"url": "wss://rtkflow.site/iowa"} (scheme optional, wss:// assumed); "" or "off" disables."""
        try:
            return server.set_ntrip(body.get("url"))
        except ValueError as e:
            raise HTTPException(400, str(e))

    @app.post("/api/source")
    def post_source(body: dict = Body(...)):
        command({**body, "type": "set_source"})
        return server.georef.state_message()

    @app.post("/api/sim")
    def post_sim(body: dict = Body(...)):
        command({**body, "type": "sim"})
        return server.georef.state_message()

    app.mount("/", StaticFiles(directory=STATUS_DIR if kind == "status" else WEB_DIR, html=True), name="static")
    return app


async def _drain_incoming(websocket: WebSocket) -> None:
    while (await websocket.receive())["type"] != "websocket.disconnect":
        pass


def _type_of(text: str):
    try:
        return json.loads(text).get("type")
    except (ValueError, AttributeError):
        return None


async def serve(args: argparse.Namespace) -> None:
    """The status port and the debug port in one process; when one stops, so does the other."""
    server = Server(args)
    apps = [(create_app(server, "status"), args.port)]
    if args.debug_port:
        apps.append((create_app(server, "debug"), args.debug_port))
    servers = [uvicorn.Server(uvicorn.Config(app, host=args.host, port=port, ws_max_size=4 * 2 ** 20,
                                             lifespan="off")) for app, port in apps]
    tasks = await server.start()
    try:
        running = [asyncio.create_task(s.serve()) for s in servers]
        _, pending = await asyncio.wait(running, return_when=asyncio.FIRST_COMPLETED)
        for s in servers:
            s.should_exit = True
        await asyncio.gather(*pending)
    finally:
        await server.stop(tasks)


if __name__ == "__main__":
    asyncio.run(serve(parse_args()))
