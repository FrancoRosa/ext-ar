"""The GNSS side of the backend: one receiver source, NTRIP corrections, and the bridge-compatible
broadcast (the same WebSocket protocol as mosaic_hc05/apiws.js, see wire.py).

Receiver sources:
  mosaic | antarx       a receiver on a serial port, read here (receiver.py)
  bridge:ws://host:port an apiws.js bridge that is already running elsewhere
  off                   no receiver (the AR can still run on simulated positions)

Every epoch is also handed to `on_fix(fix, recv_wall)` in SI units for the AR alignment.
"""
import asyncio
import json
import math
import time
from collections import deque

from . import wire
from .ntrip import NtripClient
from .receiver import SerialReceiver, list_ports

CACHED = {"ports", "gps", "ntrip", "stats", "data", "status"}  # replayed to a client when it connects
PORTS_INTERVAL = 3.0  # how often the serial ports are listed
MAX_QUEUED = 16      # a client this far behind has `data` frames dropped instead of queued
MAX_BACKLOG = 1024   # past this it is considered dead and disconnected
FT_PER_M = 3.2808


class Outbox:
    """Per-client queue of encoded frames (bytes or str)."""

    def __init__(self):
        self.queue: deque = deque()
        self.ready = asyncio.Event()
        self.dead = False

    def put(self, frame, droppable: bool = False) -> None:
        if len(self.queue) > MAX_BACKLOG:
            self.dead = True
        elif not (droppable and len(self.queue) > MAX_QUEUED):
            self.queue.append(frame)
        self.ready.set()

    async def drain(self, websocket) -> None:
        while not self.dead:
            await self.ready.wait()
            self.ready.clear()
            while self.queue:
                frame = self.queue.popleft()
                if isinstance(frame, bytes):
                    await websocket.send_bytes(frame)
                else:
                    await websocket.send_text(frame)


def fix_from_bridge(d: dict) -> dict:
    """A decoded bridge `data` message (feet, DNU attitude as zeros) -> the SI fix of sbf.py."""
    lat, lon, h = d.get("lat"), d.get("lng"), d.get("height")
    pos_ok = all(isinstance(v, (int, float)) and math.isfinite(v) for v in (lat, lon, h)) \
        and abs(lat) <= 90 and abs(lon) <= 180 and abs(h) < 1e7
    hdg, pitch, roll = d.get("heading"), d.get("pitch"), d.get("roll")
    att_ok = all(isinstance(v, (int, float)) and abs(v) <= 360 for v in (hdg, pitch)) \
        and not (hdg == 0 and pitch == 0 and not roll)
    fix_type = d.get("fixType") or []
    return {
        "tow": d.get("time"), "fix": " ".join(str(f) for f in fix_type) or "?", "pos_ok": pos_ok,
        "lat": lat if pos_ok else None, "lon": lon if pos_ok else None, "height": h / FT_PER_M if pos_ok else None,
        "heading": float(hdg) if att_ok else None, "pitch": float(pitch) if att_ok else None,
        "roll": float(roll) if att_ok and roll is not None else None,
        "hAcc": None, "vAcc": None,  # the bridge's accuracy fields aren't metres
    }


class GnssHub:
    def __init__(self, receiver: str, ntrip_url: str | None, on_fix, port: str | None = None):
        self.receiver_spec = receiver
        self.on_fix = on_fix
        self.start_time = int(time.time() * 1000)
        self.state: dict[str, bytes | str] = {}
        self.clients: set[Outbox] = set()
        self.receiver: SerialReceiver | None = None
        self.ntrip: NtripClient | None = None
        self.ntrip_status: dict = {"status": "off", "url": None}
        self.ntrip_kbps = 0.0
        self._ntrip_changed = asyncio.Event()
        self.bridge_url = None
        if receiver in ("mosaic", "antarx"):
            self.receiver = SerialReceiver(receiver, self.emit, on_fix, port=port)
        elif receiver.startswith("bridge:"):
            self.bridge_url = receiver[len("bridge:"):]
        elif receiver != "off":
            raise ValueError(f"unknown receiver {receiver!r}: use mosaic, antarx, bridge:ws://host:port or off")
        # with a bridge, the bridge has its own NTRIP link
        if ntrip_url and self.receiver:
            self.ntrip = NtripClient(ntrip_url, self.emit, self.receiver.write)

    # --- NTRIP ---
    def set_ntrip(self, url: str | None) -> None:
        """Switch the corrections source at runtime (None turns it off)."""
        if not self.receiver:
            raise ValueError("NTRIP needs a receiver read by this backend (a bridge has its own NTRIP link)")
        current = self.ntrip.url if self.ntrip else None
        if url == current:
            return
        self.ntrip = NtripClient(url, self.emit, self.receiver.write) if url else None
        self._ntrip_changed.set()

    async def _ntrip_loop(self) -> None:
        """Runs the current NTRIP client and restarts it whenever set_ntrip swaps it."""
        while True:
            self._ntrip_changed.clear()
            client = self.ntrip
            if not client:
                self.emit("ntrip", {"status": "off", "url": None})
                await self._ntrip_changed.wait()
                continue
            run = asyncio.create_task(client.run())
            changed = asyncio.create_task(self._ntrip_changed.wait())
            try:
                await asyncio.wait([run, changed], return_when=asyncio.FIRST_COMPLETED)
            finally:
                for t in (run, changed):
                    t.cancel()
                await asyncio.gather(run, changed, return_exceptions=True)

    # --- broadcast ---
    def emit(self, kind: str, message) -> None:
        if kind == "ntrip":
            self.ntrip_status = message
        self._broadcast(kind, wire.encode(kind, message))

    def _broadcast(self, kind: str, frame) -> None:
        if kind in CACHED:
            self.state[kind] = frame
        for c in self.clients:
            c.put(frame, droppable=kind == "data")

    def connect(self) -> Outbox:
        box = Outbox()
        box.put(wire.encode("meta", wire.META))
        box.put(wire.encode("boot", {"startTime": self.start_time}))
        for frame in self.state.values():
            box.put(frame)
        self.clients.add(box)
        asyncio.get_running_loop().call_later(
            3, lambda: box.put(wire.encode("driver", {"status": "driver connected"})))
        return box

    def disconnect(self, box: Outbox) -> None:
        self.clients.discard(box)

    # --- tasks ---
    def tasks(self) -> list:
        coros = []
        if self.receiver:
            coros.append(self.receiver.run())
            coros.append(self._stats())
        if self.receiver:
            coros.append(self._ntrip_loop())
        if not self.bridge_url:  # a bridge sends its own port list
            coros.append(self._ports())
        if self.bridge_url:
            coros.append(self._bridge())
        return coros

    async def _ports(self) -> None:
        """Every serial port on this machine, re-sent when the list (or the port in use) changes.
        `inUse` marks the port the receiver is reading."""
        last = None
        while True:
            try:
                ports = await asyncio.to_thread(list_ports)
            except Exception as e:  # noqa: BLE001 - pyserial missing or udev hiccup
                print(f"[gnss] cannot list serial ports: {e}", flush=True)
                ports = []
            rx = self.receiver
            in_use = rx.path if rx and rx.serial is not None else None
            # legacy /dev/ttyS* placeholders (32 of them on a PC) carry no hardware info: hide them
            ports = [p for p in ports if not (p["path"].startswith("/dev/ttyS") and p.get("vendorId") is None
                                              and p["path"] != in_use)]
            if in_use and all(p["path"] != in_use for p in ports):  # e.g. a socket:// URL
                ports.append({"path": in_use, "manufacturer": None})
            for p in ports:
                p["inUse"] = p["path"] == in_use
            if ports != last:
                self.emit("ports", {"ports": ports})
                last = ports
            await asyncio.sleep(PORTS_INTERVAL)

    async def _stats(self) -> None:
        while True:
            await asyncio.sleep(1)
            n = self.ntrip.bytes if self.ntrip else 0
            s = self.receiver.serial_bytes
            if self.ntrip:
                self.ntrip.bytes = 0
            self.receiver.serial_bytes = 0
            self.ntrip_kbps = n * 8 / 1000
            self.emit("stats", {"ntripKbps": n * 8 / 1000, "serialKbps": s * 8 / 1000})

    async def _bridge(self) -> None:
        """Relay an external apiws.js bridge: its frames go out unchanged, its fixes go to on_fix."""
        import websockets
        url = self.bridge_url.replace("http://", "ws://").replace("https://", "wss://")
        connected = False
        while True:
            try:
                async with websockets.connect(url, open_timeout=5, max_size=2 ** 20) as ws:
                    print(f"[gnss] connected to the GNSS bridge at {url}", flush=True)
                    connected = True
                    fix_names = wire.META["fix"]
                    async for msg in ws:
                        if isinstance(msg, bytes):
                            kind = wire.BINARY_TYPES.get(msg[0] if msg else 0)
                            if kind:
                                self._broadcast(kind, msg)
                            if kind == "data" and len(msg) >= wire.DATA_LEN:
                                self.on_fix(fix_from_bridge(wire.decode_data(msg, fix_names)), time.time())
                        else:
                            kind, body = json.loads(msg)
                            if kind == "meta":
                                fix_names = body.get("fix", fix_names)
                            elif kind != "boot":
                                self._broadcast(kind, msg)
            except asyncio.CancelledError:
                raise
            except Exception as e:  # noqa: BLE001 - bridge down, restarting, ...
                if connected:
                    print(f"[gnss] GNSS bridge connection lost: {e}", flush=True)
            connected = False
            await asyncio.sleep(3)
