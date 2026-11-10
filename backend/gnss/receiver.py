"""GNSS receiver on a serial port (a port of mosaic_hc05/js/mosaic.js and js/antarx.js).

  mosaic   Septentrio mosaic-H: USB serial ("Septentrio" manufacturer) or HC-05 Bluetooth (/dev/rfcommN)
  antarx   AntaRx-Si3: USB serial ("Septentrio" or "AntaRx" manufacturer)

Ports are tried in turn: a port that doesn't produce a PVTGeodetic within 5 s is closed and the
next one is tried. Once a port has carried the SBF stream, errors retry that same port. Every
retry waits 15 s, as in the bridge. RTCM corrections are written to the open port. An explicit port can also be a pyserial URL,
e.g. socket://192.168.3.1:28784 for a receiver streaming SBF on a TCP port.

The port is read in a thread; blocks are decoded on the event loop.
"""
import asyncio
import glob
import re
import threading
import time

from .sbf import SbfDecoder, SbfFramer

BAUD = 115200
CONFIRM_TIMEOUT = 5.0
RETRY = 15.0


def list_ports() -> list[dict]:
    """Serial ports in the shape of node-serialport's SerialPort.list()."""
    from serial.tools import list_ports as lp
    ports = [{
        "path": p.device, "manufacturer": p.manufacturer, "serialNumber": p.serial_number,
        "pnpId": None, "locationId": p.location,
        "vendorId": f"{p.vid:04x}" if p.vid is not None else None,
        "productId": f"{p.pid:04x}" if p.pid is not None else None,
    } for p in lp.comports()]
    known = {p["path"] for p in ports}
    ports += [{"path": path, "manufacturer": None} for path in sorted(glob.glob("/dev/rfcomm*")) if path not in known]
    return ports


def receiver_paths(kind: str, ports: list[dict]) -> list[str]:
    if kind == "antarx":
        return [p["path"] for p in ports if re.search("septentrio|antarx", p.get("manufacturer") or "", re.I)]
    return ([p["path"] for p in ports if "Septentrio" in (p.get("manufacturer") or "")] +
            [p["path"] for p in ports if "rfcomm" in p["path"]])


def visible_ports(kind: str, ports: list[dict]) -> list[dict]:
    """The "ports" list the bridge shows: USB devices (and, for the mosaic, Bluetooth ports)."""
    usb = [p for p in ports if p.get("manufacturer") is not None]
    return usb + ([p for p in ports if "rfcomm" in p["path"]] if kind == "mosaic" else [])


class SerialReceiver:
    """emit(type, message): bridge-style events ("ports", "gps", "data", "status").
    on_fix(fix, recv_wall): every epoch, in SI units (see sbf.py)."""

    def __init__(self, kind: str, emit, on_fix, port: str | None = None, device: int = 1):
        self.kind, self.emit, self.on_fix, self.port_override, self.device = kind, emit, on_fix, port, device
        self.serial = None
        self.path = None
        self.index = 0
        self.serial_bytes = 0
        self._recv_wall = 0.0
        self._decoder = SbfDecoder(self._on_data, lambda s: self.emit("status", s), device)

    def _on_data(self, legacy: dict, fix: dict) -> None:
        self.emit("data", legacy)
        self.on_fix(fix, self._recv_wall)

    def write(self, data: bytes) -> None:
        """RTCM corrections in."""
        ser = self.serial
        if ser is not None:
            try:
                ser.write(data)
            except Exception:  # noqa: BLE001 - the reader thread reports the port failing
                pass

    async def run(self) -> None:
        while True:
            confirmed = await self._session()
            if not confirmed:
                self.index += 1  # this port didn't carry the stream: try the next one
            await asyncio.sleep(RETRY)
            self.emit("gps", {"device": self.device, "status": "connecting"})

    async def _session(self) -> bool:
        """Open one port and read it until it fails. True if it carried the SBF stream."""
        if self.port_override:
            paths = [self.port_override]
        else:
            ports = await asyncio.to_thread(list_ports)
            self.emit("ports", {"ports": visible_ports(self.kind, ports)})
            paths = receiver_paths(self.kind, ports)
        if not paths:
            self.emit("gps", {"device": self.device, "status": "not connected"})
            return True  # nothing to cycle through
        self.index %= len(paths)
        self.path = path = paths[self.index]
        import serial
        try:
            ser = await asyncio.to_thread(serial.serial_for_url, path, baudrate=BAUD, timeout=0.1)
        except Exception as e:  # noqa: BLE001
            print(f"[gnss] cannot open {path}: {e}", flush=True)
            self.emit("gps", {"device": self.device, "status": "error", "path": path})
            return False
        print(f"[gnss] connected to serial port {path}", flush=True)
        self.emit("gps", {"device": self.device, "status": "connected", "path": path})
        self.serial = ser
        self._decoder.confirmed = False
        loop = asyncio.get_running_loop()
        done = loop.create_future()
        stop = threading.Event()
        threading.Thread(target=self._read, args=(ser, loop, done, stop), name="gnss-serial", daemon=True).start()
        try:
            try:
                await asyncio.wait_for(asyncio.shield(done), CONFIRM_TIMEOUT)
            except TimeoutError:
                if not self._decoder.confirmed:
                    print(f"[gnss] no SBF stream on {path}, trying the next port", flush=True)
                    return False
            error = await done
            status = "error" if error else "closed"
            print(f"[gnss] serial port {path} {status}: {error or ''}", flush=True)
            self.emit("gps", {"device": self.device, "status": status, "path": path})
            return self._decoder.confirmed
        finally:
            stop.set()
            self.serial = None
            await asyncio.to_thread(ser.close)

    def _read(self, ser, loop, done, stop) -> None:
        framer = SbfFramer()
        error = None
        try:
            while not stop.is_set():
                chunk = ser.read(4096)
                if not chunk:
                    continue
                wall = time.time()
                self.serial_bytes += len(chunk)
                blocks = framer.feed(chunk)
                if blocks:
                    loop.call_soon_threadsafe(self._decode, blocks, wall)
        except Exception as e:  # noqa: BLE001 - unplugged, Bluetooth link lost, ...
            error = str(e) or type(e).__name__
        if not stop.is_set():
            loop.call_soon_threadsafe(lambda: done.done() or done.set_result(error))

    def _decode(self, blocks: list[bytes], wall: float) -> None:
        self._recv_wall = wall
        for b in blocks:
            self._decoder.decode(b)
