"""RTCM corrections from the Socket.IO caster relay (as in mosaic_hc05/js/mosaic.js).

The URL is a socket.io-client URL: its path is the namespace, e.g. wss://rtkflow.site/iowa
connects to https://rtkflow.site with namespace /iowa. Corrections arrive as "rtcm" events.
"""
import asyncio
from urllib.parse import urlsplit


class NtripClient:
    """emit(type, message): "ntrip" status events. on_rtcm(bytes): every correction message."""

    def __init__(self, url: str, emit, on_rtcm):
        self.url, self.emit, self.on_rtcm = url, emit, on_rtcm
        self.bytes = 0
        self.connected = False
        u = urlsplit(url)
        scheme = {"wss": "https", "ws": "http"}.get(u.scheme, u.scheme)
        self.base = f"{scheme}://{u.netloc}"
        self.namespace = u.path.rstrip("/") or "/"

    def status(self, status: str, **extra) -> None:
        self.emit("ntrip", {"status": status, "url": self.url, **extra})

    async def run(self) -> None:
        import socketio
        sio = socketio.AsyncClient(reconnection=True, ssl_verify=False)
        ns = self.namespace

        @sio.on("connect", namespace=ns)
        async def _connect():
            print("[ntrip] connected to the socket.io relay", flush=True)
            self.connected = True
            self.status("connected")

        @sio.on("disconnect", namespace=ns)
        async def _disconnect(reason=None):
            self.connected = False
            self.status("disconnected", reason=str(reason) if reason else None)

        @sio.on("connect_error", namespace=ns)
        async def _connect_error(data=None):
            self.status("error", message=str(data))

        @sio.on("rtcm", namespace=ns)
        async def _rtcm(data=None):
            if isinstance(data, (bytes, bytearray)) and data:
                self.bytes += len(data)
                self.on_rtcm(bytes(data))

        self.status("connecting")
        attempt = 0
        try:
            while True:
                try:
                    await sio.connect(self.base, namespaces=[ns], transports=["websocket", "polling"],
                                      wait_timeout=10)
                    await sio.wait()  # returns once the client gives up reconnecting
                except asyncio.CancelledError:
                    raise
                except Exception as e:  # noqa: BLE001 - offline, DNS, refused, ...
                    self.status("error", message=str(e))
                attempt += 1
                await asyncio.sleep(5)
                self.status("connecting", attempt=attempt)
        finally:
            await sio.disconnect()
