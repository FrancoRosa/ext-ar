"""GNSS georeferencing: survey points in UTM, the receiver's fixes, and the transform that places
them in the tracking world.

Frames:
  UTM  EPSG:5387, Peru96 / UTM zone 18S (the survey points' northing/easting, m)
  ENU  local tangent plane at the points' centroid: east, north, up (m)
  L    ENU in Three.js axes: x = east, y = up, z = -north ("geo frame")
  B    the backend's Three.js world (IMU orientation, arbitrary heading, camera at the origin)

Both L and B are gravity-aligned, so B = R_y(yaw) L + t. GeoAlign takes the yaw from the
dual-antenna heading (against the IMU's heading, filtered) and t from each fix, so the GNSS is the
camera position and the IMU only turns the camera between fixes.

Peru96 is treated as WGS84/ITRF (no datum shift). Whatever frame the RTK base is surveyed in
is the frame the cubes end up in.
"""
import asyncio
import json
import math
import struct
import time
from collections import deque
from pathlib import Path

import numpy as np

from .tracking import quat_to_mat

# GRS80 (Peru96); WGS84 differs by < 0.1 mm here.
A = 6378137.0
F = 1 / 298.257222101
E2 = F * (2 - F)
UTM_ZONE, UTM_SOUTH = 18, True  # EPSG:5387
K0, FALSE_E, FALSE_N = 0.9996, 500000.0, 10000000.0 if UTM_SOUTH else 0.0
LON0 = math.radians(-183 + 6 * UTM_ZONE)

FT = 0.3048                 # the receiver bridge reports height in feet
GPS_UNIX_OFFSET = 315964800  # GPS epoch (1980-01-06) in unix seconds
GPS_LEAP = 18                # GPS - UTC (s)


# --- Transverse Mercator (Krüger series, mm-accurate across a zone) ---
_n = F / (2 - F)
_A = A / (1 + _n) * (1 + _n ** 2 / 4 + _n ** 4 / 64)
_ALPHA = (_n / 2 - 2 * _n ** 2 / 3 + 5 * _n ** 3 / 16,
          13 * _n ** 2 / 48 - 3 * _n ** 3 / 5,
          61 * _n ** 3 / 240)
_BETA = (_n / 2 - 2 * _n ** 2 / 3 + 37 * _n ** 3 / 96,
         _n ** 2 / 48 + _n ** 3 / 15,
         17 * _n ** 3 / 480)
_DELTA = (2 * _n - 2 * _n ** 2 / 3 - 2 * _n ** 3,
          7 * _n ** 2 / 3 - 8 * _n ** 3 / 5,
          56 * _n ** 3 / 15)


def utm_from_latlon(lat: float, lon: float) -> tuple[float, float]:
    """Degrees -> (northing, easting) in the configured zone."""
    phi, lam = math.radians(lat), math.radians(lon) - LON0
    s = math.sin(phi)
    t = math.sinh(math.atanh(s) - 2 * math.sqrt(_n) / (1 + _n) * math.atanh(2 * math.sqrt(_n) / (1 + _n) * s))
    xi, eta = math.atan2(t, math.cos(lam)), math.atanh(math.sin(lam) / math.sqrt(1 + t * t))
    x, y = xi, eta
    for j, a in enumerate(_ALPHA, 1):
        x += a * math.sin(2 * j * xi) * math.cosh(2 * j * eta)
        y += a * math.cos(2 * j * xi) * math.sinh(2 * j * eta)
    return FALSE_N + K0 * _A * x, FALSE_E + K0 * _A * y


def latlon_from_utm(n: float, e: float) -> tuple[float, float]:
    """(northing, easting) in the configured zone -> degrees."""
    xi, eta = (n - FALSE_N) / (K0 * _A), (e - FALSE_E) / (K0 * _A)
    x, y = xi, eta
    for j, b in enumerate(_BETA, 1):
        x -= b * math.sin(2 * j * xi) * math.cosh(2 * j * eta)
        y -= b * math.cos(2 * j * xi) * math.sinh(2 * j * eta)
    chi = math.asin(math.sin(x) / math.cosh(y))
    phi = chi + sum(d * math.sin(2 * j * chi) for j, d in enumerate(_DELTA, 1))
    return math.degrees(phi), math.degrees(LON0 + math.atan2(math.sinh(y), math.cos(x)))


# --- local ENU ---
def ecef(lat: float, lon: float, h: float) -> np.ndarray:
    phi, lam = math.radians(lat), math.radians(lon)
    N = A / math.sqrt(1 - E2 * math.sin(phi) ** 2)
    return np.array([(N + h) * math.cos(phi) * math.cos(lam),
                     (N + h) * math.cos(phi) * math.sin(lam),
                     (N * (1 - E2) + h) * math.sin(phi)])


class LocalFrame:
    """ENU tangent plane at (lat0, lon0) on the ellipsoid; positions returned in Three.js axes (L)."""

    def __init__(self, lat0: float, lon0: float):
        self.origin = ecef(lat0, lon0, 0.0)
        phi, lam = math.radians(lat0), math.radians(lon0)
        self.R = np.array([  # ECEF -> ENU
            [-math.sin(lam), math.cos(lam), 0],
            [-math.sin(phi) * math.cos(lam), -math.sin(phi) * math.sin(lam), math.cos(phi)],
            [math.cos(phi) * math.cos(lam), math.cos(phi) * math.sin(lam), math.sin(phi)],
        ])

    def to_local(self, lat: float, lon: float, h: float) -> np.ndarray:
        e, n, u = self.R @ (ecef(lat, lon, h) - self.origin)
        return np.array([e, u, -n])


def load_points(path: Path) -> list[dict]:
    """Survey points [{"n", "e"}, ...] -> [{"id", "n", "e", "lat", "lon"}, ...].

    Points far (> 1 km) from the median are skipped: they're almost always a typo, such as an
    easting with its leading digits missing."""
    raw = json.loads(Path(path).read_text())
    med_n = float(np.median([p["n"] for p in raw]))
    med_e = float(np.median([p["e"] for p in raw]))
    points = []
    for i, p in enumerate(raw):
        if abs(p["n"] - med_n) > 1000 or abs(p["e"] - med_e) > 1000:
            print(f"[geo] point {i} (n={p['n']:.3f}, e={p['e']:.3f}) is over 1 km from the others; skipped", flush=True)
            continue
        lat, lon = latlon_from_utm(p["n"], p["e"])
        points.append({"id": i, "n": p["n"], "e": p["e"], "lat": lat, "lon": lon})
    return points


# --- receiver samples ---
def parse_fix(d: dict, recv_wall: float) -> dict:
    """A bridge `data` message -> fix in metres/degrees, with validity flags and the epoch's wall time.

    Septentrio marks missing values with -2e10 (the bridge scales them, e.g. lat = -1.1e12°), and
    reports heading = pitch = roll = 0 when there's no attitude."""
    lat, lon, h = d.get("lat"), d.get("lng"), d.get("height")
    pos_ok = all(isinstance(v, (int, float)) for v in (lat, lon, h)) \
        and abs(lat) <= 90 and abs(lon) <= 180 and abs(h) < 1e6
    hdg, pitch, roll = d.get("heading"), d.get("pitch"), d.get("roll")
    att_ok = all(isinstance(v, (int, float)) and abs(v) <= 360 for v in (hdg, pitch)) \
        and not (hdg == 0 and pitch == 0 and not roll)
    # `time` is the GPS time of week (ms): use it to take the bridge's latency out.
    latency = 0.0
    tow = d.get("time")
    if isinstance(tow, (int, float)):
        now_tow = ((recv_wall - GPS_UNIX_OFFSET + GPS_LEAP) % 604800) * 1000
        lat_s = ((now_tow - tow + 302400000) % 604800000 - 302400000) / 1000
        if 0 <= lat_s < 2:  # else the host clock is off: use the receive time
            latency = lat_s
    fix = {
        "fix": " ".join(d["fixType"]) if isinstance(d.get("fixType"), list) else str(d.get("fixType", "?")),
        "pos_ok": pos_ok, "att_ok": att_ok, "latency": latency, "wall": recv_wall - latency,
        "hAcc": d.get("hAcc"), "vAcc": d.get("vAcc"),
    }
    if pos_ok:
        n, e = utm_from_latlon(lat, lon)
        fix.update(lat=lat, lon=lon, height=h * FT, n=n, e=e)
    if att_ok:
        fix.update(heading=float(hdg), pitch=float(pitch))
    return fix


# Binary `data` frame of the bridge (mosaic_hc05/js/wire.js), little-endian, 63 bytes:
#   0 u1 type (1) | 1 u1 device | 2 u1 fixType code (255 = none) | 3 u4 time (GPS TOW, ms)
#   7 f8 lat | 15 f8 lng | 23 f4 x 10 (DATA_F4); NaN = not received yet
DATA, DATA_LEN = 1, 63
DATA_F4 = ("height", "vn", "ve", "vu", "v", "heading", "pitch", "roll", "hAcc", "vAcc")
_DATA = struct.Struct("<BBBIdd10f")


def decode_data(buf: bytes, fix_names: dict) -> dict:
    """Binary `data` frame -> the same dict the bridge's SBF decoder produces."""
    _, device, fix, tow, lat, lng, *f4 = _DATA.unpack_from(buf)
    d = {"device": device, "time": tow, "lat": lat, "lng": lng,
         "fixType": [] if fix == 255 else [fix_names.get(str(fix), f"fix {fix}")]}
    d.update(zip(DATA_F4, f4))
    return {k: v for k, v in d.items() if not (isinstance(v, float) and math.isnan(v))}


class GnssClient:
    """Client for the receiver bridge (mosaic_hc05/apiws.js): a plain WebSocket, binary frames.

    Rare messages are JSON text frames, [type, message]; "meta" comes first and names the fix
    codes. Calls on_data(fix_dict, receive_wall_time) for every `data` frame and reconnects forever."""

    def __init__(self, url: str, on_data):
        self.url = url.replace("http://", "ws://").replace("https://", "wss://")
        self.on_data = on_data
        self.connected = False

    async def run(self) -> None:
        import websockets
        while True:
            try:
                async with websockets.connect(self.url, open_timeout=5, max_size=2 ** 20) as ws:
                    print(f"[geo] connected to the GNSS bridge at {self.url}", flush=True)
                    self.connected = True
                    fix_names: dict = {}
                    async for msg in ws:
                        if isinstance(msg, bytes):
                            if len(msg) >= DATA_LEN and msg[0] == DATA:
                                self.on_data(decode_data(msg, fix_names), time.time())
                        else:
                            kind, body = json.loads(msg)
                            if kind == "meta":
                                fix_names = body.get("fix", {})
            except asyncio.CancelledError:
                raise
            except Exception as e:  # noqa: BLE001 - bridge down, restarting, ...
                if self.connected:
                    print(f"[geo] GNSS bridge connection lost: {e}", flush=True)
            self.connected = False
            await asyncio.sleep(3)


class PoseHistory:
    """Recent camera orientations (B) by capture wall time, to pair with GNSS epochs."""

    def __init__(self, seconds: float = 10.0):
        self.buf: deque = deque()
        self.seconds = seconds

    def add(self, wall: float, q) -> None:
        self.buf.append((wall, np.asarray(q, float)))
        while self.buf and wall - self.buf[0][0] > self.seconds:
            self.buf.popleft()

    def at(self, wall: float, max_gap: float = 0.2):
        """Orientation nearest `wall`, or None if there's none within max_gap."""
        if not self.buf:
            return None
        t, q = min(self.buf, key=lambda s: abs(s[0] - wall))
        return q if abs(t - wall) <= max_gap else None


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


class GeoAlign:
    """Estimates B = R_y(yaw) L + t from GNSS fixes (L) and the camera orientation (B).

    heading_offset: camera heading minus the receiver's heading (deg). The receiver's heading is
        the direction from the main to the aux antenna, so 0 means that baseline points where the
        camera looks.
    lever: antenna position in the camera's Three.js axes (x right, y up, z back), m.
    """

    TAU = 5.0  # s, smoothing of the yaw (the IMU heading drifts slowly, the GNSS heading is noisy)

    def __init__(self, heading_offset: float = 0.0, lever=(0.0, 0.0, 0.0)):
        self.heading_offset = heading_offset
        self.lever = np.asarray(lever, float)
        self.reset()

    def reset(self) -> None:
        self.yaw = self.t = self.last_wall = None
        self.u_ref = None  # first antenna height, so the geo frame's y stays small

    def add(self, wall: float, ant_ll: np.ndarray, heading: float | None, q_cam) -> None:
        """ant_ll: antenna position in L (ellipsoidal up); q_cam: camera orientation in B."""
        if self.u_ref is None:
            self.u_ref = float(ant_ll[1])
        g = ant_ll - np.array([0, self.u_ref, 0])
        R_cam = quat_to_mat(*q_cam)
        dt = 0.0 if self.last_wall is None else max(0.0, wall - self.last_wall)
        self.last_wall = wall
        if heading is not None:
            f = R_cam @ np.array([0, 0, -1.0])
            meas = _wrap(math.atan2(-f[0], -f[2]) + math.radians(heading + self.heading_offset))
            a = min(1.0, dt / self.TAU)
            self.yaw = meas if self.yaw is None else _wrap(self.yaw + a * _wrap(meas - self.yaw))
        if self.yaw is None:
            return
        # the camera is at the origin of B, so the antenna is at R_cam @ lever
        self.t = R_cam @ self.lever - _ry(self.yaw) @ g

    def state(self) -> dict | None:
        if self.yaw is None or self.t is None:
            return None
        return {"yaw": self.yaw, "t": [float(v) for v in self.t], "u_ref": self.u_ref}


class Georef:
    """Ties it together: survey points, GNSS fixes, orientation history and the alignment."""

    def __init__(self, points_path: Path, publish, heading_offset: float = 0.0, lever=(0.0, 0.0, 0.0),
                 lines_path: Path | None = None):
        self.points = load_points(points_path)
        lat0 = float(np.mean([p["lat"] for p in self.points]))
        lon0 = float(np.mean([p["lon"] for p in self.points]))
        self.frame = LocalFrame(lat0, lon0)
        for p in self.points:
            x, _, z = self.frame.to_local(p["lat"], p["lon"], 0.0)
            p["x"], p["z"] = float(x), float(z)
        # guide line: the points of lines.json joined in file order, in the same geo frame
        self.line = []
        if lines_path is not None and Path(lines_path).exists():
            for p in json.loads(Path(lines_path).read_text()):
                x, _, z = self.frame.to_local(*latlon_from_utm(p["n"], p["e"]), 0.0)
                self.line.append({"id": p.get("id", len(self.line)), "n": p["n"], "e": p["e"],
                                  "x": float(x), "z": float(z)})
        self.poses = PoseHistory()
        self.align = GeoAlign(heading_offset, lever)
        self.publish = publish  # called with the "gnss" message after every fix
        self.last = None

    def points_message(self) -> dict:
        return {"type": "geo_points", "points": [{k: p[k] for k in ("id", "n", "e", "x", "z")} for p in self.points]}

    def line_message(self) -> dict:
        return {"type": "geo_line", "points": self.line}

    def on_frame(self, wall: float, pose: dict, tracking: str) -> None:
        if tracking == "orientation":
            self.poses.add(wall, pose["q"])

    def on_data(self, d: dict, recv_wall: float) -> None:
        fix = parse_fix(d, recv_wall)
        if fix["pos_ok"]:
            ant = self.frame.to_local(fix["lat"], fix["lon"], fix["height"])
            q = self.poses.at(fix["wall"])
            if q is not None:
                self.align.add(fix["wall"], ant, fix.get("heading"), q)
        self.last = {"type": "gnss", **fix, "align": self.align.state()}
        self.publish(self.last)

    def configure(self, msg: dict) -> None:
        if "heading_offset" in msg:
            new = float(msg["heading_offset"])
            if self.align.yaw is not None:  # apply it now instead of through the filter
                self.align.yaw = _wrap(self.align.yaw + math.radians(new - self.align.heading_offset))
            self.align.heading_offset = new
        if "lever" in msg:
            self.align.lever = np.asarray(msg["lever"], float)
        if msg.get("reset"):
            self.align.reset()
