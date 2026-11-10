"""GNSS georeferencing: point/line layers, GNSS fixes (from the receiver or simulated from the UI),
and the transform that places the layers in the tracking world.

Frames:
  ENU  local tangent plane at the session origin: east, north, up (m)
  L    ENU in Three.js axes: x = east, y = up, z = -north ("geo frame")
  B    the backend's Three.js world (IMU orientation, arbitrary heading, camera at the origin)

Both L and B are gravity-aligned, so B = R_y(yaw) L + t. GeoAlign takes the yaw from a heading
(against the IMU's heading) and t from each fix, so the GNSS is the camera position and the IMU
only turns the camera between fixes.

Position sources:
  receiver  RTK fixes; yaw from the dual-antenna heading (or the INS attitude), filtered
  sim       a position set from the UI, re-sent at 10 Hz; the yaw is set once from a heading the
            UI gives ("the camera faces H° now") and the IMU turns the camera from there

Layers and simulated positions are latitude/longitude only. The session origin is the centroid
of the first layers (or the first fix), so x/z stay small. Whatever frame the RTK base is surveyed
in is the frame the layers end up in.
"""
import json
import math
import time
from collections import deque
from pathlib import Path

import numpy as np

from .tracking import quat_to_mat

# GRS80; WGS84 differs by < 0.1 mm.
A = 6378137.0
F = 1 / 298.257222101
E2 = F * (2 - F)
GPS_UNIX_OFFSET = 315964800  # GPS epoch (1980-01-06) in unix seconds
GPS_LEAP = 18                # GPS - UTC (s)
REORIGIN_DISTANCE = 5000.0   # m; layers further than this from the origin start a new local frame
SIM_RATE = 10.0              # Hz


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
        self.lat0, self.lon0 = lat0, lon0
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

    def distance(self, lat: float, lon: float) -> float:
        x, _, z = self.to_local(lat, lon, 0.0)
        return math.hypot(x, z)


# --- layers ---
def _coord(p, where: str) -> tuple[float, float]:
    """A point as {lat, lon} (or lng), or [lon, lat] (GeoJSON order)."""
    if isinstance(p, (list, tuple)) and len(p) >= 2:
        lon, lat = float(p[0]), float(p[1])
    elif isinstance(p, dict) and "lat" in p and ("lon" in p or "lng" in p):
        lat, lon = float(p["lat"]), float(p.get("lon", p.get("lng")))
    else:
        raise ValueError(f"{where}: expected {{lat, lon}} or [lon, lat], got {json.dumps(p)[:80]}")
    if not (abs(lat) <= 90 and abs(lon) <= 180):
        raise ValueError(f"{where}: lat/lon out of range ({lat}, {lon})")
    return lat, lon


def _style(src: dict, out: dict) -> dict:
    for k in ("label", "color"):
        if isinstance(src, dict) and src.get(k) is not None:
            out[k] = str(src[k])
    return out


def parse_layers(msg: dict) -> dict:
    """{"points": [...], "lines": [...]} -> {"points": [{id, lat, lon, label?, color?}],
    "lines": [{id, points: [{lat, lon}], label?, color?}]}. A line is {id?, points: [...]} or a
    bare list of points."""
    points, lines = [], []
    for i, p in enumerate(msg.get("points") or []):
        lat, lon = _coord(p, f"points[{i}]")
        pid = p.get("id", i) if isinstance(p, dict) else i
        points.append(_style(p, {"id": pid, "lat": lat, "lon": lon}))
    for i, line in enumerate(msg.get("lines") or []):
        pts = line.get("points") if isinstance(line, dict) else line
        if not isinstance(pts, list) or len(pts) < 2:
            raise ValueError(f"lines[{i}]: a line needs at least 2 points")
        coords = [_coord(p, f"lines[{i}].points[{j}]") for j, p in enumerate(pts)]
        lid = line.get("id", i) if isinstance(line, dict) else i
        lines.append(_style(line, {"id": lid, "points": [{"lat": a, "lon": b} for a, b in coords]}))
    return {"points": points, "lines": lines}


def load_layer_files(points_path: Path | None, lines_path: Path | None) -> dict:
    """[{"lat", "lon"}, ...] for points (ids are the index), and the points of lines.json joined
    in file order as one line."""
    msg = {"points": [], "lines": []}
    if points_path:
        raw = json.loads(Path(points_path).read_text())
        msg["points"] = [{"id": i, **p} for i, p in enumerate(raw)]
    if lines_path and Path(lines_path).exists():
        msg["lines"].append({"id": 0, "points": json.loads(Path(lines_path).read_text())})
    return parse_layers(msg)


# --- fixes ---
def fix_latency(tow_ms, recv_wall: float) -> float:
    """Receive time minus the epoch's GPS time of week (s), or 0 if the host clock is off."""
    if not isinstance(tow_ms, (int, float)):
        return 0.0
    now_tow = ((recv_wall - GPS_UNIX_OFFSET + GPS_LEAP) % 604800) * 1000
    lat_s = ((now_tow - tow_ms + 302400000) % 604800000 - 302400000) / 1000
    return lat_s if 0 <= lat_s < 2 else 0.0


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

    def latest(self, max_age: float = 0.5):
        if not self.buf or time.time() - self.buf[-1][0] > max_age:
            return None
        return self.buf[-1][1]


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _camera_yaw(q_cam) -> float:
    """Heading of the camera's view direction in B (rad, Three.js convention)."""
    f = quat_to_mat(*q_cam) @ np.array([0, 0, -1.0])
    return math.atan2(-f[0], -f[2])


class GeoAlign:
    """Estimates B = R_y(yaw) L + t from GNSS fixes (L) and the camera orientation (B).

    heading_offset: camera heading minus the heading the source reports (deg). For the receiver
        that heading is the direction from the main to the aux antenna, so 0 means that baseline
        points where the camera looks.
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

    def set_heading(self, heading: float, q_cam) -> None:
        """Take the yaw from this heading now, without the filter."""
        self.yaw = _wrap(_camera_yaw(q_cam) + math.radians(heading + self.heading_offset))

    def add(self, wall: float, ant_ll: np.ndarray, heading: float | None, q_cam) -> None:
        """ant_ll: antenna position in L (ellipsoidal up); q_cam: camera orientation in B."""
        if self.u_ref is None:
            self.u_ref = float(ant_ll[1])
        g = ant_ll - np.array([0, self.u_ref, 0])
        R_cam = quat_to_mat(*q_cam)
        dt = 0.0 if self.last_wall is None else max(0.0, wall - self.last_wall)
        self.last_wall = wall
        if heading is not None:
            meas = _wrap(_camera_yaw(q_cam) + math.radians(heading + self.heading_offset))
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
    """Ties it together: layers, fixes, orientation history and the alignment.

    publish(message): called with "layers", "gnss" and "state" messages for the AR clients."""

    def __init__(self, publish, source: str = "receiver", heading_offset: float = 0.0, lever=(0.0, 0.0, 0.0)):
        self.publish = publish
        self.frame: LocalFrame | None = None
        self.layers = {"points": [], "lines": []}
        self.poses = PoseHistory()
        self.align_rx = GeoAlign(heading_offset, lever)
        self.align_sim = GeoAlign()  # the simulated position is the camera's own, and so is its heading
        self.source = source
        self.sim_pos: dict | None = None  # {lat, lon, height}
        self.sim_heading: float | None = None
        self.sim_heading_assumed = False
        self._pending_heading: float | None = None
        self.last: dict | None = None           # last "gnss" message of the active source
        self.last_receiver: dict | None = None  # last receiver fix, whatever the source

    @property
    def align(self) -> GeoAlign:
        return self.align_sim if self.source == "sim" else self.align_rx

    # --- local frame and layers ---
    def _set_frame(self, lat: float, lon: float) -> None:
        self.frame = LocalFrame(lat, lon)
        self.align_rx.reset()
        self.align_sim.reset()
        if self.sim_heading is not None:
            self._pending_heading = self.sim_heading
        for p in self.layers["points"]:
            self._place(p)
        for line in self.layers["lines"]:
            for p in line["points"]:
                self._place(p)

    def _place(self, p: dict) -> None:
        x, _, z = self.frame.to_local(p["lat"], p["lon"], 0.0)
        p["x"], p["z"] = round(float(x), 4), round(float(z), 4)

    def set_layers(self, layers: dict) -> None:
        """Parsed layers (parse_layers)."""
        self.layers = layers
        coords = [(p["lat"], p["lon"]) for p in layers["points"]] + \
                 [(p["lat"], p["lon"]) for line in layers["lines"] for p in line["points"]]
        if coords:
            lat0 = float(np.mean([c[0] for c in coords]))
            lon0 = float(np.mean([c[1] for c in coords]))
            if self.frame is None or self.frame.distance(lat0, lon0) > REORIGIN_DISTANCE:
                self._set_frame(lat0, lon0)
        if self.frame:
            for p in layers["points"]:
                self._place(p)
            for line in layers["lines"]:
                for p in line["points"]:
                    self._place(p)
        self.publish(self.layers_message())

    def layers_message(self) -> dict:
        return {"type": "layers",
                "origin": {"lat": self.frame.lat0, "lon": self.frame.lon0} if self.frame else None,
                "points": self.layers["points"] if self.frame else [],
                "lines": self.layers["lines"] if self.frame else []}

    # --- inputs ---
    def on_frame(self, wall: float, pose: dict, tracking: str) -> None:
        if tracking == "orientation":
            self.poses.add(wall, pose["q"])
            if self._pending_heading is not None and self.source == "sim":
                self.align_sim.set_heading(self._pending_heading, pose["q"])
                self._pending_heading = None

    def on_receiver_fix(self, fix: dict, recv_wall: float) -> None:
        latency = fix_latency(fix.get("tow"), recv_wall)
        msg = self._process(fix, recv_wall - latency, latency, self.align_rx, "receiver",
                            update=self.source == "receiver")
        self.last_receiver = msg
        if self.source == "receiver":
            self.last = msg
            self.publish(msg)

    def tick_sim(self) -> None:
        """Called at SIM_RATE: the simulated position as a fix."""
        if self.source != "sim" or self.sim_pos is None:
            return
        if self.align_sim.yaw is None and self._pending_heading is None:
            # no heading given yet: assume the camera faces north now
            self._pending_heading, self.sim_heading_assumed = 0.0, True
            q = self.poses.latest()
            if q is not None:
                self.align_sim.set_heading(0.0, q)
                self._pending_heading = None
        fix = {"fix": "Simulated", "pos_ok": True, "heading": None, "pitch": None, "roll": None,
               "hAcc": 0.0, "vAcc": 0.0, **self.sim_pos}
        self.last = self._process(fix, time.time(), 0.0, self.align_sim, "sim")
        self.publish(self.last)

    def _process(self, fix: dict, wall: float, latency: float, align: GeoAlign, source: str,
                 update: bool = True) -> dict:
        pos_ok = bool(fix.get("pos_ok"))
        att_ok = fix.get("heading") is not None
        msg = {"type": "gnss", "source": source, "fix": fix.get("fix", "?"), "pos_ok": pos_ok, "att_ok": att_ok,
               "latency": latency, "wall": wall, "hAcc": fix.get("hAcc"), "vAcc": fix.get("vAcc")}
        if pos_ok:
            msg.update(lat=fix["lat"], lon=fix["lon"], height=fix.get("height") or 0.0)
        if att_ok:
            msg.update(heading=float(fix["heading"]), pitch=float(fix["pitch"] or 0.0))
        if pos_ok and update:
            if self.frame is None:
                self._set_frame(fix["lat"], fix["lon"])
                self.publish(self.layers_message())
            ant = self.frame.to_local(fix["lat"], fix["lon"], msg["height"])
            q = self.poses.at(wall)
            if q is not None:
                align.add(wall, ant, fix.get("heading"), q)
        msg["align"] = align.state() if update else None
        if source == "sim":
            msg["sim"] = {"heading": self.sim_heading, "heading_assumed": self.sim_heading_assumed}
        return msg

    # --- commands from the UI ---
    def set_source(self, source: str) -> None:
        if source not in ("receiver", "sim"):
            raise ValueError(f"unknown source {source!r}: use 'receiver' or 'sim'")
        if source != self.source:
            self.source = source
            self.last = self.last_receiver if source == "receiver" else None
            if source == "sim" and self.sim_heading is not None and self.align_sim.yaw is None:
                self._pending_heading = self.sim_heading
        self.publish(self.state_message())

    def set_sim(self, msg: dict) -> None:
        """{lat, lon}, optional height (m) and heading (deg, where the camera
        faces now). Any subset: a heading alone re-aims the scene without moving it."""
        if "lat" in msg:
            lat, lon = _coord(msg, "sim")
            height = float(msg["height"]) if msg.get("height") is not None else \
                (self.sim_pos or {}).get("height", 0.0)
            self.sim_pos = {"lat": lat, "lon": lon, "height": height}
        if msg.get("heading") is not None:
            self.sim_heading = float(msg["heading"]) % 360
            self.sim_heading_assumed = False
            q = self.poses.latest()
            if q is not None and self.source == "sim":
                self.align_sim.set_heading(self.sim_heading, q)
                self._pending_heading = None
            else:
                self._pending_heading = self.sim_heading
        if msg.get("clear"):
            self.sim_pos, self.sim_heading, self._pending_heading = None, None, None
            self.align_sim.reset()
        self.tick_sim()
        self.publish(self.state_message())

    def configure(self, msg: dict) -> None:
        if "heading_offset" in msg:
            new = float(msg["heading_offset"])
            a = self.align_rx
            if a.yaw is not None:  # apply it now instead of through the filter
                a.yaw = _wrap(a.yaw + math.radians(new - a.heading_offset))
            a.heading_offset = new
        if "lever" in msg:
            self.align_rx.lever = np.asarray(msg["lever"], float)
        if msg.get("reset"):
            self.align.reset()
            if self.source == "sim":
                self.sim_heading_assumed = False
                if self.sim_heading is not None:
                    self._pending_heading = self.sim_heading

    def reset_alignment(self) -> None:
        """Both alignments, e.g. after the camera restarted in a new IMU world. A simulated
        heading is applied again to the first new pose."""
        self.align_rx.reset()
        self.align_sim.reset()
        if self.sim_heading is not None:
            self._pending_heading = self.sim_heading

    def state_message(self) -> dict:
        return {"type": "state", "source": self.source,
                "sim": {**(self.sim_pos or {}), "heading": self.sim_heading,
                        "heading_assumed": self.sim_heading_assumed} if self.sim_pos or self.sim_heading is not None else None,
                "heading_offset": self.align_rx.heading_offset, "lever": [float(v) for v in self.align_rx.lever]}
