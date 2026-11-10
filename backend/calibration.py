"""Rig calibration: where the camera is relative to the GNSS antenna, how high it is above the
ground, and how its view direction relates to the receiver's heading. Drawn in
assets/calibration.svg (served at /api/calibration/diagram.svg).

  camera_offset   {x, y, z}: camera lens centre minus the main antenna's reference point (ARP), m,
                  in the rig frame: x right, y forward (where the camera looks), z up
  camera_height   camera lens centre above the ground, m
  heading_offset  camera heading minus the receiver's heading (main -> aux antenna), deg

GET/PUT /api/calibration reads and sets it, /api/calibration/schema is its JSON schema, so other
software can run the calibration. It is saved to calibration.json.
"""
import copy
import json
import math
from pathlib import Path

DIAGRAM = Path(__file__).parent / "assets" / "calibration.svg"

AXES = "rig frame: x right, y forward (the direction the camera looks), z up"

SCHEMA = {
    "$schema": "https://json-schema.org/draft/2020-12/schema",
    "$id": "/api/calibration/schema",
    "title": "ext-ar rig calibration",
    "description": "How the camera is mounted relative to the GNSS antennas and the ground. "
                   "Diagram: /api/calibration/diagram.svg. PUT any subset to /api/calibration.",
    "type": "object",
    "additionalProperties": False,
    "properties": {
        "camera_offset": {
            "title": "RGB camera position relative to the main GNSS antenna",
            "description": "Camera lens centre minus the main antenna's reference point (ARP), "
                           f"m, in the {AXES}. Measured with the camera level; the rig is rigid, so the "
                           "offset turns with the camera.",
            "type": "object",
            "additionalProperties": False,
            "properties": {
                "x": {"title": "X: right", "description": "Sideways distance, positive when the camera is "
                      "to the right of the antenna (looking where the camera looks).",
                      "type": "number", "unit": "m", "minimum": -10, "maximum": 10, "default": 0.0},
                "y": {"title": "Y: forward", "description": "Horizontal distance along the view direction, "
                      "positive when the camera is in front of the antenna.",
                      "type": "number", "unit": "m", "minimum": -10, "maximum": 10, "default": 0.0},
                "z": {"title": "Z: up (height difference)", "description": "Vertical distance, positive when "
                      "the camera is above the antenna; negative for the usual antenna on top.",
                      "type": "number", "unit": "m", "minimum": -10, "maximum": 10, "default": 0.0},
            },
        },
        "camera_height": {
            "title": "Camera height above the ground",
            "description": "Camera lens centre above the ground, m. Points and lines are drawn on the "
                           "ground this far below the camera.",
            "type": "number", "unit": "m", "minimum": 0, "maximum": 10, "default": 1.0,
        },
        "heading_offset": {
            "title": "Heading offset",
            "description": "Camera heading minus the heading the receiver reports (the direction from the "
                           "main to the aux antenna), degrees clockwise. 0 when the antenna baseline points "
                           "where the camera looks, 90 when the aux antenna is to the camera's left.",
            "type": "number", "unit": "deg", "minimum": -180, "maximum": 180, "default": 0.0,
        },
    },
}

_PROPS = SCHEMA["properties"]
_OFFSET = _PROPS["camera_offset"]["properties"]
DEFAULT = {"camera_offset": {k: v["default"] for k, v in _OFFSET.items()},
           "camera_height": _PROPS["camera_height"]["default"],
           "heading_offset": _PROPS["heading_offset"]["default"]}


def _number(value, where: str, spec: dict) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{where}: expected a number, got {json.dumps(value)[:40]}")
    if where == "heading_offset":
        return (float(value) + 180) % 360 - 180
    if not spec["minimum"] <= value <= spec["maximum"]:
        raise ValueError(f"{where}: {value} is out of range [{spec['minimum']}, {spec['maximum']}] {spec['unit']}")
    return float(value)


class Calibration:
    def __init__(self, path: Path | None = None, values: dict | None = None):
        self.path = path
        self.values = copy.deepcopy(DEFAULT)
        if values:
            self.values = self._merged(values)

    @classmethod
    def load(cls, path: Path) -> "Calibration":
        return cls(path, json.loads(path.read_text()) if path.exists() else None)

    def _merged(self, patch: dict) -> dict:
        """The current values with `patch` applied; raises ValueError naming the bad field."""
        if not isinstance(patch, dict):
            raise ValueError("calibration: expected an object")
        out = copy.deepcopy(self.values)
        for key, value in patch.items():
            if key == "type":  # the WebSocket message's own type
                continue
            if key == "camera_offset":
                if not isinstance(value, dict):
                    raise ValueError("camera_offset: expected {x, y, z}")
                for axis, v in value.items():
                    if axis not in _OFFSET:
                        raise ValueError(f"camera_offset.{axis}: unknown axis (x right, y forward, z up)")
                    out["camera_offset"][axis] = _number(v, f"camera_offset.{axis}", _OFFSET[axis])
            elif key in ("camera_height", "heading_offset"):
                out[key] = _number(value, key, _PROPS[key])
            else:
                raise ValueError(f"{key}: unknown calibration field (camera_offset, camera_height, heading_offset)")
        return out

    def update(self, patch: dict, save: bool = True) -> dict:
        """Apply any subset of the fields (all checked before any is applied) and save."""
        self.values = self._merged(patch)
        if save and self.path:
            tmp = self.path.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.values, indent=2) + "\n")
            tmp.replace(self.path)
        return self.values

    @property
    def heading_offset(self) -> float:
        return self.values["heading_offset"]

    def lever(self) -> list[float]:
        """The antenna's position in the camera's Three.js axes (x right, y up, z back), m."""
        o = self.values["camera_offset"]
        return [-o["x"], -o["z"], o["y"]]

    @staticmethod
    def offset_from_lever(lever) -> dict:
        """Inverse of lever(), for the older geo_config message."""
        x, y, z = (float(v) for v in lever)
        return {"x": -x, "y": z, "z": -y}

    def message(self) -> dict:
        return {"type": "calibration", **self.values}
