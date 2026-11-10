"""Wire format of the GNSS stream, byte-compatible with mosaic_hc05/apiws.js (js/wire.js).

The frequent messages are binary WebSocket frames, little-endian, the first byte being the type:

  data   (0x01, 63 bytes, at the receiver output rate)
    0 u1 type | 1 u1 device | 2 u1 fixType code (255 = none)
    3 u4 time | 7 f8 lat | 15 f8 lng
    23 f4 height, vn, ve, vu, v, heading, pitch, roll, hAcc, vAcc
    a NaN f4 means the field hasn't been received yet and is left out

  stats  (0x02, 9 bytes, 1 Hz)
    0 u1 type | 1 f4 ntripKbps | 5 f4 serialKbps

  status (0x03, 26 + 4*n bytes, 1 Hz): raw ReceiverStatus fields
    0 u1 type | 1 u1 device | 2 u4 tow (DNU 0xffffffff) | 6 u2 wnc
    8 u1 cpuLoad (DNU 255) | 9 u1 extError | 10 u4 upTime | 14 u4 rxState
    18 u4 rxError | 22 u1 cmdCount | 23 u1 temperature+100 (DNU 0)
    24 u1 antenna (0 ok, 1 open, 2 short) | 25 u1 n
    26 + 4*i: u1 frontend | antenna << 5, i1 gain (-128 unlocked),
              u1 sampleVar (DNU 0), u1 blanking

Everything else (boot, ports, gps, ntrip, driver, meta) is rare and goes out as a JSON text
frame: [type, message]. "meta" is sent first on every connection and carries the name tables the
decoder needs to turn codes back into names.
"""
import json
import math
import struct

META = {
    "fix": {"0": "No GNSS", "1": "Stand Alone", "2": "Differential", "3": "Fixed Location",
            "4": "RTX fixed amb", "5": "RTX float amb", "6": "SBAS aided PVT",
            "7": "Moving Base RTK Fixed", "8": "Moving Base RTK Float", "9": "Reserved",
            "10": "Precise PPP", "11": "Reserved"},
    "extErrorBits": {"0": "SISERROR", "1": "DIFFCORRERROR", "2": "EXTSENSORERROR", "3": "SETUPERROR"},
    "rxStateBits": {"1": "ACTIVEANTENNA", "2": "EXT_FREQ", "3": "EXT_TIME", "4": "WNSET", "5": "TOWSET",
                    "6": "FINETIME", "7": "INTERNALDISK_ACTIVITY", "8": "INTERNALDISK_FULL",
                    "9": "INTERNALDISK_MOUNTED", "10": "INT_ANT", "11": "REFOUT_LOCKED",
                    "13": "EXTERNALDISK_ACTIVITY", "14": "EXTERNALDISK_FULL", "15": "EXTERNALDISK_MOUNTED",
                    "16": "PPS_IN_CAL", "17": "DIFFCORR_IN", "18": "INTERNET"},
    "rxErrorBits": {"3": "SOFTWARE", "4": "WATCHDOG", "5": "ANTENNA", "6": "CONGESTION", "8": "MISSEDEVENT",
                    "9": "CPUOVERLOAD", "10": "INVALIDCONFIG", "11": "OUTOFFENCE"},
    "frontends": {"0": "GPSL1/E1", "1": "GLOL1", "2": "E6", "3": "GPSL2", "4": "GLOL2", "5": "L5/E5a/B2a",
                  "6": "E5b/B2b", "7": "E5", "8": "L1 combined", "9": "L2 combined", "10": "MSS/L-band",
                  "11": "B1", "12": "B3", "13": "S-band", "14": "B3/E6"},
    "antennas": {"0": "main", "1": "aux1", "2": "aux2"},
}

DATA, STATS, STATUS = 1, 2, 3
DATA_F4 = ("height", "vn", "ve", "vu", "v", "heading", "pitch", "roll", "hAcc", "vAcc")
DATA_LEN = 23 + len(DATA_F4) * 4
STATUS_LEN = 26
ANTENNA = ("ok", "open", "short")
BINARY_TYPES = {DATA: "data", STATS: "stats", STATUS: "status"}

_DATA = struct.Struct("<BBBIdd10f")
_STATS = struct.Struct("<Bff")
_STATUS = struct.Struct("<BBIHBBIIIBBBB")
_AGC = struct.Struct("<BbBB")
NAN = float("nan")


def _invert(m: dict) -> dict:
    return {v: int(k) for k, v in m.items()}  # later codes win, as in wire.js


_FIX_CODES = _invert(META["fix"])
_FRONTEND_CODES = _invert(META["frontends"])
_ANTENNA_CODES = _invert(META["antennas"])


def _code_of(name, inverted: dict, prefix: str) -> int:
    """Unknown frontends/antennas are named FE<id>/ant<id> by the decoder."""
    if name in inverted:
        return inverted[name]
    try:
        return int(str(name)[len(prefix):])
    except ValueError:
        return 0


def _num(v) -> float:
    return NAN if v is None else float(v)


def _json_safe(v):
    """NaN/inf -> null, the way JSON.stringify writes them."""
    if isinstance(v, float) and not math.isfinite(v):
        return None
    if isinstance(v, dict):
        return {k: _json_safe(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_json_safe(x) for x in v]
    return v


def encode_data(m: dict) -> bytes:
    fix = (m.get("fixType") or [None])[0]
    return _DATA.pack(DATA, m.get("device") or 0, _FIX_CODES.get(fix, 255), int(m.get("time") or 0) & 0xFFFFFFFF,
                      _num(m.get("lat")), _num(m.get("lng")), *(_num(m.get(k)) for k in DATA_F4))


def encode_stats(m: dict) -> bytes:
    return _STATS.pack(STATS, m["ntripKbps"], m["serialKbps"])


def encode_status(m: dict) -> bytes:
    agc = m["agc"][:255]
    out = bytearray(_STATUS.pack(
        STATUS, m.get("device") or 0, 0xFFFFFFFF if m["tow"] is None else m["tow"], m["wnc"],
        255 if m["cpuLoad"] is None else m["cpuLoad"], m["extError"], m["upTime"],
        m["rxState"] & 0xFFFFFFFF, m["rxError"] & 0xFFFFFFFF, m["cmdCount"],
        0 if m["temperature"] is None else m["temperature"] + 100,
        ANTENNA.index(m["antenna"]) if m["antenna"] in ANTENNA else 0, len(agc)))
    for a in agc:
        fe = _code_of(a["frontend"], _FRONTEND_CODES, "FE") & 0x1F
        ant = _code_of(a["antenna"], _ANTENNA_CODES, "ant") & 0x07
        out += _AGC.pack(fe | (ant << 5), -128 if a["gain"] is None else a["gain"],
                         0 if a["sampleVar"] is None else a["sampleVar"], a["blanking"])
    return bytes(out)


_BINARY = {"data": encode_data, "stats": encode_stats, "status": encode_status}


def encode(kind: str, message) -> bytes | str:
    """bytes for the binary types, a JSON string ([type, message]) for the others."""
    if kind in _BINARY:
        return _BINARY[kind](message)
    return json.dumps([kind, _json_safe(message)], separators=(",", ":"), allow_nan=False)


def decode_data(buf: bytes, fix_names: dict = META["fix"]) -> dict:
    """Binary `data` frame -> the same dict the SBF decoder produces (missing fields left out)."""
    _, device, fix, tow, lat, lng, *f4 = _DATA.unpack_from(buf)
    d = {"time": tow, "lat": lat, "lng": lng,
         "fixType": [] if fix == 255 else [fix_names.get(str(fix), f"fix {fix}")]}
    d.update(zip(DATA_F4, f4))
    d = {k: v for k, v in d.items() if not (isinstance(v, float) and math.isnan(v))}
    d["device"] = device
    return d
