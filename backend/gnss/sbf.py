"""Septentrio SBF: framing and decoding of the blocks the receivers are set up to stream.

A port of mosaic_hc05/js/sbf_framer.js and js/mosaic_decoder.js. Each decoded epoch comes out
twice:
  - `legacy`: the exact dict mosaic_decoder.js broadcasts as "data" (height in feet, DNU
    attitude as 0, its accuracy fields), so existing UIs of the bridge keep working.
  - `fix`: the same epoch in SI units with missing values as None, for the AR alignment.

Blocks (indices below are into the block without its 2 sync bytes, i.e. starting at the CRC):
  4007 PVTGeodetic       one "data" event per block, at the receiver's output rate
  5906 PosCovGeodetic    position covariance
  5938 AttEuler          dual-antenna attitude (mosaic-H)
  4226 INSNavGeod        GNSS/IMU attitude (AntaRx-Si3)
  4014 ReceiverStatus    "status" event
"""
import math
import struct

from .wire import META

SYNC = b"$@"
HEADER = 8  # sync(2) + CRC(2) + ID(2) + Length(2)
MAX_LENGTH = 4096
RAD = 57.29577951308232
FT_PER_M = 3.2808  # the factor mosaic_decoder.js uses for `height`
DNU = -2e10        # Septentrio "do not use" for floats

PVT, COV, ATT, INS, STATUS = 4007, 5906, 5938, 4226, 4014
INS_ATTITUDE_BIT = 1
FIX_NAMES = META["fix"]


def crc16(buf: bytes) -> int:
    """CRC-CCITT (poly 0x1021, init 0) over ID..end of block (guide 4.1.1)."""
    crc = 0
    for byte in buf:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
        crc &= 0xFFFF
    return crc


class SbfFramer:
    """Splits a raw byte stream into SBF blocks using each header's Length field, so a block is
    out the moment its last byte arrives. Blocks come out with the 2 sync bytes stripped (starting
    at the CRC). Blocks failing the CRC are dropped and the scan resumes after their sync."""

    def __init__(self):
        self.buffer = b""

    def feed(self, chunk: bytes) -> list[bytes]:
        buf = self.buffer + chunk if self.buffer else bytes(chunk)
        blocks, pos = [], 0
        while True:
            start = buf.find(SYNC, pos)
            if start == -1:
                # keep a trailing "$" in case the "@" comes in the next chunk
                pos = len(buf) - 1 if buf[-1:] == b"$" else len(buf)
                break
            pos = start
            if len(buf) - start < HEADER:
                break
            length = int.from_bytes(buf[start + 6:start + 8], "little")
            if length < HEADER or length % 4 or length > MAX_LENGTH:
                pos = start + 2
                continue
            if len(buf) - start < length:
                break
            block = buf[start:start + length]
            if crc16(block[4:]) == int.from_bytes(block[2:4], "little"):
                blocks.append(block[2:])
                pos = start + length
            else:
                pos = start + 2
        self.buffer = buf[pos:]
        return blocks


def _u2(e, i): return struct.unpack_from("<H", e, i)[0]
def _i2(e, i): return struct.unpack_from("<h", e, i)[0]
def _u4(e, i): return struct.unpack_from("<I", e, i)[0]
def _f4(e, i): return struct.unpack_from("<f", e, i)[0]
def _f8(e, i): return struct.unpack_from("<d", e, i)[0]


def _sqrt(v: float) -> float:
    return math.sqrt(v) if v >= 0 else float("nan")  # Math.sqrt of a negative is NaN


def _ok(v: float | None, limit: float = 1e9) -> float | None:
    return v if v is not None and math.isfinite(v) and v > -limit else None


def _bit_names(value: int, names: dict) -> list[str]:
    return [name for bit, name in names.items() if (value >> int(bit)) & 1]


def decode_status(e: bytes) -> dict | None:
    """ReceiverStatus (4014) -> the dict mosaic_decoder.js broadcasts as "status"."""
    length = _u2(e, 4) - 2  # block length minus the stripped sync
    if length < 32 or len(e) < length or crc16(e[2:length]) != _u2(e, 0):
        return None
    tow, cpu_load, ext_error = _u4(e, 6), e[12], e[13]
    rx_state, rx_error = _u4(e, 18), _u4(e, 22)
    n, sb_length, temperature = e[26], e[27], e[29]
    agc = []
    for i in range(n if sb_length >= 4 else 0):
        o = 30 + i * sb_length
        if o + 4 > length:
            break
        ident, gain = e[o], struct.unpack_from("<b", e, o + 1)[0]
        agc.append({
            "frontend": META["frontends"].get(str(ident & 0x1F), f"FE{ident & 0x1F}"),
            "antenna": META["antennas"].get(str(ident >> 5), f"ant{ident >> 5}"),
            "gain": None if gain == -128 else gain,  # None: frontend PLL not locked
            "sampleVar": None if e[o + 2] == 0 else e[o + 2],
            "blanking": e[o + 3],
        })
    # RxError.ANTENNA only flags overcurrent (short); an open active antenna shows up as
    # RxState.ACTIVEANTENNA being cleared. Both only describe the main antenna input.
    antenna = "short" if rx_error & (1 << 5) else "ok" if rx_state & (1 << 1) else "open"
    return {
        "tow": None if tow == 0xFFFFFFFF else tow,
        "wnc": _u2(e, 10),
        "cpuLoad": None if cpu_load == 255 else cpu_load,
        "temperature": None if temperature == 0 else temperature - 100,
        "upTime": _u4(e, 14),
        "cmdCount": e[28],
        "antenna": antenna,
        "extError": ext_error, "extErrors": _bit_names(ext_error, META["extErrorBits"]),
        "rxState": rx_state, "rxStates": _bit_names(rx_state, META["rxStateBits"]),
        "rxError": rx_error, "rxErrors": _bit_names(rx_error, META["rxErrorBits"]),
        "agc": agc,
    }


class SbfDecoder:
    """Accumulates the blocks of an epoch and calls
         on_data(legacy, fix)   for every PVTGeodetic
         on_status(status)      for every ReceiverStatus
    Block identity is bits 0-12 of the ID (bits 13-15 are the revision), and lengths are only a
    lower bound: later revisions append fields."""

    def __init__(self, on_data, on_status, device: int = 1):
        self.on_data, self.on_status, self.device = on_data, on_status, device
        self.payload: dict = {}  # legacy fields, carried over between epochs like the JS decoder
        self.fix: dict = {"tow": None, "mode": None, "fix": "?", "pos_ok": False, "lat": None, "lon": None,
                          "height": None, "heading": None, "pitch": None, "roll": None, "hAcc": None, "vAcc": None}
        self.confirmed = False  # a PVTGeodetic was seen: this port carries the SBF stream

    def decode(self, e: bytes) -> None:
        if len(e) < 4:
            return
        block = _u2(e, 2) & 0x1FFF
        try:
            if block == COV and len(e) >= 26:
                self._cov(e)
            elif block == ATT and len(e) >= 26:
                self._att(e)
            elif block == INS and len(e) >= 54:
                self._ins(e)
            elif block == STATUS and len(e) >= 30:
                status = decode_status(e)
                if status:
                    self.on_status({**status, "device": self.device})
        except struct.error:  # truncated block: skipped, as the JS decoder's try/catch does
            pass
        if block == PVT and len(e) >= 92:
            try:
                self._pvt(e)
            except struct.error:
                pass
            self.confirmed = True
            self.on_data({**self.payload, "device": self.device}, dict(self.fix))

    def _pvt(self, e: bytes) -> None:
        tow, mode, error = _u4(e, 6), e[12], e[13]
        lat, lng, h = _f8(e, 14) * RAD, _f8(e, 22) * RAD, _f8(e, 30)
        vn, ve, vu = _f4(e, 42), _f4(e, 46), _f4(e, 50)
        name = FIX_NAMES.get(str(mode))
        self.payload.update(time=tow, lat=lat, lng=lng, height=FT_PER_M * h,
                            fixType=[name], vn=vn, ve=ve, vu=vu, v=math.sqrt(vn ** 2 + ve ** 2 + vu ** 2))
        kind = mode & 0x0F  # bits 6-7 are the 2D and base flags
        pos_ok = kind != 0 and error == 0 and abs(lat) <= 90 and abs(lng) <= 180 and abs(h) < 1e6
        self.fix.update(tow=tow, mode=mode, fix=FIX_NAMES.get(str(kind), f"mode {mode}"), pos_ok=pos_ok,
                        lat=lat if pos_ok else None, lon=lng if pos_ok else None, height=h if pos_ok else None)

    def _cov(self, e: bytes) -> None:
        cov_lat, cov_lon, cov_hgt = _f4(e, 14), _f4(e, 18), _f4(e, 22)
        # mosaic_decoder.js's (mislabelled, oddly scaled) accuracy fields, kept for compatibility
        self.payload.update(vAcc=_sqrt(cov_lat) * 204, hAcc=_sqrt(cov_hgt) * 1000)
        ok = all(v is not None and v >= 0 for v in (_ok(cov_lat), _ok(cov_lon), _ok(cov_hgt)))
        self.fix.update(hAcc=math.sqrt(cov_lat + cov_lon) if ok else None, vAcc=math.sqrt(cov_hgt) if ok else None)

    def _att(self, e: bytes) -> None:
        pitch, heading, roll = _f4(e, 22), _f4(e, 18), _f4(e, 26)
        legacy = lambda v: v if v > -20000 else 0  # noqa: E731 - NaN compares false -> 0
        self.payload.update(time=_u4(e, 6), heading=legacy(heading), pitch=legacy(pitch), roll=legacy(roll))
        self.fix.update(heading=_ok(heading, 20000), pitch=_ok(pitch, 20000), roll=_ok(roll, 20000))

    def _ins(self, e: bytes) -> None:
        # The Attitude sub-block only exists if its SBList bit is set; sub-blocks are packed
        # back-to-back (12 bytes each) in increasing bit order after the fixed header.
        sb_list = _u2(e, 52)
        if not sb_list & (1 << INS_ATTITUDE_BIT):
            return
        offset = 54 + 12 * sum(1 for bit in range(INS_ATTITUDE_BIT) if sb_list & (1 << bit))
        if len(e) < offset + 12:
            return
        heading, pitch, roll = _f4(e, offset), _f4(e, offset + 4), _f4(e, offset + 8)
        legacy = lambda v: v if v > -1e9 else 0  # noqa: E731
        self.payload.update(time=_u4(e, 6), heading=legacy(heading), pitch=legacy(pitch), roll=legacy(roll))
        self.fix.update(heading=_ok(heading), pitch=_ok(pitch), roll=_ok(roll))
