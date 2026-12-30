#!/usr/bin/env python3
"""Driver for the Fluke 43 / 43B Power Quality Analyzer over its optical port.

Protocol reference: "Remote Control and Programming Reference for the FLUKE 43
family" (PM9080 / OC4USB adapter).  Default link is 1200 baud, 8N1, flow
control off (binary replies carry 0x11/0x13 payload bytes).
Every command is ASCII + CR; the instrument always answers
<acknowledge><CR>, 0 meaning OK, and queries then follow with their data.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import hashlib
import json
import math
import os
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass, field, asdict

import serial

DEFAULT_PORT = "/dev/ttyUSB0"
STABLE_PORT = "/dev/fluke43b"          # udev SYMLINK, see README
DEFAULT_BAUD = 1200
BAUD_RATES = (1200, 2400, 4800, 9600, 19200)

ACK_NAMES = {
    0: "OK",
    1: "Syntax error",
    2: "Execution error",
    3: "Synchronization error",
    4: "Communication error",
}

# Status word bits (IS command, appendix B)
IS_BITS = [
    (1, "maintenance mode"),
    (2, "charging"),
    (4, "recording"),
    (8, "autoranging"),
    (16, "remote"),
    (32, "battery connected"),
    (64, "power adapter connected"),
    (128, "calibration necessary"),
    (256, "hold"),
    (512, "pre-calibration busy"),
    (1024, "pre-calibration valid"),
    (4096, "triggered"),
    (8192, "instrument on"),
    (16384, "instrument reset occurred"),
]

ST_BITS = [
    (1, "illegal command"),
    (2, "command parameter error"),
    (4, "parameter out of range"),
    (8, "command not allowed in this mode"),
    (16, "command not implemented"),
    (32, "measurement error"),
    (64, "data error"),
    (512, "device busy"),
    (16384, "reset occurred"),
]

UNITS = {
    0: "", 1: "V", 2: "A", 3: "Ω", 4: "W", 5: "F", 6: "K", 7: "s", 8: "h",
    9: "d", 10: "Hz", 11: "°", 12: "°C", 13: "°F", 14: "%", 15: "dBm(50Ω)",
    16: "dBm(600Ω)", 17: "dBV", 18: "dBA", 19: "dBW", 20: "VAR", 21: "VA",
}

SOURCES = {1: "input A (voltage)", 2: "input B (current)",
           3: "external / meter", 12: "A>B", 21: "B>A"}

TYPES = {
    0: "none", 1: "mean", 2: "rms", 3: "true rms", 4: "peak-peak",
    5: "peak max", 6: "peak min", 7: "crest factor", 8: "period",
    9: "duty cycle -", 10: "duty cycle +", 11: "frequency",
    12: "pulse width -", 13: "pulse width +", 14: "phase", 15: "diode",
    16: "continuity", 18: "reactive power", 19: "apparent power",
    20: "real power", 21: "harmonic reactive power",
    22: "harmonic apparent power", 23: "harmonic real power",
    24: "harmonic rms", 25: "displacement power factor",
    26: "total power factor", 27: "THD", 28: "THD vs fundamental",
    29: "K factor (EU)", 30: "K factor (US)", 31: "line frequency",
    32: "ac average",
}


# The instrument leaves <type> as 0 (None) for the absolute rms of the
# selected harmonic and 2 (plain Rms) for its %-of-total twin, so the type
# alone loses what the reading actually is.  The manual's per-mode reading
# table is authoritative here.
MODE_LABELS = {
    "HARMONICS": {
        51: "harmonic rms (absolute)",
        61: "harmonic rms (% of total)",
    },
}


def infer_mode(types: set[int]) -> str:
    """Reading <no> is reused per instrument mode, but <type> is not, so guess
    the mode from the types on display."""
    if types & {18, 19, 20, 25, 26}:
        return "POWER"
    if types & {21, 22, 23, 24, 27, 28, 29, 30}:
        return "HARMONICS"
    if {5, 6} <= types:
        return "TRANSIENTS"
    if 7 in types:                       # crest factor
        return "VOLTS/AMPS/HERTZ"
    if 3 in types:
        return "SCOPE / SAGS & SWELLS"
    return "unknown"


class FlukeError(RuntimeError):
    pass


class Fluke43B:
    def __init__(self, port: str = DEFAULT_PORT, baud: int = DEFAULT_BAUD,
                 timeout: float = 2.0):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.ser: serial.Serial | None = None

    # ---------------------------------------------------------------- link
    def open(self) -> "Fluke43B":
        # Flow control must stay OFF. The instrument nominally uses XON/XOFF,
        # but binary replies (QH, QP, QW) contain 0x11/0x13 as ordinary payload
        # bytes; with xonxoff=True the kernel eats them and the reply silently
        # loses bytes (observed: QH returned 288-299 bytes instead of 303).
        self.ser = serial.Serial(
            self.port, self.baud, bytesize=8, parity="N", stopbits=1,
            timeout=self.timeout, xonxoff=False, rtscts=False, dsrdtr=False,
        )
        self._drain()
        return self

    def close(self) -> None:
        if self.ser and self.ser.is_open:
            self.ser.close()

    def __enter__(self) -> "Fluke43B":
        return self.open()

    def __exit__(self, *exc) -> None:
        self.close()

    def _drain(self) -> None:
        self.ser.reset_input_buffer()

    def _read_line(self) -> bytes:
        for _ in range(3):          # tolerate stray bare CRs left on the line
            line = self.ser.read_until(b"\r")
            if not line.endswith(b"\r"):
                raise FlukeError(f"timeout waiting for reply (got {line[:20]!r})")
            line = line[:-1]
            if line:
                return line
        return b""

    def _read_ack(self) -> int:
        raw = self._read_line()
        if not raw or raw[:1] not in b"0123456789":
            raise FlukeError(f"garbage acknowledge: {raw[:20]!r}")
        return int(raw[:1])

    def resync(self) -> None:
        """Abandon any half-read reply: ESC cancels a pending response, then
        drop whatever is still in the pipe."""
        self.ser.write(b"\x1b")
        self.ser.flush()
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def send(self, cmd: str, retries: int = 2) -> int:
        """Send a command, return its acknowledge code."""
        last: FlukeError | None = None
        for attempt in range(retries + 1):
            if getattr(self, "_block_pending", False):
                # after a binary block the 43B answers the next ASCII command
                # with a syntax error until it is cancelled with ESC, even
                # seconds later (measured: QS 0 then IS -> ack 1, always)
                self.ser.write(b"\x1b")
                self.ser.flush()
                time.sleep(0.2)
                self.ser.reset_input_buffer()
                self._block_pending = False
            if self.ser.in_waiting:   # stale tail of an abandoned reply
                self.ser.reset_input_buffer()
            self.ser.write(cmd.encode("ascii") + b"\r")
            self.ser.flush()
            try:
                return self._read_ack()
            except FlukeError as exc:
                last = exc
                self.resync()
        assert last is not None
        raise last

    def query(self, cmd: str) -> bytes:
        """Send a query, return the raw response line (ack already checked)."""
        ack = self.send(cmd)
        if ack != 0:
            raise FlukeError(f"{cmd}: {ACK_NAMES.get(ack, ack)}")
        return self._read_line()

    def query_text(self, cmd: str) -> str:
        return self.query(cmd).decode("ascii", "replace")

    def query_block(self, cmd: str, idle_gap: float = 1.5,
                    total: float = 120.0) -> bytes:
        """Send a query whose answer is a binary block; read until the line
        has been quiet for `idle_gap` seconds."""
        ack = self.send(cmd)
        if ack != 0:
            raise FlukeError(f"{cmd}: {ACK_NAMES.get(ack, ack)}")
        deadline = time.monotonic() + total
        buf = bytearray()
        last = time.monotonic()
        while time.monotonic() < deadline:
            chunk = self.ser.read(max(1, self.ser.in_waiting or 1))
            if chunk:
                buf += chunk
                last = time.monotonic()
            elif buf and time.monotonic() - last > idle_gap:
                break
            elif not buf and time.monotonic() - last > idle_gap:
                raise FlukeError(f"{cmd}: no data after acknowledge")
        self._block_pending = True
        return bytes(buf)

    # ------------------------------------------------------------- baud
    def detect_baud(self) -> int:
        """Find the rate the instrument is currently listening at.

        The 43B keeps the rate across a power cycle and ``PC <rate>`` changes
        it, so an interrupted screen dump (which switches to 19200) can leave
        the link somewhere other than 1200.  Try every documented rate, lowest
        first, with a raw ``ID`` probe.
        """
        if self.ser is None:
            raise FlukeError("port is not open")
        probe = self.ser.timeout
        try:
            self.ser.timeout = 1.5
            for baud in BAUD_RATES:
                self.ser.baudrate = baud
                self._drain()
                self.ser.write(b"\x1b\r")          # cancel any half-read reply
                self.ser.flush()
                time.sleep(0.15)
                self._drain()
                self.ser.write(b"ID\r")
                self.ser.flush()
                got = self.ser.read(200)
                if got[:1] in b"01234" and len(got) > 2:
                    self.baud = baud
                    return baud
        finally:
            self.ser.timeout = probe
        raise FlukeError("no reply at any baud rate - is the 43B on and "
                         "the optical head seated?")

    def set_baud(self, baud: int) -> None:
        """Tell the instrument to switch, then reopen the port to match."""
        if baud == self.baud:
            return
        if baud not in BAUD_RATES:
            raise ValueError(f"supported rates: {BAUD_RATES}")
        ack = self.send(f"PC {baud}")
        if ack != 0:
            raise FlukeError(f"PC {baud}: {ACK_NAMES.get(ack, ack)}")
        time.sleep(0.2)
        self.ser.baudrate = baud
        self.baud = baud
        time.sleep(0.1)
        self._drain()

    # ---------------------------------------------------------- queries
    def identify(self) -> dict:
        text = self.query_text("ID")
        parts = text.split(";")
        return {
            "model": parts[0] if parts else text,
            "software": parts[1] if len(parts) > 1 else "",
            "created": parts[2] if len(parts) > 2 else "",
            "languages": parts[3] if len(parts) > 3 else "",
            "raw": text,
        }

    def status(self) -> dict:
        raw = self.query_text("IS")
        words = [int(w) for w in raw.split(",") if w.strip().isdigit()]
        flags = []
        for word in words:
            flags += [name for bit, name in IS_BITS if word & bit]
        return {"raw": raw, "words": words, "flags": flags}

    def error_status(self) -> dict:
        raw = self.query_text("ST")
        val = int(raw.strip() or 0)
        return {"raw": raw, "flags": [n for b, n in ST_BITS if val & b]}

    def clock(self) -> dict:
        """RT = hh,mm,ss and RD = yyyy,mm,dd on the instrument's own clock."""
        date = self.query_text("RD").strip()
        clock = self.query_text("RT").strip()
        return {"date": date, "time": clock, "raw": f"{date} {clock}"}

    def reading_descriptors(self) -> list[dict]:
        """QM with no arguments: 7 fields per displayed reading
        (no, valid, source, unit, type, presentation, resolution)."""
        raw = self.query_text("QM")
        if not raw:
            return []
        fields = [f for f in raw.split(",") if f != ""]
        out = []
        for i in range(0, len(fields) - 6, 7):
            no, valid, source, unit, typ, pres, resol = fields[i:i + 7]
            typ_no = int(typ)
            out.append({
                "no": int(no),
                "label": TYPES.get(typ_no, f"type {typ}"),
                "type_no": typ_no,
                "valid": bool(int(valid)),
                "source": SOURCES.get(int(source), source),
                "unit": UNITS.get(int(unit), f"unit{unit}"),
                "presentation": int(pres),
                "resolution": resol,
            })
        return out

    def reading_values(self, nums: list[int]) -> list[float | None]:
        """QM <no>,... : the actual values, in the order requested."""
        if not nums:
            return []
        raw = self.query_text("QM " + ",".join(str(n) for n in nums))
        vals: list[float | None] = []
        for field in raw.split(","):
            field = field.strip()
            try:
                vals.append(float(field.replace("E", "e")))
            except ValueError:
                vals.append(None)
        return vals

    def readings(self) -> list[dict]:
        """Descriptors joined with their current values."""
        desc = self.reading_descriptors()
        valid_nums = [d["no"] for d in desc if d["valid"]]
        values = self.reading_values(valid_nums)
        by_no = dict(zip(valid_nums, values))
        mode = infer_mode({d["type_no"] for d in desc})
        overrides = MODE_LABELS.get(mode, {})
        for d in desc:
            d["value"] = by_no.get(d["no"])
            d["mode"] = mode
            if d["no"] in overrides:
                d["label"] = overrides[d["no"]]
        return desc

    def setup(self) -> bytes:
        """Raw setup blob: <id><00><len><data><checksum><space> nodes, wrapped
        in a short header and a trailing '<FLUKE 43B\\0'.  Restore with PS."""
        return self.query_block("QS")

    def recall_setup(self, register: int) -> None:
        """RS: recall a screen/setup memory and force the instrument to
        running state.  The setup carries the *mode*, so this can switch the
        instrument (e.g. back into HARMONICS) without touching the keypad --
        but it does not restart a RECORD or re-arm a capture."""
        ack = self.send(f"RS {register}")
        if ack != 0:
            raise FlukeError(f"RS {register}: {ACK_NAMES.get(ack, ack)}")
        time.sleep(2)               # the guide asks for the settle time

    def program_setup(self, blob: bytes) -> list[int]:
        """PS, syntax 2: the header gets its own acknowledge, then the blob,
        then a terminating CR.  Sending the blob alone is a syntax error --
        the instrument answers 1 and, if the data is malformed, may crash and
        need a power cycle.  The blob already ends in CR, which is why the
        reference program's trailing CR produces a second (empty) command."""
        ack = self.send("PS")
        if ack != 0:
            raise FlukeError(f"PS: {ACK_NAMES.get(ack, ack)}")
        self.ser.write(blob)
        self.ser.flush()
        time.sleep(0.3)
        self.ser.write(b"\r")
        self.ser.flush()
        acks = []
        while len(acks) < 3:        # blob ack + empty-CR ack; a third may come
            try:
                acks.append(self._read_ack())
            except FlukeError:
                break
        if not acks:
            raise FlukeError("PS: no acknowledge for the setup data")
        if any(a != 0 for a in acks):
            raise FlukeError(f"PS: {ACK_NAMES.get(acks[-1], acks)}")
        time.sleep(2)
        return acks

    def trace_list(self) -> list[int]:
        raw = self.query_text("QW").strip()
        return [int(x) for x in raw.split(",") if x.strip().isdigit()]

    def waveform(self, trace: int, part: str = "") -> dict:
        cmd = f"QW {trace}" + (f",{part}" if part else "")
        return decode_waveform(self.query_block(cmd), trace)

    def harmonics(self, spec: str = "") -> "Harmonics":
        """QH: harmonics spectrum. spec is 10 volts, 21 amps, 32 watts;
        empty asks the instrument which one is active."""
        if not spec:
            spec = self.query_text("QH").strip()
        return decode_harmonics(self.query_block(f"QH {spec}"), spec)

    def screen_dump(self, fmt: int = 3) -> bytes:
        """0=Epson, 1=LaserJet, 2=DeskJet, 3=PostScript."""
        return self.query_block(f"QP 0,{fmt}", total=180.0)


# ------------------------------------------------------------ decoding
def _u16(b: bytes) -> int:
    return (b[0] << 8) | b[1]


def _scaled3(b: bytes) -> float:
    """<mantissa_hi><mantissa_lo><exponent>: signed 16-bit mantissa, signed
    exponent, value = mantissa * 10**exponent."""
    mant = (b[0] << 8) | b[1]
    if mant >= 0x8000:
        mant -= 0x10000
    exp = b[2] - 256 if b[2] >= 128 else b[2]
    return mant * (10.0 ** exp)


@dataclass
class Waveform:
    trace: int
    trace_kind: str = ""
    result: int = 0
    y_unit: int = 0
    x_unit: int = 0
    y_divisions: int = 0
    x_divisions: int = 0
    y_scale: float = 0.0
    x_scale: float = 0.0
    y_step: int = 0
    x_step: int = 0
    y_zero: float = 0.0
    x_zero: float = 0.0
    y_resolution: float = 0.0
    x_resolution: float = 0.0
    y_at_0: float = 0.0
    x_at_0: float = 0.0
    date: str = ""
    time: str = ""
    sample_format: int = 0
    signed: bool = False
    sample_mode: str = "normal"
    sample_bytes: int = 0
    overload: int = 0
    underload: int = 0
    invalid: int = 0
    n_points: int = 0
    points: list = field(default_factory=list)  # [(x, min, max, avg?)]
    checksum_admin_ok: bool | None = None
    checksum_samples_ok: bool | None = None

    @property
    def unit(self) -> str:
        return UNITS.get(self.y_unit, f"unit{self.y_unit}")

    @property
    def x_unit_name(self) -> str:
        return UNITS.get(self.x_unit, f"unit{self.x_unit}")

    def to_json(self) -> str:
        d = asdict(self)
        return json.dumps(d, indent=2)


def _parse_admin(p: bytes) -> dict:
    if len(p) < 47:
        raise FlukeError(f"admin block too short ({len(p)} bytes)")
    return {
        "result": p[0],
        "y_unit": p[1],
        "x_unit": p[2],
        "y_divisions": _u16(p[3:5]),
        "x_divisions": _u16(p[5:7]),
        "y_scale": _scaled3(p[7:10]),
        "x_scale": _scaled3(p[10:13]),
        "y_step": p[13],
        "x_step": p[14],
        "y_zero": _scaled3(p[15:18]),
        "x_zero": _scaled3(p[18:21]),
        "y_resolution": _scaled3(p[21:24]),
        "x_resolution": _scaled3(p[24:27]),
        "y_at_0": _scaled3(p[27:30]),
        "x_at_0": _scaled3(p[30:33]),
        "date": p[33:41].decode("ascii", "replace"),
        "time": p[41:47].decode("ascii", "replace"),
    }


def decode_waveform(data: bytes, trace: int) -> Waveform:
    wave = Waveform(trace=trace)

    def block(pos: int) -> tuple[int, bytes, int, int]:
        """Return (header, payload, newpos, block_length) at pos."""
        if data[pos:pos + 1] == b",":
            pos += 1
        if data[pos:pos + 2] != b"#0":
            raise FlukeError(f"expected #0 block at byte {pos}, "
                             f"got {data[pos:pos+4]!r}")
        pos += 2
        header = data[pos]
        length = _u16(data[pos + 1:pos + 3])
        pos += 3
        return header, data[pos:pos + length], pos + length, length

    h1, admin, pos, blen1 = block(0)
    a = _parse_admin(admin)
    for k, v in a.items():
        setattr(wave, k, v)
    wave.trace_kind = {0: "acquisition", 1: "acquisition",
                       2: "record"}.get(wave.result, str(wave.result))
    # checksum of a block covers payload bytes only
    cs1 = data[pos]
    pos += 1
    wave.checksum_admin_ok = (cs1 == (sum(admin) & 0xFF))

    if pos >= len(data) or data[pos] == 0x0D:
        return wave  # admin only (QW <n>,S)

    # ---- samples block: ",#0" header len fmt over under invalid nbr ...
    h2, samp, pos, blen2 = block(pos)
    if len(samp) < 1:
        raise FlukeError("empty sample block")
    fmt = samp[0]
    signed = bool(fmt & 0x80)
    mode_bits = fmt & 0x70
    nbytes = fmt & 0x07
    mode = {0x00: "normal", 0x40: "min/max", 0x60: "min/max/avg",
            0x70: "min=max"}.get(mode_bits, "unknown")

    wave.sample_format = fmt
    wave.signed = signed
    wave.sample_mode = mode
    wave.sample_bytes = nbytes

    bits = 8 * max(nbytes, 1)
    limit = 1 << (bits - 1)   # sign bit threshold
    full = 1 << bits          # 2's-complement modulus

    def read_val(buf: bytes, off: int) -> int:
        v = 0
        for i in range(nbytes):
            v = (v << 8) | buf[off + i]
        return v

    off = 1
    wave.overload = read_val(samp, off); off += nbytes
    wave.underload = read_val(samp, off); off += nbytes
    wave.invalid = read_val(samp, off); off += nbytes
    nbr = _u16(samp[off:off + 2]); off += 2

    per_point = {"normal": 1, "min/max": 2, "min/max/avg": 3,
                 "min=max": 1, "unknown": 1}[mode]
    n_values = nbr * per_point
    if off + n_values * nbytes > len(samp):
        raise FlukeError(f"sample block truncated: need {n_values*nbytes} "
                         f"bytes, have {len(samp)-off}")

    raw = []
    for _ in range(n_values):
        raw.append(read_val(samp, off))
        off += nbytes

    # checksum over sample payload
    cs2 = data[pos] if pos < len(data) else None
    wave.checksum_samples_ok = (cs2 == (sum(samp) & 0xFF))

    res_y = wave.y_resolution
    x = wave.x_zero
    step = wave.x_resolution

    def value(v: int) -> float:
        # y_zero is the measurement value of a sample whose raw code is 0,
        # i.e. it is the trace's vertical offset (verified against the
        # instrument's own RMS reading on a 43B).
        if not signed or v < limit:
            return v * res_y + wave.y_zero
        return -((full - v) * res_y) + wave.y_zero

    wave.n_points = nbr
    for i in range(nbr):
        if per_point == 1:
            wave.points.append((x, value(raw[i]), None, None))
        elif per_point == 2:
            mn, mx = raw[2 * i], raw[2 * i + 1]
            wave.points.append((x, value(mn), value(mx), None))
        else:
            mn, mx, av = raw[3 * i], raw[3 * i + 1], raw[3 * i + 2]
            wave.points.append((x, value(mn), value(mx), value(av)))
        x += step
    return wave


@dataclass
class Harmonics:
    spec: str
    status: int = 0
    amplitude_unit: int = 0
    phase_unit: int = 0
    amplitude_resolution: float = 0.0
    phase_resolution: float = 0.0
    fundamental_frequency: float = 0.0
    date: str = ""
    time: str = ""
    amplitudes: list = field(default_factory=list)   # index == harmonic order
    phases: list = field(default_factory=list)
    checksums_ok: bool = False

    @property
    def unit(self) -> str:
        return UNITS.get(self.amplitude_unit, f"unit{self.amplitude_unit}")

    @property
    def fundamental(self) -> float:
        return self.amplitudes[1] if len(self.amplitudes) > 1 else 0.0

    @property
    def total_rms(self) -> float:
        return math.sqrt(sum(a * a for a in self.amplitudes[1:]))

    @property
    def thd(self) -> float:
        f = self.fundamental
        if not f:
            return 0.0
        return 100.0 * math.sqrt(sum(a * a for a in self.amplitudes[2:])) / f

    def rows(self) -> list[dict]:
        out = []
        for order, (amp, ph) in enumerate(zip(self.amplitudes, self.phases)):
            out.append({
                "harmonic": order,
                "frequency": self.fundamental_frequency * order,
                "amplitude": amp,
                "amplitude_pct": (100 * amp / self.fundamental) if self.fundamental else 0.0,
                "phase_deg": ph,
            })
        return out

    def to_json(self) -> str:
        return json.dumps({**asdict(self), "unit": self.unit,
                           "fundamental": self.fundamental,
                           "total_rms": self.total_rms,
                           "thd_pct": self.thd,
                           "rows": self.rows()}, indent=2)


def decode_harmonics(data: bytes, spec: str) -> Harmonics:
    """<harm_admin>,<harm_samples>, per the QH section of the reference.

    admin  = #0 <hdr> <len> status(2) amp_unit phase_unit amp_res(3)
             phase_res(3) freq(3) date(8) time(6) <cs>
    samples= #0 <hdr> <len> nbr(2) {amp(3) phase(2)} <cs> CR
    """
    h = Harmonics(spec=spec)
    if data[:2] != b"#0":
        raise FlukeError(f"QH: expected #0, got {data[:6]!r}")
    len1 = _u16(data[3:5])
    payload = data[5:5 + len1]
    if len(payload) < 27:
        raise FlukeError(f"QH admin truncated ({len(payload)} bytes)")
    ok1 = data[5 + len1] == (sum(payload) & 0xFF)

    h.status = _u16(payload[0:2])
    h.amplitude_unit = payload[2]
    h.phase_unit = payload[3]
    h.amplitude_resolution = _scaled3(payload[4:7])
    h.phase_resolution = _scaled3(payload[7:10])
    h.fundamental_frequency = _scaled3(payload[10:13])
    h.date = payload[13:21].decode("ascii", "replace")
    h.time = payload[21:27].decode("ascii", "replace")

    pos = 6 + len1
    if data[pos:pos + 1] != b",":
        raise FlukeError(f"QH: expected ',' at {pos}, got {data[pos:pos+4]!r}")
    pos += 1
    if data[pos:pos + 2] != b"#0":
        raise FlukeError(f"QH: expected sample block at {pos}")
    len2 = _u16(data[pos + 3:pos + 5])
    body = data[pos + 5:pos + 5 + len2]
    ok2 = data[pos + 5 + len2] == (sum(body) & 0xFF)
    if len(body) < 2:
        raise FlukeError("QH: empty sample block")
    nbr = _u16(body[0:2])
    samples = body[2:]
    if len(samples) < nbr * 5:
        raise FlukeError(f"QH: truncated samples ({len(samples)} < {nbr * 5})")

    for i in range(nbr):
        chunk = samples[i * 5:i * 5 + 5]
        h.amplitudes.append(_scaled3(chunk[0:3]))
        ph = _u16(chunk[3:5])
        h.phases.append(ph - 65536 if ph >= 32768 else ph)

    h.checksums_ok = ok1 and ok2
    return h


# ------------------------------------------------------------------ CLI
def save_wave_csv(wave: Waveform, path: str) -> None:
    with open(path, "w") as fh:
        fh.write("t,min,max,avg\n")
        for x, mn, mx, av in wave.points:
            fh.write(",".join("" if v is None else repr(v)
                              for v in (x, mn, mx, av)) + "\n")


def plot_waveform(wave: Waveform, path: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    xs = [p[0] * 1000 for p in wave.points]      # seconds -> ms
    lows = [p[1] for p in wave.points]
    highs = [p[2] if p[2] is not None else p[1] for p in wave.points]
    mid = [(a + b) / 2 for a, b in zip(lows, highs)]

    fig, ax = plt.subplots(figsize=(11, 4.5))
    if wave.sample_mode == "normal":
        ax.plot(xs, lows, lw=1.2)
    else:
        ax.fill_between(xs, lows, highs, alpha=0.30, step="mid",
                        label=f"{wave.trace_kind} min/max band")
        ax.plot(xs, mid, lw=1.0, label="mid")
        ax.legend(loc="upper right")
    ax.set_xlabel("time (ms)")
    ax.set_ylabel(wave.unit or "value")
    ax.set_title(f"Fluke 43B trace {wave.trace} — {wave.date} {wave.time}")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_harmonics(h: Harmonics, path: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = h.rows()[1:]                      # drop DC
    orders = [r["harmonic"] for r in rows]
    amps = [r["amplitude"] for r in rows]

    fig, ax = plt.subplots(figsize=(11, 4.5))
    ax.bar(orders, amps, width=0.75)
    ax.set_xlabel("harmonic order")
    ax.set_ylabel(h.unit or "amplitude")
    ax.set_title(f"Fluke 43B harmonics {h.spec} — THD {h.thd:.1f}%  "
                 f"{h.date} {h.time}")
    ax.grid(True, axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def save_harm_csv(h: Harmonics, path: str) -> None:
    with open(path, "w") as fh:
        fh.write("harmonic,frequency,amplitude,amplitude_pct,phase_deg\n")
        for r in h.rows():
            fh.write(f"{r['harmonic']},{r['frequency']:.3f},"
                     f"{r['amplitude']:.6g},{r['amplitude_pct']:.3f},"
                     f"{r['phase_deg']}\n")


def ps_to_png(ps_path: str, png_path: str, dpi: int = 150) -> bool:
    """Render the screen-dump PostScript and trim the page margins."""
    if not shutil.which("gs"):
        return False
    ok = subprocess.run(
        ["gs", "-q", "-dNOPAUSE", "-dBATCH", "-dSAFER", "-sDEVICE=png16m",
         f"-r{dpi}", f"-sOutputFile={png_path}", ps_path],
        capture_output=True).returncode == 0
    if not ok:
        return False
    try:
        from PIL import Image, ImageChops
        im = Image.open(png_path).convert("RGB")
        bg = Image.new("RGB", im.size, (255, 255, 255))
        bbox = ImageChops.difference(im, bg).getbbox()
        if bbox:
            im.crop(tuple(v - 10 if i < 2 else v + 10 for i, v in
                          enumerate(bbox))).save(png_path)
    except ImportError:
        pass
    return True


def fetch_screen(instr: "Fluke43B", base: str) -> tuple[str, str | None]:
    """Grab a PostScript screen dump (the instrument wants 19200 for this)."""
    original = instr.baud
    instr.set_baud(19200)
    try:
        data = instr.screen_dump(3)
    finally:
        # If this is killed outright the instrument stays at 19200; the CLI's
        # autodetect (Fluke43B.detect_baud) recovers from that next run.
        instr.set_baud(original)
    # replies are framed by a stray EOT byte at each end
    if data[:1] == b"\x04":
        data = data[1:]
    if data[-1:] == b"\x04":
        data = data[:-1]
    ps_path = base + ".ps"
    with open(ps_path, "wb") as fh:
        fh.write(data)
    png_path = base + ".png"
    return ps_path, (png_path if ps_to_png(ps_path, png_path) else None)


# --------------------------------------------------- saved registers
def parse_setup_nodes(blob: bytes) -> list[dict]:
    """Split a QS reply into its nodes.

    Frame: ``#0 {`` + a 4-byte length + nodes + CR.  Each node is
    ``<header: 0x20 more / 0xA0 last><id><length: 2 big-endian><data><checksum>``
    and the checksum is the low byte of the data sum.  Node *meanings* are not
    documented (Appendix C only covers waveform data), so they are reported as
    raw values and compared between registers.
    """
    off, nodes = 8, []
    while off + 5 <= len(blob):
        header = blob[off]
        if header not in (0x20, 0xA0):
            break
        node_id = blob[off + 1]
        size = (blob[off + 2] << 8) | blob[off + 3]
        if off + 5 + size > len(blob):
            break
        data = blob[off + 4:off + 4 + size]
        check = blob[off + 4 + size]
        nodes.append({"id": node_id, "data": data,
                      "ok": (sum(data) & 0xFF) == check})
        off += 5 + size
        if header == 0xA0:
            break
    return nodes


def nodes_by_id(blob: bytes) -> dict[int, bytes]:
    return {node["id"]: node["data"] for node in parse_setup_nodes(blob)}


def do_saved(instr: "Fluke43B", outdir: str) -> list[str]:
    """Download the screen/setup memories (registers 0-10) without changing
    anything on the instrument: QS is a pure query."""
    os.makedirs(outdir, exist_ok=True)
    made: list[str] = []
    clock = instr.clock()
    clock["pc"] = _dt.datetime.now().astimezone().isoformat(timespec="seconds")
    for name, obj in (("id", instr.identify()), ("status", instr.status()),
                      ("clock", clock)):
        path = os.path.join(outdir, f"{name}.json")
        with open(path, "w") as fh:
            json.dump(obj, fh, indent=2)
        made.append(path)

    blobs: dict[int, bytes] = {}
    print(f"{'reg':>3}  {'bytes':>5}  {'nodes':>5}  sha1         status")
    for n in range(11):
        try:
            blob = instr.query_block(f"QS {n}")
        except FlukeError as exc:
            print(f"{n:>3}  {'-':>5}  {'-':>5}  {'-':<12} {exc}")
            continue
        blobs[n] = blob
        path = os.path.join(outdir, f"setup-{n}.bin")
        with open(path, "wb") as fh:
            fh.write(blob)
        made.append(path)
        nodes = parse_setup_nodes(blob)
        bad = sum(1 for node in nodes if not node["ok"])
        digest = hashlib.sha1(blob).hexdigest()[:12]
        print(f"{n:>3}  {len(blob):>5}  {len(nodes):>5}  {digest} "
              f"{'ok' if not bad else f'{bad} bad checksum'}")

    base = nodes_by_id(blobs[0]) if 0 in blobs else {}
    for n in sorted(blobs):
        if n == 0:
            continue
        cur = nodes_by_id(blobs[n])
        diff = sorted(k for k in set(cur) | set(base) if cur.get(k) != base.get(k))
        if not diff:
            print(f"     register {n}: identical to register 0")
        else:
            print(f"     register {n}: differs from register 0 in "
                  f"{len(diff)} node(s): " + ", ".join(f"0x{k:02x}" for k in diff))
    return made


def do_report(folder: str, out_md: str) -> str:
    """Build a Markdown report from a saved-registers folder."""
    import csv
    import glob

    def load(name):
        path = os.path.join(folder, name)
        if os.path.exists(path):
            with open(path) as fh:
                return json.load(fh)
        return None

    ident, status, clock = load("id.json"), load("status.json"), load("clock.json")
    blobs = {}
    for path in sorted(glob.glob(os.path.join(folder, "setup-*.bin"))):
        try:
            reg = int(path.rsplit("-", 1)[1].split(".")[0])
        except ValueError:
            continue
        with open(path, "rb") as fh:
            blobs[reg] = fh.read()

    lines = ["# Fluke 43B report", "",
             f"Source: `{folder}`  ",
             f"Generated: {_dt.datetime.now().astimezone().isoformat(timespec='seconds')}",
             ""]
    if ident:
        lines += [f"- **Instrument:** {ident.get('model')} firmware "
                  f"{ident.get('software')} ({ident.get('created')})"]
    if clock:
        lines += [f"- **Instrument clock:** {clock.get('date')} {clock.get('time')} "
                  "(PC clock is the reference above)"]
    if status:
        lines += [f"- **Status:** {', '.join(status.get('flags', [])) or '-'}"]
    lines += [""]

    notes = []
    if clock and clock.get("pc") and clock.get("date"):
        try:
            parts = clock["date"].split(",") + clock["time"].split(",")
            inst = _dt.datetime(*map(int, parts))
            pc = _dt.datetime.fromisoformat(clock["pc"]).replace(tzinfo=None)
            mins = (inst - pc).total_seconds() / 60
            if abs(mins) >= 1:
                notes.append(
                    f"- **Instrument clock is {abs(mins):.0f} min "
                    f"{'ahead of' if mins > 0 else 'behind'} the PC clock** — "
                    "saved-screen timestamps carry that offset.")
            else:
                notes.append("- Instrument clock agrees with the PC within a minute.")
        except (KeyError, ValueError, TypeError):
            pass
    if status and "calibration necessary" in (status.get("flags") or []):
        notes.append("- The status word raises **calibration necessary**; absolute "
                     "accuracy is unverified until the unit is calibrated.")
    if notes:
        lines += ["## Observations", "", *notes, ""]

    if blobs:
        base = nodes_by_id(blobs[0]) if 0 in blobs else {}
        lines += ["## Saved registers", "",
                  "| reg | bytes | nodes | checksums | difference vs register 0 |",
                  "|---|---|---|---|---|"]
        for reg in sorted(blobs):
            nodes = parse_setup_nodes(blobs[reg])
            bad = sum(1 for node in nodes if not node["ok"])
            cur = nodes_by_id(blobs[reg])
            diff = sorted(k for k in set(cur) | set(base) if cur.get(k) != base.get(k))
            note = "identical to 0" if reg == 0 else (
                "—" if not diff else ", ".join(f"0x{k:02x}" for k in diff))
            lines.append(f"| {reg} | {len(blobs[reg])} | {len(nodes)} | "
                         f"{'ok' if not bad else str(bad) + ' bad'} | {note} |")
        lines += [""]

        differing = [r for r in sorted(blobs)
                     if r and nodes_by_id(blobs[r]) != base]
        for reg in differing:
            cur = nodes_by_id(blobs[reg])
            lines += [f"### Register {reg} — settings that differ from the live setup", "",
                      "| node | live | register |", "|---|---|---|"]
            for k in sorted(set(cur) | set(base)):
                if cur.get(k) != base.get(k):
                    a = base[k].hex() if k in base else "—"
                    b = cur[k].hex() if k in cur else "—"
                    lines.append(f"| 0x{k:02x} | `{a}` | `{b}` |")
            lines += [""]

    shots = sorted(glob.glob(os.path.join(folder, "*.png")))
    if shots:
        lines += ["## Screens", ""]
        for shot in shots:
            name = os.path.basename(shot)
            lines += [f"### {name}", "", f"![{name}]({name})", ""]
            side = shot.rsplit(".", 1)[0] + ".txt"
            if os.path.exists(side):
                with open(side) as fh:
                    lines += ["```", fh.read().strip(), "```", ""]

    csvs = sorted(glob.glob(os.path.join(folder, "*.csv")))
    if csvs:
        lines += ["## Data files", "", "| file | rows |", "|---|---|"]
        for path in csvs:
            with open(path, newline="") as fh:
                rows = sum(1 for _ in csv.reader(fh)) - 1
            lines.append(f"| {os.path.basename(path)} | {rows} |")
        lines += [""]

    with open(out_md, "w") as fh:
        fh.write("\n".join(lines))
    return out_md


# ------------------------------------------------------------- logging
SCHEMA = """
CREATE TABLE IF NOT EXISTS snapshots (
    id        INTEGER PRIMARY KEY AUTOINCREMENT,
    ts        REAL    NOT NULL,          -- PC clock, unix seconds
    iso       TEXT    NOT NULL,          -- PC clock, local ISO 8601
    inst_date TEXT,                      -- instrument clock (RD)
    inst_time TEXT,                      -- instrument clock (RT)
    mode      TEXT,
    status    TEXT                       -- IS flags, comma separated
);
CREATE TABLE IF NOT EXISTS readings (
    snapshot_id INTEGER NOT NULL REFERENCES snapshots(id),
    no          INTEGER,
    label       TEXT,
    type_no     INTEGER,
    unit        TEXT,
    value       REAL
);
CREATE INDEX IF NOT EXISTS readings_by_snapshot ON readings(snapshot_id);
CREATE INDEX IF NOT EXISTS readings_by_label ON readings(label);
CREATE TABLE IF NOT EXISTS events (
    ts   REAL NOT NULL,
    iso  TEXT NOT NULL,
    kind TEXT NOT NULL,
    detail TEXT
);
"""


# Readings that are physically non-negative.  The 43B occasionally reports a
# nonsense value across a display update (observed once: K factor -0.6), and a
# logger must not write that to the database as if it were real.
NON_NEGATIVE = ("THD", "K factor", "harmonic rms", "frequency", "line frequency",
                "crest", "apparent power")


def plausible(label: str, value: float) -> bool:
    return not (value < 0 and str(label).startswith(NON_NEGATIVE))


def open_db(path: str):
    import sqlite3
    conn = sqlite3.connect(path, timeout=10.0)
    conn.executescript(SCHEMA)
    conn.execute("PRAGMA journal_mode=WAL")
    conn.commit()
    return conn


def _now() -> tuple[float, str]:
    now = _dt.datetime.now().astimezone()
    return now.timestamp(), now.isoformat(timespec="seconds")


def log_event(conn, kind: str, detail: str = "") -> None:
    ts, iso = _now()
    conn.execute("INSERT INTO events VALUES (?,?,?,?)", (ts, iso, kind, detail))
    conn.commit()
    print(f"{iso}  ! {kind}{': ' + detail if detail else ''}", file=sys.stderr)


# --- InfluxDB v1 line protocol (stdlib only; no client dependency) --------
def _lp_escape(text: str) -> str:
    """Escape a tag value or field key for Influx line protocol."""
    out = []
    for ch in str(text):
        if ch in ' ,=':
            out.append("\\" + ch)
        else:
            out.append(ch)
    return "".join(out)


def influx_write(url: str, db: str, lines: list[str]) -> None:
    """POST line protocol to an InfluxDB v1 /write endpoint.

    `url` may carry credentials, e.g. http://user:pass@host:8086 — nothing is
    stored by this script.
    """
    import base64
    import urllib.error
    import urllib.parse
    import urllib.request

    parts = urllib.parse.urlsplit(url)
    auth = None
    if parts.username:
        raw = f"{urllib.parse.unquote(parts.username)}:" \
              f"{urllib.parse.unquote(parts.password or '')}"
        auth = "Basic " + base64.b64encode(raw.encode()).decode()
    netloc = parts.hostname or ""
    if parts.port:
        netloc += f":{parts.port}"
    base = urllib.parse.urlunsplit((parts.scheme or "http", netloc, parts.path, "", ""))
    target = f"{base.rstrip('/')}/write?db={urllib.parse.quote(db)}&precision=ns"
    body = ("\n".join(lines) + "\n").encode()
    req = urllib.request.Request(target, data=body, method="POST")
    req.add_header("Content-Type", "text/plain; charset=utf-8")
    if auth:
        req.add_header("Authorization", auth)
    with urllib.request.urlopen(req, timeout=15) as resp:
        if resp.status not in (200, 204):
            raise FlukeError(f"influx write: HTTP {resp.status}")


def snapshot_lines(stamp_ns: int, rows: list[dict], mode: str) -> list[str]:
    lines = []
    for r in rows:
        if not r["valid"] or r.get("value") is None:
            continue
        label = _lp_escape(r["label"])
        unit = _lp_escape(r["unit"])
        lines.append(
            f"fluke,label={label},unit={unit},mode={_lp_escape(mode)} "
            f"value={r['value']:.9g} {stamp_ns}"
        )
    return lines


def _reconnect(instr: "Fluke43B") -> None:
    """Close, reopen and re-detect the link.  Baud is sticky on the instrument
    and the port can come back as a different ttyUSB after a replug."""
    try:
        instr.close()
    except Exception:
        pass
    time.sleep(2.0)
    instr.open()
    instr.detect_baud()


def do_log(instr: "Fluke43B", db_path: str, every: float, seconds: float,
           influx: str | None = None, influx_db: str = "fluke") -> int:
    """Poll the displayed readings into SQLite (and optionally InfluxDB)."""
    conn = open_db(db_path)
    log_event(conn, "start", f"{db_path} every {every:g}s")
    stop = {"flag": False}

    def _stop(signum, _frame):
        stop["flag"] = True

    import signal
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, _stop)
        except (ValueError, OSError):
            pass

    end = time.monotonic() + seconds if seconds > 0 else None
    polls = 0
    failures = 0
    last_mode = None
    try:
        while not stop["flag"] and (end is None or time.monotonic() < end):
            started = time.monotonic()
            try:
                rows = instr.readings()
                state = instr.error_status()
                clock = instr.clock()
                failures = 0
            except (FlukeError, serial.SerialException) as exc:
                failures += 1
                log_event(conn, "link-error", f"{exc} (attempt {failures})")
                if failures >= 3:
                    log_event(conn, "link-lost", "giving up after 3 attempts")
                    return 1
                try:
                    _reconnect(instr)
                    log_event(conn, "link-recovered", f"baud {instr.baud}")
                except Exception as exc2:
                    log_event(conn, "reconnect-failed", str(exc2))
                continue

            for r in rows:
                if r.get("value") is not None and not plausible(r["label"], r["value"]):
                    log_event(conn, "implausible", f"{r['label']}={r['value']}")
                    r["value"] = None

            ts, iso = _now()
            mode = rows[0].get("mode", "") if rows else ""
            status = ",".join(state["flags"])
            cur = conn.execute(
                "INSERT INTO snapshots (ts, iso, inst_date, inst_time, mode, status)"
                " VALUES (?,?,?,?,?,?)",
                (ts, iso, clock["date"], clock["time"], mode, status),
            )
            sid = cur.lastrowid
            conn.executemany(
                "INSERT INTO readings (snapshot_id, no, label, type_no, unit, value)"
                " VALUES (?,?,?,?,?,?)",
                [(sid, r["no"], r["label"], r["type_no"], r["unit"], r["value"])
                 for r in rows if r["valid"]],
            )
            conn.commit()
            polls += 1

            if mode != last_mode:
                log_event(conn, "mode", mode)
                last_mode = mode
            if state["flags"]:
                log_event(conn, "instrument", "; ".join(state["flags"]))

            shown = ", ".join(
                f"{r['label']} {r['value']:.4g}{r['unit']}"
                for r in rows
                if r["valid"] and r.get("value") is not None
            )
            print(f"{iso}  [{mode}]  {shown or '-'}", flush=True)

            if influx:
                lines = snapshot_lines(int(ts * 1e9), rows, mode)
                try:
                    influx_write(influx, influx_db, lines)
                except Exception as exc:
                    log_event(conn, "influx-error", str(exc))

            spent = time.monotonic() - started
            delay = every - spent
            if delay > 0:
                deadline = time.monotonic() + delay
                while time.monotonic() < deadline and not stop["flag"]:
                    time.sleep(min(0.2, deadline - time.monotonic()))
    finally:
        log_event(conn, "stop", f"{polls} snapshots")
        conn.close()
    return 0


def do_capture(instr: "Fluke43B", outdir: str) -> list[str]:
    os.makedirs(outdir, exist_ok=True)
    made: list[str] = []

    def write(name: str, text: str) -> None:
        path = os.path.join(outdir, name)
        with open(path, "w") as fh:
            fh.write(text)
        made.append(path)

    write("id.json", json.dumps(instr.identify(), indent=2))
    write("status.json", json.dumps(instr.status(), indent=2))
    write("readings.json", json.dumps(instr.readings(), indent=2))
    setup = instr.setup()
    with open(os.path.join(outdir, "setup.bin"), "wb") as fh:
        fh.write(setup)
    made.append(os.path.join(outdir, "setup.bin"))

    for trace in instr.trace_list():
        try:
            wave = instr.waveform(trace)
        except FlukeError:
            continue          # record traces 11/21 need a RECORD first
        csv_path = os.path.join(outdir, f"trace-{trace}.csv")
        save_wave_csv(wave, csv_path)
        made.append(csv_path)
        write(f"trace-{trace}.json", wave.to_json())

    try:                      # only answers while the instrument is in
        harm = instr.harmonics()   # HARMONICS mode
    except FlukeError:
        pass
    else:
        write("harmonics.json", harm.to_json())
        csv_path = os.path.join(outdir, "harmonics.csv")
        save_harm_csv(harm, csv_path)
        made.append(csv_path)

    ps, png = fetch_screen(instr, os.path.join(outdir, "screen"))
    made.append(ps)
    if png:
        made.append(png)
    return made


def _print_readings(rows: list[dict]) -> None:
    if not rows:
        print("  (no active readings — instrument may be in a mode that "
              "does not report them)")
        return
    print(f"  mode: {rows[0].get('mode', 'unknown')}")
    for r in rows:
        flag = "" if r["valid"] else " (invalid)"
        val = r.get("value")
        shown = f"{val:.6g} {r['unit']}".strip() if val is not None else "-"
        print(f"  {r['no']:>3}  {r['label']:<24} {shown:<14}{flag}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None,
                    help=f"serial port (default: {STABLE_PORT} if present, "
                         f"else {DEFAULT_PORT})")
    ap.add_argument("--baud", type=int, default=None,
                    help="force a link rate; default is to auto-detect")
    ap.add_argument("--json", action="store_true")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("id", help="model / firmware identification")
    sub.add_parser("status", help="instrument status word")
    sub.add_parser("qm", help="active readings")
    sub.add_parser("traces", help="list available waveform traces")
    p_w = sub.add_parser("wave", help="fetch a waveform trace")
    p_w.add_argument("trace", type=int)
    p_w.add_argument("--part", default="", choices=["", "V", "S", "v", "s"])
    p_w.add_argument("--csv", help="write samples to this CSV file")
    p_w.add_argument("--plot", help="write a PNG plot to this path")
    p_p = sub.add_parser("screen", help="screen dump: PostScript + PNG")
    p_p.add_argument("--out", default="captures/screen",
                     help="output base path (writes .ps and .png)")
    p_h = sub.add_parser("harm", help="harmonics spectrum (HARMONICS mode)")
    p_h.add_argument("spec", nargs="?", default="",
                     help="10 volts, 21 amps, 32 watts (default: the active one)")
    p_h.add_argument("--csv", help="write the spectrum to this CSV file")
    p_h.add_argument("--plot", help="write a PNG bar chart to this path")
    p_c = sub.add_parser("capture", help="everything into a timestamped folder")
    p_c.add_argument("--out", default="captures")
    p_m = sub.add_parser("monitor", help="poll QM once a second")
    p_m.add_argument("--seconds", type=float, default=10)
    p_l = sub.add_parser("log", help="log the displayed readings to SQLite")
    p_l.add_argument("--db", default="fluke.db")
    p_l.add_argument("--every", type=float, default=5.0,
                     help="seconds between snapshots (default 5)")
    p_l.add_argument("--seconds", type=float, default=0,
                     help="stop after N seconds (default: run until killed)")
    p_l.add_argument("--influx", default=os.environ.get("INFLUX_URL"),
                     help="InfluxDB v1 base URL, credentials inline "
                          "(default: $INFLUX_URL)")
    p_l.add_argument("--influx-db", default=os.environ.get("INFLUX_DB", "fluke"))
    p_m.add_argument("--interval", type=float, default=1.0)
    p_s = sub.add_parser("saved", help="download the saved screen/setup memories")
    p_s.add_argument("--out", default="captures/saved-reports")
    p_s.add_argument("--into", help="re-download into this folder instead of "
                                    "a new timestamped one (keeps screens "
                                    "already placed there)")
    p_r = sub.add_parser("report", help="Markdown report from a saved-reports folder")
    p_r.add_argument("folder")
    p_r.add_argument("--out", help="report path (default: <folder>/report.md)")

    args = ap.parse_args(argv)
    if not args.port:
        args.port = STABLE_PORT if os.path.exists(STABLE_PORT) else DEFAULT_PORT

    if args.cmd == "report":          # offline: never opens the port
        out_md = args.out or os.path.join(args.folder, "report.md")
        print(f"wrote {do_report(args.folder, out_md)}")
        return 0

    instr = Fluke43B(args.port, args.baud or DEFAULT_BAUD)
    try:
        instr.open()
    except serial.SerialException as exc:
        print(f"cannot open {args.port}: {exc}", file=sys.stderr)
        return 2

    if args.baud is None:
        try:
            found = instr.detect_baud()
        except (FlukeError, serial.SerialException) as exc:
            print(f"link not responding: {exc}", file=sys.stderr)
            instr.close()
            return 3
        if found != DEFAULT_BAUD:
            print(f"(link is at {found} baud)", file=sys.stderr)

    try:
        if args.cmd == "id":
            ident = instr.identify()
            if args.json:
                print(json.dumps(ident, indent=2))
            else:
                for k in ("model", "software", "created", "languages"):
                    print(f"{k:>10}: {ident[k]}")

        elif args.cmd == "status":
            st = instr.status()
            if args.json:
                print(json.dumps(st, indent=2))
            else:
                print(f"status words: {st['raw']}")
                print("  " + (", ".join(st["flags"]) or "(none set)"))

        elif args.cmd == "qm":
            rows = instr.readings()
            if args.json:
                print(json.dumps(rows, indent=2))
            else:
                _print_readings(rows)

        elif args.cmd == "traces":
            traces = instr.trace_list()
            print("available traces: " + (", ".join(map(str, traces)) or "none"))

        elif args.cmd == "wave":
            w = instr.waveform(args.trace, args.part)
            if args.json:
                print(w.to_json())
            else:
                print(f"trace {w.trace} ({w.trace_kind})  {w.date} {w.time}")
                print(f"  y: {w.unit}  {w.y_scale:g} {w.unit}/div, "
                      f"res {w.y_resolution:g}, zero {w.y_zero:g}")
                print(f"  x: {w.x_unit_name}  {w.x_scale:g}/div, "
                      f"res {w.x_resolution:g}, zero {w.x_zero:g}")
                print(f"  samples: {w.n_points} ({w.sample_mode}, "
                      f"{w.sample_bytes} byte, {'signed' if w.signed else 'unsigned'})")
                print(f"  checksums: admin={w.checksum_admin_ok} "
                      f"samples={w.checksum_samples_ok}")
                for x, mn, mx, av in w.points[:8]:
                    extra = "" if mx is None else f" max={mx:g}"
                    avg = "" if av is None else f" avg={av:g}"
                    print(f"    {x:12.6g}  {mn:12.6g}{extra}{avg}")
                if len(w.points) > 8:
                    print(f"    ... {len(w.points)} points total")
            if args.csv:
                save_wave_csv(w, args.csv)
                print(f"wrote {args.csv}")
            if args.plot:
                plot_waveform(w, args.plot)
                print(f"wrote {args.plot}")

        elif args.cmd == "screen":
            os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
            ps, png = fetch_screen(instr, args.out)
            print(f"wrote {ps}")
            print(f"wrote {png}" if png else "  (ghostscript not found; PS only)")

        elif args.cmd == "harm":
            h = instr.harmonics(args.spec)
            if args.json:
                print(h.to_json())
            else:
                print(f"harmonics {h.spec}  {h.date} {h.time}   "
                      f"THD {h.thd:.1f}%   checksums "
                      f"{'ok' if h.checksums_ok else 'BAD'}")
                print(f"  fundamental {h.fundamental:.4g} {h.unit} at "
                      f"{h.fundamental_frequency:.2f} Hz, total rms "
                      f"{h.total_rms:.4g} {h.unit}")
                print(f"  {'h':>3} {'freq Hz':>8} {'amplitude':>11} "
                      f"{'%fund':>7} {'phase':>6}")
                for r in h.rows()[1:]:
                    if r["amplitude_pct"] < 0.5:    # noise floor; CSV has all
                        continue
                    print(f"  {r['harmonic']:>3} {r['frequency']:8.1f} "
                          f"{r['amplitude']:11.4g} {r['amplitude_pct']:7.1f} "
                          f"{r['phase_deg']:6}")
            if args.csv:
                save_harm_csv(h, args.csv)
                print(f"wrote {args.csv}")
            if args.plot:
                plot_harmonics(h, args.plot)
                print(f"wrote {args.plot}")

        elif args.cmd == "capture":
            stamp = _dt.datetime.now().strftime("%Y%m%d-%H%M%S")
            outdir = os.path.join(args.out, stamp)
            print(f"capturing to {outdir} ...")
            for path in do_capture(instr, outdir):
                print(f"  {path}")

        elif args.cmd == "log":
            return do_log(instr, args.db, args.every, args.seconds,
                          args.influx, args.influx_db)

        elif args.cmd == "saved":
            outdir = args.into or os.path.join(
                args.out, _dt.datetime.now().strftime("%Y%m%d-%H%M%S"))
            print(f"reading saved registers into {outdir} ...")
            for path in do_saved(instr, outdir):
                print(f"  {path}")

        elif args.cmd == "monitor":
            end = time.monotonic() + args.seconds
            while time.monotonic() < end:
                rows = instr.readings()
                stamp = _dt.datetime.now().strftime("%H:%M:%S")
                vals = ", ".join(
                    f"{r['label']}={r['value']:.4g} {r['unit']}".rstrip()
                    for r in rows if r["valid"] and r.get("value") is not None
                ) or "-"
                print(f"{stamp}  {vals}")
                time.sleep(args.interval)
    except FlukeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    finally:
        instr.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
