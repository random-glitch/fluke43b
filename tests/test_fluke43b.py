"""Offline unit tests for fluke43b parsers, protocol framing, logging, and reports."""

from __future__ import annotations

import json
import math
import os
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fluke43b as f43


def _encode_scaled3(mantissa: int, exp: int) -> bytes:
    m = mantissa & 0xFFFF
    e = exp & 0xFF
    return bytes([(m >> 8) & 0xFF, m & 0xFF, e])


def _wrap_block(header: int, payload: bytes) -> bytes:
    return (
        b"#0"
        + bytes([header])
        + struct.pack(">H", len(payload))
        + payload
        + bytes([sum(payload) & 0xFF])
    )


def _build_wave_admin(
    *,
    result: int = 1,
    y_unit: int = 1,
    x_unit: int = 7,
    y_zero: tuple[int, int] = (0, 0),
    x_zero: tuple[int, int] = (0, 0),
    y_res: tuple[int, int] = (1, 0),
    x_res: tuple[int, int] = (1, -3),
    date: bytes = b"20261020",
    time_b: bytes = b"181000",
) -> bytes:
    payload = bytearray()
    payload.append(result)
    payload.append(y_unit)
    payload.append(x_unit)
    payload += struct.pack(">HH", 8, 10)  # y_divisions, x_divisions
    payload += _encode_scaled3(100, 0)   # y_scale
    payload += _encode_scaled3(10, -3)   # x_scale
    payload += bytes([1, 1])             # y_step, x_step
    payload += _encode_scaled3(*y_zero)
    payload += _encode_scaled3(*x_zero)
    payload += _encode_scaled3(*y_res)
    payload += _encode_scaled3(*x_res)
    payload += _encode_scaled3(0, 0)     # y_at_0
    payload += _encode_scaled3(0, 0)     # x_at_0
    payload += date
    payload += time_b
    assert len(payload) == 47
    return bytes(payload)


def _build_wave_samples(
    *,
    fmt: int,
    values: list[int],
    n_points: int,
    nbytes: int,
) -> bytes:
    payload = bytearray([fmt])
    for marker in (0, 0, 0):  # overload, underload, invalid
        payload += marker.to_bytes(nbytes, "big")
    payload += struct.pack(">H", n_points)
    for v in values:
        payload += (v & ((1 << (8 * nbytes)) - 1)).to_bytes(nbytes, "big")
    return bytes(payload)


class FakeSerial:
    """Minimal in-memory serial double for Fluke43B link/protocol tests."""

    def __init__(self, responses: list[bytes]):
        self._rx = bytearray()
        self._responses = list(responses)
        self.writes: list[bytes] = []
        self.is_open = True
        self.baudrate = 1200
        self.timeout = 2.0

    @property
    def in_waiting(self) -> int:
        return len(self._rx)

    def reset_input_buffer(self) -> None:
        self._rx.clear()

    def reset_output_buffer(self) -> None:
        pass

    def flush(self) -> None:
        pass

    def close(self) -> None:
        self.is_open = False

    def write(self, data: bytes) -> int:
        self.writes.append(data)
        if data != b"\x1b" and self._responses:
            self._rx += self._responses.pop(0)
        return len(data)

    def read_until(self, expected: bytes = b"\r") -> bytes:
        idx = self._rx.find(expected)
        if idx == -1:
            out = bytes(self._rx)
            self._rx.clear()
            return out
        out = bytes(self._rx[: idx + len(expected)])
        del self._rx[: idx + len(expected)]
        return out

    def read(self, size: int = 1) -> bytes:
        out = bytes(self._rx[:size])
        del self._rx[:size]
        return out


class Scaled3Tests(unittest.TestCase):
    def test_positive_negative_and_zero(self) -> None:
        self.assertAlmostEqual(f43._scaled3(_encode_scaled3(2318, -1)), 231.8)
        self.assertAlmostEqual(f43._scaled3(_encode_scaled3(-500, -2)), -5.0)
        self.assertAlmostEqual(f43._scaled3(_encode_scaled3(0, 0)), 0.0)
        self.assertAlmostEqual(f43._scaled3(_encode_scaled3(-32768, 0)), -32768.0)
        self.assertAlmostEqual(f43._scaled3(_encode_scaled3(32767, 2)), 3276700.0)


class WaveformDecodeTests(unittest.TestCase):
    def test_y_zero_offset_applied_to_signed_normal_waveform(self) -> None:
        # 230 Vrms sine sampled at 1 V/count around y_zero = -128 V, verifying y_zero
        # shifts every point rather than doubling/skewing RMS.
        n = 100
        amp = 230.8 * math.sqrt(2.0)
        y_zero = -128.0
        raw_vals = [
            round((amp * math.sin(2.0 * math.pi * i / n)) - y_zero)
            for i in range(n)
        ]
        admin = _build_wave_admin(y_zero=(-128, 0), y_res=(1, 0), x_res=(2, -4))
        # signed (0x80) | normal (0x00) | 2 bytes (0x02)
        samp = _build_wave_samples(fmt=0x82, values=raw_vals, n_points=n, nbytes=2)
        blob = _wrap_block(0x01, admin) + b"," + _wrap_block(0x02, samp) + b"\r"

        w = f43.decode_waveform(blob, trace=10)
        self.assertTrue(w.checksum_admin_ok)
        self.assertTrue(w.checksum_samples_ok)
        self.assertEqual(w.n_points, n)
        self.assertEqual(w.sample_mode, "normal")
        self.assertEqual(w.unit, "V")
        rms = math.sqrt(sum(pt[1] ** 2 for pt in w.points) / len(w.points))
        self.assertAlmostEqual(rms, 230.8, delta=0.5)

    def test_minmax_and_24bit_record_traces(self) -> None:
        # 24-bit signed min/max/avg record trace: 0x80 | 0x60 | 0x03 = 0xE3
        admin = _build_wave_admin(result=2, y_unit=2, y_zero=(0, 0), y_res=(1, -3))
        raw = [
            -1000, 2000, 500,     # point 0: -1.0 A, +2.0 A, +0.5 A
            -250, 1250, 600,      # point 1: -0.25 A, +1.25 A, +0.6 A
        ]
        samp = _build_wave_samples(fmt=0xE3, values=raw, n_points=2, nbytes=3)
        blob = _wrap_block(0x01, admin) + b"," + _wrap_block(0x02, samp) + b"\r"

        w = f43.decode_waveform(blob, trace=21)
        self.assertEqual(w.trace_kind, "record")
        self.assertEqual(w.sample_mode, "min/max/avg")
        self.assertEqual(w.sample_bytes, 3)
        self.assertTrue(w.checksum_admin_ok)
        self.assertTrue(w.checksum_samples_ok)
        self.assertAlmostEqual(w.points[0][1], -1.0)
        self.assertAlmostEqual(w.points[0][2], 2.0)
        self.assertAlmostEqual(w.points[0][3], 0.5)
        self.assertAlmostEqual(w.points[1][1], -0.25)

    def test_admin_only_waveform(self) -> None:
        blob = _wrap_block(0x01, _build_wave_admin()) + b"\r"
        w = f43.decode_waveform(blob, trace=10)
        self.assertTrue(w.checksum_admin_ok)
        self.assertEqual(w.n_points, 0)
        self.assertEqual(w.points, [])

    def test_bad_checksum_flagged_and_truncation_raises(self) -> None:
        admin = _build_wave_admin()
        samp = _build_wave_samples(fmt=0x01, values=[10, 20], n_points=2, nbytes=1)
        blob = bytearray(_wrap_block(0x01, admin) + b"," + _wrap_block(0x02, samp))
        blob[-1] ^= 0xFF  # corrupt sample checksum
        w = f43.decode_waveform(bytes(blob), trace=10)
        self.assertTrue(w.checksum_admin_ok)
        self.assertFalse(w.checksum_samples_ok)

        with self.assertRaises(f43.FlukeError):
            f43.decode_waveform(b"BAD", trace=10)


class HarmonicsDecodeTests(unittest.TestCase):
    def test_decode_spectrum_thd_and_signed_phases(self) -> None:
        # Fundamental 230.0 V @ 50.0 Hz, 3rd harmonic 6.9 V (3%), 5th 9.2 V (4%)
        # Expected THD = sqrt(3^2 + 4^2) = 5.0%
        admin = bytearray()
        admin += struct.pack(">H", 0)               # status
        admin += bytes([1, 11])                     # amp_unit=V, phase_unit=deg
        admin += _encode_scaled3(1, -1)             # amp_res
        admin += _encode_scaled3(1, 0)              # phase_res
        admin += _encode_scaled3(5000, -2)          # 50.00 Hz
        admin += b"20261020" + b"181500"
        assert len(admin) == 27

        entries = [
            (0, 0, 0),          # DC
            (2300, -1, 0),      # H1 = 230.0 V, 0 deg
            (0, 0, 0),          # H2 = 0
            (69, -1, 180),      # H3 = 6.9 V, +180 deg
            (0, 0, 0),          # H4 = 0
            (92, -1, -45),      # H5 = 9.2 V, -45 deg (signed 16-bit)
        ]
        body = bytearray(struct.pack(">H", len(entries)))
        for mant, exp, ph in entries:
            body += _encode_scaled3(mant, exp)
            body += struct.pack(">H", ph & 0xFFFF)

        blob = _wrap_block(0x01, bytes(admin)) + b"," + _wrap_block(0x02, bytes(body)) + b"\r"
        h = f43.decode_harmonics(blob, spec="10")
        self.assertTrue(h.checksums_ok)
        self.assertEqual(h.unit, "V")
        self.assertAlmostEqual(h.fundamental_frequency, 50.0)
        self.assertAlmostEqual(h.fundamental, 230.0)
        self.assertAlmostEqual(h.thd, 5.0, places=3)
        self.assertEqual(h.phases[3], 180)
        self.assertEqual(h.phases[5], -45)
        rows = h.rows()
        self.assertAlmostEqual(rows[5]["frequency"], 250.0)
        self.assertAlmostEqual(rows[5]["amplitude_pct"], 4.0, places=3)

    def test_corrupt_checksum_flagged(self) -> None:
        admin = bytearray(27)
        body = struct.pack(">H", 1) + _encode_scaled3(10, 0) + struct.pack(">H", 0)
        blob = bytearray(_wrap_block(0x01, bytes(admin)) + b"," + _wrap_block(0x02, body))
        blob[-1] ^= 0x01
        h = f43.decode_harmonics(bytes(blob), spec="10")
        self.assertFalse(h.checksums_ok)


class SetupNodesTests(unittest.TestCase):
    def _make_blob(self, items: list[tuple[int, bytes]]) -> bytes:
        body = bytearray()
        for idx, (nid, data) in enumerate(items):
            hdr = 0xA0 if idx == len(items) - 1 else 0x20
            body += bytes([hdr, nid]) + struct.pack(">H", len(data)) + data
            body.append(sum(data) & 0xFF)
        return b"#0 {" + struct.pack(">I", len(body)) + bytes(body) + b"\r"

    def test_parse_and_diff_nodes(self) -> None:
        b0 = self._make_blob([(0x10, b"\x01\x02"), (0x12, b"\xAA")])
        b2 = self._make_blob([(0x10, b"\x01\x02"), (0x12, b"\xBB")])
        nodes = f43.parse_setup_nodes(b0)
        self.assertEqual(len(nodes), 2)
        self.assertTrue(all(n["ok"] for n in nodes))

        m0, m2 = f43.nodes_by_id(b0), f43.nodes_by_id(b2)
        diff = [k for k in set(m0) | set(m2) if m0.get(k) != m2.get(k)]
        self.assertEqual(diff, [0x12])


class ProtocolAndModeTests(unittest.TestCase):
    def test_infer_mode_and_harmonics_label_overrides(self) -> None:
        self.assertEqual(f43.infer_mode({20, 26}), "POWER")
        self.assertEqual(f43.infer_mode({27, 0, 2}), "HARMONICS")
        self.assertEqual(f43.infer_mode({5, 6}), "TRANSIENTS")
        self.assertEqual(f43.infer_mode({7, 3}), "VOLTS/AMPS/HERTZ")
        self.assertEqual(f43.infer_mode({3}), "SCOPE / SAGS & SWELLS")
        self.assertEqual(f43.infer_mode(set()), "unknown")

        # QM descriptors + values in HARMONICS mode: 51 (type 0) and 61 (type 2)
        qm_desc = b"0\r11,1,1,14,27,1,1,51,1,1,1,0,1,1,61,1,1,14,2,1,1\r"
        qm_vals = b"0\r4.8E+0,11.0E+0,4.7E+0\r"
        instr = f43.Fluke43B()
        instr.ser = FakeSerial([qm_desc, qm_vals])
        rows = instr.readings()
        by_no = {r["no"]: r for r in rows}
        self.assertEqual(by_no[11]["mode"], "HARMONICS")
        self.assertEqual(by_no[51]["label"], "harmonic rms (absolute)")
        self.assertEqual(by_no[61]["label"], "harmonic rms (% of total)")
        self.assertAlmostEqual(by_no[11]["value"], 4.8)

    def test_esc_sent_after_binary_block(self) -> None:
        fake = FakeSerial([b"0\rBLOBDATA", b"0\r8192\r"])
        instr = f43.Fluke43B()
        instr.ser = fake
        data = instr.query_block("QS 0", idle_gap=0.02, total=1.0)
        self.assertEqual(data, b"BLOBDATA")
        st = instr.status()
        self.assertIn("instrument on", st["flags"])
        self.assertIn(b"\x1b", fake.writes)

    def test_plausible_and_influx_line_protocol(self) -> None:
        self.assertFalse(f43.plausible("K factor (US)", -0.6))
        self.assertFalse(f43.plausible("THD", -0.1))
        self.assertTrue(f43.plausible("real power", -150.0))
        self.assertTrue(f43.plausible("phase", -30.0))

        lines = f43.snapshot_lines(
            1_700_000_000_000_000_000,
            [{"valid": True, "label": "true rms", "unit": "V", "value": 231.5}],
            "VOLTS/AMPS/HERTZ",
        )
        self.assertEqual(
            lines,
            ["fluke,label=true\\ rms,unit=V,mode=VOLTS/AMPS/HERTZ value=231.5 1700000000000000000"],
        )

    def test_sqlite_and_offline_report_generation(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            conn = f43.open_db(os.path.join(td, "test.db"))
            f43.log_event(conn, "start", "unit-test")
            count = conn.execute("SELECT COUNT(*) FROM events").fetchone()[0]
            conn.close()
            self.assertEqual(count, 1)

            folder = Path(td) / "saved"
            folder.mkdir()
            (folder / "id.json").write_text(
                json.dumps({"model": "FLUKE 43B", "software": "V03.00", "created": "2009-01-07"}),
                encoding="utf-8",
            )
            (folder / "status.json").write_text(
                json.dumps({"flags": ["instrument on", "calibration necessary"]}),
                encoding="utf-8",
            )
            (folder / "clock.json").write_text(
                json.dumps({"date": "2026,10,20", "time": "11,31,00", "pc": "2026-10-20T18:57:00+11:00"}),
                encoding="utf-8",
            )
            (folder / "wave.csv").write_text("t,min,max,avg\n0,1,2,\n1,3,4,\n", encoding="utf-8")
            out_md = str(folder / "report.md")
            f43.do_report(str(folder), out_md)
            md = Path(out_md).read_text(encoding="utf-8")
            self.assertIn("FLUKE 43B", md)
            self.assertIn("calibration necessary", md)
            self.assertIn("446 min behind", md)
            self.assertIn("| wave.csv | 2 |", md)


if __name__ == "__main__":
    unittest.main()
