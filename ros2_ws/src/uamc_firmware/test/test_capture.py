#!/usr/bin/env python3
"""Tests for the Dinoco serial telemetry decoder, capture loop, and firmware wire compatibility."""

import binascii
import io
import json
import math
import os
from pathlib import Path
import pty
import select
import shutil
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest import mock

TEST_DIR = Path(__file__).resolve().parent
FIRMWARE_DIR = TEST_DIR.parent
sys.path.insert(0, str(FIRMWARE_DIR))

import capture  # noqa: E402


def make_frame(payload: str) -> bytes:
    raw = payload.encode("ascii")
    crc = binascii.crc_hqx(raw, 0xFFFF)
    return raw + f",{crc:04X}\n".encode("ascii")


class FakeSerialPort:
    def __init__(self, chunks):
        self._chunks = list(chunks)

    def read_until(self, terminator=b"\n", size=None):
        if not self._chunks:
            return b""
        return self._chunks.pop(0)


class DecoderUnitTests(unittest.TestCase):
    def test_valid_imu_scales_fields_and_preserves_wheel_baseline(self):
        decoder = capture.Decoder()
        b_frame = make_frame("W1,0,10000,B,32,100,0")
        self.assertIsNone(decoder.decode(b_frame)["shaft_rad_s"])

        imu_ok = make_frame("I1,0,15000,1,100,-250,981,900,-450,0")
        imu_rec = decoder.decode(imu_ok)
        self.assertEqual(imu_rec["stream"], "imu")
        self.assertTrue(imu_rec["valid"])
        self.assertEqual(imu_rec["accel_m_s2"], [1.0, -2.5, 9.81])
        self.assertEqual(imu_rec["gyro_rad_s"], [1.0, -0.5, 0.0])

        imu_invalid = make_frame("I1,1,35000,0,123,456,789,1,2,3")
        imu_inv_rec = decoder.decode(imu_invalid)
        self.assertFalse(imu_inv_rec["valid"])
        self.assertIsNone(imu_inv_rec["accel_m_s2"])
        self.assertIsNone(imu_inv_rec["gyro_rad_s"])

        v_frame = make_frame("W1,1,20000,V,32,110,10")
        v_rec = decoder.decode(v_frame)
        expected_rate = 10 * math.tau * 1_000_000 / (4096 * 10_000)
        self.assertAlmostEqual(v_rec["shaft_rad_s"], expected_rate)

    def test_rejected_delta_disagreement_clears_baseline_and_does_not_pollute_next_rate(self):
        decoder = capture.Decoder()
        decoder.decode(make_frame("W1,0,10000,B,32,100,0"))
        self.assertIsNotNone(decoder.previous_wheel)

        # Delta 50 disagrees with 100 -> 110.
        with self.assertRaises(ValueError):
            decoder.decode(make_frame("W1,1,20000,V,32,110,50"))

        self.assertIsNone(decoder.previous_wheel)

        # Next valid V frame must NOT compute a rate against either 100 or 110.
        rec = decoder.decode(make_frame("W1,2,30000,V,32,120,10"))
        self.assertIsNone(rec["shaft_rad_s"])
        self.assertEqual(decoder.previous_wheel, (2, 30000, 120))

        # Subsequent frame computes rate against (2, 30000, 120).
        rec3 = decoder.decode(make_frame("W1,3,40000,V,32,130,10"))
        expected_rate = 10 * math.tau * 1_000_000 / (4096 * 10_000)
        self.assertAlmostEqual(rec3["shaft_rad_s"], expected_rate)

    def test_bad_crc_clears_baseline(self):
        decoder = capture.Decoder()
        decoder.decode(make_frame("W1,0,10000,B,32,100,0"))
        with self.assertRaises(ValueError):
            decoder.decode(b"W1,1,20000,V,32,110,10,0000\n")
        self.assertIsNone(decoder.previous_wheel)

        with self.assertRaises(ValueError):
            decoder.decode(b"W1,1,20000,V,32,110,10,ZZZZ\n")
        self.assertIsNone(decoder.previous_wheel)

        decoder.decode(make_frame("W1,0,10000,B,32,100,0"))
        with self.assertRaises(ValueError):
            decoder.decode(b"I1,0,20000,1,0,0,981,0,0,0,0000\n")
        self.assertIsNone(decoder.previous_wheel)

    def test_invalid_header_clears_baseline(self):
        invalid_payloads = [
            "W1,-1,20000,V,32,110,10",
            f"W1,{0xFFFFFFFF + 1},20000,V,32,110,10",
            "W1,1,-5,V,32,110,10",
            "W1,abc,20000,V,32,110,10",
            "I1,0,20000",
        ]
        for payload in invalid_payloads:
            with self.subTest(payload=payload):
                decoder = capture.Decoder()
                decoder.decode(make_frame("W1,0,10000,B,32,100,0"))
                with self.assertRaises(ValueError):
                    decoder.decode(make_frame(payload))
                self.assertIsNone(decoder.previous_wheel)

    def test_invalid_imu_and_wheel_fields_clear_baseline(self):
        invalid_payloads = [
            "I1,0,20000,2,0,0,0,0,0,0",
            "I1,0,20000,1,32768,0,0,0,0,0",
            "I1,0,20000,1,0,0,-32769,0,0,0",
            "I1,0,20000,1,0,0,0,0,0",
            "W1,1,20000,E,0,-1,0",
            "W1,1,20000,E,-1,0,0",
            "W1,1,20000,E,-1,-1,1",
            "W1,1,20000,M,32,100,0",
            "W1,1,20000,M,16,100,1",
            "W1,1,20000,B,16,100,0",
            "W1,1,20000,B,32,100,1",
            "W1,1,20000,B,32,4096,0",
            "W1,1,20000,V,16,110,10",
            "W1,1,20000,V,32,110,2048",
            "W1,1,20000,V,32,110,-2048",
            "W1,1,20000,X,32,110,0",
        ]
        for payload in invalid_payloads:
            with self.subTest(payload=payload):
                decoder = capture.Decoder()
                decoder.decode(make_frame("W1,0,10000,B,32,100,0"))
                with self.assertRaises(ValueError):
                    decoder.decode(make_frame(payload))
                self.assertIsNone(decoder.previous_wheel)

    def test_clock_reset_suppresses_rate_and_rebaselines(self):
        decoder = capture.Decoder()
        decoder.decode(make_frame("W1,0,50000,B,32,100,0"))

        rec_eq = decoder.decode(make_frame("W1,1,50000,V,32,105,5"))
        self.assertIsNone(rec_eq["shaft_rad_s"])

        rec_back = decoder.decode(make_frame("W1,2,10000,V,32,115,10"))
        self.assertIsNone(rec_back["shaft_rad_s"])

        rec_next = decoder.decode(make_frame("W1,3,20000,V,32,125,10"))
        expected_rate = 10 * math.tau * 1_000_000 / (4096 * 10_000)
        self.assertAlmostEqual(rec_next["shaft_rad_s"], expected_rate)

    def test_missed_samples_and_sequence_wraparound(self):
        decoder = capture.Decoder()
        decoder.decode(make_frame(f"W1,{0xFFFFFFFF},10000,B,32,100,0"))
        rec_wrap = decoder.decode(make_frame("W1,0,20000,V,32,110,10"))
        expected_rate = 10 * math.tau * 1_000_000 / (4096 * 10_000)
        self.assertAlmostEqual(rec_wrap["shaft_rad_s"], expected_rate)

        rec_gap = decoder.decode(make_frame("W1,2,30000,V,32,120,10"))
        self.assertIsNone(rec_gap["shaft_rad_s"])

        rec_after = decoder.decode(make_frame("W1,3,40000,V,32,130,10"))
        self.assertAlmostEqual(rec_after["shaft_rad_s"], expected_rate)

    def test_gap_over_30ms_suppresses_rate_and_exact_30ms_succeeds(self):
        decoder = capture.Decoder()
        decoder.decode(make_frame("W1,0,10000,B,32,100,0"))
        rec_30ms = decoder.decode(make_frame("W1,1,40000,V,32,110,10"))
        self.assertAlmostEqual(
            rec_30ms["shaft_rad_s"], 10 * math.tau * 1_000_000 / (4096 * 30_000)
        )

        rec_over = decoder.decode(make_frame("W1,2,70001,V,32,120,10"))
        self.assertIsNone(rec_over["shaft_rad_s"])

        rec_after = decoder.decode(make_frame("W1,3,80001,V,32,130,10"))
        self.assertAlmostEqual(
            rec_after["shaft_rad_s"], 10 * math.tau * 1_000_000 / (4096 * 10_000)
        )

    def test_forward_and_reverse_encoder_wraparound(self):
        decoder = capture.Decoder()
        decoder.decode(make_frame("W1,0,10000,B,32,4090,0"))
        fwd = decoder.decode(make_frame("W1,1,20000,V,32,5,11"))
        self.assertAlmostEqual(
            fwd["shaft_rad_s"], 11 * math.tau * 1_000_000 / (4096 * 10_000)
        )
        rev = decoder.decode(make_frame("W1,2,30000,V,32,4090,-11"))
        self.assertAlmostEqual(
            rev["shaft_rad_s"], -11 * math.tau * 1_000_000 / (4096 * 10_000)
        )

    def test_banners_and_boot_noise(self):
        decoder = capture.Decoder()
        decoder.decode(make_frame("W1,0,10000,B,32,100,0"))
        self.assertIsNone(decoder.decode(b"ets Jul 29 2019 12:21:46\r\n"))
        self.assertIsNotNone(decoder.previous_wheel)

        banner = decoder.decode(b"READY,UAMC,1,SENSORS\r\n")
        self.assertEqual(banner, {"stream": "controller", "event": "sensors"})
        self.assertIsNone(decoder.previous_wheel)

        self.assertEqual(
            decoder.decode(b"READY,UAMC,1,LEGACY_PWM\n"),
            {"stream": "controller", "event": "legacy_pwm"},
        )
        self.assertEqual(
            decoder.decode(b"FAULT,UAMC,1,PWM_ATTACH\n"),
            {"stream": "controller", "event": "pwm_attach_fault"},
        )


class CaptureLoopTests(unittest.TestCase):
    def test_capture_handles_partial_overlong_and_corrupt_frames(self):
        chunks = [
            b"READY,UAMC,1,SENSORS\n",
            make_frame("W1,0,10000,B,32,100,0"),
            b"W1,1,20000,V,32,110,10," + b"X" * 105,  # overlong / no newline
            b"remainder_of_overlong_line\n",  # must be discarded
            make_frame("W1,2,30000,V,32,120,10"),  # rate suppressed after partial
            b"W1,3,40000,V,32,130,10,BAD0\n",  # corrupt CRC
            make_frame("W1,4,50000,V,32,140,10"),  # rate suppressed after corrupt
            make_frame("W1,5,60000,V,32,150,10"),  # valid rate!
        ]
        port = FakeSerialPort(chunks)
        ticks = iter(range(0, 1_000_000_000, 10_000_000))
        stdout = io.StringIO()
        stderr = io.StringIO()
        with (
            mock.patch.object(capture.time, "monotonic_ns", side_effect=lambda: next(ticks)),
            mock.patch.object(sys, "stdout", stdout),
            mock.patch.object(sys, "stderr", stderr),
        ):
            count = capture.capture(port, 0.25)

        self.assertEqual(count, 4)
        self.assertIn("invalid telemetry CRC", stderr.getvalue())
        records = [json.loads(line) for line in stdout.getvalue().splitlines()]
        self.assertEqual(len(records), 5)
        self.assertEqual(records[0]["event"], "sensors")
        self.assertIsNone(records[1]["shaft_rad_s"])
        self.assertIsNone(records[2]["shaft_rad_s"])
        self.assertIsNone(records[3]["shaft_rad_s"])
        self.assertAlmostEqual(
            records[4]["shaft_rad_s"], 10 * math.tau * 1_000_000 / (4096 * 10_000)
        )


class FirmwareTranscriptEndToEndTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        env_dir = os.environ.get("UAMC_FIRMWARE_TRANSCRIPTS_DIR")
        cls._temp_dir = None
        if env_dir:
            cls.transcript_dir = Path(env_dir)
        else:
            compiler = shutil.which("g++")
            if not compiler:
                raise unittest.SkipTest("g++ unavailable to emit firmware transcripts")
            cls._temp_dir = tempfile.TemporaryDirectory()
            root = Path(cls._temp_dir.name)
            cls.transcript_dir = root / "transcripts"
            (cls.transcript_dir / "default").mkdir(parents=True)
            (cls.transcript_dir / "legacy").mkdir(parents=True)
            for variant, macro in (("default", "0"), ("legacy", "1")):
                bin_path = root / f"test_fw_{variant}"
                subprocess.run(
                    [
                        compiler,
                        "-std=c++17",
                        "-Wall",
                        "-Wextra",
                        "-Werror",
                        f"-DUAMC_ENABLE_LEGACY_PWM={macro}",
                        "-I",
                        str(TEST_DIR / "mocks"),
                        str(TEST_DIR / "test_firmware.cpp"),
                        "-o",
                        str(bin_path),
                    ],
                    check=True,
                )
                subprocess.run(
                    [str(bin_path), "--emit-dir", str(cls.transcript_dir / variant)],
                    check=True,
                )

    @classmethod
    def tearDownClass(cls):
        if cls._temp_dir is not None:
            cls._temp_dir.cleanup()

    def _decode_transcript(self, path: Path):
        raw_lines = path.read_bytes().splitlines(keepends=True)
        port = FakeSerialPort(raw_lines)
        ticks = iter(range(0, 10_000_000_000, 1_000_000))
        stdout = io.StringIO()
        stderr = io.StringIO()
        with (
            mock.patch.object(capture.time, "monotonic_ns", side_effect=lambda: next(ticks)),
            mock.patch.object(sys, "stdout", stdout),
            mock.patch.object(sys, "stderr", stderr),
        ):
            capture.capture(port, len(raw_lines) * 0.003 + 0.01)
        self.assertEqual(stderr.getvalue(), "", f"Unexpected stderr for {path.name}")
        return [json.loads(line) for line in stdout.getvalue().splitlines()]

    def test_bus_recovery_transcript_end_to_end(self):
        records = self._decode_transcript(self.transcript_dir / "default" / "bus_recovery.txt")
        self.assertEqual(records[0]["event"], "sensors")

        wheel_records = [r for r in records if r["stream"] == "wheel"]
        imu_records = [r for r in records if r["stream"] == "imu"]

        self.assertTrue(any(r["state"] == "E" for r in wheel_records))
        self.assertTrue(any(r["state"] == "B" for r in wheel_records))
        valid_wheel = [r for r in wheel_records if r["state"] == "V"]
        self.assertGreaterEqual(len(valid_wheel), 4)
        self.assertTrue(all(r["shaft_rad_s"] is not None for r in valid_wheel))
        self.assertTrue(any(r["shaft_rad_s"] > 0 for r in valid_wheel))

        self.assertTrue(any(not r["valid"] and r["accel_m_s2"] is None for r in imu_records))
        valid_imu = [r for r in imu_records if r["valid"]]
        self.assertGreaterEqual(len(valid_imu), 1)
        self.assertEqual(valid_imu[-1]["accel_m_s2"], [0.12, -0.34, 9.81])
        self.assertEqual(valid_imu[-1]["gyro_rad_s"], [0.1, -0.2, 0.05])

    def test_encoder_wrap_and_faults_transcript_end_to_end(self):
        records = self._decode_transcript(
            self.transcript_dir / "default" / "encoder_wrap_and_faults.txt"
        )
        wheels = [r for r in records if r["stream"] == "wheel"]
        states = [r["state"] for r in wheels]
        self.assertIn("B", states)
        self.assertIn("V", states)
        self.assertIn("M", states)

        positive_wraps = [
            r for r in wheels if r["state"] == "V" and r["delta_counts"] == 6 and r["raw_counts"] == 5
        ]
        negative_wraps = [
            r for r in wheels if r["state"] == "V" and r["delta_counts"] == -6 and r["raw_counts"] == 4095
        ]
        self.assertTrue(positive_wraps)
        self.assertTrue(negative_wraps)
        self.assertGreater(positive_wraps[0]["shaft_rad_s"], 0)
        self.assertLess(negative_wraps[0]["shaft_rad_s"], 0)

    def test_missed_samples_transcript_suppresses_rate_across_gap(self):
        records = self._decode_transcript(self.transcript_dir / "default" / "missed_samples.txt")
        wheels = [r for r in records if r["stream"] == "wheel"]
        # Find where sequence jumps; that V frame must have shaft_rad_s == None.
        saw_seq_gap = False
        for prev, curr in zip(wheels, wheels[1:]):
            if curr["seq"] != ((prev["seq"] + 1) & 0xFFFFFFFF):
                saw_seq_gap = True
                self.assertIsNone(curr["shaft_rad_s"])
        self.assertTrue(saw_seq_gap)
        self.assertIsNotNone(wheels[-1]["shaft_rad_s"])

    def test_clock_reset_transcript_suppresses_rate_and_rebaselines(self):
        records = self._decode_transcript(self.transcript_dir / "default" / "clock_reset.txt")
        banners = [r for r in records if r["stream"] == "controller"]
        self.assertEqual(len(banners), 2)
        wheels = [r for r in records if r["stream"] == "wheel"]
        # After reset, first sample is B (no rate) and next V has valid rate.
        post_reset_b = [i for i, r in enumerate(wheels) if i > 0 and r["esp32_us"] < wheels[i - 1]["esp32_us"]]
        self.assertTrue(post_reset_b)
        idx = post_reset_b[0]
        self.assertIsNone(wheels[idx]["shaft_rad_s"])
        self.assertIsNotNone(wheels[idx + 1]["shaft_rad_s"])

    def test_variant_banners_and_pty_streaming(self):
        default_records = self._decode_transcript(
            self.transcript_dir / "default" / "banner_variant.txt"
        )
        legacy_records = self._decode_transcript(
            self.transcript_dir / "legacy" / "banner_variant.txt"
        )
        self.assertEqual(
            [r["event"] for r in default_records if r["stream"] == "controller"],
            ["sensors"],
        )
        self.assertEqual(
            [r["event"] for r in legacy_records if r["stream"] == "controller"],
            ["legacy_pwm"],
        )

        # Also stream real bytes over a Linux PTY into capture.capture().
        master_fd, slave_fd = pty.openpty()
        payload = (self.transcript_dir / "default" / "encoder_wrap_and_faults.txt").read_bytes()
        done = threading.Event()

        class PtyPort:
            def __init__(self, fd):
                self._fd = fd
                self._f = os.fdopen(fd, "rb", buffering=0)

            def read_until(self, terminator=b"\n", size=capture.MAX_LINE):
                buf = bytearray()
                while len(buf) < size:
                    ready, _, _ = select.select([self._fd], [], [], 0.02)
                    if not ready:
                        break
                    try:
                        b = self._f.read(1)
                    except OSError:
                        break
                    if not b:
                        break
                    buf += b
                    if buf.endswith(terminator):
                        break
                return bytes(buf)

            def close(self):
                self._f.close()

        def writer():
            with os.fdopen(master_fd, "wb", buffering=0) as out:
                out.write(payload)
                out.flush()
                done.wait(timeout=2.0)

        t = threading.Thread(target=writer, daemon=True)
        t.start()
        port = PtyPort(slave_fd)
        stdout = io.StringIO()
        stderr = io.StringIO()
        try:
            with mock.patch.object(sys, "stdout", stdout), mock.patch.object(sys, "stderr", stderr):
                count = capture.capture(port, 0.15)
        finally:
            done.set()
            port.close()
            t.join(timeout=1.0)

        self.assertGreater(count, 5)
        self.assertEqual(stderr.getvalue(), "")


if __name__ == "__main__":
    unittest.main()
