#!/usr/bin/env python3
"""Tests for the IMU mounting and bias commissioning analysis."""

from pathlib import Path
import io
import json
import math
import random
import sys
import unittest

TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TEST_DIR.parent))

import imu_commission as ic  # noqa: E402

G = 9.80665
RATE_HZ = 50
IDENTITY = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
# Sensor x points left, sensor y points back, sensor z up (mounted turned 90 degrees).
YAWED = ((0, -1, 0), (1, 0, 0), (0, 0, 1))
# Sensor upside down: x forward, y right, z down.
FLIPPED = ((1, 0, 0), (0, -1, 0), (0, 0, -1))
GYRO_BIAS = (0.010, -0.005, 0.003)


def to_sensor(mount, v):
    """mount maps sensor to base (v_base = mount @ v_sensor); apply its transpose."""
    return [sum(mount[r][c] * v[r] for r in range(3)) for c in range(3)]


class Recording:
    def __init__(self, mount, seed=7):
        self.mount = mount
        self.records = []
        self.seq = 0
        self.us = 2_000_000
        self.rng = random.Random(seed)
        self.up = (0.0, 0.0, 1.0)  # Gravity reaction in base axes.

    def _emit(self, up, gyro_base, zero=False):
        if zero:
            accel = [0.0, 0.0, 0.0]
            gyro = [0.0, 0.0, 0.0]
        else:
            a_base = [G * c + self.rng.gauss(0, 0.02) for c in up]
            accel = [round(v, 2) for v in to_sensor(self.mount, a_base)]
            g_s = to_sensor(self.mount, gyro_base)
            gyro = [round((g_s[i] + GYRO_BIAS[i] + self.rng.gauss(0, 0.002)) * 900) / 900 for i in range(3)]
        self.records.append(
            {"stream": "imu", "seq": self.seq, "esp32_us": self.us, "valid": True,
             "accel_m_s2": accel, "gyro_rad_s": gyro}
        )
        self.seq += 1
        self.us += 1_000_000 // RATE_HZ

    def zeros(self, seconds):
        for _ in range(int(seconds * RATE_HZ)):
            self._emit(self.up, (0, 0, 0), zero=True)

    def still(self, seconds):
        for _ in range(int(seconds * RATE_HZ)):
            self._emit(self.up, (0.0, 0.0, 0.0))

    def tilt_to(self, up, seconds=1.0):
        start = self.up
        n = int(seconds * RATE_HZ)
        axis = [start[1] * up[2] - start[2] * up[1], start[2] * up[0] - start[0] * up[2],
                start[0] * up[1] - start[1] * up[0]]
        angle = math.acos(max(-1.0, min(1.0, sum(a * b for a, b in zip(start, up)))))
        norm = math.sqrt(sum(a * a for a in axis)) or 1.0
        # The car rotates by -angle about this axis to move "up" this way in its own frame.
        rate = [-angle / seconds * a / norm for a in axis]
        for i in range(n):
            f = (i + 1) / n
            mixed = [s * (1 - f) + e * f for s, e in zip(start, up)]
            m = math.sqrt(sum(c * c for c in mixed))
            self._emit([c / m for c in mixed], rate)
        self.up = tuple(up)

    def yaw(self, degrees, seconds=2.0):
        rate = math.radians(degrees) / seconds
        for _ in range(int(seconds * RATE_HZ)):
            self._emit(self.up, (0.0, 0.0, rate))


def protocol(mount=IDENTITY, yaw_deg=90, left_side=True, tilt_deg=30, leading_zeros=0):
    rec = Recording(mount)
    rec.zeros(leading_zeros)
    flat = (0.0, 0.0, 1.0)
    s, c = math.sin(math.radians(tilt_deg)), math.cos(math.radians(tilt_deg))
    rec.still(10)
    rec.tilt_to((s, 0.0, c))          # Nose up: forward axis gains an upward component.
    rec.still(3)
    rec.tilt_to(flat)
    rec.still(3)
    side = s if left_side else -s
    rec.tilt_to((0.0, side, c))       # Left side up.
    rec.still(3)
    rec.tilt_to(flat)
    rec.still(3)
    rec.yaw(yaw_deg)
    rec.still(5)
    return rec.records


def matrix_close(a, b, tol=1e-6):
    return all(abs(a[r][c] - b[r][c]) <= tol for r in range(3) for c in range(3))


class ImuAnalysisTests(unittest.TestCase):
    def test_identity_mount_passes(self):
        report = ic.analyse(protocol())
        self.assertEqual(report["verdict"], "PASS", report["checks"])
        self.assertTrue(matrix_close(report["mount_rotation_snapped"], IDENTITY))
        for got, want in zip(report["gyro_bias_rad_s"], GYRO_BIAS):
            self.assertAlmostEqual(got, want, delta=0.002)
        self.assertAlmostEqual(report["gravity_m_s2"], G, delta=0.05)
        self.assertAlmostEqual(report["rate_hz"], RATE_HZ, delta=1)
        self.assertAlmostEqual(report["yaw_turn_deg"], 90, delta=8)

    def test_yawed_mount_is_recovered(self):
        report = ic.analyse(protocol(mount=YAWED))
        self.assertEqual(report["verdict"], "PASS", report["checks"])
        self.assertTrue(matrix_close(report["mount_rotation_snapped"], YAWED))
        self.assertAlmostEqual(report["tf_rpy_rad"][2], math.pi / 2, places=6)

    def test_upside_down_mount_is_recovered(self):
        report = ic.analyse(protocol(mount=FLIPPED))
        self.assertEqual(report["verdict"], "PASS", report["checks"])
        self.assertTrue(matrix_close(report["mount_rotation_snapped"], FLIPPED))
        self.assertAlmostEqual(abs(report["tf_rpy_rad"][0]), math.pi, places=6)

    def test_right_side_lift_fails_handedness(self):
        report = ic.analyse(protocol(left_side=False))
        self.assertEqual(report["verdict"], "FAIL")
        self.assertTrue(any(c["name"] == "handedness" and c["status"] == "FAIL" for c in report["checks"]))

    def test_right_turn_fails_yaw_sign(self):
        report = ic.analyse(protocol(yaw_deg=-90))
        self.assertEqual(report["verdict"], "FAIL")
        self.assertTrue(any(c["name"] == "yaw turn" and c["status"] == "FAIL" for c in report["checks"]))

    def test_small_tilts_fail(self):
        report = ic.analyse(protocol(tilt_deg=4))
        self.assertEqual(report["verdict"], "FAIL")

    def test_startup_zeros_are_counted_and_excluded(self):
        report = ic.analyse(protocol(leading_zeros=2))
        self.assertEqual(report["zero_samples"], 100)
        self.assertEqual(report["verdict"], "PASS", report["checks"])

    def test_flat_only_recording_reports_bias_but_fails_mount(self):
        rec = Recording(IDENTITY)
        rec.still(20)
        report = ic.analyse(rec.records)
        self.assertEqual(report["verdict"], "FAIL")
        self.assertIsNotNone(report["gyro_bias_rad_s"])
        self.assertIsNone(report["mount_rotation_snapped"])

    def test_reads_capture_jsonl(self):
        lines = [json.dumps({"stream": "controller", "event": "sensors"})]
        lines += [json.dumps({"stream": "wheel", "state": "E"})]
        lines += [json.dumps(r) for r in protocol()]
        lines += [json.dumps({"stream": "imu", "valid": False, "accel_m_s2": None, "gyro_rad_s": None,
                              "seq": 99999, "esp32_us": 1})]
        records = ic.load_jsonl(io.StringIO("\n".join(lines)))
        self.assertTrue(all(r["stream"] == "imu" and r["valid"] for r in records))
        self.assertEqual(ic.analyse(records)["verdict"], "PASS")


if __name__ == "__main__":
    unittest.main()
