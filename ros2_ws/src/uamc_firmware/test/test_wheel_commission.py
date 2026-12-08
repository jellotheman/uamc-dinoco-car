#!/usr/bin/env python3
"""Tests for the U2 wheel-encoder commissioning analysis."""

from pathlib import Path
import io
import json
import sys
import unittest

TEST_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TEST_DIR.parent))

import wheel_commission as wc  # noqa: E402

PERIOD_US = 10_000
COUNTS_PER_M = 90_000  # About a 0.205 m wheel circumference at 18,432 counts per turn.


class Recording:
    """Build capture.py-style wheel records at the firmware's 100 Hz cadence."""

    def __init__(self):
        self.records = []
        self.seq = 0
        self.us = 1_000_000
        self.angle = 1000

    def _emit(self, state, delta=None, status=0x20):
        self.records.append(
            {
                "stream": "wheel",
                "seq": self.seq,
                "esp32_us": self.us,
                "state": state,
                "magnet_status": status if state != "E" else None,
                "raw_counts": self.angle if state != "E" else None,
                "delta_counts": delta,
                "shaft_rad_s": None,
            }
        )
        self.seq += 1
        self.us += PERIOD_US

    def baseline(self):
        self._emit("B")

    def still(self, seconds, jitter=0):
        for i in range(int(seconds * 100)):
            delta = 0
            if jitter:
                delta = jitter if i % 2 == 0 else -jitter
            self.angle = (self.angle + delta) % 4096
            self._emit("V", delta)

    def move(self, counts, seconds, break_at=None):
        samples = int(seconds * 100)
        done = 0
        for i in range(samples):
            target = round(counts * (i + 1) / samples)
            delta = target - done
            done = target
            if break_at is not None and i == break_at:
                self._emit("E")
                continue
            self.angle = (self.angle + delta) % 4096
            self._emit("V", delta)

    def imu(self):
        self.records.append({"stream": "imu", "seq": 0, "esp32_us": self.us, "valid": True})


def protocol(sign=1, distance_m=2.0, jitter=1, break_in_run=None, counts_per_m=COUNTS_PER_M):
    rec = Recording()
    rec.baseline()
    rec.still(15, jitter)
    counts = sign * round(counts_per_m * distance_m)
    durations = [8, 8, 4, 4, 3, 3, 2.5, 2.5]  # slow, slow, medium, medium, faster, faster, brisk, brisk
    for index, seconds in enumerate(durations):
        direction = 1 if index % 2 == 0 else -1
        rec.move(direction * counts, seconds, break_at=10 if index == break_in_run else None)
        rec.imu()
        rec.still(4, jitter)
    rec.still(6, jitter)
    return rec.records


class AnalysisTests(unittest.TestCase):
    def test_nominal_protocol_passes_with_expected_constants(self):
        report = wc.analyse(protocol(), distance_m=2.0)
        self.assertEqual(report["verdict"], "PASS", report["checks"])
        self.assertEqual(report["forward_sign"], 1)
        self.assertEqual(len(report["moves"]), 8)
        self.assertAlmostEqual(report["counts_per_m"], COUNTS_PER_M, delta=5)
        self.assertAlmostEqual(report["m_per_count"], 1 / COUNTS_PER_M, delta=1e-9)
        self.assertAlmostEqual(
            report["implied_wheel_circumference_m"], 18_432 / COUNTS_PER_M, places=4
        )
        self.assertLess(report["repeatability_pct"], 0.01)

    def test_measured_circumference_gives_implied_ratio(self):
        report = wc.analyse(protocol(), distance_m=2.0, wheel_circumference_m=0.2)
        self.assertAlmostEqual(report["implied_magnet_turns_per_wheel_turn"], 0.2 * COUNTS_PER_M / 4096, places=3)
        self.assertIsNone(wc.analyse(protocol(), distance_m=2.0)["implied_magnet_turns_per_wheel_turn"])

    def test_negative_forward_counts_give_negative_sign(self):
        report = wc.analyse(protocol(sign=-1), distance_m=2.0)
        self.assertEqual(report["verdict"], "PASS", report["checks"])
        self.assertEqual(report["forward_sign"], -1)
        self.assertAlmostEqual(report["counts_per_m"], COUNTS_PER_M, delta=5)

    def test_distance_scales_counts_per_metre(self):
        report = wc.analyse(protocol(distance_m=1.5), distance_m=1.5)
        self.assertAlmostEqual(report["counts_per_m"], COUNTS_PER_M, delta=5)

    def test_standstill_jitter_is_reported(self):
        report = wc.analyse(protocol(jitter=2), distance_m=2.0)
        still = report["standstill"]
        self.assertEqual(still["max_abs_delta_counts"], 2)
        self.assertEqual(still["peak_to_peak_counts"], 2)
        self.assertEqual(still["magnet_status_values"], [0x20])

    def test_tracking_break_during_measured_run_fails(self):
        report = wc.analyse(protocol(break_in_run=2), distance_m=2.0)
        self.assertEqual(report["verdict"], "FAIL")
        self.assertTrue(report["moves"][2]["broken"])
        self.assertIn("tracking", " ".join(c["name"] for c in report["checks"] if c["status"] == "FAIL"))

    def test_too_few_moves_fails_with_reason(self):
        rec = Recording()
        rec.baseline()
        rec.still(15)
        rec.move(180_000, 8)
        rec.still(5)
        report = wc.analyse(rec.records, distance_m=2.0)
        self.assertEqual(report["verdict"], "FAIL")
        self.assertTrue(any(c["name"] == "move count" and c["status"] == "FAIL" for c in report["checks"]))

    def test_brief_hesitation_stays_one_move(self):
        rec = Recording()
        rec.baseline()
        rec.still(15)
        rec.move(90_000, 4)
        rec.still(0.6)  # Hand repositioned mid-push.
        rec.move(90_000, 4)
        rec.still(5)
        report = wc.analyse(rec.records, distance_m=2.0)
        self.assertEqual(len(report["moves"]), 1)
        self.assertEqual(report["moves"][0]["net_counts"], 180_000)

    def test_small_nudges_are_ignored(self):
        rec = Recording()
        rec.baseline()
        rec.still(15)
        rec.move(300, 0.5)  # Lining the car up with the tape.
        rec.still(3)
        rec.move(180_000, 8)
        rec.still(5)
        report = wc.analyse(rec.records, distance_m=2.0)
        self.assertEqual(len(report["moves"]), 1)
        self.assertEqual(report["ignored_nudges"], 1)

    def test_inconsistent_runs_fail_repeatability(self):
        rec = Recording()
        rec.baseline()
        rec.still(15)
        for counts in (180_000, -180_000, 190_000, -190_000, 180_000, -180_000):
            rec.move(counts, 6)
            rec.still(4)
        report = wc.analyse(rec.records, distance_m=2.0)
        self.assertTrue(
            any(c["name"] == "repeatability" and c["status"] == "FAIL" for c in report["checks"])
        )

    def test_speed_margin_reports_peak_delta(self):
        report = wc.analyse(protocol(), distance_m=2.0)
        brisk = round(COUNTS_PER_M * 2.0 / 250)
        self.assertAlmostEqual(report["speed"]["max_abs_delta_counts"], brisk, delta=1)
        self.assertAlmostEqual(
            report["speed"]["max_speed_m_s"], brisk * 100 / COUNTS_PER_M, delta=0.01
        )

    def test_reads_capture_jsonl_and_skips_non_wheel_lines(self):
        lines = [json.dumps({"stream": "controller", "event": "sensors"})]
        lines += [json.dumps(r) for r in protocol()]
        records = wc.load_jsonl(io.StringIO("\n".join(lines) + "\n"))
        self.assertTrue(all(r["stream"] == "wheel" for r in records))
        self.assertEqual(wc.analyse(records, distance_m=2.0)["verdict"], "PASS")


if __name__ == "__main__":
    unittest.main()
