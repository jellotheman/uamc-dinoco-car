#!/usr/bin/env python3
"""Analyse a U2 wheel-encoder roll test recorded with capture.py.

Protocol (drive power isolated, car on a flat floor, tape lines DISTANCE apart):
  1. Leave the car still for at least 10 s at the start line.
  2. Push forward to the end line, stop, wait at least 3 s.
  3. Push back to the start line, stop, wait at least 3 s.
  4. Repeat 2-3 twice more (walking pace, then a bit faster).
  5. One brisk forward-and-back pair (speed and tracking check only).
  6. Leave the car still for 10 s.

The analysis splits the recording at the pauses, so nothing has to be marked
by hand. The first forward push defines the forward sign. The first three
forward/back pairs give counts per metre. Small nudges (lining up with the
tape) are ignored.
"""

import argparse
import json
import math
import sys

COUNTS_PER_SHAFT_TURN = 4096
UNWRAP_LIMIT_COUNTS = COUNTS_PER_SHAFT_TURN // 2
NOMINAL_MAGNET_TURNS_PER_WHEEL_TURN = 4.5
SEQ_MODULO = 1 << 32
TIME_MODULO_US = 1 << 32

# Movement detection, in samples of the 100 Hz wheel stream.
ACTIVITY_HALF_WINDOW_US = 100_000
ACTIVITY_THRESHOLD_COUNTS = 40
MERGE_PAUSE_US = 1_500_000
MIN_MOVE_FRACTION = 0.25  # Moves smaller than this share of the largest are nudges.

MEASURED_PAIRS = 3
REPEATABILITY_LIMIT_PCT = 2.0
CLOSURE_LIMIT_PCT = 2.0
SPEED_WARN_FRACTION = 0.5


def load_jsonl(stream):
    """Return capture.py wheel records in order, skipping other streams and bad lines."""
    records = []
    for line in stream:
        line = line.strip()
        if not line:
            continue
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            continue
        if record.get("stream") == "wheel":
            records.append(record)
        elif record.get("stream") == "controller":
            # A banner means the ESP32 reset: continuity cannot carry across it.
            records.append({"stream": "wheel", "state": "R", "seq": None, "esp32_us": None})
    return records


def _timeline(records):
    """Return (time_us, position, broken) per wheel record with an unwrapped clock.

    position is the cumulative signed count from usable deltas. broken marks a
    record that interrupts continuity (non-V state, sequence gap, clock reset).
    """
    out = []
    position = 0
    offset = 0
    last_raw_us = None
    last_seq = None
    last_t = 0
    for record in records:
        if record.get("stream") != "wheel":
            continue
        state = record.get("state")
        raw_us = record.get("esp32_us")
        seq = record.get("seq")
        broken = state != "V"
        if raw_us is None:
            t = last_t
            last_raw_us = None
        else:
            if last_raw_us is not None and raw_us < last_raw_us:
                if last_raw_us - raw_us > TIME_MODULO_US // 2:
                    offset += TIME_MODULO_US  # 32-bit microsecond clock wrapped.
                else:
                    broken = True  # Clock went backwards: the ESP32 reset.
                    offset = last_t + 1 - raw_us
            t = raw_us + offset
            last_raw_us = raw_us
        if seq is not None and last_seq is not None and seq != (last_seq + 1) % SEQ_MODULO:
            broken = True
        last_seq = seq
        if state == "V" and not broken:
            position += int(record["delta_counts"])
        out.append(
            {
                "t": t,
                "position": position,
                "broken": broken,
                "state": state,
                "delta": int(record["delta_counts"]) if state == "V" else 0,
                "status": record.get("magnet_status"),
            }
        )
        last_t = t
    return out


def _segments(timeline):
    """Split the timeline into moving spans separated by pauses."""
    n = len(timeline)
    moving = [False] * n
    lo = 0
    hi = 0
    activity = 0
    for i in range(n):
        t = timeline[i]["t"]
        while hi < n and timeline[hi]["t"] <= t + ACTIVITY_HALF_WINDOW_US:
            activity += abs(timeline[hi]["delta"])
            hi += 1
        while timeline[lo]["t"] < t - ACTIVITY_HALF_WINDOW_US:
            activity -= abs(timeline[lo]["delta"])
            lo += 1
        moving[i] = activity > ACTIVITY_THRESHOLD_COUNTS

    spans = []
    i = 0
    while i < n:
        if not moving[i]:
            i += 1
            continue
        start = i
        while i < n and moving[i]:
            i += 1
        spans.append([start, i - 1])

    merged = []
    for span in spans:
        if merged and timeline[span[0]]["t"] - timeline[merged[-1][1]]["t"] < MERGE_PAUSE_US:
            merged[-1][1] = span[1]
        else:
            merged.append(span)
    return moving, merged


def _check(checks, name, status, detail):
    checks.append({"name": name, "status": status, "detail": detail})


def analyse(records, distance_m, wheel_circumference_m=None):
    if not math.isfinite(distance_m) or distance_m <= 0:
        raise ValueError("distance must be a finite positive number of metres")
    timeline = _timeline(records)
    checks = []
    report = {
        "distance_m": distance_m,
        "wheel_samples": len(timeline),
        "forward_sign": None,
        "counts_per_m": None,
        "m_per_count": None,
        "repeatability_pct": None,
        "implied_wheel_circumference_m": None,
        "implied_magnet_turns_per_wheel_turn": None,
        "moves": [],
        "ignored_nudges": 0,
        "standstill": None,
        "speed": None,
        "checks": checks,
        "verdict": "FAIL",
    }
    if len(timeline) < 2:
        _check(checks, "wheel data", "FAIL", "no wheel samples in the recording")
        return report

    moving, spans = _segments(timeline)

    # Each move runs from the last still sample before it to the first still sample after it.
    candidates = []
    for start, end in spans:
        before = max(start - 1, 0)
        after = min(end + 1, len(timeline) - 1)
        broken = any(timeline[k]["broken"] for k in range(before + 1, after + 1))
        net = timeline[after]["position"] - timeline[before]["position"]
        peak = max(abs(timeline[k]["delta"]) for k in range(start, end + 1))
        candidates.append(
            {
                "start_s": round((timeline[start]["t"] - timeline[0]["t"]) / 1e6, 2),
                "duration_s": round((timeline[end]["t"] - timeline[start]["t"]) / 1e6, 2),
                "net_counts": net,
                "peak_abs_delta_counts": peak,
                "broken": broken,
            }
        )
    largest = max((abs(c["net_counts"]) for c in candidates), default=0)
    moves = [c for c in candidates if c["broken"] or abs(c["net_counts"]) >= MIN_MOVE_FRACTION * largest]
    report["ignored_nudges"] = len(candidates) - len(moves)
    report["moves"] = moves

    # Standstill: every sample outside a move window with continuous tracking.
    still_deltas = [p["delta"] for p, m in zip(timeline, moving) if not m and not p["broken"]]
    first_move = spans[0][0] if spans else len(timeline)
    initial = [p for p in timeline[:first_move] if not p["broken"]]
    statuses = sorted({p["status"] for p in timeline if p["status"] is not None})
    report["standstill"] = {
        "initial_still_s": round((initial[-1]["t"] - initial[0]["t"]) / 1e6, 2) if initial else 0.0,
        "max_abs_delta_counts": max((abs(d) for d in still_deltas), default=None),
        "peak_to_peak_counts": (
            max(p["position"] for p in initial) - min(p["position"] for p in initial) if initial else None
        ),
        "magnet_status_values": statuses,
    }

    breaks = sum(1 for p in timeline[1:] if p["broken"])
    if report["standstill"]["initial_still_s"] < 5:
        _check(checks, "initial standstill", "WARN",
               f"{report['standstill']['initial_still_s']} s before the first push; 10 s or more is better")
    else:
        _check(checks, "initial standstill", "PASS", f"{report['standstill']['initial_still_s']} s")
    if statuses != [0x20]:
        _check(checks, "magnet field", "FAIL" if any(s != 0x20 for s in statuses) else "WARN",
               f"status values {statuses}; 0x20 (MD only) is in range, 0x28/0x30 mean too strong/weak")
    else:
        _check(checks, "magnet field", "PASS", "detected and in range throughout")

    broken_moves = [i + 1 for i, m in enumerate(moves) if m["broken"]]
    if broken_moves:
        _check(checks, "tracking during moves", "FAIL",
               f"continuity broke during move(s) {broken_moves}; check magnet gap/alignment and push speed")
    else:
        _check(checks, "tracking during moves", "PASS", f"no breaks during moves ({breaks} outside moves)")

    needed = 2 * MEASURED_PAIRS
    if len(moves) < needed:
        _check(checks, "move count", "FAIL", f"found {len(moves)} moves; need at least {needed}")
    else:
        _check(checks, "move count", "PASS", f"{len(moves)} moves")

    usable = moves[:needed]
    if len(usable) == needed and not any(m["broken"] for m in usable):
        sign = 1 if usable[0]["net_counts"] > 0 else -1
        report["forward_sign"] = sign
        alternates = all((m["net_counts"] > 0) == ((i % 2 == 0) == (sign > 0)) for i, m in enumerate(usable))
        if not alternates:
            _check(checks, "forward/back order", "FAIL", "moves do not alternate forward and back")
        else:
            _check(checks, "forward/back order", "PASS", "alternating, first push is forward")
        per_m = [abs(m["net_counts"]) / distance_m for m in usable]
        mean = sum(per_m) / len(per_m)
        spread = (max(per_m) - min(per_m)) / mean * 100
        report["counts_per_m"] = round(mean, 1)
        report["m_per_count"] = 1 / mean
        report["repeatability_pct"] = round(spread, 3)
        nominal = COUNTS_PER_SHAFT_TURN * NOMINAL_MAGNET_TURNS_PER_WHEEL_TURN
        report["implied_wheel_circumference_m"] = round(nominal / mean, 4)
        if wheel_circumference_m:
            report["implied_magnet_turns_per_wheel_turn"] = round(
                mean * wheel_circumference_m / COUNTS_PER_SHAFT_TURN, 3)
        _check(checks, "repeatability", "PASS" if spread <= REPEATABILITY_LIMIT_PCT else "FAIL",
               f"{spread:.2f} % spread across {needed} runs (limit {REPEATABILITY_LIMIT_PCT} %)")
        closures = [
            abs(usable[i]["net_counts"] + usable[i + 1]["net_counts"]) / abs(usable[i]["net_counts"]) * 100
            for i in range(0, needed, 2)
        ]
        worst = max(closures)
        _check(checks, "forward/back closure", "PASS" if worst <= CLOSURE_LIMIT_PCT else "FAIL",
               f"worst pair returns within {worst:.2f} % (limit {CLOSURE_LIMIT_PCT} %)")

    peak = max((m["peak_abs_delta_counts"] for m in moves), default=0)
    dt_s = _median_period_s(timeline)
    report["speed"] = {
        "max_abs_delta_counts": peak,
        "unwrap_limit_counts": UNWRAP_LIMIT_COUNTS,
        "sample_period_s": dt_s,
        "max_speed_m_s": round(peak / dt_s / report["counts_per_m"], 3) if report["counts_per_m"] and dt_s else None,
        "speed_limit_m_s": (
            round(UNWRAP_LIMIT_COUNTS / dt_s / report["counts_per_m"], 3) if report["counts_per_m"] and dt_s else None
        ),
    }
    fraction = peak / UNWRAP_LIMIT_COUNTS
    _check(checks, "speed margin", "PASS" if fraction < SPEED_WARN_FRACTION else "WARN",
           f"peak step {peak} counts is {fraction * 100:.0f} % of the {UNWRAP_LIMIT_COUNTS}-count unwrap limit")

    statuses_seen = {c["status"] for c in checks}
    report["verdict"] = "FAIL" if "FAIL" in statuses_seen else ("WARN" if "WARN" in statuses_seen else "PASS")
    return report


def _median_period_s(timeline):
    gaps = sorted(
        b["t"] - a["t"] for a, b in zip(timeline, timeline[1:]) if not b["broken"] and b["t"] > a["t"]
    )
    return gaps[len(gaps) // 2] / 1e6 if gaps else None


def _print_summary(report, out):
    print(f"Verdict: {report['verdict']}", file=out)
    for check in report["checks"]:
        print(f"  [{check['status']:4}] {check['name']}: {check['detail']}", file=out)
    print("Moves:", file=out)
    for i, move in enumerate(report["moves"], 1):
        flag = "  BROKEN" if move["broken"] else ""
        print(f"  {i:2}. t={move['start_s']:7.2f} s  {move['duration_s']:5.2f} s  "
              f"net {move['net_counts']:+8d}  peak step {move['peak_abs_delta_counts']:4d}{flag}", file=out)
    if report["ignored_nudges"]:
        print(f"  ({report['ignored_nudges']} small nudge(s) ignored)", file=out)
    if report["counts_per_m"]:
        print(f"Forward sign: {report['forward_sign']:+d}", file=out)
        print(f"Counts per metre: {report['counts_per_m']}  (m per count {report['m_per_count']:.3e})", file=out)
        print(f"Implied wheel circumference at 4.5 turns: {report['implied_wheel_circumference_m']} m", file=out)
        if report["implied_magnet_turns_per_wheel_turn"]:
            print(f"Implied magnet turns per wheel turn: {report['implied_magnet_turns_per_wheel_turn']}", file=out)
    s = report["standstill"]
    print(f"Standstill: max step {s['max_abs_delta_counts']} counts, "
          f"initial peak-to-peak {s['peak_to_peak_counts']} counts", file=out)
    sp = report["speed"]
    if sp and sp["max_speed_m_s"] is not None:
        print(f"Speed: peak {sp['max_speed_m_s']} m/s, tracking limit {sp['speed_limit_m_s']} m/s", file=out)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("capture", help="JSON Lines file written by capture.py ('-' for stdin)")
    parser.add_argument("--distance-m", type=float, required=True, help="measured distance between the tape lines")
    parser.add_argument("--wheel-circumference-m", type=float,
                        help="measured loaded tire circumference, to derive the true shaft ratio")
    parser.add_argument("--json", metavar="PATH", help="also write the full report as JSON")
    args = parser.parse_args()
    stream = sys.stdin if args.capture == "-" else open(args.capture, encoding="utf-8")
    with stream:
        records = load_jsonl(stream)
    try:
        report = analyse(records, args.distance_m, args.wheel_circumference_m)
    except ValueError as error:
        parser.error(str(error))
    _print_summary(report, sys.stdout)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump(report, handle, indent=2)
    sys.exit(0 if report["verdict"] != "FAIL" else 1)


if __name__ == "__main__":
    main()
