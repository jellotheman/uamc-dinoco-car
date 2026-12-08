#!/usr/bin/env python3
"""Analyse an IMU mounting and bias recording made with capture.py.

Protocol (drive power isolated, car on a flat floor, about 1 minute):
  1. Leave the car flat and still for at least 10 s.
  2. Lift the NOSE (front) about 30 degrees, hold it still for 3 s, lower it.
     Leave it flat for 3 s.
  3. Lift the LEFT side about 30 degrees, hold it still for 3 s, lower it.
     Leave it flat for 3 s.
  4. Turn the car about 90 degrees to the LEFT (anticlockwise seen from
     above) on the floor, then leave it still for 5 s.

The analysis finds the holds by itself. It reports the gyro bias, noise,
gravity magnitude and sample rate, and works out which sensor axes point
forward, left and up on the car. The resulting rotation is what A3 publishes
for the IMU mount on /tf_static (parent base_link, child imu_link).
"""

import argparse
import json
import math
import sys

G = 9.80665
SMOOTH_HALF_WINDOW = 6          # Samples either side (about 0.25 s at 50 Hz).
STILL_GYRO_RAD_S = 0.1
STILL_DIRECTION_DEG = 2.0
MIN_HOLD_S = 1.5
FLAT_MATCH_DEG = 5.0
MIN_TILT_DEG = 10.0
DISTINCT_TILT_DEG = 45.0
MAX_DT_S = 0.1
SNAP_LIMIT_DEG = 15.0


# Small vector helpers, kept local so this runs on a bare Pi python3.
def _add(a, b): return [x + y for x, y in zip(a, b)]
def _sub(a, b): return [x - y for x, y in zip(a, b)]
def _scale(a, k): return [x * k for x in a]
def _dot(a, b): return sum(x * y for x, y in zip(a, b))
def _norm(a): return math.sqrt(_dot(a, a))
def _unit(a):
    n = _norm(a)
    return _scale(a, 1 / n) if n > 0 else None
def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
def _angle_deg(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, _dot(_unit(a), _unit(b))))))
def _mean(vectors):
    return _scale([sum(v[i] for v in vectors) for i in range(3)], 1 / len(vectors))
def _std(vectors):
    m = _mean(vectors)
    return [math.sqrt(sum((v[i] - m[i]) ** 2 for v in vectors) / len(vectors)) for i in range(3)]


def load_jsonl(stream):
    """Return valid capture.py IMU records in order."""
    records = []
    for line in stream:
        line = line.strip()
        if not line:
            continue
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            continue
        if record.get("stream") == "imu" and record.get("valid") and record.get("accel_m_s2"):
            records.append(record)
    return records


def _holds(samples):
    """Return [start, end] index spans where the car is held still."""
    n = len(samples)
    still = []
    for i in range(n):
        lo, hi = max(0, i - SMOOTH_HALF_WINDOW), min(n - 1, i + SMOOTH_HALF_WINDOW)
        gyro = sum(_norm(samples[k]["gyro"]) for k in range(lo, hi + 1)) / (hi - lo + 1)
        turned = _angle_deg(samples[lo]["accel"], samples[hi]["accel"])
        still.append(gyro < STILL_GYRO_RAD_S and turned < STILL_DIRECTION_DEG)
    spans = []
    i = 0
    while i < n:
        if not still[i]:
            i += 1
            continue
        start = i
        while i < n and still[i]:
            i += 1
        end = i - 1
        if (samples[end]["t"] - samples[start]["t"]) / 1e6 >= MIN_HOLD_S:
            spans.append([start, end])
    return spans


def _rpy_from_matrix(r):
    """ZYX roll, pitch, yaw of a rotation matrix (the tf2 / URDF convention)."""
    roll = math.atan2(r[2][1], r[2][2])
    pitch = -math.asin(max(-1.0, min(1.0, r[2][0])))
    yaw = math.atan2(r[1][0], r[0][0])
    return [roll, pitch, yaw]


def _snap(rows):
    """Nearest axis-aligned rotation, with the largest row deviation in degrees."""
    snapped = []
    used = set()
    worst = 0.0
    for row in rows:
        k = max(range(3), key=lambda i: abs(row[i]))
        if k in used:
            return None, None
        used.add(k)
        unit = [0, 0, 0]
        unit[k] = 1 if row[k] > 0 else -1
        snapped.append(tuple(unit))
        worst = max(worst, math.degrees(math.acos(min(1.0, abs(row[k])))))
    if _dot(_cross(snapped[0], snapped[1]), snapped[2]) < 0.5:
        return None, None
    return tuple(snapped), worst


def _check(checks, name, status, detail):
    checks.append({"name": name, "status": status, "detail": detail})


def analyse(records):
    checks = []
    report = {
        "samples": 0,
        "zero_samples": 0,
        "rate_hz": None,
        "flat_still_s": None,
        "gravity_m_s2": None,
        "gyro_bias_rad_s": None,
        "gyro_noise_rad_s": None,
        "accel_noise_m_s2": None,
        "holds": [],
        "nose_tilt_deg": None,
        "left_tilt_deg": None,
        "mount_rotation": None,
        "mount_rotation_snapped": None,
        "snap_deviation_deg": None,
        "tf_rpy_rad": None,
        "yaw_turn_deg": None,
        "checks": checks,
        "verdict": "FAIL",
    }
    samples = []
    for r in records:
        accel, gyro = r["accel_m_s2"], r["gyro_rad_s"]
        if not any(accel) and not any(gyro):
            report["zero_samples"] += 1  # BNO055 start-up output; not a measurement.
            continue
        samples.append({"t": r["esp32_us"], "accel": list(accel), "gyro": list(gyro)})
    report["samples"] = len(samples)
    if len(samples) < 2:
        _check(checks, "IMU data", "FAIL", "no valid IMU samples in the recording")
        return report

    gaps = sorted(b["t"] - a["t"] for a, b in zip(samples, samples[1:]) if b["t"] > a["t"])
    if gaps:
        report["rate_hz"] = round(1e6 / gaps[len(gaps) // 2], 2)
    rate_ok = report["rate_hz"] is not None and 45 <= report["rate_hz"] <= 55
    _check(checks, "sample rate", "PASS" if rate_ok else "WARN", f"{report['rate_hz']} Hz (firmware targets 50 Hz)")

    spans = _holds(samples)
    if not spans:
        _check(checks, "flat standstill", "FAIL", "the car was never still for 1.5 s")
        return report
    report["holds"] = [
        {"start_s": round((samples[s]["t"] - samples[0]["t"]) / 1e6, 2),
         "duration_s": round((samples[e]["t"] - samples[s]["t"]) / 1e6, 2),
         "tilt_from_first_deg": None}
        for s, e in spans
    ]

    def span_mean(span, key):
        return _mean([samples[k][key] for k in range(span[0], span[1] + 1)])

    first = spans[0]
    flat_dir = _unit(span_mean(first, "accel"))
    flat_spans, tilted = [], []
    for info, span in zip(report["holds"], spans):
        tilt = _angle_deg(span_mean(span, "accel"), flat_dir)
        info["tilt_from_first_deg"] = round(tilt, 1)
        if tilt <= FLAT_MATCH_DEG:
            flat_spans.append(span)
        elif tilt >= MIN_TILT_DEG:
            tilted.append(span)

    flat_samples = [samples[k] for s, e in flat_spans for k in range(s, e + 1)]
    first_samples = samples[first[0]:first[1] + 1]
    report["flat_still_s"] = report["holds"][0]["duration_s"]
    bias = _mean([s["gyro"] for s in flat_samples])
    report["gyro_bias_rad_s"] = [round(v, 5) for v in bias]
    report["gyro_noise_rad_s"] = [round(v, 5) for v in _std([s["gyro"] for s in first_samples])]
    report["accel_noise_m_s2"] = [round(v, 4) for v in _std([s["accel"] for s in first_samples])]
    gravity = sum(_norm(s["accel"]) for s in flat_samples) / len(flat_samples)
    report["gravity_m_s2"] = round(gravity, 3)

    _check(checks, "flat standstill", "PASS" if report["flat_still_s"] >= 5 else "WARN",
           f"{report['flat_still_s']} s at the start (10 s or more is better)")
    error_pct = abs(gravity - G) / G * 100
    _check(checks, "gravity magnitude", "PASS" if error_pct <= 3 else "WARN",
           f"{gravity:.3f} m/s^2, {error_pct:.1f} % from standard gravity")
    bias_norm = _norm(bias)
    _check(checks, "gyro bias", "PASS" if bias_norm <= 0.05 else "WARN",
           f"{bias_norm:.4f} rad/s ({math.degrees(bias_norm):.2f} deg/s) at rest")

    # Integrate the turn about the measured up axis over the whole recording.
    yaw = 0.0
    for a, b in zip(samples, samples[1:]):
        dt = (b["t"] - a["t"]) / 1e6
        if 0 < dt <= MAX_DT_S:
            yaw += _dot(_sub(a["gyro"], bias), flat_dir) * dt
    report["yaw_turn_deg"] = round(math.degrees(yaw), 1)

    nose = tilted[0] if tilted else None
    left = None
    if nose:
        nose_shift = _sub(_unit(span_mean(nose, "accel")), flat_dir)
        for span in tilted[1:]:
            shift = _sub(_unit(span_mean(span, "accel")), flat_dir)
            if _angle_deg(shift, nose_shift) >= DISTINCT_TILT_DEG:
                left = span
                break
    if not nose or not left:
        _check(checks, "tilt holds", "FAIL",
               f"found {len(tilted)} tilted hold(s); need a nose-up hold, then a left-side-up hold, "
               f"each at least {MIN_TILT_DEG:.0f} degrees and still for {MIN_HOLD_S} s")
        report["verdict"] = "FAIL"
        return report

    nose_dir = _unit(span_mean(nose, "accel"))
    left_dir = _unit(span_mean(left, "accel"))
    report["nose_tilt_deg"] = round(_angle_deg(nose_dir, flat_dir), 1)
    report["left_tilt_deg"] = round(_angle_deg(left_dir, flat_dir), 1)
    _check(checks, "tilt holds", "PASS",
           f"nose {report['nose_tilt_deg']} deg, left side {report['left_tilt_deg']} deg")

    # Lifting the nose tips the gravity reaction toward the forward axis, and
    # lifting the left side tips it toward the left axis.
    up = flat_dir
    forward = _unit(_sub(nose_dir, _scale(up, _dot(nose_dir, up))))
    left_raw = _unit(_sub(left_dir, _scale(up, _dot(left_dir, up))))
    between = _angle_deg(forward, left_raw)
    _check(checks, "tilt directions", "PASS" if abs(between - 90) <= 20 else "FAIL",
           f"nose and left tilts are {between:.0f} deg apart (expect 90)")
    handed = _dot(_cross(forward, left_raw), up)
    _check(checks, "handedness", "PASS" if handed > 0.8 else "FAIL",
           "forward x left points up" if handed > 0.8 else
           "forward x left points down: was the RIGHT side lifted, or the rear instead of the nose?")
    y_axis = _cross(up, forward)
    rows = [forward, y_axis, up]
    report["mount_rotation"] = [[round(v, 4) for v in row] for row in rows]

    snapped, deviation = _snap(rows)
    if snapped:
        report["mount_rotation_snapped"] = snapped
        report["snap_deviation_deg"] = round(deviation, 1)
        aligned = deviation <= SNAP_LIMIT_DEG
        _check(checks, "axis alignment", "PASS" if aligned else "WARN",
               f"sensor axes within {deviation:.1f} deg of the car's axes"
               + ("" if aligned else "; use the measured rotation, not the snapped one"))
        report["tf_rpy_rad"] = [round(v, 6) for v in _rpy_from_matrix(snapped if aligned else rows)]
    else:
        _check(checks, "axis alignment", "WARN", "mount is not close to axis-aligned; use the measured rotation")
        report["tf_rpy_rad"] = [round(v, 6) for v in _rpy_from_matrix(rows)]

    turn = report["yaw_turn_deg"]
    if turn <= 0:
        _check(checks, "yaw turn", "FAIL",
               f"{turn} deg: a left turn should be positive about up. Was the car turned right?")
    elif 45 <= turn <= 135:
        _check(checks, "yaw turn", "PASS", f"{turn} deg for the left turn (about 90 expected)")
    else:
        _check(checks, "yaw turn", "WARN", f"{turn} deg for the left turn (about 90 expected)")

    states = {c["status"] for c in checks}
    report["verdict"] = "FAIL" if "FAIL" in states else ("WARN" if "WARN" in states else "PASS")
    return report


def _print_summary(report, out):
    print(f"Verdict: {report['verdict']}", file=out)
    for check in report["checks"]:
        print(f"  [{check['status']:4}] {check['name']}: {check['detail']}", file=out)
    print(f"Samples: {report['samples']} valid, {report['zero_samples']} all-zero start-up samples skipped",
          file=out)
    print("Holds:", file=out)
    for i, hold in enumerate(report["holds"], 1):
        print(f"  {i:2}. t={hold['start_s']:6.2f} s  {hold['duration_s']:5.2f} s  "
              f"tilt {hold['tilt_from_first_deg']} deg", file=out)
    if report["gyro_bias_rad_s"]:
        print(f"Gyro bias (sensor axes): {report['gyro_bias_rad_s']} rad/s", file=out)
        print(f"Gyro noise: {report['gyro_noise_rad_s']} rad/s  Accel noise: {report['accel_noise_m_s2']} m/s^2",
              file=out)
    if report["mount_rotation"]:
        print("Car axes in sensor coordinates (rows: forward, left, up):", file=out)
        for row in report["mount_rotation"]:
            print(f"  {row}", file=out)
    if report["tf_rpy_rad"]:
        r, p, y = report["tf_rpy_rad"]
        print(f"base_link -> imu_link rotation (roll, pitch, yaw): {r:.4f} {p:.4f} {y:.4f} rad", file=out)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("capture", help="JSON Lines file written by capture.py ('-' for stdin)")
    parser.add_argument("--json", metavar="PATH", help="also write the full report as JSON")
    args = parser.parse_args()
    stream = sys.stdin if args.capture == "-" else open(args.capture, encoding="utf-8")
    with stream:
        records = load_jsonl(stream)
    report = analyse(records)
    _print_summary(report, sys.stdout)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump(report, handle, indent=2)
    sys.exit(0 if report["verdict"] != "FAIL" else 1)


if __name__ == "__main__":
    main()
