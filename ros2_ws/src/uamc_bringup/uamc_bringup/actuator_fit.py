"""Offline fit of the A2 actuator calibration from two actuator_sweep recordings.

Input is a throttle recording and a steer recording (JSON lines, schema
uamc-actuator-sweep/1, written by the actuator_sweep tool). Output is the version 1 calibration
YAML the C++ loader in uamc_physical_adapter reads, and a JSON report. Pure standard library so it
also runs on the Pi. The method and every rejection are documented in the bringup README.
"""

from argparse import ArgumentParser
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import sys

from uamc_bringup.steering_limits import radius_for_steering_limit, round_limit_down

SCHEMA = 'uamc-actuator-sweep/1'
THROTTLE_CEILING = 0.45
STEER_CEILING = 1.0
HAND_RADIUS_M = {'left': 0.341, 'right': 0.410}
README_REFERENCE = 'ros2_ws/src/uamc_bringup/README.md#actuator-sweep-and-calibration-fit'


class FitError(Exception):
    """A recording or a fit that must not become a calibration. `code` is stable for tests."""

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


@dataclass(frozen=True)
class Settings:
    settle_min_s: float = 1.0          # discard at least this much of every step ...
    settle_fraction: float = 0.5       # ... or this fraction of the hold, whichever is longer
    min_hold_s: float = 2.0
    min_wheel_samples: int = 30
    min_imu_samples: int = 15
    max_gap_s: float = 0.25
    not_moving_mps: float = 0.02
    min_moving_steps: int = 3
    min_steer_steps: int = 5
    min_steer_speed_mps: float = 0.05
    unsettled_rel: float = 0.10
    unsettled_speed_abs: float = 0.01
    unsettled_gyro_abs: float = 0.02
    saturation_tol_rad: float = 0.015
    near_zero_rad: float = 0.002
    deadband_window_rad: float = 0.01
    min_effect_rad: float = 0.05
    radius_warn_rel: float = 0.10


DEFAULTS = Settings()


# ------------------------------------------------------------------ reading

@dataclass
class Recording:
    path: str
    name: str
    sha256: str
    header: dict
    plan: list
    cmds: list
    imus: list
    wheels: list

    @property
    def mode(self):
        return self.header['mode']


def read_recording(path, settings=DEFAULTS):
    path = Path(path)
    try:
        raw = path.read_bytes()
    except OSError as error:
        raise FitError('unreadable', f'cannot read {path}: {error}') from error
    records = []
    for number, line in enumerate(raw.decode('utf-8', 'replace').splitlines(), 1):
        if not line.strip():
            continue
        try:
            record = json.loads(line)
        except ValueError as error:
            raise FitError('bad_recording', f'{path.name} line {number} is not JSON: {error}') from error
        if not isinstance(record, dict) or 'type' not in record:
            raise FitError('bad_recording', f'{path.name} line {number} is not a record')
        records.append(record)
    if not records or records[0]['type'] != 'header':
        raise FitError('bad_recording', f'{path.name} does not start with a header record')
    header = records[0]
    if header.get('schema') != SCHEMA:
        raise FitError('bad_recording', f'{path.name} has schema {header.get("schema")!r}, '
                                        f'expected {SCHEMA!r}')
    for key in ('mode', 'plan', 'wheelbase_m', 'gyro_scale', 'wheel_forward_sign', 'imu_rpy',
                'profile_revision', 'started_utc', 'firmware_banner', 'device'):
        if key not in header:
            raise FitError('bad_recording', f'{path.name} header lacks "{key}"')
    ends = [r for r in records if r['type'] == 'end']
    if len(ends) != 1 or ends[0].get('status') != 'completed':
        reason = ends[0].get('reason', '') if ends else 'no end record (the run was cut off)'
        raise FitError('run_not_completed',
                       f'{path.name} did not run to completion ({reason}); repeat the run')
    cmds = [r for r in records if r['type'] == 'cmd']
    try:
        for r in cmds:
            throttle, steer = float(r['throttle']), float(r['steer'])
            if not (0.0 <= throttle <= THROTTLE_CEILING and abs(steer) <= STEER_CEILING):
                raise FitError('commands_beyond_caps',
                               f'{path.name} holds a command (steer {steer}, throttle {throttle}) '
                               'outside the actuator_sweep hard caps; it was not made by the tool')
            int(r['t_ns'])
        imus = [(int(r['t_ns']), float(r['gyro_z'])) for r in records if r['type'] == 'imu']
        wheels = [(int(r['t_ns']), float(r['speed'])) for r in records if r['type'] == 'wheel']
    except (KeyError, TypeError, ValueError) as error:
        raise FitError('bad_recording', f'{path.name} has a malformed record: {error!r}') from error
    return Recording(str(path), path.name, hashlib.sha256(raw).hexdigest(), header,
                     list(header['plan']), cmds, imus, wheels)


# ------------------------------------------------------------------ per-step statistics

def _mean(values):
    return sum(values) / len(values)


def _gaps_ok(times, begin, end, limit):
    edges = [begin] + times + [end]
    return max(b - a for a, b in zip(edges, edges[1:])) <= limit


def analyze_steps(recording, settings=DEFAULTS):
    """Mean wheel speed and yaw rate over the settled part of every step."""
    steps = [item for item in recording.plan if item['phase'] == 'step']
    if not steps:
        raise FitError('bad_recording', f'{recording.name} has no steps')
    result = []
    for item in steps:
        index = item['step']
        label = _label(recording.mode, item)
        hold = float(item['duration_s'])
        if hold < settings.min_hold_s:
            raise FitError('hold_too_short',
                           f'{label}: hold {hold:g} s leaves no settled part; use --hold-s of at '
                           f'least {settings.min_hold_s:g}')
        sent = [c for c in recording.cmds if c['phase'] == 'step' and c['step'] == index]
        if not sent:
            raise FitError('bad_recording', f'{label}: no command was recorded for this step')
        for c in sent:
            if (abs(float(c['throttle']) - item['throttle']) > 1e-9
                    or abs(float(c['steer']) - item['steer']) > 1e-9):
                raise FitError('command_changed',
                               f'{label}: the command sent differs from the plan; the step is not a '
                               'steady state')
        start = min(int(c['t_ns']) for c in sent)
        settle = max(settings.settle_min_s, settings.settle_fraction * hold)
        begin = start + int(settle * 1e9)
        end = start + int(hold * 1e9)
        wheel = [(t, v) for t, v in recording.wheels if begin <= t <= end]
        gyro = [(t, w) for t, w in recording.imus if begin <= t <= end]
        if len(wheel) < settings.min_wheel_samples or len(gyro) < settings.min_imu_samples:
            raise FitError('too_few_samples',
                           f'{label}: only {len(wheel)} wheel and {len(gyro)} IMU samples in the '
                           f'settled window (need {settings.min_wheel_samples} and '
                           f'{settings.min_imu_samples}); the telemetry dropped out')
        for kind, series in (('wheel', wheel), ('IMU', gyro)):
            if not _gaps_ok([t for t, _ in series], begin, end, settings.max_gap_s * 1e9):
                raise FitError('telemetry_gap',
                               f'{label}: a hole of more than {settings.max_gap_s:g} s in the '
                               f'{kind} samples during the settled window')
        speed = _mean([v for _, v in wheel])
        yaw = _mean([w for _, w in gyro])
        if speed < -settings.not_moving_mps:
            raise FitError('direction',
                           f'{label}: the car measured {speed:.3f} m/s, i.e. backwards; check '
                           'the wheel sign and the ESC before fitting')
        middle = (begin + end) / 2
        first_v = _mean([v for t, v in wheel if t < middle])
        second_v = _mean([v for t, v in wheel if t >= middle])
        first_w = _mean([w for t, w in gyro if t < middle])
        second_w = _mean([w for t, w in gyro if t >= middle])
        if (abs(second_v - first_v) > max(settings.unsettled_rel * abs(speed), settings.unsettled_speed_abs)
                or abs(second_w - first_w) > max(settings.unsettled_rel * abs(yaw), settings.unsettled_gyro_abs)):
            raise FitError('unsettled',
                           f'{label}: speed or yaw rate was still changing in the settled window '
                           f'(speed halves {first_v:.3f} and {second_v:.3f} m/s); repeat with a '
                           'longer --hold-s')
        result.append({'step': index, 'throttle': item['throttle'], 'steer': item['steer'],
                       'hold_s': hold, 'settled_window_s': round((end - begin) / 1e9, 3),
                       'wheel_samples': len(wheel), 'imu_samples': len(gyro),
                       'speed_mps': speed, 'yaw_rate_rad_s': yaw})
    return result


def _label(mode, item):
    if mode == 'steer':
        return f'steer {item["steer"]:+.3f}'
    return f'throttle {item["throttle"]:.3f}'


def _rule(settings):
    return {
        'settle_fraction': settings.settle_fraction, 'settle_min_s': settings.settle_min_s,
        'rule': 'The first max(settle_min_s, settle_fraction * hold) of every step is discarded: '
                'the ESC, the motor and the speed estimate settle with a time constant of a few '
                'tenths of a second, so the rest is steady state. A step is rejected as '
                'unsettled if the means of the two halves of the kept window differ by more than '
                f'{settings.unsettled_rel:.0%} (plus a small absolute floor).'}


# ------------------------------------------------------------------ throttle

def fit_throttle(recording, settings=DEFAULTS):
    if recording.mode != 'throttle':
        raise FitError('wrong_mode', f'{recording.name} is a {recording.mode} recording; '
                                     'a throttle recording is needed here')
    steps = analyze_steps(recording, settings)
    throttles = [s['throttle'] for s in steps]
    if any(b <= a for a, b in zip(throttles, throttles[1:])):
        raise FitError('bad_recording', f'{recording.name}: throttle steps are not increasing')
    moving = [s for s in steps if s['speed_mps'] > settings.not_moving_mps]
    if len(moving) < settings.min_moving_steps:
        raise FitError('too_few_moving_steps',
                       f'only {len(moving)} step(s) moved the car (more than '
                       f'{settings.not_moving_mps:g} m/s); at least {settings.min_moving_steps} '
                       'are needed. Raise --stop or check the ESC and battery')
    first_moving = moving[0]
    for s in steps:
        if s['throttle'] > first_moving['throttle'] and s['speed_mps'] <= settings.not_moving_mps:
            raise FitError('stall',
                           f'throttle {s["throttle"]:.3f} did not move the car although '
                           f'{first_moving["throttle"]:.3f} did: the car stalled or the ESC cut '
                           'out; repeat with a charged battery')
    for a, b in zip(moving, moving[1:]):
        if round(b['speed_mps'], 6) <= round(a['speed_mps'], 6):
            raise FitError('non_monotonic',
                           f'throttle vs speed is not monotonic: throttle {b["throttle"]:.3f} gave '
                           f'{b["speed_mps"]:.3f} m/s, not more than throttle {a["throttle"]:.3f} '
                           f'which gave {a["speed_mps"]:.3f} m/s; the calibration needs a strictly '
                           'increasing curve, so repeat the run (battery, floor, wheel slip)')
    stopped = [s for s in steps if s['throttle'] < first_moving['throttle']]
    notes = []
    dead_band_throttle = max((s['throttle'] for s in stopped), default=None)
    if dead_band_throttle is None:
        notes.append(f'the car already moved at the first step ({first_moving["throttle"]:.3f}); '
                     'the dead band lies below the first step and was not measured')
    deadband = max([0.0] + [s['speed_mps'] for s in stopped])
    samples = [[0.0, 0.0]] + [[_r(s['speed_mps']), _r(s['throttle'])] for s in moving]
    if deadband >= samples[1][0]:
        raise FitError('bad_recording', 'dead band speed reaches the first moving speed')
    return {
        'samples': samples, 'deadband_mps': _r(deadband),
        'dead_band_throttle': dead_band_throttle,
        'first_moving_throttle': first_moving['throttle'],
        'min_moving_speed_mps': samples[1][0], 'steady_window_rule': _rule(settings),
        'notes': notes, 'steps': steps}


def _r(value):
    return round(value, 6) + 0.0


# ------------------------------------------------------------------ steering

def fit_steering(recording, settings=DEFAULTS):
    if recording.mode != 'steer':
        raise FitError('wrong_mode', f'{recording.name} is a {recording.mode} recording; '
                                     'a steer recording is needed here')
    wheelbase = float(recording.header['wheelbase_m'])
    steps = analyze_steps(recording, settings)
    if len(steps) < settings.min_steer_steps:
        raise FitError('too_few_steps', f'{len(steps)} steering steps; at least '
                                        f'{settings.min_steer_steps} are needed')
    for s in steps:
        if s['speed_mps'] < settings.min_steer_speed_mps:
            raise FitError('too_slow',
                           f'steer {s["steer"]:+.3f}: speed {s["speed_mps"]:.3f} m/s is under '
                           f'{settings.min_steer_speed_mps:g} m/s, too slow to read a yaw rate; '
                           'raise --steer-throttle')
        s['curvature_per_m'] = s['yaw_rate_rad_s'] / s['speed_mps']
        s['angle_rad'] = math.atan(wheelbase * s['curvature_per_m'])
    steps.sort(key=lambda s: s['steer'])
    if any(b['steer'] <= a['steer'] for a, b in zip(steps, steps[1:])):
        raise FitError('bad_recording', 'steer commands are not distinct')
    swing = steps[-1]['angle_rad'] - steps[0]['angle_rad']
    if abs(swing) < settings.min_effect_rad:
        raise FitError('no_steering_effect',
                       f'full steering range changed the path angle by only {swing:+.3f} rad; '
                       'the servo or the steering linkage does nothing measurable')
    positive_steers = 'right' if swing < 0 else 'left'
    sequence = steps if swing > 0 else steps[::-1]   # path angle increasing (towards left)
    tol = settings.saturation_tol_rad
    dropped = []
    while len(sequence) >= 3:
        if abs(sequence[-1]['angle_rad'] - sequence[-2]['angle_rad']) <= tol:
            drop = max((sequence[-1], sequence[-2]), key=lambda s: abs(s['steer']))
        elif abs(sequence[1]['angle_rad'] - sequence[0]['angle_rad']) <= tol:
            drop = max((sequence[0], sequence[1]), key=lambda s: abs(s['steer']))
        else:
            break
        sequence.remove(drop)
        dropped.append(drop['steer'])
    for a, b in zip(sequence, sequence[1:]):
        change = b['angle_rad'] - a['angle_rad']
        if change <= tol:
            kind = 'reverses' if change < -tol else 'does not change'
            raise FitError('non_monotonic',
                           f'path angle {kind} between steer {a["steer"]:+.3f} '
                           f'({a["angle_rad"]:+.3f} rad) and {b["steer"]:+.3f} '
                           f'({b["angle_rad"]:+.3f} rad); the steering is not monotonic there')
    crossing = None
    for a, b in zip(sequence, sequence[1:]):
        if a['angle_rad'] <= 0.0 <= b['angle_rad']:
            crossing = (a['steer'] + (0.0 - a['angle_rad']) * (b['steer'] - a['steer'])
                        / (b['angle_rad'] - a['angle_rad']))
            break
    if crossing is None:
        raise FitError('no_zero_crossing',
                       'no steering value gave a straight path: all measured angles are on one '
                       'side of zero, so the centre cannot be interpolated (never extrapolated)')
    rows = [s for s in sequence if abs(s['angle_rad']) >= settings.near_zero_rad]
    samples = sorted([[_r(s['angle_rad']), _r(s['steer'])] for s in rows] + [[0.0, _r(crossing)]])
    angles = [a for a, _ in samples]
    commands = [c for _, c in samples]
    if (any(b <= a for a, b in zip(angles, angles[1:])) or angles.count(0.0) != 1
            or not (angles[0] < 0.0 < angles[-1])):
        raise FitError('no_zero_crossing', 'the measured angles do not straddle zero cleanly')
    step_sign = 1 if commands[-1] > commands[0] else -1
    if any((b - a) * step_sign <= 0 for a, b in zip(commands, commands[1:])):
        raise FitError('non_monotonic', 'the interpolated centre breaks the monotonic order')
    near = [abs(s['angle_rad']) for s in steps if abs(s['angle_rad']) <= settings.deadband_window_rad]
    deadband = _r(max(near)) if near else 0.0
    if deadband >= min(-angles[0], angles[-1]):
        deadband = 0.0
    lock = {}
    for side, sample in (('left', samples[-1]), ('right', samples[0])):
        radius = wheelbase / math.tan(abs(sample[0]))
        lock[side] = {'angle_rad': sample[0], 'command': sample[1], 'radius_m': _r(radius),
                      'hand_measured_radius_m': HAND_RADIUS_M[side],
                      'ratio_to_hand_measured': _r(radius / HAND_RADIUS_M[side])}
    return {
        'samples': samples, 'deadband_rad': deadband, 'firmware_positive_steers': positive_steers,
        'centre_command': _r(crossing), 'full_lock': lock,
        'saturated_commands_dropped': sorted(dropped), 'wheelbase_m': wheelbase,
        'steady_window_rule': _rule(settings), 'steps': steps}


# ------------------------------------------------------------------ calibration

@dataclass
class FitResult:
    yaml_text: str
    report: dict


def _quote(text):
    return json.dumps(text, ensure_ascii=True)


def _pairs(samples):
    return '\n'.join(f'    - [{a:.6f}, {c:.6f}]' for a, c in samples)


def fit(throttle, steer, esc=None, servo=None, settings=DEFAULTS):
    if throttle.mode != 'throttle' or steer.mode != 'steer':
        raise FitError('wrong_mode', f'need a throttle and a steer recording, got '
                                     f'{throttle.mode} and {steer.mode}')
    for key in ('wheelbase_m', 'gyro_scale', 'wheel_forward_sign', 'imu_rpy', 'profile_revision'):
        if throttle.header[key] != steer.header[key]:
            raise FitError('recordings_differ',
                           f'the two recordings were made with different "{key}" '
                           f'({throttle.header[key]!r} vs {steer.header[key]!r}); redo both runs '
                           'with one profile')
    t = fit_throttle(throttle, settings)
    s = fit_steering(steer, settings)
    h = throttle.header
    warnings = []
    for side in ('left', 'right'):
        lock = s['full_lock'][side]
        if abs(lock['ratio_to_hand_measured'] - 1.0) > settings.radius_warn_rel:
            warnings.append(
                f'{side} full-lock radius {lock["radius_m"]:.3f} m differs from the hand-measured '
                f'{lock["hand_measured_radius_m"]:.3f} m by more than {settings.radius_warn_rel:.0%} '
                '(the encoder reads about 13% short in tight turns, so a larger radius than '
                'measured by hand is expected from the wheel speed)')
    max_steering = float(h['max_steering_rad'])
    low, high = s['samples'][0][0], s['samples'][-1][0]
    steering_ok = low <= -max_steering and max_steering <= high
    recommended = max_steering
    if not steering_ok:
        # The profile's own rounding rule: the limit down, the radius it means up.
        recommended = round_limit_down(min(-low, high))
        for side, angle in (('left', high), ('right', -low)):
            if angle < max_steering:
                warnings.append(
                    f'{side} steering lock measured {angle:.3f} rad is under the profile limit '
                    f'{max_steering:.3f} rad: validate_caps would refuse the profile; lower '
                    f'max_steering_rad to at most {recommended:.3f} rad and min_turn_radius_m to '
                    f'at least {radius_for_steering_limit(float(h["wheelbase_m"]), recommended):.3f} m')
    recommended_radius = radius_for_steering_limit(float(h['wheelbase_m']), recommended)
    dates = [throttle.header['started_utc'][:10], steer.header['started_utc'][:10]]
    measured_on = (f'{dates[0]} (UTC)' if dates[0] == dates[1]
                   else f'{dates[0]} throttle and {dates[1]} steering (UTC)')
    notes = [throttle.header.get('note', ''), steer.header.get('note', '')]
    note = notes[0] if notes[0] == notes[1] else f'{notes[0]} / {notes[1]}'
    scale = h['gyro_scale'][2]
    provenance = {
        'board': f'ESP32 drive board on {h["device"]}',
        'firmware': f'{h["firmware_banner"]} drive firmware (steering and throttle as PWM, '
                    'S,steer,throttle frames)',
        'esc': esc or 'ESC as fitted to the car, driven by the firmware PWM output; neutral held '
                      'at least 3 s after power-up, forward only',
        'servo': servo or f'steering servo as fitted to the car, driven by the firmware PWM output; '
                          f'angle read as atan({h["wheelbase_m"]:g} * yaw rate / speed)',
        'measured_on': measured_on,
        'method': (f'Open-loop steps from actuator_sweep, settled window only. Throttle: mean wheel '
                   f'speed per step. Steering: curvature = mean gyro z (profile gyro scale {scale:g}, '
                   f'base_link) / mean wheel speed, angle = atan({h["wheelbase_m"]:g} * curvature), '
                   'positive left; centre interpolated where the angle crosses zero'),
        'conditions': f'{note}; vehicle profile {h["profile_revision"]}',
        'reference': f'{README_REFERENCE}; recordings {throttle.name} (sha256 '
                     f'{throttle.sha256[:16]}) and {steer.name} (sha256 {steer.sha256[:16]})'}
    text = ['version: 1', 'provenance:']
    text += [f'  {key}: {_quote(value)}' for key, value in provenance.items()]
    text += ['steering:', f'  deadband_rad: {s["deadband_rad"]:.6f}', '  samples:',
             _pairs(s['samples']),
             'throttle:', f'  deadband_mps: {t["deadband_mps"]:.6f}', '  samples:',
             _pairs(t['samples'])]
    caps = {'max_steering_rad': max_steering, 'min_moving_speed_mps': t['min_moving_speed_mps'],
            'max_measured_speed_mps': t['samples'][-1][0],
            'min_measured_steering_rad': low, 'max_measured_steering_rad': high,
            'steering_ok': steering_ok, 'recommended_max_steering_rad': recommended,
            'recommended_min_turn_radius_m': recommended_radius}
    firmware = s['firmware_positive_steers']
    report = {
        'status': 'ok', 'provenance': provenance, 'warnings': warnings,
        'firmware_positive_steers': firmware, 'caps': caps,
        'inputs': {
            'wheelbase_m': float(h['wheelbase_m']), 'gyro_scale': h['gyro_scale'],
            'wheel_forward_sign': h['wheel_forward_sign'],
            'throttle': _input(throttle), 'steer': _input(steer)},
        'throttle': t, 'steering': s}
    return FitResult('\n'.join(text) + '\n', report)


def _input(recording):
    h = recording.header
    return {'path': recording.path, 'name': recording.name, 'sha256': recording.sha256,
            'profile_revision': h['profile_revision'], 'started_utc': h['started_utc'],
            'note': h.get('note', ''), 'device': h['device'], 'firmware_banner': h['firmware_banner']}


# ------------------------------------------------------------------ command line

def main(argv=None):
    parser = ArgumentParser(
        prog='actuator_fit', description='Fit the actuator calibration YAML from an actuator_sweep '
        'throttle recording and steer recording. Exit 0 written, 1 rejected, 2 usage.')
    parser.add_argument('--throttle', required=True, help='throttle recording (.jsonl)')
    parser.add_argument('--steer', required=True, help='steer recording (.jsonl)')
    parser.add_argument('--out', required=True, help='calibration YAML to write (never overwritten)')
    parser.add_argument('--report', required=True, help='JSON report to write (never overwritten)')
    parser.add_argument('--esc', help='ESC description for the provenance')
    parser.add_argument('--servo', help='servo description for the provenance')
    args = parser.parse_args(argv)
    out, report_path = Path(args.out), Path(args.report)
    for path in (out, report_path):
        if path.exists():
            print(f'actuator_fit: {path} exists; it is never overwritten', file=sys.stderr)
            return 2
    try:
        result = fit(read_recording(args.throttle), read_recording(args.steer), args.esc, args.servo)
    except FitError as error:
        report_path.write_text(json.dumps(
            {'status': 'rejected', 'code': error.code, 'message': str(error)}, indent=2) + '\n')
        print(f'actuator_fit: REJECTED ({error.code}): {error}', file=sys.stderr)
        print(f'report: {report_path}', file=sys.stderr)
        return 1
    with open(out, 'x') as handle:
        handle.write(result.yaml_text)
    with open(report_path, 'x') as handle:
        handle.write(json.dumps(result.report, indent=2) + '\n')
    for warning in result.report['warnings']:
        print(f'warning: {warning}', file=sys.stderr)
    print(f'calibration: {out}\nreport: {report_path}\n'
          f'firmware positive steer is {result.report["firmware_positive_steers"]}')
    return 0
