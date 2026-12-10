"""actuator_fit: recovering known tables from synthetic recordings, and refusing bad data.

The recordings come from actuator_synthetic.py in the exact format of the C++ recorder. The
loader acceptance of the written YAML is tested against the real C++ loader in
test_actuator_fit_loader.cpp.
"""

import json
import math
from pathlib import Path
import re
import subprocess
import sys

import pytest
import yaml

from uamc_bringup import actuator_fit
from uamc_bringup.actuator_fit import FitError, Settings

sys.path.insert(0, str(Path(__file__).resolve().parent))
import actuator_synthetic as synth  # noqa: E402

BRINGUP = Path(__file__).resolve().parents[1]
SCRIPT = BRINGUP / 'scripts/actuator_fit'
L = synth.WHEELBASE


@pytest.fixture(scope='module')
def truth():
    return synth.Truth()


def make(tmp_path, name, truth, **kwargs):
    path = tmp_path / name
    synth.write_recording(path, truth, synth.Options(**kwargs))
    return path


def throttle_run(tmp_path, truth, steps=None, **kwargs):
    steps = steps if steps is not None else synth.throttle_steps(0.15, 0.45, 0.025)
    return make(tmp_path, 'throttle.jsonl', truth, mode='throttle', steps=steps, **kwargs)


def steer_run(tmp_path, truth, steps=None, **kwargs):
    kwargs.setdefault('hold_s', 4.0)
    steps = steps if steps is not None else synth.steer_steps(9)
    return make(tmp_path, 'steer.jsonl', truth, mode='steer', steps=steps, **kwargs)


# ------------------------------------------------------------------ throttle

def test_throttle_table_recovers_the_truth_with_a_dead_band(tmp_path, truth):
    fit = actuator_fit.fit_throttle(actuator_fit.read_recording(throttle_run(tmp_path, truth)))
    samples = fit['samples']
    assert samples[0] == [0.0, 0.0]
    # Throttle 0.15 and 0.175 are under the dead band (0.18): no motion. 0.2 is the first mover.
    assert fit['dead_band_throttle'] == pytest.approx(0.175)
    assert fit['first_moving_throttle'] == pytest.approx(0.2)
    assert fit['min_moving_speed_mps'] == pytest.approx(truth.target_speed(0.2), abs=0.015)
    assert fit['deadband_mps'] == pytest.approx(0.0, abs=0.02)
    for speed, throttle in samples[1:]:
        assert speed == pytest.approx(truth.target_speed(throttle), abs=0.015)
    assert [t for _, t in samples[1:]] == pytest.approx(
        [round(0.2 + 0.025 * i, 3) for i in range(len(samples) - 1)])
    speeds = [s for s, _ in samples]
    assert speeds == sorted(speeds) and len(set(speeds)) == len(speeds)
    assert fit['steady_window_rule']['settle_fraction'] == 0.5


def test_when_the_first_step_already_moves_the_dead_band_is_not_measured(tmp_path, truth):
    steps = synth.throttle_steps(0.25, 0.45, 0.05)
    fit = actuator_fit.fit_throttle(actuator_fit.read_recording(
        throttle_run(tmp_path, truth, steps=steps)))
    assert fit['dead_band_throttle'] is None
    assert fit['first_moving_throttle'] == pytest.approx(0.25)
    assert fit['samples'][0] == [0.0, 0.0]
    assert fit['deadband_mps'] == 0.0
    assert any('below the first step' in note for note in fit['notes'])


def test_a_throttle_dip_is_rejected_as_not_monotonic(tmp_path, truth):
    def curve(throttle):
        # 0.35 gives less speed than 0.30 does
        return 0.0 if throttle <= 0.18 else (0.25 if abs(throttle - 0.35) < 1e-6 else
                                             0.06 + 2.4 * (throttle - 0.19))
    dip = synth.Truth(speed_curve=curve)
    path = throttle_run(tmp_path, dip, steps=synth.throttle_steps(0.20, 0.45, 0.05))
    with pytest.raises(FitError, match='not monotonic') as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'non_monotonic'
    assert '0.350' in str(error.value) and '0.300' in str(error.value)


def test_a_stall_above_a_moving_throttle_is_rejected(tmp_path, truth):
    stalling = synth.Truth(speed_curve=lambda t: 0.0 if (t <= 0.18 or t > 0.33) else 0.06 + 2.4 * (t - 0.19))
    path = throttle_run(tmp_path, stalling)
    with pytest.raises(FitError) as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'stall'


def test_too_few_steady_samples_in_a_step_rejects_the_run(tmp_path, truth):
    path = throttle_run(tmp_path, truth, drop_wheel_in_step=4)
    with pytest.raises(FitError) as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'too_few_samples'


def test_a_hole_in_the_wheel_stream_rejects_the_run(tmp_path, truth):
    path = throttle_run(tmp_path, truth, gap_wheel_in_step=6)
    with pytest.raises(FitError) as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'telemetry_gap'


def test_a_car_that_has_not_settled_is_rejected_not_averaged(tmp_path):
    slow = synth.Truth(speed_tau_s=2.0)
    path = throttle_run(tmp_path, slow)
    with pytest.raises(FitError) as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'unsettled'
    assert 'hold' in str(error.value)


def test_reverse_motion_is_rejected(tmp_path):
    backwards = synth.Truth(speed_curve=lambda t: -0.2 if t > 0.3 else (0.0 if t <= 0.18 else 0.06 + 2.4 * (t - 0.19)))
    path = throttle_run(tmp_path, backwards)
    with pytest.raises(FitError) as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'direction'


def test_a_run_that_never_moves_is_rejected(tmp_path):
    still = synth.Truth(speed_curve=lambda t: 0.0)
    path = throttle_run(tmp_path, still)
    with pytest.raises(FitError) as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'too_few_moving_steps'


def test_too_few_moving_steps_are_rejected(tmp_path, truth):
    path = throttle_run(tmp_path, truth, steps=(0.15, 0.175, 0.2, 0.225))
    with pytest.raises(FitError) as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'too_few_moving_steps'


# ------------------------------------------------------------------ steering

def test_steering_table_recovers_asymmetric_locks_and_the_centre(tmp_path, truth):
    fit = actuator_fit.fit_steering(actuator_fit.read_recording(steer_run(tmp_path, truth)))
    assert fit['firmware_positive_steers'] == 'right'
    samples = fit['samples']
    angles = [a for a, _ in samples]
    commands = [c for _, c in samples]
    assert angles == sorted(angles)
    assert all(b < a for a, b in zip(commands, commands[1:]))  # positive command steers right
    assert 0.0 in angles
    centre = dict(zip(angles, commands))[0.0]
    assert centre == pytest.approx(0.03, abs=0.01)
    for angle, command in samples:
        if angle != 0.0:
            assert angle == pytest.approx(truth.angle(command), abs=0.012)
    # The locks and their radii, against the hand measurements (0.341 left, 0.410 right).
    lock = fit['full_lock']
    assert lock['left']['command'] == -1.0 and lock['right']['command'] == 1.0
    assert lock['left']['radius_m'] == pytest.approx(0.341, rel=0.05)
    assert lock['right']['radius_m'] == pytest.approx(0.410, rel=0.05)
    assert lock['left']['hand_measured_radius_m'] == 0.341
    assert lock['right']['hand_measured_radius_m'] == 0.410
    assert lock['left']['ratio_to_hand_measured'] == pytest.approx(1.0, abs=0.05)
    assert fit['deadband_rad'] < 0.02
    assert samples[0][0] < 0 < samples[-1][0]


def test_reversed_polarity_is_derived_from_the_data(tmp_path):
    reversed_truth = synth.Truth(steer_points=tuple(
        (-c, a) for c, a in reversed(synth.Truth().steer_points)))
    fit = actuator_fit.fit_steering(actuator_fit.read_recording(steer_run(tmp_path, reversed_truth)))
    assert fit['firmware_positive_steers'] == 'left'
    commands = [c for _, c in fit['samples']]
    assert all(b > a for a, b in zip(commands, commands[1:]))  # positive command steers left
    centre = dict((a, c) for a, c in fit['samples'])[0.0]
    assert centre == pytest.approx(-0.03, abs=0.01)


def test_a_saturated_lock_keeps_the_gentlest_command_that_reaches_it(tmp_path):
    # The servo reaches the lock at 0.75: 0.75 and 1.0 give the same angle on the right.
    saturated = synth.Truth(steer_points=(
        (-1.0, 0.5974), (-0.5, 0.30), (0.03, 0.0), (0.5, -0.26), (0.75, -0.515), (1.0, -0.515)))
    fit = actuator_fit.fit_steering(actuator_fit.read_recording(steer_run(tmp_path, saturated)))
    commands = [c for _, c in fit['samples']]
    assert 0.75 in commands and 1.0 not in commands
    assert fit['saturated_commands_dropped'] == [1.0]
    angles = [a for a, _ in fit['samples']]
    assert angles == sorted(angles) and len(set(angles)) == len(angles)


def test_steering_that_reverses_in_the_middle_is_rejected(tmp_path):
    # The angle falls from -0.75 to -0.5 and rises again to -0.25: the servo reverses.
    bent = synth.Truth(steer_points=(
        (-1.0, 0.5974), (-0.75, 0.55), (-0.5, 0.20), (-0.25, 0.35), (0.03, 0.0), (0.5, -0.26),
        (1.0, -0.515)))
    with pytest.raises(FitError) as error:
        actuator_fit.fit_steering(actuator_fit.read_recording(steer_run(tmp_path, bent)))
    assert error.value.code == 'non_monotonic'


def test_a_run_that_never_crosses_straight_is_rejected(tmp_path):
    one_sided = synth.Truth(steer_points=((-1.0, -0.05), (0.0, -0.2), (1.0, -0.515)))
    with pytest.raises(FitError) as error:
        actuator_fit.fit_steering(actuator_fit.read_recording(steer_run(tmp_path, one_sided)))
    assert error.value.code == 'no_zero_crossing'


def test_steering_that_does_nothing_is_rejected(tmp_path):
    dead = synth.Truth(steer_points=((-1.0, 0.0), (1.0, 0.0)))
    with pytest.raises(FitError) as error:
        actuator_fit.fit_steering(actuator_fit.read_recording(steer_run(tmp_path, dead)))
    assert error.value.code == 'no_steering_effect'


def test_a_car_too_slow_for_a_circle_is_rejected(tmp_path):
    slow = synth.Truth(speed_curve=lambda t: 0.02)
    with pytest.raises(FitError) as error:
        actuator_fit.fit_steering(actuator_fit.read_recording(steer_run(tmp_path, slow)))
    assert error.value.code == 'too_slow'
    assert 'steer-throttle' in str(error.value)


def test_steering_runs_reject_missing_samples_and_reverse_motion(tmp_path, truth):
    with pytest.raises(FitError) as error:
        actuator_fit.fit_steering(actuator_fit.read_recording(
            steer_run(tmp_path, truth, drop_wheel_in_step=2)))
    assert error.value.code == 'too_few_samples'
    backwards = synth.Truth(speed_curve=lambda t: -0.3)
    with pytest.raises(FitError) as error:
        actuator_fit.fit_steering(actuator_fit.read_recording(steer_run(tmp_path, backwards)))
    assert error.value.code in ('direction', 'too_slow')


def test_the_angle_is_atan_of_wheelbase_times_curvature(tmp_path):
    # A constant 0.5 rad/s at 0.25 m/s is a curvature of 2 /m: atan(0.232 * 2) = 0.4337 rad.
    constant = synth.Truth(speed_curve=lambda t: 0.25, steer_points=(
        (-1.0, math.atan(L * 2.0)), (0.0, 0.0), (1.0, -math.atan(L * 2.0))))
    fit = actuator_fit.fit_steering(actuator_fit.read_recording(
        steer_run(tmp_path, constant, steps=synth.steer_steps(5))))
    angles = {c: a for a, c in fit['samples']}
    assert angles[-1.0] == pytest.approx(math.atan(L * 2.0), abs=0.01)
    assert fit['full_lock']['left']['radius_m'] == pytest.approx(0.5, rel=0.03)


# ------------------------------------------------------------------ recordings

def test_an_aborted_or_unfinished_recording_is_rejected(tmp_path, truth):
    aborted = throttle_run(tmp_path, truth, abort_after_step=5)
    with pytest.raises(FitError) as error:
        actuator_fit.read_recording(aborted)
    assert error.value.code == 'run_not_completed'
    unfinished = make(tmp_path, 'unfinished.jsonl', truth, mode='throttle',
                      steps=synth.throttle_steps(), no_end_record=True)
    with pytest.raises(FitError) as error:
        actuator_fit.read_recording(unfinished)
    assert error.value.code == 'run_not_completed'


@pytest.mark.parametrize('damage', ['not json', '{"type":"header"}', ''])
def test_a_damaged_recording_is_rejected(tmp_path, truth, damage):
    path = tmp_path / 'bad.jsonl'
    path.write_text(damage + '\n')
    with pytest.raises(FitError):
        actuator_fit.read_recording(path)


def test_a_recording_with_commands_beyond_the_caps_is_not_from_the_tool(tmp_path, truth):
    for field, value in (('throttle', 0.6), ('throttle', -0.1), ('steer', 1.2)):
        path = throttle_run(tmp_path, truth)
        lines = path.read_text().splitlines()
        for index, line in enumerate(lines):
            record = json.loads(line)
            if record['type'] == 'cmd' and record['phase'] == 'step' and record['step'] == 3:
                record[field] = value
                lines[index] = json.dumps(record)
        path.write_text('\n'.join(lines) + '\n')
        with pytest.raises(FitError) as error:
            actuator_fit.fit_throttle(actuator_fit.read_recording(path))
        assert error.value.code == 'commands_beyond_caps', (field, value)


def test_a_step_whose_command_changed_is_rejected(tmp_path, truth):
    path = throttle_run(tmp_path, truth)
    lines = path.read_text().splitlines()
    for index, line in enumerate(lines):
        record = json.loads(line)
        if record['type'] == 'cmd' and record['phase'] == 'step' and record['step'] == 3:
            record['throttle'] += 0.025
            lines[index] = json.dumps(record)
            break
    path.write_text('\n'.join(lines) + '\n')
    with pytest.raises(FitError) as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'command_changed'


# ------------------------------------------------------------------ calibration file

def build(tmp_path, truth, **extra):
    throttle = actuator_fit.read_recording(throttle_run(tmp_path, truth))
    steer = actuator_fit.read_recording(steer_run(tmp_path, truth))
    return actuator_fit.fit(throttle, steer, **extra), throttle, steer


def test_the_calibration_has_the_a2_schema_and_real_provenance(tmp_path, truth):
    result, _, _ = build(tmp_path, truth)
    document = yaml.safe_load(result.yaml_text)
    assert set(document) == {'version', 'provenance', 'steering', 'throttle'}
    assert document['version'] == 1 and type(document['version']) is int
    assert set(document['provenance']) == {
        'board', 'firmware', 'esc', 'servo', 'measured_on', 'method', 'conditions', 'reference'}
    for field, value in document['provenance'].items():
        assert isinstance(value, str) and len(value.strip()) > 12, field
        assert not re.search(r'\b(todo|tbd|placeholder|unknown|unmeasured)\b', value, re.I), field
    provenance = document['provenance']
    assert 'physical-2026-12-10-8' in provenance['conditions']
    assert 'tile floor, full battery' in provenance['conditions']
    assert '2026-12-11' in provenance['measured_on']
    assert 'DRIVE' in provenance['firmware']
    assert 'throttle.jsonl' in provenance['reference'] and 'steer.jsonl' in provenance['reference']
    assert 'atan' in provenance['method'] and '1.07' in provenance['method']
    assert set(document['steering']) == {'deadband_rad', 'samples'}
    assert set(document['throttle']) == {'deadband_mps', 'samples'}
    assert document['throttle']['samples'][0] == [0.0, 0.0]
    for section in ('steering', 'throttle'):
        for pair in document[section]['samples']:
            assert len(pair) == 2 and all(type(v) is float for v in pair)
    # The text the C++ loader sees: canonical decimals only (no exponent, no integers as floats).
    numbers = re.findall(r'\[(-?[0-9.]+), (-?[0-9.]+)\]', result.yaml_text)
    assert len(numbers) == len(document['steering']['samples']) + len(document['throttle']['samples'])
    assert 'e-' not in result.yaml_text.split('samples:')[1]


def test_the_report_carries_the_method_the_radii_and_the_caps_check(tmp_path):
    truth = synth.Truth(steer_points=(
        (-1.0, 0.5974), (-0.5, 0.30), (0.03, 0.0), (0.5, -0.26), (1.0, -0.50)))
    result, _, _ = build(tmp_path, truth)
    report = result.report
    assert report['status'] == 'ok'
    assert report['throttle']['samples'] == yaml.safe_load(result.yaml_text)['throttle']['samples']
    assert report['steering']['full_lock']['left']['radius_m'] == pytest.approx(0.341, rel=0.05)
    assert report['firmware_positive_steers'] == 'right'
    assert report['inputs']['throttle']['profile_revision'] == 'physical-2026-12-10-8'
    assert report['inputs']['wheelbase_m'] == L
    caps = report['caps']
    assert caps['max_steering_rad'] == 0.514
    assert caps['min_moving_speed_mps'] == pytest.approx(truth.target_speed(0.2), abs=0.015)
    assert caps['max_measured_speed_mps'] == pytest.approx(truth.target_speed(0.45), abs=0.02)
    # The right lock here is 0.50 rad, under the profile's 0.514, and validate_caps has no
    # tolerance: the report says so and recommends a cap the measurement does cover, with the
    # radius that limit means (the profile's rule: limit rounded down, radius rounded up).
    assert caps['steering_ok'] is False
    assert caps['recommended_max_steering_rad'] == pytest.approx(0.499, abs=0.003)
    recommended = caps['recommended_max_steering_rad']
    assert caps['recommended_min_turn_radius_m'] == math.ceil(L / math.tan(recommended) * 1000) / 1000
    assert caps['recommended_min_turn_radius_m'] >= L / math.tan(recommended)  # never tighter
    assert caps['recommended_min_turn_radius_m'] - L / math.tan(recommended) < 1e-3
    assert caps['recommended_max_steering_rad'] <= min(
        abs(a) for a in (report['steering']['samples'][0][0], report['steering']['samples'][-1][0]))
    json.dumps(report)  # serialisable


def test_a_lock_wider_than_the_profile_limit_passes_the_caps_check(tmp_path):
    wide = synth.Truth(steer_points=(
        (-1.0, 0.5974), (-0.5, 0.30), (0.03, 0.0), (0.5, -0.27), (1.0, -0.52)))
    result, _, _ = build(tmp_path, wide)
    assert result.report['caps']['steering_ok'] is True
    assert result.report['caps']['recommended_max_steering_rad'] == 0.514  # the profile's limit
    assert result.report['caps']['recommended_min_turn_radius_m'] == 0.411  # and its radius
    assert not result.report['warnings']


def test_a_measured_lock_below_the_profile_limit_is_a_warning_not_a_rewrite(tmp_path):
    tight = synth.Truth(steer_points=(
        (-1.0, 0.5974), (-0.5, 0.30), (0.03, 0.0), (0.5, -0.26), (1.0, -0.49)))
    result, _, _ = build(tmp_path, tight)
    assert result.report['caps']['steering_ok'] is False
    assert any('0.514' in warning and 'right' in warning for warning in result.report['warnings'])
    document = yaml.safe_load(result.yaml_text)
    assert min(a for a, _ in document['steering']['samples']) > -0.7  # nothing was extrapolated
    assert max(abs(a) for a, _ in document['steering']['samples']) < 0.6


def test_recordings_from_different_cars_or_wrong_modes_are_refused(tmp_path, truth):
    throttle = actuator_fit.read_recording(throttle_run(tmp_path, truth))
    steer = actuator_fit.read_recording(steer_run(tmp_path, truth))
    with pytest.raises(FitError) as error:
        actuator_fit.fit(steer, throttle)  # swapped
    assert error.value.code == 'wrong_mode'
    other = actuator_fit.read_recording(make(
        tmp_path, 'other.jsonl', truth, mode='steer', steps=synth.steer_steps(9), hold_s=4.0,
        header={'gyro_scale': [1.0, 1.0, 1.0]}))
    with pytest.raises(FitError) as error:
        actuator_fit.fit(throttle, other)
    assert error.value.code == 'recordings_differ'
    other = actuator_fit.read_recording(make(
        tmp_path, 'other2.jsonl', truth, mode='steer', steps=synth.steer_steps(9), hold_s=4.0,
        header={'wheelbase_m': 0.25}))
    with pytest.raises(FitError) as error:
        actuator_fit.fit(throttle, other)
    assert error.value.code == 'recordings_differ'


def test_the_fit_is_deterministic(tmp_path, truth):
    first, _, _ = build(tmp_path, truth)
    second, _, _ = build(tmp_path, truth)
    assert first.yaml_text == second.yaml_text


# ------------------------------------------------------------------ the command line

def run_cli(*args):
    return subprocess.run([sys.executable, str(SCRIPT), *map(str, args)], capture_output=True,
                          text=True, timeout=120)


def test_the_script_writes_the_file_and_the_report_and_never_overwrites(tmp_path, truth):
    throttle = throttle_run(tmp_path, truth)
    steer = steer_run(tmp_path, truth)
    out = tmp_path / 'actuator_calibration.yaml'
    report = tmp_path / 'report.json'
    done = run_cli('--throttle', throttle, '--steer', steer, '--out', out, '--report', report)
    assert done.returncode == 0, done.stderr
    assert yaml.safe_load(out.read_text())['version'] == 1
    assert json.loads(report.read_text())['status'] == 'ok'
    assert str(out) in done.stdout
    again = run_cli('--throttle', throttle, '--steer', steer, '--out', out, '--report', report)
    assert again.returncode == 2 and 'exists' in again.stderr


def test_the_script_reports_a_rejection_in_the_report_and_writes_no_file(tmp_path, truth):
    throttle = throttle_run(tmp_path, truth, abort_after_step=5)
    steer = steer_run(tmp_path, truth)
    out = tmp_path / 'actuator_calibration.yaml'
    report = tmp_path / 'report.json'
    done = run_cli('--throttle', throttle, '--steer', steer, '--out', out, '--report', report)
    assert done.returncode == 1
    assert not out.exists()
    rejected = json.loads(report.read_text())
    assert rejected['status'] == 'rejected' and rejected['code'] == 'run_not_completed'
    assert 'REJECTED' in done.stderr


def test_the_script_checks_its_arguments(tmp_path):
    assert run_cli().returncode == 2
    assert run_cli('--throttle', tmp_path / 'missing.jsonl', '--steer', tmp_path / 'm2.jsonl',
                   '--out', tmp_path / 'o.yaml', '--report', tmp_path / 'r.json').returncode in (1, 2)
    assert run_cli('--help').returncode == 0


# ------------------------------------------------------------------ operator-paced recordings

def _flat(samples):
    return [value for pair in samples for value in pair]


def test_a_paced_recording_with_long_pauses_fits_the_same_as_a_fixed_one(tmp_path, truth):
    fixed = tmp_path / 'fixed'
    paced = tmp_path / 'paced'
    fixed.mkdir()
    paced.mkdir()
    steps = synth.throttle_steps(0.15, 0.45, 0.05)
    a = make(fixed, 'throttle.jsonl', truth, mode='throttle', steps=steps)
    b = make(paced, 'throttle.jsonl', truth, mode='throttle', steps=steps, pause_s=9.0)
    assert '"phase": "pause"' in b.read_text() and '"pause_start"' in b.read_text()
    first = actuator_fit.fit_throttle(actuator_fit.read_recording(a))
    second = actuator_fit.fit_throttle(actuator_fit.read_recording(b))
    assert _flat(second['samples']) == pytest.approx(_flat(first['samples']), abs=0.006)
    sa = make(fixed, 'steer.jsonl', truth, mode='steer', steps=synth.steer_steps(9), hold_s=4.0)
    sb = make(paced, 'steer.jsonl', truth, mode='steer', steps=synth.steer_steps(9), hold_s=4.0,
              pause_s=7.0)
    assert _flat(actuator_fit.fit_steering(actuator_fit.read_recording(sb))['samples']) == \
        pytest.approx(_flat(actuator_fit.fit_steering(actuator_fit.read_recording(sa))['samples']),
                      abs=0.006)


def test_a_paced_pair_builds_a_calibration_and_pause_commands_are_not_fitted(tmp_path, truth):
    throttle = make(tmp_path, 'throttle.jsonl', truth, mode='throttle',
                    steps=synth.throttle_steps(0.15, 0.45, 0.025), pause_s=5.0)
    steer = make(tmp_path, 'steer.jsonl', truth, mode='steer', steps=synth.steer_steps(9),
                 hold_s=4.0, pause_s=5.0)
    result = actuator_fit.fit(actuator_fit.read_recording(throttle), actuator_fit.read_recording(steer))
    assert result.report['status'] == 'ok'
    assert yaml.safe_load(result.yaml_text)['version'] == 1


def test_a_changed_command_inside_a_step_is_still_rejected_in_a_paced_run(tmp_path, truth):
    path = make(tmp_path, 'throttle.jsonl', truth, mode='throttle',
                steps=synth.throttle_steps(0.15, 0.45, 0.05), pause_s=5.0)
    lines = path.read_text().splitlines()
    for index, line in enumerate(lines):
        record = json.loads(line)
        if record['type'] == 'cmd' and record['phase'] == 'step' and record['step'] == 2:
            record['throttle'] += 0.05
            lines[index] = json.dumps(record)
            break
    path.write_text('\n'.join(lines) + '\n')
    with pytest.raises(FitError) as error:
        actuator_fit.fit_throttle(actuator_fit.read_recording(path))
    assert error.value.code == 'command_changed'
