"""Tracker benchmark metrics on synthetic recordings with known answers.

The seam is ``compute_metrics(settings, decoded, shared)`` (decoded topic -> messages, the shape
``open_record`` returns) and ``compare_table(runs)``. Expected values are worked out by hand from
the geometry that built each recording, not recomputed the way the script does.
"""

import json
import math
from pathlib import Path
from runpy import run_path
from types import SimpleNamespace as NS

from pytest import approx, fixture, raises
from uamc_sim.practice_scene import practice_scene

PACKAGE = Path(__file__).resolve().parents[1]
STRAIGHT_SCENE = {
    'scene_revision': 'fixture', 'clear_lane_width_m': 0.35,
    'segments': [{'kind': 'straight', 'start': [0.0, 0.0, 0.0], 'end': [10.0, 0.0, 0.0],
                  'length_m': 10.0}],
}
PROFILE = {
    'profile_revision': 'fixture', 'footprint_front': 0.30, 'footprint_rear': 0.10,
    'footprint_half_width': 0.125, 'max_speed': 0.24, 'max_steering': 0.50, 'wheelbase': 0.232,
}


def header(t):
    sec = int(t)
    return NS(stamp=NS(sec=sec, nanosec=round((t - sec) * 1e9)), frame_id='')


def truth_msg(t, x, y, yaw=0.0):
    return NS(header=header(t), pose=NS(
        position=NS(x=x, y=y, z=0.0),
        orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))


def odom_msg(t, x, y, yaw=0.0):
    return NS(header=header(t), pose=NS(pose=truth_msg(t, x, y, yaw).pose))


def status(t, run_id='run', phase='driving', reason='Tracking camera lane'):
    return NS(header=header(t), run_id=run_id, phase=phase, reason=reason, outcome=0, progress_m=0.0)


def result(t, outcome=1):
    return NS(header=header(t), run_id='run', phase='completed', reason='done', outcome=outcome,
              progress_m=5.0)


def request(t, steering):
    return NS(command=NS(header=header(t), drive=NS(steering_angle=steering, speed=0.16)),
              source='lane_tracker', run_id='run')


@fixture(scope='module')
def tool():
    return run_path(str(PACKAGE / 'scripts/tracker_benchmark'))


@fixture(scope='module')
def shared():
    from uamc_bringup import scorer_core
    return scorer_core


def settings_for(scene=STRAIGHT_SCENE, tracker='rpp', odom_error='car_like'):
    return {
        'scene': scene, 'profile': PROFILE, 'session_id': 's', 'task': 'practice',
        'limits': {'standstill_dwell_s': 0.45},
        'trackers': {'lane': {'selection': tracker, 'entry': {}},
                     'bypass': {'selection': 'lane_steering', 'entry': {}}},
        'odom_error': {'selection': odom_error, 'parameters': {}},
    }


def decoded_for(truth=(), requests=(), statuses=(), results=(), odom=(), sim_odom=()):
    return {'/sim/truth': list(truth), '/drive/request': list(requests),
            '/mission/status': list(statuses), '/mission/result': list(results),
            '/odometry/filtered': list(odom), '/sim/odometry': list(sim_odom)}


def straight_run(offsets, speed=0.2, rate=50):
    """Truth along the course x axis; one sample per offset, 50 Hz from t = 0.02."""
    return [truth_msg(0.02 * (i + 1), speed * 0.02 * (i + 1), y) for i, y in enumerate(offsets)]


def test_completion_time_and_outcome_run_from_the_first_identified_status_to_the_result(tool, shared):
    statuses = [status(0.1, run_id=''), status(1.0), status(5.0), status(11.5)]
    decoded = decoded_for(truth=straight_run([0.0] * 600), statuses=statuses, results=[result(11.5)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['outcome'] == 'completed'
    assert metrics['completion_time_s'] == approx(10.5)


def test_a_run_without_a_result_has_no_outcome_or_time(tool, shared):
    decoded = decoded_for(truth=straight_run([0.0] * 600), statuses=[status(1.0)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['outcome'] is None
    assert metrics['completion_time_s'] is None


def test_cross_track_error_is_the_distance_to_the_centreline(tool, shared):
    # Half the samples 30 mm off the line, half 50 mm: RMS sqrt((0.03^2 + 0.05^2) / 2).
    offsets = [0.03] * 25 + [-0.05] * 25
    decoded = decoded_for(truth=straight_run(offsets), statuses=[status(0.02)], results=[result(1.0)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['cross_track_rms_m'] == approx(math.sqrt((0.03**2 + 0.05**2) / 2))
    assert metrics['cross_track_max_m'] == approx(0.05)


def test_cross_track_error_follows_an_arc(tool, shared):
    # A pose 30 mm outside a 1.5 m left arc is 30 mm from the centreline.
    arc = {'kind': 'arc', 'start': [0.0, 0.0, 0.0], 'end': [1.5 * math.sin(0.75), 1.5 * (1 - math.cos(0.75)), 0.75],
           'length_m': 1.125, 'radius_m': 1.5, 'turn_rad': 0.75}
    scene = {**STRAIGHT_SCENE, 'segments': [arc]}
    truth = []
    for i in range(1, 21):
        angle = 0.75 * i / 20
        radius = 1.5 + 0.03  # outside of a left turn is away from the centre at (0, 1.5)
        truth.append(truth_msg(0.02 * i, radius * math.sin(angle), 1.5 - radius * math.cos(angle), angle))
    decoded = decoded_for(truth=truth, statuses=[status(0.02)], results=[result(0.4)])
    metrics = tool['compute_metrics'](settings_for(scene), decoded, shared)
    assert metrics['cross_track_rms_m'] == approx(0.03, abs=1e-6)
    assert metrics['cross_track_max_m'] == approx(0.03, abs=1e-6)


def test_the_bypass_phase_is_left_out_of_lane_following_metrics(tool, shared):
    # 0.30 m offset between t = 0.50 and 0.70 while the mission reports "bypass".
    offsets = [0.30 if 0.50 <= 0.02 * (i + 1) <= 0.70 else 0.01 for i in range(50)]
    statuses = [status(0.02), status(0.5, phase='bypass'), status(0.6, phase='bypass'),
                status(0.7, phase='bypass'), status(0.8, phase='approach_finish')]
    decoded = decoded_for(truth=straight_run(offsets), statuses=statuses, results=[result(1.0)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['cross_track_max_m'] == approx(0.01)
    assert metrics['bypass_excluded_s'] == approx(0.2)


def bypass_statuses(reason='Tracking the observed-clear departure and return reference'):
    return [status(0.02), status(1.0, phase='bypass', reason=reason), status(1.1, phase='bypass'),
            status(1.2, phase='bypass'), status(1.3, phase='verify_lane_return'), status(1.5)]


def test_bypass_phase_steering_is_reported_apart_from_lane_following(tool, shared):
    # 10 Hz requests: lane steering is smooth (0.01 steps), the bypass window (1.0 to 1.2 s) has
    # 0.5 rad at the clamp then 0.1: rates 0 -4 over the pair inside, and the lane metrics skip it.
    steering = {0.5: 0.0, 0.6: 0.01, 0.7: 0.02, 0.8: 0.03, 0.9: 0.04, 1.0: 0.5, 1.1: 0.5, 1.2: 0.1,
                1.3: 0.05, 1.4: 0.06}
    requests = [request(t, v) for t, v in steering.items()]
    decoded = decoded_for(truth=straight_run([0.0] * 600), requests=requests,
                          statuses=bypass_statuses(), results=[result(1.5)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['bypass_entered'] is True
    assert metrics['bypass_request_ticks'] == 3
    assert metrics['bypass_saturated_ticks'] == 2
    # Rates inside the window: (0.5 - 0.5) / 0.1 = 0 and (0.1 - 0.5) / 0.1 = -4 rad/s.
    assert metrics['bypass_steering_rate_rms_rad_s'] == approx(math.sqrt(16 / 2))
    # One jerk between those two rates: (-4 - 0) / 0.1 = -40 rad/s^2.
    assert metrics['bypass_steering_jerk_rms_rad_s2'] == approx(40.0)
    # Lane metrics keep leaving the window out.
    assert metrics['saturated_ticks'] == 0
    assert metrics['steering_rate_rms_rad_s'] < 0.2
    assert metrics['bypass_completed'] is True


def test_bypass_cannot_track_ticks_count_only_inside_the_bypass_window(tool, shared):
    statuses = bypass_statuses(reason='Cannot track: odometry not trusted')
    statuses.insert(0, status(0.5, reason='Cannot track: tracker costmap not ready'))
    decoded = decoded_for(truth=straight_run([0.0] * 600), statuses=statuses, results=[result(1.5)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['bypass_cannot_track_ticks'] == 1
    assert metrics['cannot_track_ticks'] == 2


def test_a_bypass_that_ends_in_a_fault_is_not_completed(tool, shared):
    statuses = [status(0.02), status(1.0, phase='bypass'), status(1.1, phase='bypass'),
                status(1.2, phase='faulted')]
    decoded = decoded_for(truth=straight_run([0.0] * 600), statuses=statuses, results=[result(1.2, outcome=3)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['bypass_entered'] is True
    assert metrics['bypass_completed'] is False


def test_a_run_without_a_bypass_reports_no_bypass_phase_metrics(tool, shared):
    decoded = decoded_for(truth=straight_run([0.0] * 600), statuses=[status(1.0)], results=[result(1.4)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['bypass_entered'] is False
    assert metrics['bypass_completed'] is None
    assert metrics['bypass_request_ticks'] == 0
    assert metrics['bypass_steering_rate_rms_rad_s'] is None


def test_min_lane_margin_agrees_with_the_practice_scorer(tool, shared, monkeypatch):
    scene = practice_scene('qualification')
    settings = {**settings_for(scene), 'obstacle': 'in_path', 'revision': 'r',
                'limits': {'standstill_dwell_s': 0.45, 'standstill_speed_mps': 0.015,
                           'stop_near_m': 0.1, 'stop_far_m': 0.3}}
    truth = [truth_msg(0.02 * (i + 1), 0.02 * (i + 1) * 3.0, 0.04 * math.sin(i / 7)) for i in range(60)]
    decoded = decoded_for(truth=truth, statuses=[status(0.02)], results=[result(1.2)])
    benchmark = tool['compute_metrics'](settings, decoded, shared)

    scorer_decoded = {**decoded, '/drive/authorized': [], '/feedback/motion': []}
    practice = run_path(str(PACKAGE / 'scripts/score_practice'))
    monkeypatch.setitem(practice['score'].__globals__, 'open_record',
                        lambda directory: (settings, {}, scorer_decoded))
    reference, ledger = practice['score'](Path('unused'))
    assert benchmark['min_lane_margin_lower_bound_m'] == approx(reference['min_lane_margin_lower_bound_m'])
    # The Qualification run is judged as four events and the report's verdict is their conjunction.
    verdict = practice['events_result'](reference, ledger)
    assert list(verdict['events']) == ['run', 'lane_containment', 'obstacle_clearance', 'finish_stop']
    assert verdict['pass'] is reference['geometry_pass'] is ledger.passed


def test_steering_rate_and_jerk_rms_from_drive_requests(tool, shared):
    # 10 Hz steering 0, .01, .02, .04, .04 -> rates .1 .1 .2 0 rad/s, jerks 0 1 -2 rad/s^2.
    steering = [0.0, 0.01, 0.02, 0.04, 0.04]
    requests = [request(1.0 + 0.1 * i, value) for i, value in enumerate(steering)]
    decoded = decoded_for(truth=straight_run([0.0] * 600), requests=requests,
                          statuses=[status(0.9)], results=[result(1.6)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['steering_rate_rms_rad_s'] == approx(math.sqrt(0.015))
    assert metrics['steering_jerk_rms_rad_s2'] == approx(math.sqrt(5 / 3))


def test_saturated_ticks_count_requests_at_the_clamp(tool, shared):
    steering = [0.1, 0.5, -0.5, 0.4999, 0.5]
    requests = [request(1.0 + 0.1 * i, value) for i, value in enumerate(steering)]
    decoded = decoded_for(truth=straight_run([0.0] * 600), requests=requests,
                          statuses=[status(0.9)], results=[result(1.6)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['saturated_ticks'] == 3
    assert metrics['request_ticks'] == 5


def test_cannot_track_ticks_count_distinct_status_stamps_with_the_reason(tool, shared):
    statuses = [status(1.0), status(1.1, reason='Cannot track: odometry not trusted'),
                status(1.1, reason='Cannot track: odometry not trusted'),
                status(1.2, reason='Cannot track: tracker costmap not ready'), status(1.3)]
    decoded = decoded_for(truth=straight_run([0.0] * 600), statuses=statuses, results=[result(1.4)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['cannot_track_ticks'] == 2


def test_selection_comes_from_the_session_snapshot(tool, shared):
    decoded = decoded_for(truth=straight_run([0.0] * 600), statuses=[status(1.0)], results=[result(1.4)])
    metrics = tool['compute_metrics'](settings_for(tracker='rpp', odom_error='car_like'), decoded, shared)
    assert metrics['tracker'] == 'rpp'
    assert metrics['bypass_tracker'] == 'lane_steering'
    assert metrics['odom_error'] == 'car_like'
    old_session = {k: v for k, v in settings_for().items() if k not in ('trackers', 'odom_error')}
    old = tool['compute_metrics'](old_session, decoded, shared)
    assert old['tracker'] is None and old['odom_error'] is None


def test_odom_position_error_is_measured_against_truth_from_the_rebase_origin(tool, shared):
    # Truth starts at (1, 2) heading 0.5 rad at 0.2 m/s; odom starts at the identity and reads 5 %
    # short. After 10 s truth moved 2.0 m, odom 1.9 m along the same heading: 0.1 m error.
    yaw0, x0, y0 = 0.5, 1.0, 2.0
    truth, odom = [], []
    for i in range(0, 501):
        t = 0.02 * i + 0.02
        truth.append(truth_msg(t, x0 + 0.2 * (t - 0.02) * math.cos(yaw0), y0 + 0.2 * (t - 0.02) * math.sin(yaw0), yaw0))
        odom.append(odom_msg(t, 0.19 * (t - 0.02), 0.0, 0.0))
    first = NS(header=header(0.02), pose=NS(pose=truth_msg(0.02, x0, y0, yaw0).pose))
    decoded = decoded_for(truth=truth, odom=odom, sim_odom=[first],
                          statuses=[status(0.02)], results=[result(10.0)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['odom_final_position_error_m'] == approx(0.1, abs=1e-3)
    assert metrics['odom_final_heading_error_rad'] == approx(0.0, abs=1e-9)


def test_a_run_without_recorded_odometry_has_no_odom_error(tool, shared):
    decoded = decoded_for(truth=straight_run([0.0] * 600), statuses=[status(1.0)], results=[result(1.4)])
    metrics = tool['compute_metrics'](settings_for(), decoded, shared)
    assert metrics['odom_final_position_error_m'] is None


def test_truth_is_required(tool, shared):
    with raises(ValueError, match='truth'):
        tool['compute_metrics'](settings_for(), decoded_for(statuses=[status(1.0)]), shared)


def run_json(tracker, odom, suite, scenario, **values):
    base = {'tracker': tracker, 'odom_error': odom, 'suite': suite, 'scenario': scenario,
            'outcome': 'completed', 'completion_time_s': 20.0, 'cross_track_rms_m': 0.05,
            'cross_track_max_m': 0.08, 'min_lane_margin_lower_bound_m': 0.003,
            'steering_rate_rms_rad_s': 0.1, 'steering_jerk_rms_rad_s2': 1.0, 'saturated_ticks': 0,
            'cannot_track_ticks': 0, 'odom_final_position_error_m': None}
    return {**base, **values}


def test_compare_table_reports_mean_and_sample_spread_per_group(tool):
    runs = [run_json('rpp', 'none', 'qual', 'nominal', cross_track_rms_m=value)
            for value in (0.04, 0.05, 0.06)]
    table = tool['compare_table'](runs)
    row = next(line for line in table.splitlines() if line.startswith('| qual | nominal | rpp | none'))
    cells = [cell.strip() for cell in row.strip('|').split('|')]
    header_cells = [cell.strip() for cell in table.splitlines()[0].strip('|').split('|')]
    assert cells[header_cells.index('n')] == '3'
    assert cells[header_cells.index('XTE RMS (mm)')] == '50.0 ± 10.0'


def test_compare_table_groups_by_tracker_and_odometry_and_skips_missing_values(tool):
    runs = [
        run_json('lane_steering', 'none', 'basic', 'nominal'),
        run_json('rpp', 'none', 'basic', 'nominal'),
        run_json('rpp', 'car_like', 'basic', 'nominal', odom_final_position_error_m=0.012),
        run_json('rpp', 'car_like', 'basic', 'nominal', odom_final_position_error_m=0.016),
        run_json('rpp', 'car_like', 'basic', 'nominal', outcome='faulted', completion_time_s=None),
    ]
    table = tool['compare_table'](runs)
    lines = [line for line in table.splitlines() if line.startswith('| basic')]
    assert len(lines) == 3
    car_like = next(line for line in lines if 'car_like' in line)
    cells = [c.strip() for c in car_like.strip('|').split('|')]
    names = [c.strip() for c in table.splitlines()[0].strip('|').split('|')]
    assert cells[names.index('n')] == '3'
    assert cells[names.index('Completed')] == '2/3'
    assert cells[names.index('Odom end error (mm)')] == '14.0 ± 2.8'
    clean = next(line for line in lines if '| lane_steering |' in line)
    assert '| - |' in clean  # no odometry error for a run without one


def test_compare_table_keeps_bypass_tracker_arms_apart(tool):
    runs = [run_json('rpp', 'none', 'basic', 'nominal', bypass_tracker=bypass,
                     bypass_saturated_ticks=ticks)
            for bypass, ticks in (('lane_steering', 0), ('rpp', 4))]
    table = tool['compare_table'](runs)
    lines = [line for line in table.splitlines() if line.startswith('| basic')]
    assert len(lines) == 2
    names = [c.strip() for c in table.splitlines()[0].strip('|').split('|')]
    rpp = next(line for line in lines if '| rpp | none | rpp |' in line)
    assert [c.strip() for c in rpp.strip('|').split('|')][names.index('Bypass sat. ticks')] == '4.0'


def test_compare_table_marks_unrecorded_selection(tool):
    table = tool['compare_table']([run_json(None, None, 'qual', 'nominal')])
    assert '| qual | nominal | unknown | unknown |' in table
