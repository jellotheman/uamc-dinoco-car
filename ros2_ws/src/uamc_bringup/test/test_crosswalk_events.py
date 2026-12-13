"""The route crosswalk evaluator (T12) on small synthetic recordings: a car driving north (+y)
toward a crosswalk whose near edge is at y = 1.0."""
from types import SimpleNamespace

from uamc_bringup import crosswalk_events as events
from uamc_bringup import scorer_core as core


def header(t):
    return SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int(round((t % 1) * 1e9))))


def pose(t, y):
    return SimpleNamespace(header=header(t), pose=SimpleNamespace(
        position=SimpleNamespace(x=0.0, y=y),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.7071067811865475, w=0.7071067811865476)))


def zones(t, occupancy, coverage=1.0):
    return SimpleNamespace(header=header(t), meta=SimpleNamespace(valid=True), zones=[
        SimpleNamespace(zone_id='z_cw', occupancy=occupancy, coverage=coverage, confidence=1.0)])


def recording(truth, observed, observer=None):
    def messages(name):
        return {'/sim/truth': truth, '/perception/zones': observed}.get(name, [])
    return SimpleNamespace(
        settings={'profile': {'footprint_front': 0.3, 'footprint_rear': 0.1, 'footprint_half_width': 0.1,
                              'max_speed': 0.2, 'max_steering': 0.4, 'wheelbase': 0.23},
                  'truth_observer': {'parameters': observer or {}}},
        scene={'index': {'crosswalks': {'cw': {'x': 0.0, 'y': 1.175, 'yaw': 1.5707963267948966,
                                               'length_m': 0.35, 'width_m': 0.35}}},
               'snapshot': {'zones': [{'id': 'z_cw', 'polygon': [[0.175, 1.0], [0.175, 1.35],
                                                                 [-0.175, 1.35], [-0.175, 1.0]]}]}},
        messages=messages)


def event(**changes):
    base = {'id': 'cw', 'kind': 'route_crosswalk', 'zone_id': 'z_cw', 'start_s': 0.0, 'result_s': 6.0,
            'standstill_speed_mps': 0.015, 'sensor_timeout_s': 0.35, 'release_window_s': 9.4,
            'max_truth_gap_s': 0.6, 'position_uncertainty_m': 0.01}
    base.update(changes)
    return base


def drive(points):
    return [pose(t, y) for t, y in points]


def test_a_clear_crosswalk_crossed_without_stopping_passes():
    truth = drive([(t / 4, 0.25 * t / 4 * 2) for t in range(0, 25)])  # 0.5 m/s, front past 1.0 at 1.4 s
    ledger = core.evaluate_events([event()], recording(truth, [zones(0.5, 1), zones(1.0, 1)]))
    assert ledger.verdict()['pass'], ledger.verdict()


def test_a_crossing_seen_occupied_and_left_holds_the_car_outside_then_lets_it_cross():
    # Someone is on the crossing until 2.0 s; the car holds with its front 0.3 m short, then goes.
    truth = drive([(0.0, 0.0), (0.3, 0.3), (0.5, 0.4), (1.0, 0.4), (1.5, 0.4), (2.0, 0.4), (2.2, 0.4),
                   (2.5, 0.6), (3.0, 1.0), (3.5, 1.4), (4.0, 1.8)])
    observed = [zones(0.4, 2), zones(1.0, 2), zones(2.1, 1), zones(2.4, 1)]
    held = event(hold_start_s=0.6, hold_end_s=1.6)
    occupied = {'occupied_until_zones': ['z_cw'], 'occupied_until_s': 2.0}
    ledger = core.evaluate_events([held], recording(truth, observed, occupied))
    assert ledger.verdict()['pass'], ledger.verdict()


def test_entering_an_occupied_crossing_fails():
    truth = drive([(t / 4, 0.25 * t / 4 * 2) for t in range(0, 25)])
    occupied = {'occupied_until_zones': ['z_cw'], 'occupied_until_s': 4.0}
    verdict = core.evaluate_events([event()], recording(truth, [zones(0.5, 1)], occupied)).verdict()
    checks = verdict['events']['cw']['checks']
    assert not checks['outside_while_occupied'] and not checks['entered_after_crossing_cleared']


def test_stopping_for_a_clear_crossing_or_going_on_an_unseen_one_fails():
    stopped = drive([(0.0, 0.0), (0.5, 0.3), (1.0, 0.4), (1.5, 0.4), (2.0, 0.4), (2.5, 0.8), (3.0, 1.2),
                     (3.5, 1.6)])
    assert not core.evaluate_events([event()], recording(stopped, [zones(0.5, 1)])).verdict()['pass']
    truth = drive([(t / 4, 0.25 * t / 4 * 2) for t in range(0, 25)])
    partial = [zones(0.5, 1, coverage=0.6)]
    assert not core.evaluate_events([event()], recording(truth, partial)).verdict()['pass']


def test_a_clear_view_older_than_the_timeout_plus_the_window_time_does_not_count():
    # Clear last seen at 0.5 s, entry at 1.4 s: 0.9 s old. Allowed 0.35 s plus the window time.
    truth = drive([(t / 4, 0.25 * t / 4 * 2) for t in range(0, 25)])
    observed = [zones(0.5, 1)]
    assert core.evaluate_events([event(release_window_s=0.9)], recording(truth, observed)).verdict()['pass']
    verdict = core.evaluate_events([event(release_window_s=0.2)], recording(truth, observed)).verdict()
    assert not verdict['events']['cw']['checks']['seen_clear_before_entry']


def test_occupied_until_reads_the_truth_observers_schedule():
    assert events.occupied_until({'occupied_zones': ['z']}, 'z') == float('inf')
    assert events.occupied_until({'occupied_until_zones': ['z'], 'occupied_until_s': 45.0}, 'z') == 45.0
    assert events.occupied_until({}, 'z') is None
