from types import SimpleNamespace

import pytest
from route_fixtures import REAL_ROUTES, SIGNAL_TWICE, route_snapshot, setup_routes

from uamc_bringup import scorer_core as core
from uamc_bringup import signal_events  # registers the event


def truth(t, y):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int((t % 1) * 1e9))),
        pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=y),
                             orientation=SimpleNamespace(x=0.0, y=0.0, z=0.7071067811865475,
                                                         w=0.7071067811865476)))


def recording(samples):
    return SimpleNamespace(
        settings={'profile': {'footprint_front': 0.3, 'footprint_rear': 0.1,
                              'footprint_half_width': 0.1, 'max_speed': 0.2,
                              'max_steering': 0.4, 'wheelbase': 0.23},
                  'limits': {'stop_target_m': 0.22}},
        scene={'index': {'stop_lines': {'line': {'x': 0.0, 'y': 1.0, 'yaw': 1.5707963267948966}}}},
        messages=lambda name: samples if name == '/sim/truth' else [])


def test_signal_hold_uses_front_footprint_and_fails_crossing_the_line():
    event = {'id': 'line', 'kind': 'signal_junction', 'hold_start_s': 1.0,
             'hold_end_s': 2.0, 'max_truth_gap_s': 0.6, 'position_uncertainty_m': 0.01}
    held = recording([truth(1.0, 0.5), truth(1.5, 0.5), truth(2.0, 0.5)])
    assert core.evaluate_events([event], held).verdict()['pass']
    crossed = recording([truth(1.0, 0.5), truth(1.5, 0.75), truth(2.0, 0.75)])
    assert not core.evaluate_events([event], crossed).verdict()['pass']


def test_a_hold_far_short_of_the_line_fails():
    event = {'id': 'line', 'kind': 'signal_junction', 'hold_start_s': 1.0,
             'hold_end_s': 2.0, 'max_truth_gap_s': 0.6, 'position_uncertainty_m': 0.01}
    # Front clearance 1.0 m: a startup wait, not a hold at the line (limit 0.72 m).
    far = recording([truth(1.0, -0.3), truth(1.5, -0.3), truth(2.0, -0.3)])
    assert not core.evaluate_events([event], far).verdict()['pass']
    near = recording([truth(1.0, 0.2), truth(1.5, 0.2), truth(2.0, 0.2)])
    assert core.evaluate_events([event], near).verdict()['pass']


def test_green_case_requires_truth_footprint_to_cross_the_line():
    event = {'id': 'line', 'kind': 'signal_junction', 'cross_required': True}
    assert core.evaluate_events([event], recording([truth(1.0, 0.5), truth(2.0, 0.9)])).verdict()['pass']
    assert not core.evaluate_events([event], recording([truth(1.0, 0.5), truth(2.0, 0.6)])).verdict()['pass']


def test_stale_case_requires_an_earlier_signal_and_a_fresh_clear_zone():
    def observation(t, **items):
        return SimpleNamespace(header=header(t), meta=SimpleNamespace(valid=True), **items)
    def header(t):
        return SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int((t % 1) * 1e9)))
    signal = SimpleNamespace(signal_id='head', movement_id='straight', state=3, confidence=1.0)
    zone = SimpleNamespace(zone_id='exit', occupancy=1, coverage=1.0, confidence=1.0)
    signals = [observation(1.0, signals=[signal])]
    zones = [observation(3.0, zones=[zone])]
    fake = SimpleNamespace(messages=lambda name: signals if name == '/perception/signals' else zones)
    event = {'id': 'line', 'signal_id': 'head', 'movement_id': 'straight', 'exit_zone_id': 'exit',
             'case': 'stale', 'hold_start_s': 3.0, 'sensor_timeout_s': 0.35}
    ledger = core.Ledger()
    signal_events.signal_observation_checks(event, fake, ledger)
    assert ledger.verdict()['pass']
    signals.append(observation(3.0, signals=[signal]))
    ledger = core.Ledger()
    signal_events.signal_observation_checks(event, fake, ledger)
    assert not ledger.verdict()['pass']


def test_entry_is_after_hold_and_permanent_hold_never_crosses():
    assert not signal_events.valid_crossing('red_green', 2.5, 3.0)
    assert signal_events.valid_crossing('red_green', 3.5, 3.0)
    assert not signal_events.valid_crossing('red', 2.5, 3.0)
    assert signal_events.valid_crossing('red', None, 3.0)
    assert signal_events.valid_crossing('green', 2.5, None)
    assert not signal_events.valid_crossing('green', None, None)


def test_entry_requires_green_and_clear_at_crossing_not_a_later_green():
    def observation(t, **items):
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=t, nanosec=0)),
                               meta=SimpleNamespace(valid=True), **items)
    light = SimpleNamespace(signal_id='head', movement_id='straight', state=1, confidence=1.0)
    green = SimpleNamespace(signal_id='head', movement_id='straight', state=3, confidence=1.0)
    zone = SimpleNamespace(zone_id='exit', occupancy=1, coverage=1.0, confidence=1.0)
    messages = {'/perception/signals': [observation(2, signals=[light]), observation(4, signals=[green])],
                '/perception/zones': [observation(2, zones=[zone])]}
    fake = SimpleNamespace(messages=lambda name: messages[name])
    event = {'id': 'entry', 'signal_id': 'head', 'movement_id': 'straight', 'exit_zone_id': 'exit',
             'case': 'green', 'hold_start_s': 2.0, 'sensor_timeout_s': 0.35}
    ledger = core.Ledger()
    signal_events.signal_observation_checks(event, fake, ledger)
    assert not ledger.verdict()['pass']


def test_a_hold_short_of_the_crosswalk_before_the_line_is_judged_at_that_crosswalk():
    # The line at y = 1.0, its crosswalk's near edge 0.39 m before it (y = 0.61). Held with the front
    # 0.31 m short of the crosswalk: 0.70 m from the line, still a hold at the stop point.
    event = {'id': 'line', 'kind': 'signal_junction', 'hold_start_s': 1.0, 'hold_end_s': 2.0,
             'max_truth_gap_s': 0.6, 'position_uncertainty_m': 0.01,
             'hold_line_pose': {'x': 0.0, 'y': 0.61, 'yaw': 1.5707963267948966}}
    short = recording([truth(1.0, 0.0), truth(1.5, 0.0), truth(2.0, 0.0)])
    assert core.evaluate_events([event], short).verdict()['pass']
    # Standing on the crosswalk is not before the stop point, though it is before the line.
    on = recording([truth(1.0, 0.4), truth(1.5, 0.4), truth(2.0, 0.4)])
    checks = core.evaluate_events([event], on).verdict()['events']['line']['checks']
    assert not checks['front_stays_before_line']


def test_hold_clearance_limit_is_the_recorded_stop_distance_and_margin():
    rec = recording([])
    # Today's limit: the 0.52 m stop distance (front 0.30 m plus stop target 0.22 m), the 0.15 m route
    # margin and the 0.05 m stopping tolerance.
    assert signal_events.hold_clearance_limit(rec.settings) == 0.52 + 0.15 + 0.05
    rec.settings['route_rules'] = {'route_margin_m': 0.25}
    assert signal_events.hold_clearance_limit(rec.settings) == pytest.approx(0.82)


def test_the_real_routes_are_the_task_setup_routes():
    assert {(s, tuple(v), t) for s, v, t in REAL_ROUTES.values()} == setup_routes()


def test_route_binding_refuses_a_route_that_passes_the_signal_twice():
    with pytest.raises(ValueError, match=r'tl_junction.*2 times'):
        signal_events.route_binding(route_snapshot(SIGNAL_TWICE, 0.25))


@pytest.mark.parametrize('name', sorted(REAL_ROUTES))
def test_route_binding_is_unchanged_on_every_real_route(name):
    snapshot = route_snapshot(REAL_ROUTES[name])
    if name in ('signal_junction', 'intermediate'):
        assert signal_events.route_binding(snapshot) == (
            'sl_junction_south', 'tl_junction', 'tl_junction_to_56', 'z_junction_north_exit')
    else:
        with pytest.raises(ValueError, match='Expected one signal route binding, found 0'):
            signal_events.route_binding(snapshot)


def test_route_bindings_bind_each_pass_of_a_two_pass_route():
    found = signal_events.route_bindings(route_snapshot(SIGNAL_TWICE, 0.25))
    assert [b['key'] for b in found] == ['sl_junction_south', 'sl_junction_south@2']
    assert [b['visit'] for b in found] == [1, 2]
    assert [b['movement_id'] for b in found] == ['tl_junction_to_56'] * 2
    assert found[0]['s'] == pytest.approx(1.41, abs=0.01)
    assert found[1]['s'] == pytest.approx(25.81, abs=0.01)


@pytest.mark.parametrize('name', sorted(REAL_ROUTES))
def test_route_bindings_on_every_real_route_are_one_visit_as_before(name):
    snapshot = route_snapshot(REAL_ROUTES[name])
    if name in ('signal_junction', 'intermediate'):
        (only,) = signal_events.route_bindings(snapshot)
        assert (only['line_id'], only['signal_id'], only['movement_id'], only['exit_zone_id']) == \
            signal_events.route_binding(snapshot)
        assert (only['key'], only['visit']) == ('sl_junction_south', 1)
    else:
        with pytest.raises(ValueError, match='Expected one signal route binding, found 0'):
            signal_events.route_bindings(snapshot)


def test_a_later_visit_is_judged_only_in_its_own_window():
    # The car crossed the line (y 1) once, at t 2, and the recording ends: visit 2's window
    # [3, 5] holds no truth, so the missing second pass fails.
    crossed = recording([truth(1.0, 0.5), truth(2.0, 0.9)])
    later = {'id': 'line@2', 'feature_id': 'line', 'kind': 'signal_junction', 'cross_required': True,
             'start_s': 3.0, 'result_s': 5.0}
    verdict = core.evaluate_events([later], crossed).verdict()
    assert verdict['events']['line@2']['checks']['front_crossed'] is False
    first = {'id': 'line', 'kind': 'signal_junction', 'cross_required': True}
    assert core.evaluate_events([first], crossed).verdict()['events']['line']['checks']['front_crossed']
