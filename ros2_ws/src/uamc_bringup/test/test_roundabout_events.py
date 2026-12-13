import copy
from types import SimpleNamespace

import pytest
from route_fixtures import REAL_ROUTES, RING_TWICE, route_snapshot, VIA_342

from uamc_bringup import roundabout_events as events
from uamc_bringup import scorer_core as core


def header(t):
    return SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int(round((t % 1) * 1e9))))


def zones(t, occupancy, coverage=1.0, valid=True):
    return SimpleNamespace(header=header(t), meta=SimpleNamespace(valid=valid), zones=[
        SimpleNamespace(zone_id='ring', occupancy=occupancy, coverage=coverage, confidence=1.0)])


def edge(t, edge_id):
    return SimpleNamespace(header=header(t), edge_id=edge_id)


def test_the_exit_is_the_last_edge_and_no_other_exit_is_visited():
    messages = [edge(1, '1374'), edge(2, '1372'), edge(3, '1372'), edge(4, '1439')]
    assert events.visited_edges(messages, 0, 10) == ['1374', '1372', '1439']
    assert events.visited_edges(messages, 2.5, 10) == ['1372', '1439']


def test_moving_until_fails_on_a_standstill_after_starting_but_not_before():
    def truth(speeds, dt=0.1):
        x, t, out = 0.0, 0.0, []
        for speed in [0.0, *speeds]:
            out.append((t, x, 0.0, 0.0))
            x += speed * dt
            t += dt
        return out
    assert events.moving_until(truth([0.0, 0.0, 0.1, 0.15, 0.15, 0.15, 0.15]), 0.0, 0.8, 0.015)
    assert not events.moving_until(truth([0.1, 0.15, 0.0, 0.0, 0.0, 0.15, 0.15]), 0.0, 0.9, 0.015)
    assert not events.moving_until(truth([0.0] * 6), 0.0, 0.5, 0.015)


def test_ring_observation_needs_a_fresh_valid_single_row():
    fake = SimpleNamespace(messages=lambda name: [zones(1.0, 2), zones(3.0, 1)])
    assert events.ring_observation(fake, 'ring', 1.2, 0.35) == (2, 1.0)
    assert events.ring_observation(fake, 'ring', 2.0, 0.35) is None
    assert events.ring_observation(fake, 'ring', 3.1, 0.35) == (1, 1.0)
    assert events.ring_observation(fake, 'ring', 0.5, 0.35) is None
    assert events.ring_observation(SimpleNamespace(messages=lambda name: [zones(1.0, 1, valid=False)]),
                                   'ring', 1.1, 0.35) is None


def test_cleared_after_ignores_partial_and_earlier_observations():
    fake = SimpleNamespace(messages=lambda name: [zones(1.0, 1), zones(2.0, 2), zones(3.0, 1, 0.5), zones(4.0, 1)])
    assert events.cleared_after(fake, 'ring', 1.5) == 4.0
    assert events.cleared_after(fake, 'ring', 4.0) is None


def line_recording(truth_messages, zone_messages, edge_messages):
    def messages(name):
        return {'/sim/truth': truth_messages, '/perception/zones': zone_messages,
                '/sim/route_truth': edge_messages}.get(name, [])
    return SimpleNamespace(
        settings={'profile': {'footprint_front': 0.3, 'footprint_rear': 0.1, 'footprint_half_width': 0.1,
                              'max_speed': 0.2, 'max_steering': 0.4, 'wheelbase': 0.23},
                  'limits': {'stop_target_m': 0.22}},
        scene={'index': {'stop_lines': {'line': {'x': 0.0, 'y': 1.0, 'yaw': 1.5707963267948966}}}},
        messages=messages)


def pose(t, y):
    return SimpleNamespace(
        header=header(t), pose=SimpleNamespace(
            position=SimpleNamespace(x=0.0, y=y),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.7071067811865475, w=0.7071067811865476)))


def event(**changes):
    base = {'id': 'line', 'kind': 'roundabout', 'case': 'empty', 'ring_zone_id': 'ring',
            'sensor_timeout_s': 0.35, 'max_truth_gap_s': 0.6, 'position_uncertainty_m': 0.01,
            'cross_required': True, 'crossed_s': 2.0, 'start_s': 0.0, 'result_s': 4.0,
            'standstill_speed_mps': 0.015, 'exit_edge': 1439, 'other_exit_edges': [1430, 1400]}
    base.update(changes)
    return base


def test_an_empty_ring_entered_moving_and_left_on_the_assigned_exit_passes():
    truth = [pose(t / 2, 0.5 * (t / 2) ** 1.0) for t in range(0, 9)]
    recording = line_recording(truth, [zones(1.9, 1)], [edge(0.5, '1374'), edge(3.9, '1439')])
    ledger = core.evaluate_events([event()], recording)
    assert ledger.verdict()['pass'], ledger.verdict()


def test_a_route_that_drives_on_past_the_assigned_exit_still_left_on_it():
    # T12: the Intermediate route goes on after the ring exit; the exit taken is the first one met.
    truth = [pose(t / 2, 0.5 * (t / 2) ** 1.0) for t in range(0, 9)]
    on = line_recording(truth, [zones(1.9, 1)], [edge(0.5, '1374'), edge(3.0, '1439'), edge(3.5, '1500'),
                                                 edge(3.9, '1501')])
    assert core.evaluate_events([event()], on).verdict()['pass']
    wrong = line_recording(truth, [zones(1.9, 1)], [edge(0.5, '1374'), edge(3.0, '1430'), edge(3.5, '1439')])
    assert not core.evaluate_events([event()], wrong).verdict()['pass']


def test_the_wrong_exit_or_a_stop_before_the_entry_fails():
    truth = [pose(t / 2, 0.5 * (t / 2)) for t in range(0, 9)]
    wrong = line_recording(truth, [zones(1.9, 1)], [edge(0.5, '1374'), edge(3.9, '1430')])
    assert not core.evaluate_events([event()], wrong).verdict()['pass']
    stopped = [pose(0.0, 0.0), pose(0.5, 0.2), pose(1.0, 0.4), pose(1.5, 0.4), pose(1.8, 0.4),
               pose(2.1, 0.6), pose(2.5, 1.2), pose(3.0, 1.6), pose(4.0, 2.0)]
    held = line_recording(stopped, [zones(1.9, 1)], [edge(0.5, '1374'), edge(3.9, '1439')])
    assert not core.evaluate_events([event(crossed_s=2.5)], held).verdict()['pass']


def test_wait_needs_an_occupied_hold_and_an_entry_only_after_the_ring_cleared():
    truth = [pose(0.0, 0.2), pose(0.5, 0.5), pose(1.0, 0.5), pose(1.5, 0.5), pose(2.0, 0.5),
             pose(2.5, 0.6), pose(3.0, 1.1), pose(4.0, 1.9)]
    wait = dict(case='wait', hold_start_s=0.6, hold_end_s=1.6, crossed_s=3.0)
    observed = [zones(0.5, 2), zones(1.0, 2), zones(2.4, 1), zones(2.9, 1)]
    edges = [edge(0.5, '1374'), edge(3.9, '1439')]
    good = line_recording(truth, observed, edges)
    ledger = core.evaluate_events([event(**wait)], good)
    assert ledger.verdict()['pass'], ledger.verdict()
    early = line_recording(truth, [zones(0.5, 2), zones(1.0, 2), zones(3.5, 1)], edges)
    assert not core.evaluate_events([event(**wait)], early).verdict()['pass']


def test_route_entry_refuses_a_route_that_enters_the_roundabout_twice():
    with pytest.raises(ValueError, match=r'rb1.*2 times'):
        events.route_entry(route_snapshot(RING_TWICE, 0.25))


@pytest.mark.parametrize('name', sorted(REAL_ROUTES))
def test_route_entry_is_unchanged_on_every_real_route(name):
    snapshot = route_snapshot(REAL_ROUTES[name])
    if name.startswith('roundabout') or name == 'intermediate':
        roundabout, entry, line = events.route_entry(snapshot)
        assert (roundabout['id'], entry['id'], line) == ('rb1', 'rb1_entry_318', 'sl_ring_318')
    else:
        with pytest.raises(ValueError, match='Expected one roundabout entry on the route, found 0'):
            events.route_entry(snapshot)


def test_route_entries_bind_each_entry_pass_with_its_own_exit():
    found = events.route_entries(route_snapshot(RING_TWICE, 0.25))
    assert [e['key'] for e in found] == ['sl_ring_318', 'sl_ring_318@2']
    assert [e['exit_edge'] for e in found] == [1361, 1439]
    assert [e['zone_id'] for e in found] == ['z_rb1_ring'] * 2
    assert found[1]['s'] == pytest.approx(25.67, abs=0.01)


@pytest.mark.parametrize('name', sorted(REAL_ROUTES))
def test_route_entries_on_every_real_route_are_one_visit_as_before(name):
    snapshot = route_snapshot(REAL_ROUTES[name])
    if name.startswith('roundabout') or name == 'intermediate':
        (only,) = events.route_entries(snapshot)
        roundabout, entry, line = events.route_entry(snapshot)
        assert (only['roundabout']['id'], only['entry']['id'], only['line_id'], only['visit']) == \
            (roundabout['id'], entry['id'], line, 1)
        assert only['exit_edge'] == {'roundabout_405': 1439, 'roundabout_397': 1430,
                                     'roundabout_367': 1400, 'intermediate': 1361}[name]
    else:
        with pytest.raises(ValueError, match='Expected one roundabout entry on the route, found 0'):
            events.route_entries(snapshot)


def test_a_later_visit_on_the_wrong_exit_fails_and_the_first_still_passes():
    truth = [pose(t / 2, 0.25 * (t / 2)) for t in range(0, 41)]
    edges = [edge(0.5, '1374'), edge(3.9, '1361'), edge(10.5, '1374'), edge(13.9, '1361')]
    recording = line_recording(truth, [zones(1.9, 1), zones(11.9, 1)], edges)
    first = event(id='line', feature_id='line', crossed_s=2.0, start_s=0.0, result_s=10.0,
                  exit_edge=1361, other_exit_edges=[1439, 1430, 1400])
    second = event(id='line@2', feature_id='line', crossed_s=12.0, start_s=10.0, result_s=20.0,
                   exit_edge=1439, other_exit_edges=[1361, 1430, 1400])
    verdict = core.evaluate_events([first, second], recording).verdict()['events']
    assert verdict['line']['checks']['left_on_assigned_exit'] is True
    assert verdict['line@2']['checks']['left_on_assigned_exit'] is False


def with_entry_zones(snapshot, zones):
    changed = copy.deepcopy(snapshot)
    for entry in changed['roundabouts'][0]['entries']:
        if entry['id'] in zones:
            entry['zone'] = zones[entry['id']]
        else:
            entry.pop('zone', None)
    return changed


def test_an_entry_zone_is_used_when_the_roundabout_names_one():
    snapshot = with_entry_zones(route_snapshot(REAL_ROUTES['roundabout_405']), {'rb1_entry_318': 'z_other'})
    assert events.route_entries(snapshot)[0]['zone_id'] == 'z_other'


def test_an_older_recording_without_entry_zones_uses_the_ring_zone():
    snapshot = with_entry_zones(route_snapshot(REAL_ROUTES['roundabout_405']), {})
    assert events.route_entries(snapshot)[0]['zone_id'] == 'z_rb1_ring'


def test_an_entry_without_a_zone_beside_one_that_has_one_is_refused():
    with pytest.raises(ValueError, match='rb1_entry_342'):
        events.route_entries(route_snapshot(VIA_342))
