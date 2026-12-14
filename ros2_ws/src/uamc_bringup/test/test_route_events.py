"""The route scorer events (T12) on small synthetic recordings: a stop line, the static obstruction
and the never-on-the-bus-lane check. The car drives north (+y) on a straight route along x = 0."""
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from uamc_bringup import route_events as events
from uamc_bringup import scorer_core as core

HALF_PI = math.pi / 2


def header(t):
    return SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int(round((t % 1) * 1e9))))


def pose(t, x, y, heading=HALF_PI):
    return SimpleNamespace(header=header(t), pose=SimpleNamespace(
        position=SimpleNamespace(x=x, y=y),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(heading / 2), w=math.cos(heading / 2))))


def zones(t, occupancy=1, coverage=1.0, zone_id='z_junction'):
    return SimpleNamespace(header=header(t), meta=SimpleNamespace(valid=True), zones=[
        SimpleNamespace(zone_id=zone_id, occupancy=occupancy, coverage=coverage, confidence=1.0)])


def status(t, phase):
    return SimpleNamespace(header=header(t), phase=phase)


ROUTE = [[0.0, 0.1 * i, HALF_PI, 0.1 * i] for i in range(0, 101)]


def snapshot(**extra):
    base = {'traffic_side': 'keep_left', 'nodes': [], 'edges': [], 'zones': [],
            'parking_bays': [], 'planned_route': {'path': ROUTE, 'landmarks': [{'id': 'sl', 's': [1.0]}]},
            'stop_lines': [{'id': 'sl', 'kind': 'stop', 'zone': 'z_junction'}], 'crosswalks': []}
    base.update(extra)
    return base


def recording(truth, zone_rows=(), phases=(), **snapshot_extra):
    def messages(name):
        return {'/sim/truth': truth, '/perception/zones': list(zone_rows),
                '/mission/status': list(phases)}.get(name, [])
    return SimpleNamespace(
        settings={'profile': {'footprint_front': 0.3, 'footprint_rear': 0.1, 'footprint_half_width': 0.125,
                              'wheelbase': 0.232, 'wheel_track': 0.165, 'tire_width': 0.038},
                  'scene': {'clear_lane_width_m': 0.35},
                  'limits': {'standstill_dwell_s': 0.45, 'stop_target_m': 0.22}},
        scene={'index': {'stop_lines': {'sl': {'x': 0.0, 'y': 1.0, 'yaw': HALF_PI}}},
               'snapshot': snapshot(**snapshot_extra)},
        messages=messages)


def drive(points):
    return [pose(t, x, y) for t, x, y in points]


def stop_event(**changes):
    base = {'id': 'sl', 'kind': 'route_stop_line', 'zone_id': 'z_junction', 'start_s': 0.0, 'result_s': 10.0,
            'standstill_speed_mps': 0.015}
    base.update(changes)
    return base


# A car that stands with its front 0.1 m short of the line (rear axle at y 0.6) for a second, then goes.
STOPPED = [(0.0, 0, 0.0), (1.0, 0, 0.5), (1.5, 0, 0.6)] + [(1.5 + 0.1 * k, 0, 0.6) for k in range(1, 12)] + \
    [(2.8, 0, 0.7), (3.5, 0, 1.1), (4.5, 0, 1.6)]


def test_the_car_standing_short_of_the_line_and_going_only_afterwards_passes():
    rec = recording(drive(STOPPED), [zones(2.0)])
    ledger = core.evaluate_events([stop_event()], rec)
    assert ledger.verdict()['pass'], ledger.verdict()
    assert ledger.verdict()['events']['sl']['checks']['junction_seen_clear_during_stop']


def test_driving_over_the_line_without_stopping_fails():
    through = drive([(t / 2, 0, 0.3 * t) for t in range(0, 12)])
    checks = core.evaluate_events([stop_event()], recording(through, [zones(1.0)])).verdict()['events']['sl']['checks']
    assert checks['front_crossed'] and not checks['stood_still_before_line']


def test_standing_past_the_line_fails_and_so_does_never_reaching_it():
    past = [(0.0, 0, 0.0), (1.0, 0, 0.5)] + [(1.0 + 0.1 * k, 0, 0.9) for k in range(1, 12)] + [(3.0, 0, 1.5)]
    checks = core.evaluate_events([stop_event()], recording(drive(past), [zones(2.0)])).verdict()['events']['sl']['checks']
    assert not checks['stood_still_before_line'] or not checks['front_short_of_line_at_stop']
    short = drive([(t / 2, 0, 0.1 * t) for t in range(0, 5)])
    assert not core.evaluate_events([stop_event()], recording(short, [zones(1.0)])).verdict()['pass']


def test_a_junction_never_seen_clear_while_standing_fails():
    verdict = core.evaluate_events([stop_event()], recording(drive(STOPPED), [zones(2.0, occupancy=2)])).verdict()
    assert not verdict['events']['sl']['checks']['junction_seen_clear_during_stop']


def test_stop_events_exist_for_every_stop_line_on_the_route_and_only_for_those():
    rec = recording([])
    rec.scene['snapshot']['stop_lines'] += [{'id': 'yield_line', 'kind': 'yield', 'zone': 'z_ring'},
                                            {'id': 'off_route', 'kind': 'stop', 'zone': 'z_x'}]
    rec.scene['snapshot']['planned_route']['landmarks'] += [{'id': 'yield_line', 's': [2.0]}]
    # The line a crosswalk holds the car short of: the hold line is looked up by the crosswalk module.
    found = events.stop_line_events(rec, {'start_s': 0.0, 'result_s': 9.0})
    assert [event['id'] for event in found] == ['sl']
    assert found[0]['kind'] == 'route_stop_line' and found[0]['zone_id'] == 'z_junction'
    assert found[0]['result_s'] == 9.0


def test_a_stop_line_is_judged_only_while_the_car_is_near_it_along_the_route():
    # The line at 5 m along the route: judged from 2 m before it (y 3, t 6) to 1 m past it (y 6, t 12).
    rec = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 21)]))
    rec.scene['snapshot']['planned_route']['landmarks'] = [{'id': 'sl', 's': [5.0]}]
    found = events.stop_line_events(rec, {'start_s': 0.0, 'result_s': 20.0})
    assert (found[0]['start_s'], found[0]['result_s']) == (6, 12)
    # The run's own window still bounds it.
    found = events.stop_line_events(rec, {'start_s': 7.0, 'result_s': 10.0})
    assert (found[0]['start_s'], found[0]['result_s']) == (7.0, 10.0)


# --- The bus lane -------------------------------------------------------------------------------

BUS_ZONE = {'id': 'z_bus', 'kind': 'bus_lane', 'polygon': [[0.3, 2.0], [1.0, 2.0], [1.0, 3.0], [0.3, 3.0]],
            'edges': [], 'rules': [{'type': 'lane_use', 'params': {'allowed': 'bus_only'}}]}


def bus_ledger(truth, zones_=(BUS_ZONE,)):
    ledger = core.Ledger()
    events.bus_lane_check(recording(truth, zones=list(zones_)), ledger, 0.0, 10.0)
    return ledger.verdict()


def test_a_run_that_stays_off_the_bus_lane_passes():
    truth = drive([(t / 2, 0, 0.5 * t) for t in range(0, 12)])  # footprint to x 0.125, lane from 0.3
    verdict = bus_ledger(truth)
    assert verdict['pass'], verdict


def test_any_part_of_the_footprint_on_the_bus_lane_fails_the_run():
    truth = drive([(t / 2, 0.2 if 3 <= t <= 6 else 0.0, 0.5 * t) for t in range(0, 12)])  # edge at x 0.325
    assert not bus_ledger(truth)['pass']


def test_only_the_painted_polygon_of_a_bus_lane_counts_not_the_zones_edges():
    # The planner blocks the zone's edge, but a car on that edge's strip off the painted band is not on the lane.
    nodes = [{'id': 'a', 'x': 0.5, 'y': 1.0}, {'id': 'b', 'x': 0.5, 'y': 3.0}]
    extra = {'nodes': nodes, 'edges': [{'id': 7, 'from': 'a', 'to': 'b'}]}
    with_polygon = {**BUS_ZONE, 'edges': [7]}
    rec = recording(drive([(0.0, 0.0, 0.0), (1.0, 0.0, 1.0)]), zones=[with_polygon], **extra)
    assert len(events.bus_lane_polygons(rec.scene['snapshot'])) == 1
    ledger = core.Ledger()
    events.bus_lane_check(rec, ledger, 0.0, 10.0)
    assert ledger.verdict()['pass']


def test_a_bus_lane_zone_without_a_painted_polygon_fails_the_check():
    # Nothing to check the run against is not a pass: the course data is missing the lane.
    edge_only = {**BUS_ZONE, 'polygon': [], 'edges': []}
    assert not bus_ledger(drive([(0.0, 0.0, 0.0), (1.0, 0.0, 1.0)]), zones_=(edge_only,))['pass']


def test_standstill_runs_measure_a_half_second_stop_in_full():
    # Truth every 30 ms; still from 1.0 s to 1.5 s (0.5 s), moving before and after at 0.1 m/s.
    truth, y = [], 0.0
    for k in range(0, 100):
        t = k * 0.03
        if not 1.0 <= t <= 1.5:
            y += 0.1 * 0.03
        truth.append((t, 0.0, y, 0.0))
    runs = events.standstill_runs(truth, 0.015)
    assert len(runs) == 1
    first, last = runs[0]
    assert truth[last][0] - truth[first][0] >= 0.45
    assert truth[last][0] - truth[first][0] <= 0.62


def test_standstill_runs_measure_a_gradual_stop_by_its_true_standstill():
    # Truth every 20 ms (the sim's rate): braking from 0.12 m/s to rest by 1.0 s, still to 1.5 s, then
    # pulling away at 0.5 m/s^2. Only the time the speed is at or below 0.015 m/s counts.
    truth, y, speed = [], 0.0, 0.12
    for k in range(0, 150):
        t = k * 0.02
        speed = max(0.0, 0.12 - 0.6 * (t - 0.8)) if t < 1.5 else 0.5 * (t - 1.5)
        speed = 0.12 if t < 0.8 else speed
        truth.append((t, 0.0, y, 0.0))
        y += speed * 0.02
    runs = events.standstill_runs(truth, 0.015)
    assert len(runs) == 1
    first, last = runs[0]
    assert 0.5 <= truth[last][0] - truth[first][0] <= 0.62


def test_a_course_without_a_bus_lane_passes_the_check_given_truth():
    assert bus_ledger(drive([(0.0, 0, 0.0), (1.0, 0, 1.0)]), zones_=())['pass']
    assert not bus_ledger([], zones_=())['pass']  # no truth recorded: nothing proves the run


# --- The obstruction ----------------------------------------------------------------------------

def obstruction_event(**changes):
    base = {'id': 'obstacle', 'kind': 'route_obstruction', 'start_s': 0.0, 'result_s': 30.0,
            'obstacle': {'pose': [-0.112, 5.0, HALF_PI], 'size_m': [0.03, 0.014, 0.31]},
            'stretch_s': [2.0, 9.0], 'hold_distance_m': 0.5, 'min_offset_m': 0.05, 'return_by_m': 1.95,
            'return_tolerance_m': 0.05, 'standstill_speed_mps': 0.015}
    base.update(changes)
    return base


def bypass_run(offset=0.10, hold_y=4.2):
    """Drives up to the hold, stands, steps aside by `offset` (+x: the right of the northbound car, the
    oncoming side of a keep-left course; the post stands to its left), passes and returns."""
    points = [(0.0, 0.0, 0.0), (1.0, 0.0, 2.0), (2.0, 0.0, hold_y)]
    points += [(2.0 + 0.1 * k, 0.0, hold_y) for k in range(1, 13)]
    points += [(3.5 + 0.5 * k, offset, hold_y + 0.5 * k) for k in range(0, 4)]
    points += [(5.5, offset, hold_y + 2.0), (6.0, offset / 2, hold_y + 2.5), (6.5, 0.0, hold_y + 3.0),
               (7.0, 0.0, 8.5)]
    return drive(points)


PHASES = [status(0.5, 'approach_obstruction'), status(2.5, 'wait_bypass'), status(3.6, 'bypass'),
          status(6.0, 'verify_lane_return')]


def test_holding_then_passing_on_the_oncoming_side_and_returning_passes():
    verdict = core.evaluate_events([obstruction_event()], recording(bypass_run(), phases=PHASES)).verdict()
    assert verdict['pass'], verdict['events']['obstacle']
    assert verdict['events']['obstacle']['metrics']['max_offset_to_oncoming_side_m'] > 0.09


def test_passing_on_the_wrong_side_or_not_waiting_or_not_returning_fails():
    wrong = core.evaluate_events([obstruction_event()], recording(bypass_run(offset=-0.10), phases=PHASES)).verdict()
    assert not wrong['events']['obstacle']['checks']['passed_on_oncoming_side']
    quick = [status(0.5, 'approach_obstruction'), status(3.6, 'bypass')]
    nowait = core.evaluate_events([obstruction_event()], recording(bypass_run(), phases=quick)).verdict()
    assert not nowait['events']['obstacle']['checks']['waited_before_bypass']
    stays = drive([(t / 2, 0.10 if t > 8 else 0.0, 0.0 + 0.7 * t) for t in range(0, 14)])
    off = core.evaluate_events([obstruction_event(stretch_s=[2.0, 9.0])], recording(stays, phases=PHASES)).verdict()
    assert not off['events']['obstacle']['checks']['returned_to_route'] or \
        not off['events']['obstacle']['checks']['held_short_of_obstacle']


def test_touching_the_obstacle_fails():
    hits = drive([(t / 2, -0.05, 0.7 * t) for t in range(0, 14)])  # drives into the post at (-0.112, 5)
    verdict = core.evaluate_events([obstruction_event()], recording(hits, phases=PHASES)).verdict()
    assert not verdict['events']['obstacle']['checks']['never_touched_obstacle']


def refused_event(**changes):
    base = {'id': 'obstacle', 'kind': 'route_obstruction_refused', 'start_s': 0.0, 'result_s': 30.0,
            'obstacles': [{'pose': [-0.112, 5.0, HALF_PI], 'size_m': [0.03, 0.014, 0.31]},
                          {'pose': [0.0, 6.4, HALF_PI], 'size_m': [0.10, 0.10, 0.31]}],
            'hold_distance_m': 0.5, 'standstill_speed_mps': 0.015,
            'reason': 'Bypass departure or return is occupied'}
    base.update(changes)
    return base


def held_run():
    """Drives up to the hold (front 0.5 m short of the post at y 5.0: rear axle at y 4.2) and stands."""
    points = [(0.0, 0.0, 0.0), (1.0, 0.0, 2.0), (2.0, 0.0, 4.2)]
    points += [(2.0 + 0.1 * k, 0.0, 4.2) for k in range(1, 30)]
    return drive(points)


def said(t, phase, reason):
    return SimpleNamespace(header=header(t), phase=phase, reason=reason)


REFUSED = [said(0.5, 'approach_obstruction', 'Approaching the observed obstruction before bypass'),
           said(2.5, 'wait_bypass', 'Bypass departure or return is occupied')]


def test_holding_short_and_reporting_the_refusal_passes():
    verdict = core.evaluate_events([refused_event()], recording(held_run(), phases=REFUSED)).verdict()
    assert verdict['pass'], verdict['events']['obstacle']


def test_a_refusal_that_bypasses_anyway_or_gives_another_reason_fails():
    went = REFUSED + [said(3.6, 'bypass', 'Tracking the observed-clear departure and return reference')]
    bypassed = core.evaluate_events([refused_event()], recording(held_run(), phases=went)).verdict()
    assert not bypassed['events']['obstacle']['checks']['never_bypassed']
    other = [said(0.5, 'approach_obstruction', ''),
             said(2.5, 'wait_bypass', 'Waiting for observed-clear bypass and return')]
    quiet = core.evaluate_events([refused_event()], recording(held_run(), phases=other)).verdict()
    assert not quiet['events']['obstacle']['checks']['refusal_reported']


# --- A route that passes a junction twice ---------------------------------------------------------

def loop_recording(truth):
    # North 0..5 m, a turn, and back south along the same x (a route that passes the same place twice).
    path = [[0.0, 0.1 * i, HALF_PI, 0.1 * i] for i in range(0, 51)] + \
           [[0.0, 5.0 - 0.1 * i, -HALF_PI, 5.0 + 0.1 * i] for i in range(0, 51)]
    rec = recording(truth)
    rec.scene['snapshot']['planned_route']['path'] = path
    return rec


def test_route_times_follow_the_route_in_order_through_a_place_it_passes_twice():
    up = [(t / 5, 0.0, t / 5 * 1.0) for t in range(0, 26)]                # 1 m/s north to y 5.0 at 5 s
    down = [(5.2 + t / 5, 0.0, 5.0 - t / 5) for t in range(0, 26)]        # back south
    rec = loop_recording([pose(t, x, y) for t, x, y in up] + [pose(t, x, y, -HALF_PI) for t, x, y in down])
    first, second = events.route_times(rec, [2.0, 7.0])
    assert first == 2.0                       # on the way north
    assert 7.1 <= second <= 7.3               # 7 m along the route is y = 3 on the way back (t 7.2), not y = 2 on the way up


def intermediate_scorer():
    from importlib.machinery import SourceFileLoader
    return SourceFileLoader('score_intermediate', str(
        Path(__file__).resolve().parents[1] / 'scripts' / 'score_intermediate')).load_module()


def test_the_obstruction_numbers_are_the_recorded_route_rules():
    from uamc_bringup import scorer_core
    scorer = intermediate_scorer()
    assert scorer.obstruction_numbers(scorer_core.LEGACY_ROUTE_RULES) == {
        'hold_distance_m': 0.5, 'min_offset_m': 0.05, 'return_by_m': 1.95, 'return_tolerance_m': 0.06}
    other = scorer.obstruction_numbers({**scorer_core.LEGACY_ROUTE_RULES, 'route_bypass_hold_distance_m': 0.6,
                                        'route_bypass_offset_m': 0.12, 'route_bypass_length_m': 2.75,
                                        'route_bypass_aligned_lateral_m': 0.05})
    assert other == pytest.approx(
        {'hold_distance_m': 0.6, 'min_offset_m': 0.06, 'return_by_m': 2.15, 'return_tolerance_m': 0.05})


def test_the_release_window_in_seconds_is_the_recorded_window_at_cruise():
    from uamc_bringup import scorer_core
    scorer = intermediate_scorer()
    settings = {'profile': {'footprint_front': 0.30}, 'limits': {'stop_target_m': 0.22, 'cruise_speed_mps': 0.16}}
    assert scorer.release_window_s(scorer_core.LEGACY_ROUTE_RULES, settings) == (1.5 + 0.30 + 0.22) / 0.16
    wider = {**scorer_core.LEGACY_ROUTE_RULES, 'crosswalk_release_window_m': 2.0}
    assert scorer.release_window_s(wider, settings) == (2.0 + 0.30 + 0.22) / 0.16


# --- Lane departure (Brief p. 6: wheels fully outside the lane, each time) ---------------------------
# The lane is the clear width (0.35 m) about the planned route's path (x = 0). All four wheels are
# outside when the nearest wheel's tyre is more than 0.175 m from the path: a rear axle on x = 0.30 has
# wheels at 0.2175 and 0.3825 m, tyres from 0.1985 m.

BYPASS_ZONE = {'id': 'z_bypass', 'kind': 'bypass_stretch', 'edges': [1, 2], 'polygon': [],
               'rules': [{'type': 'pass_static_obstruction', 'params': {}}]}
BAY = {'id': 'bay', 'x': 1.0, 'y': 5.0, 'yaw_rad': HALF_PI, 'length_m': 0.765, 'width_m': 0.35}


def drift(x_at):
    """Northbound at 0.5 m/s, the rear axle at x = x_at(t), samples every 0.2 s over 10 s."""
    return drive([(0.2 * k, x_at(0.2 * k), 0.1 * k) for k in range(0, 51)])


def departures(truth, phases=(), **snapshot_extra):
    return events.lane_departures(recording(truth, phases=phases, **snapshot_extra), 0.0, 10.0)


def test_a_run_inside_its_lane_has_no_lane_departure():
    assert departures(drift(lambda t: 0.1 if 3 <= t <= 6 else 0.0)) == []


def test_a_wheel_on_the_line_is_not_fully_outside_it():
    assert departures(drift(lambda t: 0.25)) == []  # inner front/rear wheels' tyres at 0.1485 m: inside


def test_leaving_the_lane_once_is_one_departure_however_long_it_lasts():
    found = departures(drift(lambda t: 0.30 if 3 <= t <= 6 else 0.0))
    assert len(found) == 1 and 2.9 <= found[0][0] <= 3.3 and found[0][3] > 0.2  # (begin, end, x, y)


def test_leaving_the_lane_twice_counts_twice():
    assert len(departures(drift(lambda t: 0.30 if 2 <= t <= 3 or 6 <= t <= 7 else 0.0))) == 2


def test_the_check_records_the_count_and_passes_only_without_a_departure():
    for x_at, count in ((lambda t: 0.0, 0), (lambda t: 0.30 if 3 <= t <= 6 else 0.0, 1)):
        ledger = core.Ledger()
        events.lane_departure_check(recording(drift(x_at)), ledger, 0.0, 10.0)
        run = ledger.verdict()['events']['run']
        assert run['metrics']['lane_departures'] == count
        assert run['checks']['no_lane_departure'] == (count == 0)


def test_only_the_runs_own_window_counts():
    truth = drift(lambda t: 0.30 if 3 <= t <= 6 else 0.0)
    assert events.lane_departures(recording(truth), 7.0, 10.0) == []


def test_the_bypass_beyond_the_lane_is_legal_only_while_the_bypass_is_active_inside_its_stretch():
    # The bypass zone's stretch is route s 2 to 4 m (the car is at y = 0.5 t, so t 4 to 8).
    stretch = {'zones': [BYPASS_ZONE], 'nodes': [{'id': 'a', 'x': 0.0, 'y': 2.0}, {'id': 'b', 'x': 0.0, 'y': 4.0}],
               'edges': [{'id': 1, 'from': 'a', 'to': 'b'}, {'id': 2, 'from': 'a', 'to': 'b'}]}
    active = [status(3.0, 'bypass'), status(9.5, 'lane_returned')]
    inside = drift(lambda t: 0.30 if 5 <= t <= 7 else 0.0)
    assert departures(inside, phases=active, **stretch) == []
    assert len(departures(inside, phases=[status(3.0, 'approach_obstruction')], **stretch)) == 1  # no bypass
    past_the_end = drift(lambda t: 0.30 if 7 <= t <= 9 else 0.0)  # leaves the stretch at t 8 still outside
    found = departures(past_the_end, phases=active, **stretch)
    assert len(found) == 1 and found[0][0] > 8.0  # only the part beyond the stretch counts


def test_the_parking_manoeuvre_inside_the_bay_area_is_not_a_departure():
    # The bay (x 0.825 to 1.175, y 2.1175 to 2.8825) stands to the right of the lane; the car is in it
    # for t 4.4 to 5.6 (rear axle y 2.2 to 2.8).
    into_bay = drift(lambda t: 1.0 if 4.4 <= t <= 5.6 else 0.0)
    bay = {'parking_bays': [{**BAY, 'y': 2.5}]}
    assert departures(into_bay, **bay) == []
    assert len(departures(into_bay)) == 1  # the same drive with no bay there is a departure


def test_visit_windows_split_the_run_at_each_later_pass():
    rec = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 21)]))
    assert events.visit_windows(rec, [3.0], 0.0, 20.0) == [(0.0, 20.0)]
    assert events.visit_windows(rec, [3.0, 8.0], 0.0, 20.0) == [(0.0, 12), (12, 20.0)]
    short = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 11)]))
    assert events.visit_windows(short, [3.0, 8.0], 0.0, 20.0) == [(0.0, 20.0), (20.0, 20.0)]


def test_each_pass_of_a_repeated_stop_line_is_its_own_event():
    rec = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 21)]))
    rec.scene['snapshot']['planned_route']['landmarks'] = [{'id': 'sl', 's': [3.0, 8.0]}]
    found = events.stop_line_events(rec, {'start_s': 0.0, 'result_s': 20.0})
    assert [(e['id'], e['feature_id'], e['start_s'], e['result_s'], e['route_s_m']) for e in found] == [
        ('sl', 'sl', 2, 8, 3.0), ('sl@2', 'sl', 12, 18, 8.0)]


def test_a_line_passed_once_keeps_todays_event():
    rec = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 21)]))
    rec.scene['snapshot']['planned_route']['landmarks'] = [{'id': 'sl', 's': [5.0]}]
    (only,) = events.stop_line_events(rec, {'start_s': 0.0, 'result_s': 20.0})
    assert only['id'] == 'sl' and 'feature_id' not in only


def test_a_stop_line_beyond_the_finish_is_not_an_event():
    rec = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 21)]))
    rec.scene['snapshot']['planned_route']['landmarks'] = [{'id': 'sl', 's': [3.0, 8.0]}]
    found = events.stop_line_events(rec, {'start_s': 0.0, 'result_s': 20.0}, finish_s=5.0)
    assert [e['id'] for e in found] == ['sl'] and 'feature_id' not in found[0]


def test_score_intermediate_lists_every_visit_in_route_order():
    from route_fixtures import SIGNAL_TWICE, route_snapshot
    scorer = intermediate_scorer()
    snapshot = route_snapshot(SIGNAL_TWICE, 0.25)
    rows = [(round(s, 2), kind, key, visit) for s, kind, key, _, visit in
            scorer.route_visit_events(snapshot, snapshot['planned_route']['length_m'])]
    assert rows == [
        (1.04, 'route_crosswalk', 'cw_junction_south', 1), (1.41, 'signal_junction', 'sl_junction_south', 1),
        (8.22, 'roundabout', 'sl_ring_318', 1), (17.68, 'route_stop_line', 'sl_junction_north', 1),
        (20.65, 'route_crosswalk', 'cw_east_road', 1), (23.33, 'route_stop_line', 'sl_bottom_road', 1),
        (25.44, 'route_crosswalk', 'cw_junction_south@2', 2),
        (25.81, 'signal_junction', 'sl_junction_south@2', 2)]
    assert [row[2] for row in scorer.route_visit_events(snapshot, 20.0)] == [
        'cw_junction_south', 'sl_junction_south', 'sl_ring_318', 'sl_junction_north']

# --- Speed zones -------------------------------------------------------------------------------
def speed_snapshot():
    return {'nodes': [{'id': 'a', 'x': 0, 'y': 1}, {'id': 'b', 'x': 0, 'y': 3}],
            'edges': [{'id': 7, 'from': 'a', 'to': 'b'}],
            'zones': [{'id': 'z_speed', 'kind': 'speed', 'edges': [7], 'rules': [{'type': 'speed_limit', 'params': {'speed_mps': '0.12'}}]}],
            'speed_limits': [{'edge': 7, 'speed_mps': 0.12}],
            'planned_route': {'path': ROUTE, 'edges': [7], 'landmarks': []}}


def speed_verdict(fn):
    truth = [pose(k * 0.02, 0, fn(k * 0.02)) for k in range(1501)]
    rec = recording(truth, **speed_snapshot())
    ledger = core.Ledger()
    events.speed_zone_check(rec, ledger, 0, 30)
    return ledger.verdict()['events']['z_speed']


def test_route_speed_spans_follow_the_planned_route():
    from route_fixtures import REAL_ROUTES, route_snapshot
    spans = events.route_speed_spans(route_snapshot(REAL_ROUTES['intermediate']))
    assert len(spans) == 2
    ring = next(span for span in spans if span[0] == 'z_ring_speed')
    assert 8.22 < ring[1] < ring[2] < 17.68


def test_a_car_within_the_speed_limit_passes():
    verdict = speed_verdict(lambda t: 0.1 * t)
    assert verdict['checks']['within_speed_limit']
    assert verdict['metrics']['max_speed_mps'] == pytest.approx(0.1, abs=0.002)


def test_a_car_over_the_speed_limit_anywhere_in_the_zone_fails():
    verdict = speed_verdict(lambda t: 0.16 * t)
    assert not verdict['checks']['within_speed_limit']


def test_speed_before_the_front_enters_is_not_judged():
    verdict = speed_verdict(lambda t: 0.16 * t if t < 3.0 else 0.48 + 0.1 * (t - 3.0))
    assert verdict['checks']['within_speed_limit']


def test_a_route_without_speed_zones_records_nothing():
    rec = recording(drive([(0, 0, 0), (1, 0, 1)]))
    ledger = core.Ledger()
    events.speed_zone_check(rec, ledger, 0, 1)
    assert ledger.verdict()['events'] == {}
