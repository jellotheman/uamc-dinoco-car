"""The route scorer events (T12) on small synthetic recordings: a stop line, the static obstruction
and the never-on-the-bus-lane check. The car drives north (+y) on a straight route along x = 0."""
import math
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
            'planned_route': {'path': ROUTE, 'landmarks': [{'id': 'sl', 's': [1.0]}]},
            'stop_lines': [{'id': 'sl', 'kind': 'stop', 'zone': 'z_junction'}], 'crosswalks': []}
    base.update(extra)
    return base


def recording(truth, zone_rows=(), phases=(), **snapshot_extra):
    def messages(name):
        return {'/sim/truth': truth, '/perception/zones': list(zone_rows),
                '/mission/status': list(phases)}.get(name, [])
    return SimpleNamespace(
        settings={'profile': {'footprint_front': 0.3, 'footprint_rear': 0.1, 'footprint_half_width': 0.125},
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


def test_an_edge_only_bus_lane_zone_is_a_lane_wide_strip_along_its_edge():
    nodes = [{'id': 'a', 'x': 0.5, 'y': 1.0}, {'id': 'b', 'x': 0.5, 'y': 3.0}]
    zone = {**BUS_ZONE, 'polygon': [], 'edges': [7]}
    extra = {'nodes': nodes, 'edges': [{'id': 7, 'from': 'a', 'to': 'b'}]}
    rec = recording(drive([(1.0, 0.45, 2.0), (2.0, 0.45, 2.5)]), zones=[zone], **extra)
    polygons = events.bus_lane_polygons(rec.scene['snapshot'])
    assert len(polygons) == 1
    xs = [p[0] for p in polygons[0]]
    assert min(xs) == pytest.approx(0.5 - events.LANE_WIDTH_M / 2) and max(xs) == pytest.approx(0.5 + events.LANE_WIDTH_M / 2)
    ledger = core.Ledger()
    events.bus_lane_check(rec, ledger, 0.0, 10.0)
    assert not ledger.verdict()['pass']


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
