"""Route events from sim truth (T12): a stop line, the static obstruction, and the bus lane.

The evaluators are keyed by overlay IDs and read only the recorded truth, course and truth observer
settings, never the car's own estimate:

- `route_stop_line` (REQ-BASIC-01 on a route): the car stands still with its front short of the
  line, and goes only after that;
- `route_obstruction` (REQ-BASIC-03 and REQ-ROUTE-05): the car holds short of the obstacle, passes it
  on the oncoming side without touching it, and is back on the route when the stretch ends;
- `bus_lane_check`: no part of the car footprint ever enters a bus-only zone. It is one function every
  course scorer (intermediate, signal, roundabout, parking) calls on its run.
"""
import math

from uamc_bringup import crosswalk_events, signal_events
from uamc_bringup.parking_events import overlap, rectangle
from uamc_bringup.scorer_core import evaluator, footprint, min_separation, stamp, yaw


def truth_samples(recording, begin=-math.inf, end=math.inf):
    """(time, x, y, yaw) of the recorded truth between `begin` and `end`, in time order."""
    return sorted((stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
                  for m in recording.messages('/sim/truth') if begin <= stamp(m.header) <= end)


def car_corners(recording, sample):
    profile = recording.settings['profile']
    return footprint(sample[1:], profile['footprint_front'], profile['footprint_rear'],
                     profile['footprint_half_width'])


def standstill_runs(truth, speed_limit):
    """[(first, last)] sample indexes of each stretch where the truth speed, from each sample to the
    next, stays at or below `speed_limit`: the run starts at the first sample of a still step and ends
    at the last sample of the last one, so its duration is the true standstill (a window-averaged
    speed would shorten it, or stretch it over the braking and pulling away)."""
    runs, begin = [], None
    for index in range(len(truth) - 1):
        sample, following = truth[index], truth[index + 1]
        still = math.dist(sample[1:3], following[1:3]) <= speed_limit * (following[0] - sample[0])
        if still and begin is None:
            begin = index
        elif not still and begin is not None:
            runs.append((begin, index))
            begin = None
    if begin is not None:
        runs.append((begin, len(truth) - 1))
    return runs


def front_margin(recording, sample, line):
    """How far the footprint's front is short of the line pose (negative once any corner is past)."""
    direction = math.cos(line['yaw']), math.sin(line['yaw'])
    return min((line['x'] - x) * direction[0] + (line['y'] - y) * direction[1]
               for x, y in car_corners(recording, sample))


def bus_lane_polygons(snapshot):
    """The painted polygon of every zone with a `lane_use` rule `allowed: bus_only` (an empty list for
    a zone with none). Only the polygon counts: the planner blocks the zone's edges (the dead-end
    junction movement 1068 begins inside the junction the route itself drives), but the bus lane the
    run must never enter is the painted one."""
    return [[tuple(point) for point in zone['polygon']] for zone in snapshot['zones']
            if any(rule['type'] == 'lane_use' and rule['params'].get('allowed') == 'bus_only'
                   for rule in zone['rules'])]


def bus_lane_check(recording, ledger, begin, end):
    """The car never drives on the bus lane: no truth footprint between `begin` and `end` overlaps a
    bus-only zone's painted polygon (the user's rule: the bus lane is never driven on). Recorded as
    `run`'s `never_on_bus_lane`; a course with no bus lane passes it given truth, and a bus-only zone
    without a polygon fails it (there is nothing to prove the run against)."""
    polygons = bus_lane_polygons(recording.scene['snapshot'])
    truth = truth_samples(recording, begin, end)
    ledger.check('run', 'never_on_bus_lane', bool(truth) and all(polygons) and not any(
        overlap(car_corners(recording, sample), polygon) for sample in truth for polygon in polygons))


def zone_stretch_s(snapshot, zone_id):
    """(first, last) route position of a zone's edges, in route order: from the start of its first edge
    to the end of its last, against the planned route's path points [x, y, yaw, s]."""
    zone = next(item for item in snapshot['zones'] if item['id'] == zone_id)
    nodes = {str(node['id']): node for node in snapshot['nodes']}
    edges = {edge['id']: edge for edge in snapshot['edges']}
    path = snapshot['planned_route']['path']
    begin, end = nodes[str(edges[zone['edges'][0]]['from'])], nodes[str(edges[zone['edges'][-1]]['to'])]
    return tuple(route_lateral(path, node['x'], node['y'])[0] for node in (begin, end))


def route_times(recording, route_s):
    """The first time the truth is at or beyond each route position in `route_s` (None if it never
    is), by following the route from its start: each sample is placed on the path points near the
    previous one, so a route that passes the same place twice (the north junction) is read in order."""
    path = recording.scene['snapshot']['planned_route']['path']
    times, at = [None] * len(route_s), 0
    for sample in truth_samples(recording):
        window = range(max(0, at - 10), min(len(path), at + 40))
        at = min(window, key=lambda i: (path[i][0] - sample[1]) ** 2 + (path[i][1] - sample[2]) ** 2)
        for index, wanted in enumerate(route_s):
            if times[index] is None and path[at][3] >= wanted:
                times[index] = sample[0]
    return times


# A stop line is judged from this far before it to this far past it along the route.
STOP_LINE_BEFORE_M = 2.0
STOP_LINE_AFTER_M = 1.0


def stop_line_events(recording, common):
    """One `route_stop_line` event per `kind: stop` line of the course on the planned route, in route
    order, each carrying the run's common fields narrowed to the time the car is at the line (a route
    passes the same junction more than once, and a line is crossed in one direction only), and the
    crosswalk edge its hold stays short of, if any: `crosswalk_events.hold_line`."""
    snapshot = recording.scene['snapshot']
    passes = {item['id']: item['s'] for item in snapshot['planned_route']['landmarks']}
    lines = sorted((min(passes[line['id']]), line) for line in snapshot['stop_lines']
                   if line['kind'] == 'stop' and line['id'] in passes)
    before = route_times(recording, [s - STOP_LINE_BEFORE_M for s, _ in lines])
    after = route_times(recording, [s + STOP_LINE_AFTER_M for s, _ in lines])
    events = []
    for (_, line), begin, end in zip(lines, before, after):
        event = {**common, 'id': line['id'], 'kind': 'route_stop_line', 'zone_id': line['zone']}
        event['start_s'] = max(common['start_s'], begin if begin is not None else common['start_s'])
        event['result_s'] = min(common['result_s'], end if end is not None else common['result_s'])
        hold_line = crosswalk_events.hold_line(recording, line['id'])
        if hold_line:
            event['hold_line_pose'] = hold_line
        events.append(event)
    return events


@evaluator('route_stop_line')
def route_stop_line(event, recording, ledger):
    """The car stood still, for the dwell, with its whole footprint short of the line (or short of
    the crosswalk the hold stays short of) and not far from it, saw the junction zone clear while it
    stood, and crossed the line only after that."""
    event_id = event['id']
    line = recording.scene['index']['stop_lines'][event_id]
    hold_line = event.get('hold_line_pose') or line
    truth = truth_samples(recording, event['start_s'], event['result_s'])
    crossed = signal_events.first_crossing(recording, event_id, event['start_s'], event['result_s'])
    ledger.check(event_id, 'front_crossed', crossed is not None)
    if crossed is None or len(truth) < 2:
        return
    dwell = recording.settings['limits']['standstill_dwell_s']
    stands = [(truth[first][0], truth[last][0], [front_margin(recording, truth[i], hold_line)
                                                  for i in range(first, last + 1)])
              for first, last in standstill_runs(truth, event['standstill_speed_mps'])
              if truth[last][0] <= crossed + 1e-9 and truth[last][0] - truth[first][0] + 1e-9 >= dwell]
    ledger.check(event_id, 'stood_still_before_line', bool(stands))
    if not stands:
        return
    begin, end, margins = stands[-1]
    ledger.metric(event_id, 'stop_duration_s', end - begin)
    ledger.metric(event_id, 'stop_front_clearance_m', min(margins))
    ledger.check(event_id, 'front_short_of_line_at_stop', min(margins) >= 0.0)
    ledger.check(event_id, 'stopped_at_line',
                 max(margins) <= event.get('hold_clearance_limit_m', signal_events.HOLD_CLEARANCE_LIMIT_M))
    ledger.check(event_id, 'crossed_after_stop', crossed >= end)
    seen = [m for m in recording.messages('/perception/zones')
            if begin <= stamp(m.header) <= crossed and m.meta.valid and any(
                row.zone_id == event['zone_id'] and row.occupancy == 1 and row.coverage == 1.0
                for row in m.zones)]
    ledger.check(event_id, 'junction_seen_clear_during_stop', bool(seen))


def route_lateral(path, x, y):
    """(s, signed lateral offset d, left positive) of the point (x, y) against the route path
    points [x, y, yaw, s], from the nearest path point."""
    px, py, pyaw, ps = min(path, key=lambda p: (p[0] - x) ** 2 + (p[1] - y) ** 2)
    return ps, -(x - px) * math.sin(pyaw) + (y - py) * math.cos(pyaw)


@evaluator('route_obstruction')
def route_obstruction(event, recording, ledger):
    """The car held short of the static obstacle, waited for the bypass, passed it on the oncoming
    side (right for keep-left) without touching it, and was back on the route after it, all inside
    the declared stretch."""
    event_id = event['id']
    obstacle = rectangle(*event['obstacle']['pose'], event['obstacle']['size_m'][0],
                         event['obstacle']['size_m'][1])
    snapshot = recording.scene['snapshot']
    path = snapshot['planned_route']['path']
    obstacle_s, _ = route_lateral(path, *event['obstacle']['pose'][:2])
    stretch_begin, stretch_end = event['stretch_s']
    truth = truth_samples(recording, event['start_s'], event['result_s'])
    ledger.check(event_id, 'truth_recorded', len(truth) > 1)
    if len(truth) < 2:
        return
    side = 1.0 if snapshot['traffic_side'] == 'keep_left' else -1.0  # oncoming side, left positive
    clearance = min(min_separation(car_corners(recording, sample), obstacle) for sample in truth)
    ledger.metric(event_id, 'min_obstacle_separation_m', clearance)
    ledger.check(event_id, 'never_touched_obstacle', clearance > 0.0)
    placed = [(sample, *route_lateral(path, sample[1], sample[2])) for sample in truth]
    inside = [(sample, s, d) for sample, s, d in placed if stretch_begin <= s <= stretch_end]
    ledger.check(event_id, 'inside_stretch', bool(inside))
    offsets = [-side * d for _, s, d in inside]  # toward the oncoming side, positive
    ledger.metric(event_id, 'max_offset_to_oncoming_side_m', max(offsets, default=0.0))
    ledger.check(event_id, 'passed_on_oncoming_side', max(offsets, default=0.0) >= event['min_offset_m'])
    # The car stood still, short of the obstacle (the nearest the footprint may be is the hold distance).
    dwell = recording.settings['limits']['standstill_dwell_s']
    front = recording.settings['profile']['footprint_front']
    held = [first for first, last in standstill_runs(truth, event['standstill_speed_mps'])
            if truth[last][0] - truth[first][0] + 1e-9 >= dwell
            and 0.0 < obstacle_s - placed[first][1] - front <= event['hold_distance_m'] + 0.3]
    ledger.check(event_id, 'held_short_of_obstacle', bool(held))
    # After the obstacle the car is back on the route's line by the end of the bypass, and stays there to
    # the end of the stretch.
    after = [abs(d) for _, s, d in placed if obstacle_s + event['return_by_m'] <= s <= stretch_end]
    ledger.metric(event_id, 'return_offset_m', max(after, default=math.inf))
    ledger.check(event_id, 'returned_to_route', bool(after) and max(after) <= event['return_tolerance_m'])
    # The oncoming lane was checked before the car went: wait_bypass came before bypass.
    phases = [m.phase for m in sorted(recording.messages('/mission/status'), key=lambda m: stamp(m.header))
              if event['start_s'] <= stamp(m.header) <= event['result_s']]
    ledger.check(event_id, 'waited_before_bypass', 'wait_bypass' in phases and 'bypass' in phases and
                 phases.index('wait_bypass') < phases.index('bypass'))
