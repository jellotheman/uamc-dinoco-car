"""Route events from sim truth (T12): a stop line, the static obstruction, and the bus lane.

The evaluators are keyed by overlay IDs and read only the recorded truth, course and truth observer
settings, never the car's own estimate:

- `route_stop_line` (REQ-BASIC-01 on a route): the car stands still with its front short of the
  line, and goes only after that;
- `route_obstruction` (REQ-BASIC-03 and REQ-ROUTE-05): the car holds short of the obstacle, passes it
  on the oncoming side without touching it, and is back on the route when the stretch ends;
- `route_obstruction_refused` (REQ-BASIC-03, prohibited or obstructed
  path): the car holds short of the obstacle, touches neither it nor
  what blocks the bypass, never begins the bypass, and reports the
  refusal's reason while it holds;
- `bus_lane_check`: no part of the car footprint ever enters a bus-only zone. It is one function every
  course scorer (intermediate, signal, roundabout, parking) calls on its run;
- `lane_departure_check`: each time all four wheels are outside the lane the planned route occupies
  (Brief p. 6), counted as `lane_departures` and passing `no_lane_departure` at zero. It too is called by
  every course scorer on its run.
"""
import math

from uamc_bringup import crosswalk_events, signal_events
from uamc_bringup.scorer_core import (
    car_corners, evaluator, front_margin, min_separation, overlap, point, projection_distance, rectangle, stamp,
    standstill_runs,
    truth_samples, visit_key)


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


SPEED_TOLERANCE_MPS = 0.03  # provisional, until the Brief or the officials give one
SPEED_WINDOW_S = 0.2


def route_speed_spans(snapshot):
    """Contiguous speed-limited planned-route runs, in route order, split when the limit changes."""
    route = snapshot['planned_route']
    path = route['path']
    if not path:
        return []
    nodes = {str(node['id']): node for node in snapshot['nodes']}
    edges = {edge['id']: edge for edge in snapshot['edges']}
    limits = {row['edge']: row['speed_mps'] for row in snapshot.get('speed_limits', [])}
    spans, at = [], 0
    for edge_id in route.get('edges', []):
        edge = edges[edge_id]
        positions = []
        for key in ('from', 'to'):
            node = nodes[str(edge[key])]
            at = min(range(at, len(path)), key=lambda i: (path[i][0] - node['x']) ** 2 +
                     (path[i][1] - node['y']) ** 2)
            positions.append(path[at][3])
        if edge_id not in limits:
            continue
        limit = limits[edge_id]
        if spans and spans[-1][3] == limit and positions[0] - spans[-1][2] <= 1e-6:
            spans[-1] = (spans[-1][0], spans[-1][1], positions[1], limit)
        else:
            zone = next(z['id'] for z in snapshot['zones'] if z['kind'] == 'speed' and
                        edge_id in z['edges'] and any(r['type'] == 'speed_limit' and
                        float(r['params']['speed_mps']) == limit for r in z['rules']))
            spans.append((zone, positions[0], positions[1], limit))
    return spans


def speed_zone_check(recording, ledger, begin, end):
    """Judge truth speed over 0.2 s while any part of the footprint is in each speed span."""
    snapshot = recording.scene['snapshot']
    spans = route_speed_spans(snapshot)
    if not spans:
        return
    path = snapshot['planned_route']['path']
    truth = truth_samples(recording, begin, end)
    profile = recording.settings['profile']
    speeds = [[] for _ in spans]
    at, previous = 0, 0
    for i, sample in enumerate(truth):
        window = range(max(0, at - 10), min(len(path), at + 40))
        at = min(window, key=lambda j: (path[j][0] - sample[1]) ** 2 + (path[j][1] - sample[2]) ** 2)
        while previous + 1 < i and truth[previous + 1][0] <= sample[0] - SPEED_WINDOW_S + 1e-9:
            previous += 1
        dt = sample[0] - truth[previous][0]
        if dt < SPEED_WINDOW_S - 1e-6:
            continue
        speed = math.hypot(sample[1] - truth[previous][1], sample[2] - truth[previous][2]) / dt
        s = path[at][3]
        for index, (_, first, last, _) in enumerate(spans):
            if s + profile['footprint_front'] >= first and s - profile['footprint_rear'] <= last:
                speeds[index].append(speed)
    visits = {}
    for (zone, _, _, limit), values in zip(spans, speeds):
        visits[zone] = visits.get(zone, 0) + 1
        key = visit_key(zone, visits[zone])
        maximum = max(values, default=0.0)
        ledger.metric(key, 'max_speed_mps', maximum)
        ledger.metric(key, 'speed_limit_mps', limit)
        ledger.check(key, 'within_speed_limit', bool(values) and maximum <= limit + SPEED_TOLERANCE_MPS)


def wheel_points(recording, sample):
    """The four wheel centres (rear axle at the pose, front axle a wheelbase ahead) at a truth sample."""
    profile = recording.settings['profile']
    return [point(sample[1:], x, y) for x in (0.0, profile['wheelbase'])
            for y in (-profile['wheel_track'] / 2, profile['wheel_track'] / 2)]


def bypass_windows(recording):
    """[(begin, end)] of the times a bypass is active: from the mission phase `bypass` to the phase that
    verifies the car is back in its lane (`verify_lane_return`, or `lane_returned`), or the recording's
    end if the bypass never finishes."""
    phases = sorted((stamp(m.header), m.phase) for m in recording.messages('/mission/status'))
    windows, begin = [], None
    for time, phase in phases:
        if begin is None and phase == 'bypass':
            begin = time
        elif begin is not None and phase in ('verify_lane_return', 'lane_returned'):
            windows.append((begin, time))
            begin = None
    if begin is not None:
        windows.append((begin, math.inf))
    return windows


def lane_departures(recording, begin, end):
    """[(first time, last time, x, y of the rear axle at the first)] of each episode between `begin` and
    `end` in which all four wheels are outside the lane: the clear lane width about the planned route's
    path, a wheel counting as outside when its whole tyre is (distance from the path, less half the tyre
    width, beyond half the lane). The wheel positions are modelled (wheelbase, track and tyre width of the
    profile), so the footprint corners are not used.

    Two things are legal and so are not counted: the bypass of a static obstruction, while a bypass is
    active and the car is inside a `bypass_stretch` zone's stretch; and the parking manoeuvre, while the
    car's footprint overlaps a parking bay (a bay is off the lane by design)."""
    snapshot = recording.scene['snapshot']
    path = snapshot['planned_route']['path']
    half_lane = recording.settings['scene']['clear_lane_width_m'] / 2
    reach = half_lane + recording.settings['profile']['tire_width'] / 2
    cell = 1.0  # a wheel's distance beyond `reach` needs no more than the segments in the 3 x 3 cells about it
    grid = {}
    for a, b in zip(path, path[1:]):
        for i in range(math.floor(min(a[0], b[0]) / cell), math.floor(max(a[0], b[0]) / cell) + 1):
            for j in range(math.floor(min(a[1], b[1]) / cell), math.floor(max(a[1], b[1]) / cell) + 1):
                grid.setdefault((i, j), []).append((a[:2], b[:2]))

    def outside(wheel):
        i, j = math.floor(wheel[0] / cell), math.floor(wheel[1] / cell)
        return all(projection_distance(wheel, a, b)[0] > reach
                   for di in (-1, 0, 1) for dj in (-1, 0, 1) for a, b in grid.get((i + di, j + dj), ()))

    stretches = [zone_stretch_s(snapshot, zone['id']) for zone in snapshot['zones']
                 if zone['kind'] == 'bypass_stretch']
    windows = bypass_windows(recording)
    bays = [rectangle(bay['x'], bay['y'], bay['yaw_rad'], bay['length_m'], bay['width_m'])
            for bay in snapshot['parking_bays']]
    episodes, open_episode = [], False
    for sample in truth_samples(recording, begin, end):
        counted = all(outside(wheel) for wheel in wheel_points(recording, sample))
        if counted and any(first <= sample[0] <= last for first, last in windows):
            s = route_lateral(path, sample[1], sample[2])[0]
            counted = not any(first <= s <= last for first, last in stretches)
        if counted and bays:
            corners = car_corners(recording, sample)
            counted = not any(overlap(corners, bay) for bay in bays)
        if counted and not open_episode:
            episodes.append([sample[0], sample[0], sample[1], sample[2]])
        elif counted:
            episodes[-1][1] = sample[0]
        open_episode = counted
    return [tuple(episode) for episode in episodes]


def lane_departure_check(recording, ledger, begin, end):
    """Records the run's `lane_departures` (the count) and `no_lane_departure` (passes at zero)."""
    count = len(lane_departures(recording, begin, end))
    ledger.metric('run', 'lane_departures', count)
    ledger.check('run', 'no_lane_departure', count == 0)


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


def visit_windows(recording, passes, start_s, result_s):
    """(start_s, result_s) of each visit of a feature passed at the route positions `passes`
    (ascending): visit 1 starts with the run, each later one when the car is STOP_LINE_BEFORE_M
    before it (an empty window at the run's end if the car never got there), and each ends where
    the next begins."""
    if len(passes) < 2:
        return [(start_s, result_s)]
    times = route_times(recording, [s - STOP_LINE_BEFORE_M for s in passes[1:]])
    starts = [start_s] + [result_s if t is None else min(max(t, start_s), result_s) for t in times]
    return list(zip(starts, starts[1:] + [result_s]))


def stop_line_events(recording, common, finish_s=None):
    """One `route_stop_line` event per pass of a `kind: stop` line on the planned route before
    `finish_s` (all when None), in route order, keyed by visit (`visit_key`), each with the run's
    common fields narrowed to the time the car is at that pass, its route position `route_s_m`,
    and the crosswalk edge its hold stays short of, if any. A line passed more than once also
    carries `feature_id`."""
    snapshot = recording.scene['snapshot']
    passes = {item['id']: sorted(item['s']) for item in snapshot['planned_route']['landmarks']}
    rows = []
    for line in snapshot['stop_lines']:
        if line['kind'] != 'stop' or line['id'] not in passes:
            continue
        kept = [s for s in passes[line['id']] if finish_s is None or s < finish_s]
        rows += [(s, visit, len(kept), line) for visit, s in enumerate(kept, 1)]
    rows.sort(key=lambda row: row[0])
    before = route_times(recording, [s - STOP_LINE_BEFORE_M for s, *_ in rows])
    after = route_times(recording, [s + STOP_LINE_AFTER_M for s, *_ in rows])
    events = []
    for (s, visit, count, line), begin, end in zip(rows, before, after):
        event = {**common, 'id': visit_key(line['id'], visit), 'kind': 'route_stop_line',
                 'zone_id': line['zone'], 'route_s_m': s}
        if count > 1:
            event['feature_id'] = line['id']
        event['start_s'] = max(common['start_s'], begin if begin is not None else common['start_s'])
        event['result_s'] = min(common['result_s'], end if end is not None else common['result_s'])
        hold_line = crosswalk_events.hold_line(recording, line['id'], s)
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
    feature = event.get('feature_id', event_id)
    line = recording.scene['index']['stop_lines'][feature]
    hold_line = event.get('hold_line_pose') or line
    truth = truth_samples(recording, event['start_s'], event['result_s'])
    crossed = signal_events.first_crossing(recording, feature, event['start_s'], event['result_s'])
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
    limit = event.get('hold_clearance_limit_m', signal_events.hold_clearance_limit(recording.settings))
    ledger.check(event_id, 'stopped_at_line', max(margins) <= limit)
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


@evaluator('route_obstruction_refused')
def route_obstruction_refused(event, recording, ledger):
    """The bypass was refused because its way out or back was occupied (B7): the car held short of the
    first obstacle (the one in its lane), touched none of them, never began the bypass, and the mission
    reported the refusal's reason while it held."""
    event_id = event['id']
    boxes = [rectangle(*o['pose'], o['size_m'][0], o['size_m'][1]) for o in event['obstacles']]
    path = recording.scene['snapshot']['planned_route']['path']
    obstacle_s, _ = route_lateral(path, *event['obstacles'][0]['pose'][:2])
    truth = truth_samples(recording, event['start_s'], event['result_s'])
    ledger.check(event_id, 'truth_recorded', len(truth) > 1)
    if len(truth) < 2:
        return
    clearance = min(min_separation(car_corners(recording, sample), box) for sample in truth for box in boxes)
    ledger.metric(event_id, 'min_obstacle_separation_m', clearance)
    ledger.check(event_id, 'never_touched_obstacle', clearance > 0.0)
    dwell = recording.settings['limits']['standstill_dwell_s']
    front = recording.settings['profile']['footprint_front']
    held = [first for first, last in standstill_runs(truth, event['standstill_speed_mps'])
            if truth[last][0] - truth[first][0] + 1e-9 >= dwell
            and 0.0 < obstacle_s - route_lateral(path, truth[first][1], truth[first][2])[0] - front
            <= event['hold_distance_m'] + 0.3]
    ledger.check(event_id, 'held_short_of_obstacle', bool(held))
    statuses = [m for m in sorted(recording.messages('/mission/status'), key=lambda m: stamp(m.header))
                if event['start_s'] <= stamp(m.header) <= event['result_s']]
    ledger.check(event_id, 'never_bypassed', not any(m.phase == 'bypass' for m in statuses))
    ledger.check(event_id, 'refusal_reported',
                 any(m.phase == 'wait_bypass' and m.reason == event['reason'] for m in statuses))
