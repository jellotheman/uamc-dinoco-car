"""Route crosswalk scorer (T12): REQ-BASIC-02 on a route, keyed by the overlay crosswalk ID.

The car stays outside the crossing while the sim schedule has someone on it, enters only after
they have left and after it last saw the crossing clear, and either holds short of the crosswalk
(the case that puts someone on it) or crosses it without stopping. The hold is judged like a stop
line's (`signal_events`), on the crosswalk's near edge. Everything comes from the recorded truth,
course and truth observer settings; nothing from the car's own estimate.
With the recorded rule `crosswalk_full_stop` (B9, Q-1) every crossing is judged as a stop first;
older recordings as before.
"""
import math

from uamc_bringup import roundabout_events, signal_events
from uamc_bringup.scorer_core import (evaluator, footprint, front_margin, overlap, route_rules,
                                      stamp, standstill_runs, truth_samples, yaw)


def near_edge(crosswalk):
    """The crosswalk's near edge as a line pose, from the world index (centre, yaw, length)."""
    c, s = math.cos(crosswalk['yaw']), math.sin(crosswalk['yaw'])
    half = crosswalk['length_m'] / 2
    return {'x': crosswalk['x'] - c * half, 'y': crosswalk['y'] - s * half, 'yaw': crosswalk['yaw']}


def crosswalk_rectangle(crosswalk):
    """The crosswalk's corners from the world index (centre, yaw, length along travel, width)."""
    c, s = math.cos(crosswalk['yaw']), math.sin(crosswalk['yaw'])
    half_l, half_w = crosswalk['length_m'] / 2, crosswalk['width_m'] / 2
    return [(crosswalk['x'] + c * along - s * across, crosswalk['y'] + s * along + c * across)
            for along, across in ((-half_l, -half_w), (half_l, -half_w), (half_l, half_w), (-half_l, half_w))]


def hold_short_crosswalk(snapshot, line_id, reach, s=None):
    """The crosswalk whose near edge a hold for the line `line_id` stays short of, or None (T12
    rules; the mission's `hold_short_of_crosswalks`, from the same overlay data): one the car's
    footprint could stand on while it holds, that is one starting before the stop point and ending
    within `reach` behind it, and again for any crosswalk before that one."""
    passes = {item['id']: item['s'] for item in snapshot['planned_route']['landmarks']}
    spans = sorted((s, s + crosswalk['length_m'], crosswalk['id']) for crosswalk in snapshot['crosswalks']
                   for s in passes.get(crosswalk['id'], []))
    point, found = (min(passes[line_id]) if s is None else s), None
    while True:
        under = [span for span in spans if span[0] < point - 1e-6 and span[1] > point - reach]
        if not under:
            return found
        point, _, found = under[0]


def hold_reach(recording):
    """How far behind its stop point a holding car's footprint can reach: the route margin, the
    front overhang plus the stop target (the stop distance), and the rear overhang."""
    profile, limits = recording.settings['profile'], recording.settings['limits']
    return (route_rules(recording.settings)['route_margin_m'] + profile['footprint_front'] + limits['stop_target_m'] +
            profile['footprint_rear'])


def hold_line(recording, line_id, s=None):
    """The stop point of a hold for the line `line_id` as a line pose: the near edge of the
    crosswalk the hold stays short of, or None when that is the line itself."""
    crosswalk_id = hold_short_crosswalk(recording.scene['snapshot'], line_id, hold_reach(recording), s)
    return near_edge(recording.scene['index']['crosswalks'][crosswalk_id]) if crosswalk_id else None


def holds_on_crosswalks(recording, begin, end, standstill_speed_mps, interval_s=0.1):
    """IDs of the crosswalks the truth footprint stood on between `begin` and `end`: standing is a
    truth speed (over at least `interval_s`) at or below the standstill speed."""
    profile = recording.settings['profile']
    rectangles = {cw_id: crosswalk_rectangle(cw) for cw_id, cw in recording.scene['index']['crosswalks'].items()}
    truth = sorted((stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
                   for m in recording.messages('/sim/truth'))
    found, later = set(), 0
    for sample in truth:
        if not begin <= sample[0] <= end:
            continue
        while later < len(truth) and truth[later][0] - sample[0] < interval_s:
            later += 1
        if later == len(truth):
            break
        other = truth[later]
        if math.dist(sample[1:3], other[1:3]) > standstill_speed_mps * (other[0] - sample[0]):
            continue
        corners = footprint(sample[1:], profile['footprint_front'], profile['footprint_rear'],
                            profile['footprint_half_width'])
        found.update(cw_id for cw_id, rectangle in rectangles.items() if overlap(corners, rectangle))
    return sorted(found)


def occupied_until(observer, zone_id):
    """Until when (sim s) the truth observer's schedule had the zone occupied: inf for a zone it
    always reports occupied, None for one it never does."""
    if zone_id in observer.get('occupied_zones', []):
        return math.inf
    if zone_id in observer.get('occupied_until_zones', []):
        return float(observer['occupied_until_s'])
    return None


def last_full_observation(recording, zone_id, before):
    """(occupancy, stamp) of the zone in the latest valid, fully covered observation before
    `before`; (None, None) if there is none."""
    latest = None, None
    for message in sorted(recording.messages('/perception/zones'), key=lambda m: stamp(m.header)):
        if stamp(message.header) >= before or not message.meta.valid:
            continue
        rows = [item for item in message.zones if item.zone_id == zone_id and item.coverage == 1.0]
        if len(rows) == 1:
            latest = rows[0].occupancy, stamp(message.header)
    return latest


def full_stop_checks(event, recording, ledger, line, crossed):
    """Q-1 (B9): the car stood still for the dwell with its whole footprint short of the
    crosswalk's near edge, and not far from it, before it crossed (judged like a stop line's
    stop, from `stop_from_s`: an earlier hold that stood at the same place counts)."""
    event_id = event['id']
    truth = truth_samples(recording, event.get('stop_from_s', event['start_s']), crossed)
    dwell = recording.settings['limits']['standstill_dwell_s']
    stands = [(truth[first][0], truth[last][0],
               [front_margin(recording, truth[i], line) for i in range(first, last + 1)])
              for first, last in standstill_runs(truth, event['standstill_speed_mps'])
              if truth[last][0] - truth[first][0] + 1e-9 >= dwell]
    ledger.check(event_id, 'stood_still_before_entry', bool(stands))
    if not stands:
        return
    begin, end, margins = stands[-1]
    ledger.metric(event_id, 'stop_duration_s', end - begin)
    ledger.metric(event_id, 'stop_front_clearance_m', min(margins))
    ledger.check(event_id, 'front_short_of_crosswalk_at_stop', min(margins) >= 0.0)
    limit = event.get('hold_clearance_limit_m', signal_events.hold_clearance_limit(recording.settings))
    ledger.check(event_id, 'stopped_at_crosswalk', max(margins) <= limit)


@evaluator('route_crosswalk')
def route_crosswalk(event, recording, ledger):
    event_id = event['id']
    feature = event.get('feature_id', event_id)
    crosswalk = recording.scene['index']['crosswalks'][feature]
    line = near_edge(crosswalk)
    signal_events.signal_junction({**event, 'line_pose': line, 'cross_required': True}, recording, ledger)
    crossed = signal_events.first_crossing(recording, feature, event['start_s'], event['result_s'], line)
    profile = recording.settings['profile']
    truth = sorted((stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
                   for m in recording.messages('/sim/truth'))
    if 'feature_id' in event:
        truth = [s for s in truth if event.get('start_s', -math.inf) <= s[0] <= event.get('result_s', math.inf)]
    zone = next(z for z in recording.scene['snapshot']['zones'] if z['id'] == event['zone_id'])
    polygon = [tuple(p) for p in zone['polygon']]
    until = occupied_until(recording.settings['truth_observer']['parameters'], event['zone_id'])

    def inside(sample):
        return overlap(footprint(sample[1:], profile['footprint_front'], profile['footprint_rear'],
                                 profile['footprint_half_width']), polygon)

    ledger.check(event_id, 'outside_while_occupied',
                 until is None or not any(sample[0] < until and inside(sample) for sample in truth))
    ledger.check(event_id, 'entered_after_crossing_cleared',
                 crossed is not None and (until is None or crossed >= until))
    seen, seen_s = last_full_observation(recording, event['zone_id'], crossed) if crossed is not None \
        else (None, None)
    # The clear view the car went on must not be older than the sensor timeout plus the time the
    # release window takes to drive.
    ledger.check(event_id, 'seen_clear_before_entry',
                 seen == 1 and crossed - seen_s <= event['sensor_timeout_s'] + event['release_window_s'])
    if 'hold_start_s' in event:
        held, _ = last_full_observation(recording, event['zone_id'], event['hold_start_s'])
        ledger.check(event_id, 'occupied_while_held', held == 2)
        ledger.check(event_id, 'entered_after_hold', crossed is not None and crossed > event['hold_end_s'])
    if route_rules(recording.settings)['crosswalk_full_stop']:
        if crossed is not None:
            full_stop_checks(event, recording, ledger, line, crossed)
    elif 'hold_start_s' not in event and crossed is not None:
        ledger.check(event_id, 'no_standstill_before_entry', roundabout_events.moving_until(
            truth, event['start_s'], crossed, event['standstill_speed_mps']))
