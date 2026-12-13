"""Signal junction scorer: truth footprint against the recorded stop-line geometry."""
from itertools import pairwise
import math

from uamc_bringup.scorer_core import (
    bracket, corner_envelope, evaluator, footprint, lower_margin, route_rules, stamp, visit_key, yaw)


# The stopping tolerance on top of the hold's stop distance, in metres.
HOLD_TOLERANCE_M = 0.05


def hold_clearance_limit(settings):
    """The hold starts within the handler's stop distance (front overhang plus stop target) of the
    route-derived stop target, which sits a route margin before the stop point (the recorded
    `route_margin_m`); the extra 0.05 m is stopping tolerance."""
    return (settings['profile']['footprint_front'] + settings['limits']['stop_target_m'] +
            route_rules(settings)['route_margin_m'] + HOLD_TOLERANCE_M)


@evaluator('signal_junction')
def signal_junction(event, recording, ledger):
    """The front crossed the line, and a hold stayed short of its stop point. The line is the
    overlay stop line of the event's ID, or `line_pose` ({x, y, yaw}) for a line that is no stop
    line (a crosswalk's near edge, T12). The stop point is the line, or `hold_line_pose` when the
    hold stays short of the crosswalk before the line (`crosswalk_events.hold_line`, T12 rules)."""
    event_id = event['id']
    feature = event.get('feature_id', event_id)
    profile = recording.settings['profile']
    line = event.get('line_pose') or recording.scene['index']['stop_lines'][feature]
    hold_line = event.get('hold_line_pose') or line
    truth = sorted((stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
                   for m in recording.messages('/sim/truth'))
    if 'feature_id' in event:
        truth = [s for s in truth if event.get('start_s', -math.inf) <= s[0] <= event.get('result_s', math.inf)]

    def corners(sample):
        return footprint(sample[1:], profile['footprint_front'], profile['footprint_rear'],
                         profile['footprint_half_width'])

    def margin_to(pose):
        direction = math.cos(pose['yaw']), math.sin(pose['yaw'])
        return lambda sample: min((pose['x'] - x) * direction[0] + (pose['y'] - y) * direction[1]
                                  for x, y in corners(sample))

    margin = margin_to(hold_line)
    if event.get('cross_required'):
        ledger.check(event_id, 'front_crossed', bool(truth) and min(map(margin_to(line), truth)) < 0.0)
    if 'hold_start_s' not in event:
        return
    begin, end = event['hold_start_s'], event['hold_end_s']
    try:
        intervals = bracket(truth, begin, end)
        if not intervals or any(b[0] <= a[0] or b[0] - a[0] > event['max_truth_gap_s']
                                for a, b in intervals):
            raise ValueError('Truth samples have a gap or are out of order')
    except (IndexError, ValueError):
        ledger.check(event_id, 'truth_covers_hold', False)
        return
    ledger.check(event_id, 'truth_covers_hold', True)
    _, corner_speed = corner_envelope(profile)
    clearance = lower_margin(intervals, margin, corner_speed, event['position_uncertainty_m'])
    samples = [intervals[0][0], *(end_sample for _, end_sample in intervals)]
    first = corners(samples[0])
    motion = max(math.dist(a, b) for sample in samples for a, b in zip(first, corners(sample)))
    ledger.metric(event_id, 'min_front_clearance_m', clearance)
    ledger.metric(event_id, 'hold_footprint_motion_m', motion)
    ledger.check(event_id, 'front_stays_before_line', clearance >= 0.0)
    ledger.check(event_id, 'held_at_line',
                 clearance <= event.get('hold_clearance_limit_m', hold_clearance_limit(recording.settings)))
    ledger.check(event_id, 'held_stationary', motion <= event.get('hold_motion_limit_m', 0.05))


def route_binding(snapshot):
    """The signal the planned route passes: its stop line, signal, movement and the junction exit
    zone of that movement, as overlay IDs."""
    route = snapshot['planned_route']
    steps = list(pairwise(route['edges']))
    passes = {item['id']: sorted(item['s']) for item in route['landmarks']}
    for signal in snapshot['signals']:
        line_s = passes.get(signal['stop_line'], [])
        taken = sum(steps.count((m['from_edge'], m['to_edge'])) for m in signal['movements'])
        n = max(len(line_s), taken)
        if n >= 2:
            raise ValueError(f"Route passes signal '{signal['id']}' {n} times (stop line "
                             f"'{signal['stop_line']}' at s {', '.join(f'{s:.2f}' for s in line_s)}); "
                             'the scorer binds one visit per signal')
    pairs = set(pairwise(snapshot['planned_route']['edges']))
    matches = [(signal, movement, zone) for signal in snapshot['signals']
               for movement in signal['movements']
               if (movement['from_edge'], movement['to_edge']) in pairs
               for zone in snapshot['zones'] if zone['kind'] == 'junction_exit'
               and movement['to_edge'] in zone['edges']]
    if len(matches) != 1:
        raise ValueError(f'Expected one signal route binding, found {len(matches)}')
    signal, movement, zone = matches[0]
    return signal['stop_line'], signal['id'], movement['id'], zone['id']


def route_bindings(snapshot):
    """Each pass of the planned route over a signal's stop line, in route order, bound to the
    movement taken after it and its junction exit zone: dicts with key, visit, line_id, signal_id,
    movement_id, exit_zone_id and s. Line passes and movement passes are paired in route order."""
    route = snapshot['planned_route']
    steps = list(pairwise(route['edges']))
    passes = {item['id']: sorted(item['s']) for item in route['landmarks']}
    found = []
    for signal in snapshot['signals']:
        line_s = passes.get(signal['stop_line'], [])
        taken = [movement for pair in steps for movement in signal['movements']
                 if pair == (movement['from_edge'], movement['to_edge'])]
        if not line_s or not taken:
            continue
        if len(line_s) != len(taken):
            raise ValueError(f"Signal '{signal['id']}': stop line passes at s "
                             f"{', '.join(f'{s:.2f}' for s in line_s)} do not match {len(taken)} movements taken")
        for visit, (s, movement) in enumerate(zip(line_s, taken), 1):
            zones = [zone for zone in snapshot['zones']
                     if zone['kind'] == 'junction_exit' and movement['to_edge'] in zone['edges']]
            if len(zones) != 1:
                raise ValueError(f'Expected one signal route binding, found {len(zones)}')
            found.append({'key': visit_key(signal['stop_line'], visit), 'visit': visit,
                          'line_id': signal['stop_line'], 'signal_id': signal['id'],
                          'movement_id': movement['id'], 'exit_zone_id': zones[0]['id'], 's': s})
    if not found:
        raise ValueError('Expected one signal route binding, found 0')
    return sorted(found, key=lambda binding: binding['s'])


def junction_checks(event, trace, recording, ledger):
    """The run-level signal checks: the crossing matches the case, and what was observed at the
    hold and on entry."""
    case, line_id = event['case'], event['id']
    crossed = first_crossing(recording, line_id, trace['start_s'], trace['result_s'])
    ledger.check('run', 'crossing_matches_scenario',
                 valid_crossing(case, crossed, trace.get('hold_end_s')))
    if case != 'green':
        signal_observation_checks(event, recording, ledger)
    if case in ('green', 'red_green') and crossed is not None:
        signal_observation_checks({**event, 'id': line_id + '#entry', 'case': 'green', 'hold_start_s': crossed},
                                  recording, ledger)
    return crossed


def signal_observation_checks(event, recording, ledger):
    """Check which selected observations were available at the held pose."""
    event_id, case, at = event['id'], event['case'], event['hold_start_s']
    timeout = event['sensor_timeout_s']
    signals = sorted((m for m in recording.messages('/perception/signals') if stamp(m.header) <= at),
                     key=lambda m: stamp(m.header))
    zones = sorted((m for m in recording.messages('/perception/zones') if stamp(m.header) <= at),
                   key=lambda m: stamp(m.header))
    latest_signal = signals[-1] if signals else None
    latest_zone = zones[-1] if zones else None
    rows = [item for item in (latest_signal.signals if latest_signal and latest_signal.meta.valid else [])
            if item.signal_id == event['signal_id'] and item.movement_id == event['movement_id']]
    zone_rows = [item for item in (latest_zone.zones if latest_zone and latest_zone.meta.valid else [])
                 if item.zone_id == event['exit_zone_id']]
    signal_age = at - stamp(latest_signal.header) if latest_signal else math.inf
    zone_age = at - stamp(latest_zone.header) if latest_zone else math.inf
    expected_signal = {'red': 1, 'red_green': 1, 'yellow': 2, 'unknown': 0,
                       'stale': 3, 'blocked': 3, 'green': 3}.get(case)
    ledger.check(event_id, 'selected_signal_observed',
                 len(rows) == 1 and rows[0].state == expected_signal)
    ledger.check(event_id, 'signal_freshness_matches_case',
                 latest_signal is not None and (signal_age > timeout if case == 'stale' else 0 <= signal_age <= timeout))
    ledger.check(event_id, 'selected_exit_observed',
                 len(zone_rows) == 1 and 0 <= zone_age <= timeout
                 and zone_rows[0].coverage == 1.0
                 and zone_rows[0].occupancy == (2 if case == 'blocked' else 1))
    if case == 'red_green':
        later = [item for message in recording.messages('/perception/signals')
                 if event['hold_end_s'] < stamp(message.header) <= event['result_s'] and message.meta.valid
                 for item in message.signals
                 if item.signal_id == event['signal_id'] and item.movement_id == event['movement_id']]
        ledger.check(event_id, 'green_observed_after_hold', any(item.state == 3 for item in later))


def valid_crossing(case, crossed_s, hold_end_s):
    """A releasing case crosses; a permanent hold never enters before Stop."""
    if case == 'green':
        return crossed_s is not None
    if case == 'red_green':
        return crossed_s is not None and hold_end_s is not None and crossed_s > hold_end_s
    return crossed_s is None


def first_crossing(recording, line_id, begin, end, line=None):
    """When the truth footprint first passed the stop line `line_id` (or the pose `line`)."""
    line = line or recording.scene['index']['stop_lines'][line_id]
    direction = math.cos(line['yaw']), math.sin(line['yaw'])
    profile = recording.settings['profile']
    for message in sorted(recording.messages('/sim/truth'), key=lambda m: stamp(m.header)):
        at = stamp(message.header)
        if at < begin or at > end:
            continue
        pose = message.pose
        polygon = footprint((pose.position.x, pose.position.y, yaw(pose.orientation)),
                            profile['footprint_front'], profile['footprint_rear'], profile['footprint_half_width'])
        if min((line['x'] - x) * direction[0] + (line['y'] - y) * direction[1]
               for x, y in polygon) < 0.0:
            return stamp(message.header)
    return None
