"""Roundabout scorer: the yield-line geometry of the signal evaluator, plus the ring zone, the
assigned exit and "no standstill before the entry", all keyed by overlay IDs."""
import math

from uamc_bringup import signal_events
from uamc_bringup.scorer_core import evaluator, stamp, visit_key, yaw


def visited_edges(messages, begin, end):
    """Edge IDs of the car's true route position in time order, repeats dropped."""
    result = []
    for message in sorted(messages, key=lambda m: stamp(m.header)):
        if begin <= stamp(message.header) <= end and (not result or result[-1] != message.edge_id):
            result.append(message.edge_id)
    return result


def moving_until(truth, begin, end, standstill_speed, window_s=0.1):
    """Once the car has started moving after `begin`, its truth speed stays above
    `standstill_speed` until `end`. Truth is (time, x, y, yaw); speed is taken over `window_s`."""
    samples = [sample for sample in truth if begin <= sample[0] <= end]
    started = False
    for index, sample in enumerate(samples):
        later = next((other for other in samples[index + 1:] if other[0] - sample[0] >= window_s), None)
        if later is None:
            break
        speed = math.dist(sample[1:3], later[1:3]) / (later[0] - sample[0])
        if speed > standstill_speed:
            started = True
        elif started:
            return False
    return started


def ring_observation(recording, zone_id, at, timeout_s):
    """(occupancy, coverage) of the ring zone in the latest observation at or before `at` that is
    fresh; None when there is none."""
    messages = sorted((m for m in recording.messages('/perception/zones') if stamp(m.header) <= at),
                      key=lambda m: stamp(m.header))
    if not messages or at - stamp(messages[-1].header) > timeout_s or not messages[-1].meta.valid:
        return None
    rows = [item for item in messages[-1].zones if item.zone_id == zone_id]
    return (rows[0].occupancy, rows[0].coverage) if len(rows) == 1 else None


def cleared_after(recording, zone_id, after):
    """Time of the first fully observed clear observation of the ring zone after `after`."""
    for message in sorted(recording.messages('/perception/zones'), key=lambda m: stamp(m.header)):
        if stamp(message.header) > after and message.meta.valid and any(
                item.zone_id == zone_id and item.occupancy == 1 and item.coverage == 1.0
                for item in message.zones):
            return stamp(message.header)
    return None


def route_entry(snapshot):
    """The roundabout whose entry the planned route drives, that entry and its yield line ID."""
    route = snapshot['planned_route']['edges']
    passes = {item['id']: sorted(item['s']) for item in snapshot['planned_route']['landmarks']}
    for roundabout in snapshot['roundabouts']:
        edges = [entry['edge'] for entry in roundabout['entries']]
        n = sum(route.count(edge) for edge in edges)
        line_s = sorted(s for line in snapshot['stop_lines'] if line['edge'] in edges
                        for s in passes.get(line['id'], []))
        if n >= 2:
            raise ValueError(f"Route enters roundabout '{roundabout['id']}' {n} times (yield lines at s "
                             f"{', '.join(f'{s:.2f}' for s in line_s)}); the scorer binds one visit per roundabout")
    matches = [(roundabout, entry) for roundabout in snapshot['roundabouts']
               for entry in roundabout['entries'] if entry['edge'] in route]
    if len(matches) != 1:
        raise ValueError(f'Expected one roundabout entry on the route, found {len(matches)}')
    roundabout, entry = matches[0]
    lines = [line['id'] for line in snapshot['stop_lines']
             if line['edge'] == entry['edge'] and line['kind'] == 'yield']
    if len(lines) != 1:
        raise ValueError(f'Expected one yield line on the entry edge, found {len(lines)}')
    return roundabout, entry, lines[0]


def route_entries(snapshot):
    """Each pass of the planned route over a roundabout entry's yield line, in route order: dicts
    with key, visit (per yield line), roundabout, entry, line_id, zone_id, exit_edge (the first ring
    exit after that entry), other_exit_edges and s."""
    route = snapshot['planned_route']['edges']
    passes = {item['id']: sorted(item['s']) for item in snapshot['planned_route']['landmarks']}
    found = []
    for roundabout in snapshot['roundabouts']:
        exits = [port['edge'] for port in roundabout['exits']]
        own = any(entry.get('zone') for entry in roundabout['entries'])
        for entry in roundabout['entries']:
            indices = [index for index, edge in enumerate(route) if edge == entry['edge']]
            if not indices:
                continue
            zone = entry.get('zone') if own else roundabout['ring_zone']
            if own and not zone:
                raise ValueError(f"Route enters roundabout '{roundabout['id']}' at entry '{entry['id']}', "
                                 'which names no zone')
            lines = [line['id'] for line in snapshot['stop_lines']
                     if line['edge'] == entry['edge'] and line['kind'] == 'yield']
            if len(lines) != 1:
                raise ValueError(f'Expected one yield line on the entry edge, found {len(lines)}')
            line_s = passes.get(lines[0], [])
            if len(line_s) != len(indices):
                raise ValueError(f"Entry '{entry['id']}' is driven {len(indices)} times but its yield line "
                                 f"is passed {len(line_s)} times")
            for visit, (index, s) in enumerate(zip(indices, line_s), 1):
                taken = next((edge for edge in route[index + 1:] if edge in exits), None)
                if taken is None:
                    raise ValueError('The planned route leaves the ring on no exit')
                found.append({'key': visit_key(lines[0], visit), 'visit': visit, 'roundabout': roundabout,
                              'entry': entry, 'line_id': lines[0], 'zone_id': zone,
                              'exit_edge': taken, 'other_exit_edges': [e for e in exits if e != taken], 's': s})
    if not found:
        raise ValueError('Expected one roundabout entry on the route, found 0')
    return sorted(found, key=lambda item: item['s'])


@evaluator('roundabout')
def roundabout(event, recording, ledger):
    event_id = event['id']
    # The yield line is judged like a stop line: front crossed, and held short of it while waiting.
    signal_events.signal_junction(event, recording, ledger)
    timeout = event['sensor_timeout_s']
    zone = event['ring_zone_id']
    crossed = event['crossed_s']
    if crossed is not None:
        seen = ring_observation(recording, zone, crossed, timeout)
        ledger.check(event_id, 'ring_clear_at_entry', seen == (1, 1.0))
    if event['case'] == 'wait':
        held = ring_observation(recording, zone, event['hold_start_s'], timeout)
        ledger.check(event_id, 'ring_occupied_while_held', held == (2, 1.0))
        cleared = cleared_after(recording, zone, event['hold_start_s'])
        ledger.check(event_id, 'entered_after_ring_cleared',
                     crossed is not None and cleared is not None and crossed >= cleared
                     and crossed > event['hold_end_s'])
    elif crossed is not None:
        truth = sorted((stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
                       for m in recording.messages('/sim/truth'))
        ledger.check(event_id, 'no_standstill_before_entry',
                     moving_until(truth, event['start_s'], crossed, event['standstill_speed_mps']))
    edges = visited_edges(recording.messages('/sim/route_truth'), event['start_s'], event['result_s'])
    wanted = str(event['exit_edge'])
    others = {str(edge) for edge in event['other_exit_edges']}
    # The first exit edge the car drives is the assigned one (a route may go on past it, T12).
    taken = next((edge for edge in edges if edge == wanted or edge in others), None)
    ledger.check(event_id, 'left_on_assigned_exit', taken == wanted)
    ledger.check(event_id, 'no_other_exit_taken', not (others & set(edges)))
