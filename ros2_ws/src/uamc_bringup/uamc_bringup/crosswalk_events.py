"""Route crosswalk scorer (T12): REQ-BASIC-02 on a route, keyed by the overlay crosswalk ID.

The car stays outside the crossing while the sim schedule has someone on it, enters only after
they have left and after it last saw the crossing clear, and either holds short of the crosswalk
(the case that puts someone on it) or crosses it without stopping. The hold is judged like a stop
line's (`signal_events`), on the crosswalk's near edge. Everything comes from the recorded truth,
course and truth observer settings; nothing from the car's own estimate.
"""
import math

from uamc_bringup import roundabout_events, signal_events
from uamc_bringup.parking_events import overlap
from uamc_bringup.scorer_core import evaluator, footprint, stamp, yaw


def near_edge(crosswalk):
    """The crosswalk's near edge as a line pose, from the world index (centre, yaw, length)."""
    c, s = math.cos(crosswalk['yaw']), math.sin(crosswalk['yaw'])
    half = crosswalk['length_m'] / 2
    return {'x': crosswalk['x'] - c * half, 'y': crosswalk['y'] - s * half, 'yaw': crosswalk['yaw']}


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


@evaluator('route_crosswalk')
def route_crosswalk(event, recording, ledger):
    event_id = event['id']
    crosswalk = recording.scene['index']['crosswalks'][event_id]
    line = near_edge(crosswalk)
    signal_events.signal_junction({**event, 'line_pose': line, 'cross_required': True}, recording, ledger)
    crossed = signal_events.first_crossing(recording, event_id, event['start_s'], event['result_s'], line)
    profile = recording.settings['profile']
    truth = sorted((stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
                   for m in recording.messages('/sim/truth'))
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
    elif crossed is not None:
        ledger.check(event_id, 'no_standstill_before_entry', roundabout_events.moving_until(
            truth, event['start_s'], crossed, event['standstill_speed_mps']))
