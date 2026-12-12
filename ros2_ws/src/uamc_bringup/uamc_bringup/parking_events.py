"""Parking scorer: the final pose, the parked cars and the refusals, judged from sim truth.

The pass criteria are the provisional practice ones (the footprint inside the marks with a minimum
distance to every line, heading within a limit of the bay, measured standstill). The numbers belong
to the parking task definition (`uamc_task`, read through its registry), so the scorer and the
car's own check cannot drift apart. Everything is keyed
by the overlay's bay ID and read from the recorded truth and course, not from the car's own pose.
"""
import math

from uamc_bringup.scorer_core import evaluator, footprint, stamp, yaw
from uamc_task import tasks

CLEARANCE_M = tasks.bay_pose('parking')['min_clearance_m']
HEADING_RAD = math.radians(tasks.bay_pose('parking')['max_heading_deg'])
STANDSTILL_WINDOW_S = 0.4
# The occupancy the truth observer reports for the bay in the refusing cases (BayState).
OBSERVED = {'occupied': 2, 'uncertain': 0}
REASON = {'occupied': 'occupied', 'uncertain': 'not seen free'}


def rectangle(x, y, angle, length, width):
    """Corners of a rectangle centred at (x, y) with `length` along `angle`."""
    c, s = math.cos(angle), math.sin(angle)
    return [(x + u * c - v * s, y + u * s + v * c)
            for u, v in ((-length / 2, -width / 2), (length / 2, -width / 2),
                         (length / 2, width / 2), (-length / 2, width / 2))]


def bay_clearance(corners, bay):
    """The smallest distance from a corner to the bay's lines, negative for a corner outside."""
    c, s = math.cos(bay['yaw']), math.sin(bay['yaw'])
    worst = math.inf
    for x, y in corners:
        u = (x - bay['x']) * c + (y - bay['y']) * s
        v = -(x - bay['x']) * s + (y - bay['y']) * c
        worst = min(worst, bay['length_m'] / 2 - abs(u), bay['width_m'] / 2 - abs(v))
    return worst


def heading_error(car_yaw, bay_yaw):
    return abs(math.remainder(car_yaw - bay_yaw, 2 * math.pi))


def overlap(first, second):
    """Whether two convex polygons (corner lists) overlap (separating axis test)."""
    for polygon in (first, second):
        for (ax, ay), (bx, by) in zip(polygon, polygon[1:] + polygon[:1]):
            axis = (ay - by, bx - ax)
            spans = [[x * axis[0] + y * axis[1] for x, y in other] for other in (first, second)]
            if max(spans[0]) <= min(spans[1]) or max(spans[1]) <= min(spans[0]):
                return False
    return True


def final_standstill(truth, end, window_s, speed_limit):
    """The truth speed over the last `window_s` before `end` stays at or below `speed_limit`."""
    samples = [sample for sample in truth if end - window_s <= sample[0] <= end]
    if len(samples) < 2 or samples[-1][0] - samples[0][0] < window_s * 0.5:
        return False
    return all(math.dist(a[1:3], b[1:3]) / (b[0] - a[0]) <= speed_limit
               for a, b in zip(samples, samples[1:]) if b[0] > a[0])


def latest_before(messages, at):
    earlier = [m for m in messages if stamp(m.header) <= at]
    return max(earlier, key=lambda m: stamp(m.header)) if earlier else None


@evaluator('parking')
def parking(event, recording, ledger):
    event_id, case = event['id'], event['case']
    profile = recording.settings['profile']
    bay = recording.scene['index']['parking_bays'][event_id]
    manifest = recording.scene.get('scene_manifest', {})
    cars = [rectangle(car['pose'][0], car['pose'][1], car['pose'][2], car['size_m'][0], car['size_m'][1])
            for car in manifest.get('parked_cars', [])]
    truth = sorted((stamp(m.header), m.pose.position.x, m.pose.position.y, yaw(m.pose.orientation))
                   for m in recording.messages('/sim/truth')
                   if event['start_s'] <= stamp(m.header) <= event['result_s'])
    ledger.check(event_id, 'truth_recorded', len(truth) > 1)
    if len(truth) < 2:
        return

    def corners(sample):
        return footprint(sample[1:], profile['footprint_front'], profile['footprint_rear'],
                         profile['footprint_half_width'])

    bay_polygon = rectangle(bay['x'], bay['y'], bay['yaw'], bay['length_m'], bay['width_m'])
    entered = any(overlap(corners(sample), bay_polygon) for sample in truth)
    if case == 'free':
        final = truth[-1]
        clearance = bay_clearance(corners(final), bay)
        error = heading_error(final[3], bay['yaw'])
        ledger.metric(event_id, 'final_line_clearance_m', clearance)
        ledger.metric(event_id, 'final_heading_error_deg', math.degrees(error))
        ledger.check(event_id, 'entered_bay', entered)
        ledger.check(event_id, 'footprint_inside_marks', clearance >= event.get('clearance_m', CLEARANCE_M))
        ledger.check(event_id, 'heading_within_limit', error <= event.get('heading_rad', HEADING_RAD))
        ledger.check(event_id, 'standstill_at_end',
                     final_standstill(truth, event['result_s'], STANDSTILL_WINDOW_S,
                                      event['standstill_speed_mps']))
        ledger.check(event_id, 'no_contact_with_parked_cars',
                     not any(overlap(corners(sample), car) for sample in truth for car in cars))
        return
    # A refusal: the car stops on the road and never enters, with the reason given.
    ledger.check(event_id, 'never_entered_bay', not entered)
    begin, end = event['hold_start_s'], event['hold_end_s']
    held = [sample for sample in truth if begin <= sample[0] <= end]
    ledger.check(event_id, 'held_stationary',
                 len(held) > 1 and max(math.dist(held[0][1:3], sample[1:3]) for sample in held) <= 0.02)
    bays = latest_before(recording.messages('/perception/bays'), begin)
    rows = [row for row in (bays.bays if bays is not None and bays.meta.valid else [])
            if row.bay_id == event_id]
    ledger.check(event_id, 'bay_observation_matches_case',
                 len(rows) == 1 and rows[0].occupancy == OBSERVED[case])
    ledger.check(event_id, 'refusal_reason_recorded', any(
        m.phase == 'refused_bay' and REASON[case] in m.reason and 'not entering' in m.reason
        for m in recording.messages('/mission/status') if begin <= stamp(m.header) <= end))
