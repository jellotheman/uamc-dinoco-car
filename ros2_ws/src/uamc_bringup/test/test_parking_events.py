import math
from types import SimpleNamespace

from uamc_bringup import parking_events as events
from uamc_bringup import scorer_core as core

BAY = {'x': 10.19, 'y': 0.546, 'yaw': 3.1416, 'length_m': 0.765, 'width_m': 0.35}
PROFILE = {'footprint_front': 0.30, 'footprint_rear': 0.10, 'footprint_half_width': 0.125}


def header(t):
    return SimpleNamespace(stamp=SimpleNamespace(sec=int(t), nanosec=int(round((t % 1) * 1e9))))


def truth(t, x, y, angle):
    return SimpleNamespace(header=header(t), pose=SimpleNamespace(
        position=SimpleNamespace(x=x, y=y),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(angle / 2), w=math.cos(angle / 2))))


def status(t, phase, reason):
    return SimpleNamespace(header=header(t), phase=phase, reason=reason)


def bays(t, occupancy, valid=True, bay_id='bay_s2'):
    return SimpleNamespace(header=header(t), meta=SimpleNamespace(valid=valid), bays=[
        SimpleNamespace(bay_id=bay_id, occupancy=occupancy)])


def recording(truth_messages, status_messages=(), bay_messages=(), cars=()):
    topics = {'/sim/truth': list(truth_messages), '/mission/status': list(status_messages),
              '/perception/bays': list(bay_messages)}
    return SimpleNamespace(
        settings={'profile': PROFILE},
        scene={'index': {'parking_bays': {'bay_s2': BAY}}, 'scene_manifest': {'parked_cars': list(cars)}},
        messages=lambda name: topics.get(name, []))


def event(case='free', **changes):
    base = {'id': 'bay_s2', 'kind': 'parking', 'case': case, 'start_s': 0.0, 'result_s': 4.0,
            'standstill_speed_mps': 0.015}
    base.update(changes)
    return base


def score(recorded, **changes):
    ledger = core.evaluate_events([event(**changes)], recorded, core.Ledger())
    return ledger.verdict()['events']['bay_s2']['checks']


def test_clearance_is_the_smallest_distance_of_a_corner_to_a_line_and_negative_outside():
    inside = events.rectangle(BAY['x'], BAY['y'], BAY['yaw'], 0.6, 0.25)
    assert math.isclose(events.bay_clearance(inside, BAY), 0.05, abs_tol=1e-6)
    shifted = events.rectangle(BAY['x'], BAY['y'] + 0.09, BAY['yaw'], 0.6, 0.25)
    assert events.bay_clearance(shifted, BAY) < 0.0
    assert math.isclose(events.bay_clearance(shifted, BAY), 0.05 - 0.09, abs_tol=1e-6)


def test_heading_error_wraps_around_a_half_turn():
    assert math.isclose(events.heading_error(-3.1416, 3.1416), 0.0, abs_tol=1e-3)
    assert math.isclose(events.heading_error(3.0, 3.1416), 0.1416, abs_tol=1e-9)


def test_overlap_needs_area_in_common_not_a_shared_edge():
    square = events.rectangle(0.0, 0.0, 0.0, 1.0, 1.0)
    assert events.overlap(square, events.rectangle(0.9, 0.0, 0.3, 1.0, 1.0))
    assert not events.overlap(square, events.rectangle(1.0, 0.0, 0.0, 1.0, 1.0))
    assert not events.overlap(square, events.rectangle(3.0, 0.0, 0.0, 1.0, 1.0))


def test_the_scorer_takes_its_criteria_from_the_task_definition():
    assert events.CLEARANCE_M == 0.01
    assert math.isclose(events.HEADING_RAD, math.radians(8.0))


def test_final_standstill_needs_samples_and_a_low_speed():
    still = [(t / 10, 1.0, 0.0, 0.0) for t in range(10)]
    assert events.final_standstill(still, 0.9, 0.4, 0.015)
    moving = [(t / 10, t * 0.01, 0.0, 0.0) for t in range(10)]
    assert not events.final_standstill(moving, 0.9, 0.4, 0.015)
    assert not events.final_standstill(still[:1], 0.0, 0.4, 0.015)


def test_a_free_bay_is_scored_on_the_final_pose():
    good = [truth(0.0, 10.6, 0.9, math.pi), truth(1.0, 10.4, 0.7, math.pi)] + \
        [truth(2.0 + t / 10, 10.29, 0.546, 3.1416) for t in range(25)]
    checks = score(recording(good), result_s=4.4)
    assert all(checks.values()), checks
    # The provisional criteria are the task definition's: 8 degrees and 1 cm to every line.
    off = good[:2] + [truth(2.0 + t / 10, 10.29, 0.546, 3.1416 + math.radians(7)) for t in range(25)]
    assert score(recording(off), result_s=4.4)['heading_within_limit']
    crooked = good[:2] + [truth(2.0 + t / 10, 10.29, 0.546, 3.1416 + math.radians(9)) for t in range(25)]
    assert not score(recording(crooked), result_s=4.4)['heading_within_limit']
    near = good[:2] + [truth(2.0 + t / 10, 10.29, 0.546 + 0.035, 3.1416) for t in range(25)]
    assert score(recording(near), result_s=4.4)['footprint_inside_marks']
    close = good[:2] + [truth(2.0 + t / 10, 10.29, 0.546 + 0.045, 3.1416) for t in range(25)]
    assert not score(recording(close), result_s=4.4)['footprint_inside_marks']
    rolling = good[:2] + [truth(2.0 + t / 10, 10.29 + 0.01 * t, 0.546, 3.1416) for t in range(25)]
    assert not score(recording(rolling), result_s=4.4)['standstill_at_end']


def test_touching_a_parked_car_fails_even_with_a_good_final_pose():
    car = {'name': 'parked_bay_s1', 'pose': [9.405, 0.546, 3.1416], 'size_m': [0.36, 0.20, 0.10]}
    good = [truth(0.0, 10.6, 0.9, math.pi), truth(1.0, 9.6, 0.546, math.pi)] + \
        [truth(2.0 + t / 10, 10.29, 0.546, 3.1416) for t in range(25)]
    assert not score(recording(good, cars=[car]), result_s=4.4)['no_contact_with_parked_cars']
    assert score(recording(good[:1] + good[2:], cars=[car]), result_s=4.4)['no_contact_with_parked_cars']


def refusal(case, x=10.9, y=0.9, reason='Bay occupied: not entering', occupancy=2, phase='refused_bay'):
    held = [truth(t / 10, x, y, math.pi) for t in range(0, 40)]
    return recording(held, [status(1.0, phase, reason)], [bays(0.5, occupancy)])


def test_a_refusal_holds_on_the_road_with_its_reason_and_never_enters():
    for case, reason, occupancy in (('occupied', 'Bay occupied: not entering', 2),
                                    ('uncertain', 'Bay not seen free: not entering', 0)):
        checks = score(refusal(case, reason=reason, occupancy=occupancy), case=case,
                       hold_start_s=1.0, hold_end_s=3.0)
        assert all(checks.values()), (case, checks)


def test_a_refusal_fails_for_entering_a_wrong_reason_or_a_wrong_observation():
    base = dict(case='occupied', hold_start_s=1.0, hold_end_s=3.0)
    assert not score(refusal('occupied', x=10.3, y=0.6), **base)['never_entered_bay']
    assert not score(refusal('occupied', reason='Waiting'), **base)['refusal_reason_recorded']
    assert not score(refusal('occupied', phase='approach_bay'), **base)['refusal_reason_recorded']
    assert not score(refusal('occupied', occupancy=1), **base)['bay_observation_matches_case']
    assert not score(refusal('uncertain', reason='Bay occupied: not entering'), case='uncertain',
                     hold_start_s=1.0, hold_end_s=3.0)['refusal_reason_recorded']
