"""Focused normalized evidence checks for Basic full-footprint scoring."""

from collections import defaultdict
from copy import deepcopy
import json
import math
from pathlib import Path
from runpy import run_path
from types import SimpleNamespace

from pytest import fixture, raises
from uamc_sim.practice_scene import practice_scene


@fixture(params=['archived', 'derived'])
def course(request):
    """The scorer on the scene an archived recording holds (the old scene JSON, read through the legacy
    reader) and on the scene a session derives now: the verdicts are the same."""
    package = Path(__file__).resolve().parents[1]
    scorer = run_path(str(package / 'scripts/score_basic'))
    sim = package.parent / 'uamc_sim'
    scene = (json.loads((sim / 'test/data/legacy_basic_scene.json').read_text())
             if request.param == 'archived' else practice_scene('basic', sim))
    # Use labeled sample poses. The fixture exercises scoring, not vehicle dynamics.
    profile = {
        'profile_revision': 'fixture', 'footprint_front': 0.30, 'footprint_rear': 0.10,
        'footprint_half_width': 0.125, 'max_speed': 0.24, 'max_steering': 0.50,
        'wheelbase': 0.232,
    }
    settings = {
        'task': 'basic_heat', 'scene': scene, 'profile': profile, 'obstacle': 'in_path',
        'session_id': 'fixture', 'revision': 'fixture',
        'limits': {'standstill_speed_mps': 0.015, 'standstill_dwell_s': 0.45, 'sensor_timeout_s': 0.35},
    }
    m = scorer['limits_for_score'](settings)
    waypoints = [
        (1.0, 0.0, 0.0), (4.5, 0.60, 0.0), (5.5, 0.60, 0.0),
        (12.5, 1.76, 0.0), (13.5, 1.76, 0.0), (19.5, 2.80, 0.0),
        (20.5, 2.80, 0.0), (24.5, 3.43, 0.10), (30.5, 4.40, 0.10),
        (34.5, 5.05, 0.0), (37.5, 5.46, 0.0), (39.5, 5.46, 0.0),
    ]
    samples = [waypoints[0] + (0.0,)]
    for a, b in zip(waypoints, waypoints[1:]):
        count = round((b[0] - a[0]) * 50)
        samples.extend(
            tuple(x + (y - x) * step / count for x, y in zip(a, b)) + (0.0,)
            for step in range(1, count + 1)
        )
    trace = {
        'case': 'nominal', 'start_s': 1.1, 'result_s': 38.5, 'run_id': 'run',
        'start_count': 1, 'accepted_start_count': 1, 'result_count': 1, 'outcome': 1,
        'run_identity_matches': True, 'hold_and_source_evidence_valid': True,
        'neutral_and_no_restart_after_result': True,
        'intersection_hold_s': (4.6, 5.2), 'intersection_permit_s': 5.4,
        'crossing_hold_s': (12.6, 13.1), 'actor_removal_requested_s': 13.12,
        'actor_removal_confirmed_s': 13.25, 'crossing_permit_s': 13.4,
        'bypass_permit_s': 20.4, 'returned_s': 34.5,
    }

    def score(samples=samples, trace=trace):
        return scorer['score_basic'](settings, m, samples, trace)

    def ledger(samples=samples, trace=trace):
        return scorer['evaluate_basic'](settings, m, samples, trace)

    score.ledger = ledger
    # The events of the three marks are keyed by the overlay IDs of a derived scene, by the fixed names
    # an archived scene had.
    score.names = (
        {'stop_line': 'stop_line', 'crosswalk': 'crosswalk', 'finish': 'finish_band'}
        if request.param == 'archived' else
        {'stop_line': 'basic_stop_line', 'crosswalk': 'basic_crosswalk', 'finish': 'basic_finish'})
    score.report = lambda: scorer['basic_report'](settings, samples, trace, ledger())
    return samples, trace, score


def test_control_reaches_all_geometry_gates(course):
    _, _, score = course
    report = score()
    assert report['pass'], report
    assert all(t is not None for t in report['metrics']['crosswalk_entry_bounds_s'])


def test_events_group_the_checks_the_report_carries_and_agree_with_its_verdict(course):
    _, _, score = course
    report, verdict = score.report(), score.ledger().verdict()
    assert verdict['pass'] is report['pass'] is True
    names = score.names
    assert list(verdict['events']) == [
        'run', names['stop_line'], names['crosswalk'], 'bypass_zone', names['finish'], 'course_containment']
    assert [event['kind'] for event in verdict['events'].values()] == [
        'run', 'stop_line', 'crosswalk', 'bypass_zone', 'finish_band', 'course']
    grouped = {name: value for event in verdict['events'].values() for name, value in event['checks'].items()}
    assert grouped == report['checks']
    assert 'intersection_hold_standstill' in verdict['events'][names['stop_line']]['checks']
    assert 'finish_axle_in_zone' in verdict['events'][names['finish']]['checks']


def test_a_failed_event_fails_only_its_own_verdict(course):
    _, trace, score = course
    events = score.ledger(trace={**trace, 'actor_removal_confirmed_s': 16.0}).verdict()['events']
    names = score.names
    assert not events[names['crosswalk']]['pass']
    assert events[names['stop_line']]['pass'] and events[names['finish']]['pass']


def test_crosswalk_entry_before_gazebo_confirmation_is_rejected(course):
    _, trace, score = course
    changed = {**trace, 'actor_removal_confirmed_s': 16.0}
    report = score(trace=changed)
    assert not report['checks']['crosswalk_outside_until_clearance_and_removal_confirmed']


def test_rotated_front_corner_crosses_stop_line_with_axle_outside(course):
    samples, trace, score = course
    changed = [
        (t, 0.84, y, math.atan2(0.125, 0.30)) if 4.5 <= t <= 5.5 else (t, x, y, yaw)
        for t, x, y, yaw in samples
    ]
    report = score(samples=changed)
    assert not report['checks']['intersection_hold_outside']
    assert max(x for t, x, _, _ in changed if trace['intersection_hold_s'][0] <= t <= 5.2) < 1.15


def test_corridor_and_duplicate_start_fail_independently(course):
    samples, trace, score = course
    changed = [
        (t, x, 0.25 if 24.5 <= t <= 30.5 else y, yaw) for t, x, y, yaw in samples
    ]
    corridor = score(samples=changed)
    assert not corridor['checks']['adjacent_corridor']
    duplicate = score(trace={**deepcopy(trace), 'start_count': 2})
    assert not duplicate['checks']['one_start_and_result_with_matching_identity']

def load_scorer():
    return run_path(str(Path(__file__).resolve().parents[1] / 'scripts/score_basic'))


def test_sparse_neutral_recording_cannot_prove_continuous_hold():
    scorer = load_scorer()
    scorer['continuous']([1.0, 1.1, 1.2, 1.3], 1.0, 1.3, 0.15, 'neutral')
    with raises(ValueError, match='observation gap'):
        scorer['continuous']([1.0, 1.01, 1.75, 1.80], 1.0, 1.80, 0.15, 'neutral')


def test_phase_sequence_rejects_resume_regression_and_missing_crossing_hold():
    scorer = load_scorer()
    names = (
        'APPROACH_STOP', 'STOP_INTERSECTION', 'APPROACH_CROSSWALK', 'YIELD_CROSSWALK',
        'APPROACH_OBSTRUCTION', 'WAIT_BYPASS', 'BYPASS', 'VERIFY_LANE_RETURN',
        'APPROACH_FINISH', 'STOP_AT_FINISH', 'FAULT',
    )
    binding = SimpleNamespace(**dict(zip(names, range(len(names)), strict=True)))

    def check(phases):
        return scorer['check_phase_sequence'](
            [SimpleNamespace(phase=phase) for phase in phases], binding, 'nominal',
        )

    assert check([0, 1, 2, 3, 4, 5, 6, 8, 9]) == [0, 1, 2, 3, 4, 5, 6, 8, 9]
    with raises(ValueError, match='Illegal or incomplete'):
        check([0, 1, 2, 3, 4, 3, 5, 6, 7, 8, 9])
    with raises(ValueError, match='Illegal or incomplete'):
        check([0, 1, 2, 4, 5, 6, 7, 8, 9])


def test_receipt_evidence_uses_sim_time_and_bounds_delay():
    scorer = load_scorer()
    decoded = defaultdict(list)
    decoded['/clock'] = [
        SimpleNamespace(clock=SimpleNamespace(sec=1, nanosec=i * 10_000_000))
        for i in range(101)
    ]
    item = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=200_000_000)))
    decoded['/sim/truth'] = [item]
    trace = {'start_s': 1.0, 'result_s': 1.2}
    limits = {'receipt_early_s': 0.025, 'receipt_late_s': 0.20, 'post_result_observation_s': 0.75}
    receipts = {'/sim/truth': [1_185_000_000]}
    assert scorer['check_receipts'](decoded, receipts, trace, limits)[id(item)] == 1.185
    receipts['/sim/truth'] = [1_760_000_000_000_000_000]
    with raises(ValueError, match='source/record time'):
        scorer['check_receipts'](decoded, receipts, trace, limits)


def _suspension_case(stamp_ns, received_ns, topic='crossing_check', **trace_extra):
    scorer = load_scorer()
    decoded = defaultdict(list)
    decoded['/clock'] = [
        SimpleNamespace(clock=SimpleNamespace(sec=i // 100, nanosec=(i % 100) * 10_000_000))
        for i in range(1400, 1700)
    ]
    item = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=14, nanosec=stamp_ns)))
    decoded[topic] = [item]
    trace = {'start_s': 14.0, 'result_s': 15.1, 'perception_suspended_s': 14.9,
             'perception_resumed_s': 15.1, **trace_extra}
    limits = {'receipt_early_s': 0.025, 'receipt_late_s': 0.20, 'post_result_observation_s': 0.75,
              'resumed_backlog_late_s': 0.35}
    return scorer, decoded, trace, limits, {topic: [received_ns]}, item


def test_a_resumed_producers_backlog_may_be_recorded_late_but_within_the_freshness_window():
    # stopping_assessment was SIGSTOPped at 14.9 and resumed at 15.1; its first zone message
    # carries the 14.9 scan it had queued and is recorded 0.212 s after that stamp (T8f-d part 2).
    scorer, decoded, trace, limits, receipts, item = _suspension_case(900_000_000, 15_112_000_000)
    assert scorer['check_receipts'](decoded, receipts, trace, limits)[id(item)] == 15.112


def test_the_resumed_backlog_exemption_is_narrow():
    # Past the node's own freshness window (0.35 s): refused.
    scorer, decoded, trace, limits, receipts, _ = _suspension_case(900_000_000, 15_260_000_000)
    with raises(ValueError, match='source/record time'):
        scorer['check_receipts'](decoded, receipts, trace, limits)
    # The same lateness on another topic, or with no suspension in the trace: refused.
    scorer, decoded, trace, limits, receipts, _ = _suspension_case(900_000_000, 15_112_000_000, '/scan')
    with raises(ValueError, match='source/record time'):
        scorer['check_receipts'](decoded, receipts, trace, limits)
    scorer, decoded, trace, limits, receipts, _ = _suspension_case(900_000_000, 15_112_000_000)
    del trace['perception_suspended_s']
    with raises(ValueError, match='source/record time'):
        scorer['check_receipts'](decoded, receipts, trace, limits)
    # A message recorded late before the process was resumed, or stamped after it: refused.
    scorer, decoded, trace, limits, receipts, _ = _suspension_case(300_000_000, 14_600_000_000)
    with raises(ValueError, match='source/record time'):
        scorer['check_receipts'](decoded, receipts, trace, limits)
    scorer, decoded, trace, limits, receipts, _ = _suspension_case(
        900_000_000, 15_112_000_000, perception_resumed_s=14.8)
    with raises(ValueError, match='source/record time'):
        scorer['check_receipts'](decoded, receipts, trace, limits)


def test_registration_requires_one_transaction_not_one_observed_response():
    scorer = load_scorer()
    request = SimpleNamespace(operation=4, REGISTER=4, session_id='s', arm_id='a', run_id='r')
    reply = SimpleNamespace(accepted=True, session_id='s', arm_id='a')

    def pair(sequence):
        info = SimpleNamespace(client_gid=[1] * 16, sequence_number=sequence)
        return [
            SimpleNamespace(info=info, request=[request], response=[]),
            SimpleNamespace(info=info, request=[], response=[reply]),
        ]

    decoded = defaultdict(list)
    decoded[scorer['CONTROL_EVENTS']] = pair(1) + pair(1)
    trace = {'run_id': 'r', 'arm_id': 'a'}
    scorer['start_proof'](decoded, {'session_id': 's'}, trace)
    assert trace['start_evidence']['accepted_register_transactions'] == 1

    decoded[scorer['CONTROL_EVENTS']] += pair(2)
    with raises(ValueError, match='accepted REGISTER transaction'):
        scorer['start_proof'](decoded, {'session_id': 's'}, trace)


def test_typed_registration_requires_correlated_accepted_run():
    scorer = load_scorer()
    identity = SimpleNamespace(session_id="s", arm_id="a", run_id="r")
    reply = SimpleNamespace(accepted=True, session_id="s", arm_id="a")
    info = SimpleNamespace(client_gid=[2] * 16, sequence_number=1)
    decoded = defaultdict(list)
    decoded["/authority/register_run/_service_event"] = [
        SimpleNamespace(info=info, request=[SimpleNamespace(identity=identity)], response=[]),
        SimpleNamespace(info=info, request=[], response=[SimpleNamespace(reply=reply)]),
    ]
    trace = {"run_id": "r", "arm_id": "a"}
    types = {"/mission/result": "uamc_interfaces/msg/MissionStatusV2"}
    scorer["start_proof"](decoded, {"session_id": "s"}, trace, types)
    assert trace["start_evidence"]["accepted_register_transactions"] == 1
    decoded["/authority/register_run/_service_event"].append(
        SimpleNamespace(info=info, request=[], response=[SimpleNamespace(
            reply=SimpleNamespace(accepted=False, session_id="s", arm_id="a"))]))
    with raises(ValueError, match="conflicting REGISTER"):
        scorer["start_proof"](decoded, {"session_id": "s"}, trace, types)


def test_v2_requires_typed_registration_even_with_legacy_event():
    scorer = load_scorer()
    decoded = defaultdict(list)
    types = {'/mission/status': 'uamc_interfaces/msg/MissionStatusV2',
             '/mission/result': 'uamc_interfaces/msg/MissionStatusV2'}
    trace = {'run_id': 'r', 'arm_id': 'a'}
    with raises(ValueError, match='accepted REGISTER transaction'):
        scorer['start_proof'](decoded, {'session_id': 's'}, trace, types)
    info = SimpleNamespace(client_gid=[1] * 16, sequence_number=1)
    request = SimpleNamespace(operation=4, REGISTER=4, session_id='s', arm_id='a', run_id='r')
    reply = SimpleNamespace(accepted=True, session_id='s', arm_id='a')
    decoded[scorer['CONTROL_EVENTS']] = [
        SimpleNamespace(info=info, request=[request], response=[]),
        SimpleNamespace(info=info, request=[], response=[reply]),
    ]
    with raises(ValueError, match='accepted REGISTER transaction'):
        scorer['start_proof'](decoded, {'session_id': 's'}, trace, types)


def test_stale_assessment_uses_latest_request_received_by_result():
    scorer = load_scorer()
    def stamp(seconds):
        return SimpleNamespace(sec=int(seconds), nanosec=round((seconds % 1) * 1e9))
    def assessment(request):
        return SimpleNamespace(header=SimpleNamespace(stamp=stamp(14.2)), request_stamp=stamp(request),
                               session_id="s", arm_id="a", run_id="r")
    rows = [assessment(14.244), assessment(14.260), assessment(14.250), assessment(14.304)]
    received = dict(zip(map(id, rows), [14.246, 14.270, 14.280, 14.462], strict=True))
    trace = {"arm_id": "a", "run_id": "r", "perception_suspended_s": 14.252, "result_s": 14.454}
    selected = scorer["stale_assessment"](rows, received, {"session_id": "s"}, trace)
    assert selected is rows[1]


def test_stale_expiry_attributes_the_crossing_occupancy_fault_to_the_last_zone_before_the_pause():
    scorer = load_scorer()
    def zone(seconds, valid=True):
        sec = int(seconds)
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=round((seconds % 1) * 1e9))),
                               valid=valid)
    zones = [zone(14.7), zone(14.85), zone(14.89, valid=False), zone(14.95), zone(15.2)]
    trace = {"perception_suspended_s": 14.9}
    limits = {"sensor_timeout_s": 0.35}
    expiry = scorer["stale_expiry"]
    for reason in ("Required crossing occupancy observation lost", "required course scan evidence stale"):
        assert abs(expiry(reason, {"crossing_check": zones, "/perception/stopping": []}, {}, {}, trace, limits)
                   - 15.2) < 1e-9
    with raises(ValueError, match="cannot be attributed"):
        expiry("something else", {"crossing_check": zones}, {}, {}, trace, limits)


def hold_recording(release_s=2.0, rogue_s=None):
    """Synthetic same-run recording of a stop_intersection hold released at release_s.

    Motion feedback is stationary through the release stamp (as in the sim, where
    the last standstill sample can coincide with the release). Intents, authority
    and status at or after the release are the post-release state. A rogue_s adds
    a non-hold intent strictly inside the hold.
    """
    def stamp(seconds):
        return SimpleNamespace(sec=int(seconds), nanosec=round((seconds % 1) * 1e9))

    def header(seconds):
        return SimpleNamespace(stamp=stamp(seconds))

    def stamp_value(value):
        return value.sec + value.nanosec / 1e9

    ident = {'session_id': 's', 'arm_id': 'a', 'run_id': 'r'}
    times = [round(1.0 + 0.05 * k, 6) for k in range(23)]
    held = [t for t in times if t < release_s]
    after = [t for t in times if t >= release_s]
    intents = [SimpleNamespace(header=header(t), hold=True, speed_cap_mps=0.0, **ident) for t in held]
    intents += [SimpleNamespace(header=header(t), hold=False, speed_cap_mps=0.16, **ident) for t in after]
    if rogue_s is not None:
        intents.append(SimpleNamespace(header=header(rogue_s), hold=False, speed_cap_mps=0.16, **ident))
        intents.sort(key=lambda m: stamp_value(m.header.stamp))
    authority = [SimpleNamespace(header=header(t), armed=True, permitted=t >= release_s,
                                 faulted=False, **ident) for t in times]
    status = [SimpleNamespace(header=header(t), phase='stop_intersection' if t < release_s
                              else 'approach_crosswalk', reason='Waiting for right of way',
                              progress_m=1.0, **ident) for t in times]
    commands = [SimpleNamespace(command=SimpleNamespace(
        header=header(t), drive=SimpleNamespace(speed=0.0 if t < release_s else 0.16)), **ident)
        for t in times]
    motion = [SimpleNamespace(header=header(t), backend_session_id='b', valid=True, speed_mps=0.0)
              for t in times if t <= release_s]
    backend = [SimpleNamespace(linear=SimpleNamespace(x=0.0 if t < release_s else 0.16)) for t in times]
    decoded = {
        '/mission/status': status, '/mission/intent': intents, '/authority/status': authority,
        '/feedback/motion': motion, '/drive/authorized': commands, '/sim/cmd_vel': backend,
    }
    received = {id(m): t for m, t in zip(backend, times)}
    settings = {'session_id': 's', 'backend_session_id': 'b', 'limits': {'standstill_speed_mps': 0.015}}
    trace = {'case': 'withheld', 'arm_id': 'a', 'run_id': 'r', 'intersection_hold_epoch_s': 1.0,
             'operator_stop_requested_s': release_s}
    measurement = {'max_feedback_gap_s': 0.10, 'max_runtime_gap_s': 0.15,
                   'cross_subscription_reorder_s': 0.10, 'hold_progress_tolerance_m': 0.015}
    return decoded, received, settings, trace, measurement


def test_hold_ignores_post_release_records_stamped_at_the_release_tick():
    scorer = load_scorer()
    scorer['motion_proof'](*hold_recording(release_s=2.0))


def test_hold_still_rejects_a_non_hold_intent_inside_the_window():
    scorer = load_scorer()
    with raises(ValueError, match='Unproven healthy same-run hold during stop_intersection'):
        scorer['motion_proof'](*hold_recording(release_s=2.0, rogue_s=1.52))


def test_crossing_checks_read_zones_by_the_scene_ids_and_archives_as_recorded():
    scorer = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/score_basic'))
    occupancy, zones, archived = scorer['OCCUPANCY'], scorer['ZONES'], scorer['ARCHIVED_OCCUPANCY']
    settings = {'scene': {'basic': {'conflict_zones': {'intersection': 'i', 'crosswalk': 'c'}}}}

    def stamp(sec):
        return SimpleNamespace(sec=sec, nanosec=0)

    def observation(valid, inputs, *zones_seen):
        return SimpleNamespace(
            header=SimpleNamespace(stamp=stamp(9), frame_id='base_link'),
            meta=SimpleNamespace(valid=valid, reason='r',
                                 inputs=[SimpleNamespace(stamp=stamp(s)) for s in inputs]),
            zones=[SimpleNamespace(zone_id=zone_id, occupancy=value) for zone_id, value in zones_seen])

    decoded = {zones: [observation(True, (7, 9), ('c', 2), ('other', 1)), observation(True, (9,))],
               archived: []}
    receipts = {zones: [1.0, 2.0]}
    scorer['crossing_checks'](decoded, receipts, settings)
    seen, one_input = decoded[occupancy]
    assert receipts[occupancy] == [1.0, 2.0]
    assert seen.valid and seen.camera_stamp.sec == 7 and seen.header.stamp.sec == 9
    assert seen.crosswalk_observed and seen.crosswalk_coverage == seen.OCCUPIED
    assert not seen.intersection_observed and seen.intersection_coverage == seen.UNKNOWN
    # The check is made from one image and one scan; anything else is not a valid check.
    assert not one_input.valid

    old = SimpleNamespace(valid=True)
    decoded = {zones: [], archived: [old]}
    receipts = {archived: [3.0]}
    scorer['crossing_checks'](decoded, receipts, settings)
    assert decoded[occupancy] == [old] and receipts[occupancy] == [3.0]


def test_the_basic_and_qualification_verdicts_are_registered_scorer_core_evaluators():
    from uamc_bringup import basic_events, practice_events, scorer_core
    assert {'run', 'stop_line', 'crosswalk', 'bypass_zone', 'finish_band', 'course',
            'practice_run', 'practice_lane', 'practice_obstacle', 'practice_finish'} <= set(scorer_core.EVALUATORS)
    assert basic_events.basic_events and practice_events.practice_events


def test_basic_events_follow_the_overlay_items_of_a_derived_scene_and_the_fixed_names_of_an_archive():
    from uamc_bringup.basic_events import basic_events
    sim = Path(__file__).resolve().parents[2] / 'uamc_sim'
    archived = json.loads((sim / 'test/data/legacy_basic_scene.json').read_text())
    for scene, ids in ((archived, ['stop_line', 'crosswalk', 'finish_band']),
                       (practice_scene('basic', sim), ['basic_stop_line', 'basic_crosswalk', 'basic_finish'])):
        events = basic_events({'scene': scene, 'obstacle': 'in_path'})
        assert [e['id'] for e in events] == ['run', ids[0], ids[1], 'bypass_zone', ids[2], 'course_containment']
        assert abs(events[1]['x_m'] - 1.15) < 1e-9


def test_the_result_time_matches_the_probes_however_each_converted_it_to_seconds():
    # T12: the probe writes `sec + nanosec / 1e9` (22.951999999999998), the scorer read
    # `stamp_ns / 1e9` (22.952). The same stamp must match, a different one must not.
    scorer = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/score_basic'))
    stamp = SimpleNamespace(sec=22, nanosec=952_000_000)
    result = SimpleNamespace(header=SimpleNamespace(stamp=stamp))
    assert scorer['same_stamp'](result, stamp.sec + stamp.nanosec / 1e9)
    assert not scorer['same_stamp'](result, 22.953)
