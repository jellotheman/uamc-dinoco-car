"""The shared scorer core: event keying, the result format, course-session reading, score_course."""

import json
from pathlib import Path
from runpy import run_path
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
import pytest
from rclpy.serialization import serialize_message
import rosbag2_py
from uamc_bringup import scorer_core as core

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
ORDER = ['sl_junction_south', 'sign_roundabout_318', 'sl_ring_318', 'sign_parking_bays',
         'bay_s2', 'bay_s1']


# The car drives the route at 1 m/s from t = 9 s (route position s = t - 9). Landmark number i is
# 1 + 2i m along it, so the car reaches it at t = 10 + 2i.
LANDMARK_S = {name: [1.0 + 2.0 * i] for i, name in enumerate(ORDER)}


def header(t):
    sec = int(t)
    return SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=int(round((t - sec) * 1e9))))


def route_truth(until=25.0, rate=1.0):
    return [SimpleNamespace(header=header(9.0 + i * 0.1), route_s_m=rate * i * 0.1)
            for i in range(int((until - 9.0) * 10) + 1)]


def recording(passes=None, truth=None, extra=None):
    topics = {'/sim/route_truth': route_truth() if truth is None else truth, **(extra or {})}
    passes = LANDMARK_S if passes is None else passes
    return SimpleNamespace(
        directory=Path('fixture'), course={'name': 'intermediate'}, landmark_passes=passes,
        scene_manifest=MANIFEST, messages=lambda topic: list(topics.get(topic, [])))


MANIFEST = json.loads((Path(get_package_share_directory('uamc_sim'))
                       / 'config/course_intermediate.json').read_text())


# --- The result format ---------------------------------------------------------------------

def test_verdict_groups_checks_and_metrics_by_event_and_fails_the_run_with_any_event():
    ledger = core.Ledger()
    ledger.declare('stop_a', 'stop_line')
    ledger.check('stop_a', 'standstill', True)
    ledger.metric('stop_a', 'dwell_s', 0.6)
    ledger.check('bay_s1', 'pose', False)
    verdict = ledger.verdict()
    assert verdict == {'pass': False, 'events': {
        'stop_a': {'kind': 'stop_line', 'pass': True, 'checks': {'standstill': True},
                   'metrics': {'dwell_s': 0.6}},
        'bay_s1': {'pass': False, 'checks': {'pose': False}, 'metrics': {}},
    }}
    assert core.run_verdict(ledger, session_id='s')['session_id'] == 's'


def test_a_run_with_every_event_passing_passes():
    ledger = core.Ledger()
    ledger.check('a', 'x', True)
    ledger.check('b', 'x', True)  # the same name under another event is allowed in a course ledger
    assert ledger.verdict()['pass'] is True


def test_flat_ledger_keeps_the_legacy_dictionaries_and_refuses_a_name_used_twice():
    ledger = core.Ledger(flat=True)
    ledger.check('stop_line', 'hold', True)
    ledger.metric('crosswalk', 'gap_m', 0.1)
    assert ledger.checks == {'hold': True} and ledger.metrics == {'gap_m': 0.1}
    with pytest.raises(ValueError, match='two events'):
        ledger.check('crosswalk', 'hold', True)
    with pytest.raises(ValueError, match='twice'):
        ledger.check('stop_line', 'hold', True)
    with pytest.raises(ValueError, match='flat=True'):
        core.Ledger().checks


# --- Event evaluators keyed by overlay ID --------------------------------------------------

def test_landmark_events_chain_in_route_order():
    events = core.landmark_events(['a', 'b', 'c'])
    assert events == [{'id': 'a', 'kind': 'landmark_passed'},
                      {'id': 'b', 'kind': 'landmark_passed', 'after': 'a'},
                      {'id': 'c', 'kind': 'landmark_passed', 'after': 'b'}]


def test_landmarks_passed_in_order_pass_each_event_by_overlay_id():
    verdict = core.evaluate_events(core.landmark_events(ORDER), recording()).verdict()
    assert verdict['pass'] is True
    assert list(verdict['events']) == ORDER
    assert verdict['events']['bay_s1']['metrics']['crossed_s'] == pytest.approx(20.0, abs=0.11)
    assert verdict['events']['bay_s1']['kind'] == 'landmark_passed'


def test_a_detector_that_misses_or_invents_crossings_cannot_change_a_driving_verdict():
    # Scoring reads the truth and the course; /perception/landmarks (a detector's channel once T7
    # and T8 publish on it) is not an input. Lying detector output changes nothing.
    liar = [SimpleNamespace(header=header(10), landmark_id='bay_s1', event=1, EVENT_CROSSED=1)]
    plain = core.evaluate_events(core.landmark_events(ORDER), recording()).verdict()
    lied = core.evaluate_events(
        core.landmark_events(ORDER), recording(extra={'/perception/landmarks': liar})).verdict()
    assert lied == plain and plain['pass'] is True


def test_an_out_of_order_landmark_fails_only_that_event():
    # c lies before b on the route (a course whose order is wrong): c is passed before b.
    passes = {'a': [1.0], 'b': [5.0], 'c': [3.0]}
    verdict = core.evaluate_events(core.landmark_events(['a', 'b', 'c']), recording(passes)).verdict()
    events = verdict['events']
    assert not verdict['pass']
    assert events['a']['pass'] and events['b']['pass']
    assert events['c']['checks'] == {'on_route': True, 'crossed': True, 'after_b': False}


def test_a_landmark_the_car_never_reached_is_not_passed():
    rec = recording(truth=route_truth(until=13.0))  # the car stops at s = 4 m
    events = core.evaluate_events(core.landmark_events(ORDER), rec).verdict()['events']
    assert events['sl_junction_south']['pass'] and events['sign_roundabout_318']['pass']
    assert events['sl_ring_318']['checks']['crossed'] is False
    assert events['bay_s1']['metrics']['crossed_s'] is None


def test_a_landmark_off_the_planned_route_is_not_on_route():
    rec = recording(passes={'a': []})
    event, = core.evaluate_events(core.landmark_events(['a']), rec).verdict()['events'].values()
    assert event['checks'] == {'on_route': False, 'crossed': False}


def test_an_unknown_event_kind_is_refused_and_a_kind_registers_once():
    with pytest.raises(ValueError, match='No evaluator'):
        core.evaluate_events([{'id': 'sig', 'kind': 'signal_obeyed'}], recording())
    with pytest.raises(ValueError, match='already'):
        core.evaluator('landmark_passed')(lambda *_: None)


def test_a_new_kind_is_one_registered_function(monkeypatch):
    monkeypatch.setitem(core.EVALUATORS, 'always', lambda event, rec, ledger: ledger.check(
        event['id'], 'ok', True))
    verdict = core.evaluate_events([{'id': 'tl_junction', 'kind': 'always'}], recording()).verdict()
    assert verdict['events']['tl_junction']['kind'] == 'always' and verdict['pass']


def test_course_events_come_from_the_recorded_scene_manifest_in_route_order():
    events = core.course_events(recording())
    assert [e['id'] for e in events] == ORDER
    assert MANIFEST['scored_landmarks']['landmark_passed'] == ORDER
    # The recording's own manifest decides, not whatever is installed today.
    other = recording()
    other.scene_manifest = {'scored_landmarks': {'landmark_passed': ['only_this']}}
    assert [e['id'] for e in core.course_events(other)] == ['only_this']


def test_an_older_scene_is_not_a_course_session():
    with pytest.raises(core.NotScorable, match='not a course session'):
        core.course_events(SimpleNamespace(directory=Path('x'), course=None))


# --- The localization evaluator (T5) -------------------------------------------------------

def progress_msg(t, s, accepted=0, rejected=0, status=2, reason='', landmark=''):
    return SimpleNamespace(header=header(t), route_s_m=s, snaps_accepted=accepted,
                           snaps_rejected=rejected, status=status, reason=reason,
                           correction_landmark_id=landmark)


def localization_recording(progress, truth, localization=None):
    topics = {'/localization/route_progress': progress, '/sim/route_truth': truth}
    course = {'name': 'intermediate', **({'localization': localization} if localization else {})}
    return SimpleNamespace(directory=Path('fixture'), course=course, scene_manifest=MANIFEST,
                           messages=lambda topic: list(topics.get(topic, [])))


EVENT = {'id': 'localization', 'kind': 'localization_error', 'after_snap_m': 0.15,
         'between_m': 0.30, 'window_s': 0.5}


def truth_line(seconds=20.0, rate=0.2):
    return [SimpleNamespace(header=header(i * 0.1), route_s_m=rate * i * 0.1)
            for i in range(int(seconds * 10) + 1)]


def run_event(recording):
    return core.evaluate_events([EVENT], recording).verdict()['events']['localization']


def test_localization_error_separates_the_window_after_a_snap_from_the_gaps_between():
    truth = truth_line()
    progress = []
    accepted = 0
    for i in range(200):
        t = i * 0.1
        s = 0.2 * t + (0.0 if t < 10 else 0.0)
        error = 0.02 * t if t < 10 else 0.02 * (t - 10)  # drifts 2 cm/s, snapped away at 10 s
        if abs(t - 10.0) < 1e-9:
            accepted = 1
        progress.append(progress_msg(t, s + error, accepted=accepted, landmark='sl' if accepted else ''))
    result = run_event(localization_recording(progress, truth))
    assert result['pass'], result
    assert result['metrics']['between_max_m'] == pytest.approx(0.2, abs=0.01)
    assert result['metrics']['snaps_accepted'] == 1


def test_localization_error_fails_a_gap_beyond_the_between_snap_bound():
    truth = truth_line()
    progress = [progress_msg(i * 0.1, 0.2 * i * 0.1 + 0.04 * i * 0.1, accepted=1) for i in range(200)]
    result = run_event(localization_recording(progress, truth))
    assert result['checks']['error_between_snaps_within_bound'] is False


def test_localization_error_fails_a_rejected_snap_and_a_lost_status():
    truth = truth_line()
    progress = [progress_msg(i * 0.1, 0.2 * i * 0.1, accepted=1, rejected=1 if i > 100 else 0,
                             status=4 if i > 100 else 2) for i in range(200)]
    result = run_event(localization_recording(progress, truth))
    assert result['checks']['no_snap_rejected'] is False and result['checks']['not_lost'] is False


def test_a_wrong_declared_start_must_be_rejected_at_the_first_snap_not_silently_applied():
    truth = truth_line()
    wrong = {'declared_start': 'start_junction', 'placed_start': 'start_route'}
    good = [progress_msg(i * 0.1, 1.8 + 0.2 * i * 0.1, accepted=0, rejected=1 if i > 80 else 0,
                         status=4 if i > 80 else 1, reason='snap to x rejected: far' if i > 80 else '')
            for i in range(200)]
    assert run_event(localization_recording(good, truth, wrong))['pass']
    jumped = [progress_msg(i * 0.1, 0.2 * i * 0.1, accepted=1 if i > 80 else 0, landmark='sl' if i > 80 else '')
              for i in range(200)]
    result = run_event(localization_recording(jumped, truth, wrong))
    assert result['checks']['first_snap_rejected'] is False
    assert result['checks']['no_correction_applied'] is False


def test_the_localization_event_needs_both_topics():
    result = run_event(localization_recording([], truth_line()))
    assert result['pass'] is False and result['checks']['progress_recorded'] is False


def test_course_events_add_localization_only_for_a_recording_with_route_progress():
    plain = recording()
    assert 'localization' not in [e['id'] for e in core.course_events(plain)]
    assert recording().scene_manifest is MANIFEST
    plain.counts = {'/localization/route_progress': 10}
    events = core.course_events(plain)
    assert events[-1]['kind'] == 'localization_error'
    assert events[-1]['after_snap_m'] == 0.15 and events[-1]['between_m'] == 0.30


# --- Reading a course session --------------------------------------------------------------

def hashed_topic(name, kind):
    package, category, typename = kind.split('/')
    share = Path(get_package_share_directory('uamc_interfaces'))
    description = json.loads((share / category / f'{typename}.json').read_text())
    digest = next(item['hash_string'] for item in description['type_hashes']
                  if item['type_name'] == kind)
    return rosbag2_py.TopicMetadata(
        id=0, name=name, type=kind, serialization_format='cdr', offered_qos_profiles=[],
        type_description_hash=digest)


def write_bag(directory, topics_and_messages):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(directory / 'bag'), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    for name, kind in {n: k for n, k, _ in topics_and_messages}.items():
        if kind.startswith('uamc_interfaces/'):
            writer.create_topic(hashed_topic(name, kind))
        else:
            writer.create_topic(rosbag2_py.TopicMetadata(
                id=0, name=name, type=kind, serialization_format='cdr', offered_qos_profiles=''))
    for name, kind, message in topics_and_messages:
        writer.write(name, serialize_message(message), int(1e9))
    del writer


def course_messages(swapped=False):
    """A course drive: the car's true route position, and a (not scored) detector event."""
    from uamc_interfaces.msg import (
        DecisionRecord, LandmarkEvent, RouteProgress, SignalObservation, TaskState)
    rows = []
    for i in range(0, 161):
        message = RouteProgress()
        message.header.stamp.sec = 9 + i // 10
        message.header.stamp.nanosec = (i % 10) * 100_000_000
        message.route_s_m = i * 0.1
        rows.append(('/sim/route_truth', 'uamc_interfaces/msg/RouteProgress', message))
    event = LandmarkEvent()
    event.header.stamp.sec, event.landmark_id, event.event = 10, ORDER[0], LandmarkEvent.EVENT_CROSSED
    rows.append(('/perception/landmarks', 'uamc_interfaces/msg/LandmarkEvent', event))
    rows.append(('/sim/signal_truth', 'uamc_interfaces/msg/SignalObservation', SignalObservation()))
    rows.append(('/mission/task_state', 'uamc_interfaces/msg/TaskState', TaskState()))
    rows.append(('/mission/decision_record', 'uamc_interfaces/msg/DecisionRecord', DecisionRecord()))
    return rows


def course_session(directory, rows, course=True, environment='Simulation', passes=None,
                   view=True):
    directory.mkdir(parents=True)
    scene = {'scene_revision': 'intermediate_route_1', 'segments': [], 'obstacles': {'absent': None}}
    settings = {'environment': environment, 'task': 'obstacle_stop', 'session_id': 'fixture',
                'revision': 'fixture', 'scene': scene, 'obstacle': 'absent'}
    if course:
        scene['course'] = {'name': 'intermediate', 'course_id': 'practice-intermediate-section'}
    if course and view:
        # What the launch records beside session.json: the manifest the run was set up with and
        # the snapshot with the planned route (where each landmark is on it).
        passes = LANDMARK_S if passes is None else passes
        settings['course_view'] = 'course_view.json'
        (directory / 'course_view.json').write_text(json.dumps({
            'schema': 'uamc.course_view/1', 'scene_manifest': MANIFEST,
            'snapshot': {'planned_route': {'landmarks': [
                {'id': name, 's': s} for name, s in passes.items()]}}}))
    (directory / 'session.json').write_text(json.dumps(settings))
    write_bag(directory, rows)
    return directory


def test_a_course_session_reads_the_course_topics(tmp_path):
    session = course_session(tmp_path / 'run', course_messages())
    rec = core.open_recording(session)
    assert rec.course['name'] == 'intermediate'
    assert len(rec.messages('/perception/landmarks')) == 1
    assert len(rec.messages('/sim/route_truth')) == 161
    assert rec.landmark_passes == LANDMARK_S and rec.scene_manifest['scored_landmarks']
    for topic in ('/sim/signal_truth', '/mission/task_state', '/mission/decision_record'):
        assert len(rec.messages(topic)) == 1, topic


def test_an_older_scene_does_not_decode_course_topics(tmp_path):
    session = course_session(tmp_path / 'run', course_messages(), course=False)
    rec = core.open_recording(session)
    assert rec.course is None and rec.messages('/perception/landmarks') == []
    assert rec.counts['/perception/landmarks'] == 1


def test_a_physical_session_is_not_scored(tmp_path):
    session = course_session(tmp_path / 'run', course_messages(), environment='Physical')
    with pytest.raises(core.NotScorable, match='not scored'):
        core.open_recording(session)


def test_score_course_gives_one_verdict_per_overlay_event(tmp_path, capsys):
    scorer = run_path(str(SCRIPTS / 'score_course'))
    session = course_session(tmp_path / 'good', course_messages())
    assert scorer['main']([str(session)]) == 0
    verdict = json.loads(capsys.readouterr().out)
    assert verdict['pass'] is True and list(verdict['events']) == ORDER
    assert verdict['session_id'] == 'fixture' and verdict['course'] == 'intermediate'

    # A route whose landmarks are not in the manifest's order: bay_s2 comes before the sign.
    swapped = {**LANDMARK_S, 'bay_s2': LANDMARK_S['sign_parking_bays'],
               'sign_parking_bays': LANDMARK_S['bay_s2']}
    session = course_session(tmp_path / 'bad', course_messages(), passes=swapped)
    assert scorer['main']([str(session)]) == 1
    verdict = json.loads(capsys.readouterr().out)
    assert verdict['pass'] is False
    failed = [name for name, event in verdict['events'].items() if not event['pass']]
    assert failed == ['bay_s2']  # passed before the parking sign that precedes it


def test_a_recording_without_its_own_scene_falls_back_to_the_installed_one_with_a_warning(tmp_path):
    session = course_session(tmp_path / 'old', course_messages(), view=False)
    with pytest.warns(UserWarning, match='no course scene of its own.*installed'):
        rec = core.open_recording(session)
    # The installed scene knows the real route; its landmarks are on it, in route order.
    passes = rec.landmark_passes
    assert set(ORDER) <= set(passes) and all(len(passes[name]) == 1 for name in ORDER)
    assert [passes[name][0] for name in ORDER] == sorted(passes[name][0] for name in ORDER)
    assert [e['id'] for e in core.course_events(rec)] == ORDER


def test_a_course_session_without_a_course_is_refused(tmp_path, capsys):
    scorer = run_path(str(SCRIPTS / 'score_course'))
    session = course_session(tmp_path / 'old', course_messages(), course=False)
    assert scorer['main']([str(session)]) == 2
    assert 'not a course session' in capsys.readouterr().err


# --- The Basic and Qualification scorers are configurations of the core ---------------------

@pytest.mark.parametrize('name', ['score_basic', 'score_practice', 'score_course'])
def test_scorers_hold_no_task_name_and_no_second_geometry(name):
    text = (SCRIPTS / name).read_text()
    assert 'basic_heat' not in text and 'obstacle_stop' not in text
    assert 'def footprint' not in text and 'def min_separation' not in text
    assert 'run_path' not in text  # the scorers import the core instead of loading each other


def test_score_basic_reads_the_task_from_the_registry():
    scorer = run_path(str(SCRIPTS / 'score_basic'))
    assert scorer['scored_task']({'task': 'basic_heat'}) == 'basic_heat'
    with pytest.raises(ValueError, match='Basic'):
        scorer['scored_task']({'task': 'obstacle_stop'})
    with pytest.raises(ValueError, match='Basic'):
        scorer['scored_task']({'task': 'unknown_task'})


def test_a_recording_without_route_rules_scores_with_todays_values():
    assert core.route_rules({}) == core.LEGACY_ROUTE_RULES
    assert core.LEGACY_ROUTE_RULES == {
        'crosswalk_full_stop': False, 'crosswalk_release_window_m': 1.5, 'route_bypass_hold_distance_m': 0.5,
        'route_bypass_offset_m': 0.10, 'route_bypass_length_m': 2.55,
        'route_bypass_shift_out_end_m': 0.83, 'route_bypass_return_start_m': 1.52,
        'route_bypass_aligned_lateral_m': 0.06, 'route_margin_m': 0.15}


def test_a_recording_with_route_rules_is_scored_with_its_own():
    own = {**core.LEGACY_ROUTE_RULES, 'crosswalk_release_window_m': 2.0, 'route_bypass_hold_distance_m': 0.6,
           'route_bypass_offset_m': 0.12, 'route_bypass_length_m': 2.75, 'route_bypass_aligned_lateral_m': 0.05}
    assert core.route_rules({'route_rules': own}) == own


def test_a_number_a_recording_lacks_is_todays():
    rules = core.route_rules({'route_rules': {'crosswalk_release_window_m': 2.0}})
    assert rules == {**core.LEGACY_ROUTE_RULES, 'crosswalk_release_window_m': 2.0}


def test_the_first_visit_keeps_the_feature_id_and_later_ones_are_numbered():
    assert core.visit_key('sl', 1) == 'sl'
    assert core.visit_key('sl', 2) == 'sl@2'


def test_crosswalk_legacy_rule_and_shared_stop_helpers():
    from uamc_bringup.route_events import front_margin as route_front_margin, standstill_runs as route_standstill_runs
    from uamc_bringup.scorer_core import front_margin, standstill_runs
    assert core.LEGACY_ROUTE_RULES['crosswalk_full_stop'] is False
    assert front_margin is route_front_margin
    assert standstill_runs is route_standstill_runs
