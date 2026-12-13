"""One definition of each topic group, and the places that must agree about them (T8f-a)."""
import importlib.util
from pathlib import Path

from uamc_bringup import scorer_core, topics
from uamc_sim import truth_config

LAUNCH = Path(__file__).resolve().parents[1] / 'launch'


def load(name):
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), LAUNCH / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_practice_and_replay_launches_and_the_scorer_share_the_course_topics():
    practice, replay = load('practice.launch.py'), load('replay.launch.py')
    assert practice.COURSE_TOPICS is topics.COURSE_TOPICS and replay.COURSE_TOPICS is topics.COURSE_TOPICS
    assert practice.BASIC_DIAGNOSTICS == topics.BASIC_DIAGNOSTICS
    assert replay.BASIC_DIAGNOSTICS == topics.ARCHIVED_BASIC_DIAGNOSTICS
    assert set(scorer_core.COURSE_TOPICS) == {
        '/sim/signal_truth', '/perception/landmarks', '/perception/signs', '/perception/signals',
        '/perception/bays', '/perception/zones', '/sim/route_truth', '/localization/route_progress',
        '/mission/task_state', '/mission/decision_record'}


def test_the_detector_and_observation_topics_have_one_definition():
    practice, replay = load('practice.launch.py'), load('replay.launch.py')
    assert practice.DETECTOR_TOPICS is truth_config.DETECTOR_TOPICS is replay.DETECTOR_TOPICS
    assert practice.CAMERA_OBSERVATION_TOPICS is truth_config.CAMERA_OBSERVATION_TOPICS
    assert replay.REPLAYED_OBSERVATION_TOPICS is truth_config.REPLAYED_OBSERVATION_TOPICS


def test_every_optional_recorded_course_topic_is_one_a_replay_carries_or_is_course_only():
    # A topic recorded for a course session must be replayed, or a course replay silently drops it.
    practice, replay = load('practice.launch.py'), load('replay.launch.py')
    recorded_optional = set(practice.OPTIONAL_RECORD_TOPICS)
    replayed = (set(replay.HISTORICAL_TOPICS) | set(replay.COURSE_TOPICS) | set(replay.DETECTOR_TOPICS)
                | set(replay.REPLAYED_OBSERVATION_TOPICS) | set(replay.COSTMAP_TOPICS))
    assert recorded_optional - replayed <= {'/imu/data', '/tf'}, recorded_optional - replayed - {'/imu/data', '/tf'}
