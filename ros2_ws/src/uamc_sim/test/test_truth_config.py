"""The truth observer's documented defaults and its launch arguments."""
import pytest

from uamc_sim import truth_config


def test_documented_defaults_are_pinned():
    # The README's "Truth observer" table and the C++ ObserverConfig (pinned in
    # test_truth_observer.cpp) carry these same numbers.
    assert truth_config.DEFAULTS == {
        'seed': 1, 'rate_hz': 10.0, 'latency_s': 0.10, 'dropout_probability': 0.02,
        'event_dropout_probability': 0.0, 'range_sigma_m': 0.02, 'bearing_sigma_rad': 0.01,
        'along_sigma_m': 0.02, 'sign_range_m': 1.5, 'signal_range_m': 2.0,
        'landmark_range_m': 1.5, 'area_range_m': 1.5, 'max_view_angle_rad': 1.309}


def test_blank_arguments_keep_the_defaults_and_values_override():
    assert truth_config.from_arguments({}) == truth_config.DEFAULTS
    assert truth_config.from_arguments({name: '' for name in truth_config.ARGUMENTS}) == truth_config.DEFAULTS
    params = truth_config.from_arguments({'truth_seed': '7', 'truth_dropout': '0.1',
                                          'truth_latency_s': '0.25'})
    assert params['seed'] == 7 and params['dropout_probability'] == 0.1 and params['latency_s'] == 0.25
    assert params['range_sigma_m'] == 0.02


@pytest.mark.parametrize('arguments', [
    {'truth_dropout': '1.5'}, {'truth_dropout': '-0.1'}, {'truth_seed': '1.5'},
    {'truth_latency_s': 'fast'}, {'truth_along_sigma_m': 'nan'}, {'truth_range_sigma_m': '-1'},
])
def test_invalid_arguments_are_refused(arguments):
    with pytest.raises(ValueError):
        truth_config.from_arguments(arguments)


def test_session_record_says_simulation_only_and_truth():
    record = truth_config.session_record(truth_config.parameters())
    assert record['enabled'] and record['sim_only'] and record['source'] == 'truth'
    assert record['parameters'] == truth_config.DEFAULTS
    assert '/perception/landmarks' in record['topics'] and '/sim/truth' in record['inputs']
    assert 'Nothing recorded from it is perception evidence' in record['note']


def test_truth_reference_topics_never_overlap_the_topics_consumers_read():
    # With the camera observation node on (T8b) the truth observer's signs and signals move here.
    assert truth_config.TRUTH_REFERENCE_PARAMETERS == {
        'signs_topic': '/sim/truth_signs', 'signals_topic': '/sim/truth_signals'}
    assert not set(truth_config.TRUTH_REFERENCE_TOPICS) & set(truth_config.TOPICS)
    assert set(truth_config.OBSERVATION_TOPICS) == {'/perception/objects'}


def test_truth_landmarks_leave_the_camera_topic_when_the_camera_publishes_landmarks():
    # T8f-a: /perception/landmarks has one source. The matcher reads that topic and must never get
    # perfect truth events and camera events at once.
    assert truth_config.truth_landmark_parameters(False) == {
        'landmarks_topic': '/perception/landmarks', 'camera_landmarks': False}
    assert truth_config.truth_landmark_parameters(True) == {
        'landmarks_topic': '/sim/truth_landmarks', 'camera_landmarks': True}
    assert truth_config.TRUTH_LANDMARKS_TOPIC in truth_config.REPLAYED_OBSERVATION_TOPICS
    assert truth_config.TRUTH_LANDMARKS_TOPIC not in truth_config.TOPICS


def test_both_sources_on_one_landmark_topic_is_refused():
    with pytest.raises(ValueError, match='both publish /perception/landmarks'):
        truth_config.check_landmark_topics('/perception/landmarks', True)
    truth_config.check_landmark_topics('/perception/landmarks', False)
    truth_config.check_landmark_topics('/sim/truth_landmarks', True)


def test_area_range_override_is_recorded_without_changing_defaults():
    params = truth_config.from_arguments({'truth_area_range_m': '2.5'})
    assert params['area_range_m'] == 2.5
    assert truth_config.session_record(params)['parameters']['area_range_m'] == 2.5
    assert truth_config.from_arguments({})['area_range_m'] == 1.5
