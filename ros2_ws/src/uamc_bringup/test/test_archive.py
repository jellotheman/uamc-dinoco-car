from types import SimpleNamespace
import pytest
from uamc_bringup.archive import decoded_fields, validate_topics


def test_rejects_missing_and_wrong_hash():
    topic = SimpleNamespace(name="/mission/status", type="uamc_interfaces/msg/MissionStatusV2", serialization_format="cdr", type_description_hash="")
    with pytest.raises(ValueError, match="hash"):
        validate_topics([topic])
    topic.type_description_hash = "RIHS01_" + "0" * 64
    with pytest.raises(ValueError, match="hash"):
        validate_topics([topic])


def test_v2_cdr_decoding_preserves_identity_and_sources():
    from rclpy.serialization import deserialize_message, serialize_message
    from uamc_interfaces.msg import StoppingAssessmentV2

    message = StoppingAssessmentV2()
    message.identity.session_id = 'session with spaces'
    message.identity.arm_id = 'arm'
    message.identity.run_id = 'run'
    message.request_source.stamp.sec = 17
    message.request_source.stamp.nanosec = 234
    message.lane_source.stamp.sec = 9
    message.reason = 'observed obstacle'
    result = decoded_fields(deserialize_message(serialize_message(message), StoppingAssessmentV2))
    assert (result.session_id, result.arm_id, result.run_id) == ('session with spaces', 'arm', 'run')
    assert (result.request_stamp.sec, result.request_stamp.nanosec, result.lane_stamp.sec) == (17, 234, 9)
    assert result.reason == 'observed obstacle'


def test_mixed_known_topics_and_conflicting_topic_types():
    import json
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory('uamc_interfaces'))
    def topic(name, typename):
        kind = 'uamc_interfaces/msg/' + typename
        description = json.loads((share / 'msg' / (typename + '.json')).read_text())
        digest = next(item['hash_string'] for item in description['type_hashes'] if item['type_name'] == kind)
        return SimpleNamespace(name=name, type=kind, serialization_format='cdr', type_description_hash=digest)

    old = topic('/mission/status', 'MissionStatus')
    new = topic('/mission/result', 'MissionStatusV2')
    assert validate_topics([old, new])['/mission/result'].endswith('MissionStatusV2')
    new.name = old.name
    with pytest.raises(ValueError, match='Conflicting'):
        validate_topics([old, new])


def test_odometry_topic_is_not_a_uamc_schema_and_needs_no_hash():
    topic = SimpleNamespace(name='/odometry/filtered', type='nav_msgs/msg/Odometry',
                            serialization_format='cdr', type_description_hash='')
    assert validate_topics([topic]) == {'/odometry/filtered': 'nav_msgs/msg/Odometry'}
