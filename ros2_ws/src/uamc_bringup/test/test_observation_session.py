"""An oracle observation run is not camera evidence (stage B review M2, D11)."""
import json

import pytest
from uamc_bringup.observation_session import discard_oracle_recording, refuse_oracle_session


def make_recording(root):
    (root / 'bag').mkdir(parents=True)
    (root / 'bag' / 'bag_0.mcap').write_bytes(b'camera-looking messages')
    (root / 'course_view.json').write_text('{}')
    (root / 'session.json').write_text(json.dumps({'session_id': 'abc', 'detector': {}, 'observation': {}}))


def test_the_oracle_recording_loses_its_bag_and_keeps_a_marked_session(tmp_path):
    make_recording(tmp_path)
    discard_oracle_recording(tmp_path)
    assert sorted(p.name for p in tmp_path.iterdir()) == ['session.json']
    settings = json.loads((tmp_path / 'session.json').read_text())
    assert settings['oracle'] is True
    assert settings['session_id'] == 'abc'


def test_replay_refuses_an_oracle_session_as_camera_evidence(tmp_path):
    make_recording(tmp_path)
    discard_oracle_recording(tmp_path)
    with pytest.raises(AssertionError, match='oracle'):
        refuse_oracle_session(json.loads((tmp_path / 'session.json').read_text()))
    refuse_oracle_session({'session_id': 'abc', 'observation': {}})


def test_a_course_session_refuses_observation_with_a_detector_that_names_no_model(tmp_path):
    from uamc_bringup.observation_session import require_detector_model
    idle = tmp_path / 'idle.yaml'
    idle.write_text('object_detector:\n  ros__parameters:\n    model_param: ""\n')
    with pytest.raises(ValueError, match='names no model'):
        require_detector_model(str(idle), oracle=False)
    require_detector_model(str(idle), oracle=True)
    real = tmp_path / 'real.yaml'
    real.write_text('object_detector:\n  ros__parameters:\n    model_param: /m/model.param\n')
    require_detector_model(str(real), oracle=False)
