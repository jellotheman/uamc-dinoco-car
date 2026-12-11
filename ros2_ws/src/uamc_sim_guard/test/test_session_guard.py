import json

import pytest
from uamc_sim_guard import file_refusal, refusal, require_simulation


def test_only_a_simulation_session_may_start():
    assert refusal(json.dumps({'environment': 'Simulation', 'task': 'obstacle_stop'})) == ''
    for text in (json.dumps({'environment': 'Physical'}), json.dumps({'environment': 'simulation'}),
                 json.dumps({'task': 'obstacle_stop'}), 'not json: [', '[1, 2]', ''):
        assert refusal(text) != '', text
    assert file_refusal('/nonexistent/session.json') != ''
    assert file_refusal('') != ''
    assert file_refusal(None) != ''


def test_require_simulation_needs_the_session_and_simulation_time(tmp_path):
    session = tmp_path / 'session.json'
    session.write_text(json.dumps({'environment': 'Physical'}))
    with pytest.raises(RuntimeError, match='demo refuses to start.*simulation only'):
        require_simulation('demo', str(session), True)
    session.write_text(json.dumps({'environment': 'Simulation'}))
    require_simulation('demo', str(session), True)
    with pytest.raises(RuntimeError, match='use_sim_time'):
        require_simulation('demo', str(session), False)
    with pytest.raises(RuntimeError, match='no readable session file'):
        require_simulation('demo', '', True)
