"""Exercise run-control requests and refusal handling without a vehicle."""
import importlib.machinery
import importlib.util
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from uamc_interfaces.msg import AuthorityStatusV2

loader = importlib.machinery.SourceFileLoader('run_control', str(
    __import__('pathlib').Path(__file__).resolve().parents[1] / 'scripts/run_control'))
spec = importlib.util.spec_from_loader(loader.name, loader)
cli = importlib.util.module_from_spec(spec)
loader.exec_module(cli)


@pytest.fixture
def control():
    node = object.__new__(cli.RunControl)
    node.status = AuthorityStatusV2()
    node.status.identity.session_id = 'session'
    node.status.identity.arm_id = 'arm-token'
    node.status.revision = 42
    node.status.armed = True
    node.wait = lambda predicate, description: None
    return node


@pytest.mark.parametrize('operation', ['arm', 'stop', 'reset'])
def test_services_use_current_session_and_revision(control, operation):
    reply = SimpleNamespace(accepted=True, reason='ok')
    client = Mock()
    client.wait_for_service.return_value = True
    client.call_async.return_value.result.return_value = SimpleNamespace(reply=reply)
    control.create_client = Mock(return_value=client)
    assert 'accepted' in control.execute(operation)
    request = client.call_async.call_args.args[0]
    assert request.session_id == 'session'
    if operation != 'stop':
        assert request.expected_revision == 42
    assert control.create_client.call_args.args[1] == '/authority/' + operation


def test_rejection_is_an_error(control):
    client = Mock()
    client.call_async.return_value.result.return_value.reply = SimpleNamespace(
        accepted=False, reason='not ready')
    control.create_client = Mock(return_value=client)
    with pytest.raises(RuntimeError, match='not ready'):
        control.execute('arm')


def test_start_uses_armed_session(control, monkeypatch):
    client = Mock()
    client.send_goal_async.return_value.result.return_value.accepted = True
    monkeypatch.setattr(cli, 'ActionClient', Mock(return_value=client))
    assert control.execute('start') == 'Start accepted'
    goal = client.send_goal_async.call_args.args[0]
    assert (goal.session_id, goal.arm_id, goal.task) == ('session', 'arm-token', 'obstacle_stop')
    control.status.armed = False
    with pytest.raises(RuntimeError, match='Not armed'):
        control.execute('start')


def test_start_rejected(control, monkeypatch):
    client = Mock()
    client.send_goal_async.return_value.result.return_value.accepted = False
    monkeypatch.setattr(cli, 'ActionClient', Mock(return_value=client))
    with pytest.raises(RuntimeError, match='Start rejected'):
        control.execute('start')
