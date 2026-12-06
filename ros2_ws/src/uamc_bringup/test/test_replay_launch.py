"""Exercise replay ownership through independent ROS launch processes, without DDS."""

from contextlib import ExitStack
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import pytest
from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions


REPLAY_LAUNCH = Path(__file__).resolve().parents[1] / 'launch/replay.launch.py'
STUB = '''#!/usr/bin/python3
import json
import os
from pathlib import Path
import signal
import sys
import time

role = 'player' if Path(sys.argv[0]).name == 'ros2' else 'viewer'
assert role != 'player' or sys.argv[1:3] == ['bag', 'play']
work = Path(os.environ['REPLAY_TEST_RUN'])

def stop(*_):
    (work / (role + '.stopped')).touch()
    hold = work / (role + '.hold_shutdown')
    until = time.monotonic() + 4
    while hold.exists() and time.monotonic() < until:
        time.sleep(0.01)
    sys.exit(0)

signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
(work / (role + '.started')).write_text(json.dumps({
    key: os.environ.get(key) for key in
    ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE', 'ROS_STATIC_PEERS')
}))
for _ in range(3000):
    exit_code = work / (role + '.exit')
    if exit_code.exists() and (value := exit_code.read_text()):
        sys.exit(int(value))
    time.sleep(0.01)
sys.exit(2)
'''


@pytest.fixture
def replay_launch(tmp_path):
    record = tmp_path / 'record'
    record.mkdir()
    settings = record / 'session.json'
    settings.write_text('{}')
    # A closed, empty bag exercises the real storage and metadata setup, but
    # only the stub player can run: no ROS participants are created.
    writer = SequentialWriter()
    writer.open(StorageOptions(uri=str(record / 'bag'), storage_id='mcap'), ConverterOptions('', ''))
    writer.close()

    prefix = tmp_path / 'stubs'
    index = prefix / 'share/ament_index/resource_index/packages'
    index.mkdir(parents=True)
    (index / 'uamc_operator').touch()
    for executable in (prefix / 'bin/ros2', prefix / 'lib/uamc_operator/practice_view'):
        executable.parent.mkdir(parents=True)
        executable.write_text(STUB)
        executable.chmod(0o755)
    launch_cli = shutil.which('ros2')
    assert launch_cli is not None
    locks = tmp_path / 'locks'
    locks.mkdir()

    def stop(process):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)

    with ExitStack() as cleanup:
        def start(name, *, viewer=False):
            work = tmp_path / name
            work.mkdir()
            env = dict(os.environ, REPLAY_TEST_RUN=str(work), UAMC_REPLAY_LOCK_DIR=str(locks),
                       ROS_STATIC_PEERS='192.0.2.1', ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET',
                       ROS_LOG_DIR=str(work), ROS_DOMAIN_ID='78')
            env['PATH'] = str(prefix / 'bin') + os.pathsep + env['PATH']
            env['AMENT_PREFIX_PATH'] = str(prefix) + os.pathsep + env['AMENT_PREFIX_PATH']
            with (work / 'launch.log').open('w') as log:
                process = subprocess.Popen(
                    [str(launch_cli), 'launch', str(REPLAY_LAUNCH), f'record:={record}',
                     f'headless:={str(not viewer).lower()}'],
                    env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
            cleanup.callback(stop, process)
            return process, work

        yield start, settings


def wait_started(process, work, role='player'):
    path = work / f'{role}.started'
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline and process.poll() is None:
        try:
            return json.loads(path.read_text())
        except (FileNotFoundError, json.JSONDecodeError):
            time.sleep(0.02)
    pytest.fail(f'{role} did not start:\n' + (work / 'launch.log').read_text())


def test_replay_rejects_contender_before_children_and_releases_on_normal_stop(replay_launch):
    start, _ = replay_launch
    owner, work = start('owner', viewer=True)
    discovery = wait_started(owner, work)
    assert wait_started(owner, work, 'viewer') == discovery

    def assert_rejected(name):
        contender, rejected = start(name, viewer=True)
        deadline = time.monotonic() + 8
        while contender.poll() is None:
            assert not list(rejected.glob('*.started')), 'Contender started a replay child'
            assert time.monotonic() < deadline, (rejected / 'launch.log').read_text()
            time.sleep(0.02)
        assert contender.returncode != 0
        assert 'A UAMC replay is active in ROS domain 97' in (rejected / 'launch.log').read_text()
        assert not list(rejected.glob('*.started'))

    assert_rejected('contender')
    assert discovery == {
        'ROS_DOMAIN_ID': '97', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'ROS_STATIC_PEERS': None,
    }
    (work / 'player.exit').write_text('0')
    deadline = time.monotonic() + 5
    while 'process has finished cleanly' not in (work / 'launch.log').read_text():
        assert owner.poll() is None and time.monotonic() < deadline
        time.sleep(0.02)

    assert_rejected('after_eof')
    assert owner.poll() is None, 'The viewer should remain open after normal playback'
    hold = work / 'viewer.hold_shutdown'
    hold.touch()
    os.killpg(owner.pid, signal.SIGINT)
    deadline = time.monotonic() + 5
    while not (work / 'viewer.stopped').exists():
        assert owner.poll() is None and time.monotonic() < deadline
        time.sleep(0.02)
    assert_rejected('during_teardown')
    assert owner.poll() is None
    hold.unlink()
    assert owner.wait(timeout=12) == 0

    retry, work = start('retry')
    wait_started(retry, work)


def test_player_failure_stops_consumers_and_releases_replay_domain(replay_launch):
    start, _ = replay_launch
    owner, work = start('failed_player', viewer=True)
    wait_started(owner, work)
    wait_started(owner, work, 'viewer')
    (work / 'player.exit').write_text('42')
    assert owner.wait(timeout=12) != 0
    assert 'Replay player exited with code 42' in (work / 'launch.log').read_text()
    assert (work / 'viewer.stopped').exists()

    retry, work = start('retry')
    wait_started(retry, work)


def test_setup_failure_releases_replay_domain_without_starting_children(replay_launch):
    start, settings = replay_launch
    settings.write_text('{invalid')
    owner, work = start('invalid_settings', viewer=True)
    assert owner.wait(timeout=10) != 0
    assert 'Expecting property name' in (work / 'launch.log').read_text()
    assert not list(work.glob('*.started'))

    settings.write_text('{}')
    retry, work = start('retry')
    wait_started(retry, work)
