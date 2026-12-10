"""The Pi shell scripts: syntax, usage errors and dry runs with a fake docker."""

import os
from pathlib import Path
import shutil
import stat
import subprocess

import pytest

SCRIPTS = Path(__file__).resolve().parents[4] / 'scripts'
PI_SETUP = SCRIPTS / 'pi-setup.sh'
CAR_PROBE = SCRIPTS / 'car-probe.sh'


def run(script, *arguments, env=None):
    return subprocess.run(['bash', str(script), *arguments], capture_output=True, text=True,
                          env={**os.environ, **(env or {})}, timeout=60)


@pytest.fixture
def fake_docker(tmp_path):
    """A docker that logs its arguments; `inspect` says running and the rest succeeds."""
    log = tmp_path / 'docker.log'
    binary = tmp_path / 'bin'
    binary.mkdir()
    docker = binary / 'docker'
    docker.write_text(f'#!/bin/bash\necho "$@" >> {log}\n'
                      '[[ $1 == inspect ]] && echo true\n'
                      '[[ $1 == exec && $* == *"apt-cache policy"* ]] && '
                      'printf "x:\\n  Installed: 1.0\\n  Candidate: 1.0\\n"\n'
                      '[[ $1 == exec && $* == *"ros2 pkg prefix"* ]] && echo /opt/pkg\n'
                      '[[ $1 == exec && $* == *"stat -L"* ]] && echo 51:0\n'
                      'exit 0\n')
    docker.chmod(docker.stat().st_mode | stat.S_IEXEC)
    return {'PATH': f'{binary}:{os.environ["PATH"]}'}, log


@pytest.mark.parametrize('script', [PI_SETUP, CAR_PROBE])
def test_scripts_are_executable_valid_bash_with_help(script):
    assert os.access(script, os.X_OK)
    assert subprocess.run(['bash', '-n', str(script)]).returncode == 0
    helped = run(script, '--help')
    assert helped.returncode == 0 and 'Usage:' in helped.stdout and '--dry-run' in helped.stdout
    bad = run(script, '--nonsense')
    assert bad.returncode == 2 and 'Unknown argument' in bad.stderr


@pytest.mark.skipif(shutil.which('shellcheck') is None, reason='shellcheck is not installed')
@pytest.mark.parametrize('script', [PI_SETUP, CAR_PROBE])
def test_shellcheck_is_clean(script):
    assert subprocess.run(['shellcheck', str(script)]).returncode == 0


@pytest.mark.parametrize('arguments', [['--jobs', '0'], ['--jobs', 'x'], ['--container']])
def test_pi_setup_rejects_bad_options(arguments):
    assert run(PI_SETUP, *arguments).returncode == 2


@pytest.mark.parametrize('arguments', [['--domain', 'x'], ['--seconds', 'soon'], ['--out']])
def test_car_probe_rejects_bad_options(arguments):
    assert run(CAR_PROBE, *arguments).returncode == 2


def test_pi_setup_dry_run_prints_the_whole_plan_without_docker():
    done = run(PI_SETUP, '--dry-run', '--jobs', '3', env={'PATH': '/usr/bin:/bin'})
    assert done.returncode == 0, done.stderr
    text = done.stdout
    for expected in ('rosdep install --from-paths src --ignore-src --rosdistro jazzy -y',
                     'MAKEFLAGS=-j3', '--executor sequential', 'vcs import src/external',
                     'ros-jazzy-nav2-controller', 'ros-jazzy-nav2-regulated-pure-pursuit-controller',
                     'ros-jazzy-usb-cam', 'ros2 pkg prefix usb_cam', 'ros2 pkg prefix rplidar_ros',
                     'camera_calibration.yaml', 'actuator_calibration.yaml',
                     '/dev/serial/by-id', '/dev/v4l/by-id', 'nothing was executed'):
        assert expected in text or expected in done.stderr, expected
    assert 'BUILD_TESTING=OFF' in text


def test_pi_setup_check_only_skips_install_and_build(fake_docker, tmp_path):
    env, log = fake_docker
    by_id = tmp_path / 'dev/v4l/by-id'
    by_id.mkdir(parents=True)
    (by_id / 'usb-cam-video-index0').touch()
    done = run(PI_SETUP, '--check-only', env={**env, 'UAMC_DEV_ROOT': str(tmp_path / 'dev')})
    commands = log.read_text()
    assert 'rosdep install' not in commands and 'colcon build' not in commands
    assert '[ ok ] apt: ros-jazzy-usb-cam 1.0' in done.stdout
    # The fake host node's device numbers differ from the container's 51:0: reported, exit 1.
    assert '[FAIL] camera' in done.stdout and done.returncode == 1


def test_pi_setup_reports_a_stopped_container(tmp_path):
    docker = tmp_path / 'docker'
    docker.write_text('#!/bin/bash\n[[ $1 == inspect ]] && echo false\nexit 0\n')
    docker.chmod(0o755)
    done = run(PI_SETUP, '--check-only', env={'PATH': f'{tmp_path}:{os.environ["PATH"]}'})
    assert done.returncode == 1 and 'is not running' in done.stderr


def test_car_probe_dry_run_prints_the_docker_command():
    done = run(CAR_PROBE, '--dry-run', '--domain', '91', '--seconds', '5', '--strict',
               '--out', 'x.json', '--container', 'box')
    assert done.returncode == 0
    for expected in ('docker exec', 'box', 'ROS_DOMAIN_ID=91', 'ros2 run uamc_bringup car_probe',
                     '--seconds 5', '--strict', 'x.json'):
        assert expected in done.stdout, expected


def test_car_probe_writes_the_container_output_to_the_file(fake_docker, tmp_path):
    env, log = fake_docker
    out = tmp_path / 'p.json'
    done = run(CAR_PROBE, '--out', str(out), env=env)
    assert done.returncode == 0 and out.exists()
    assert 'car_probe --seconds 20 --out -' in log.read_text()
