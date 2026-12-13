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
                      'if [[ $1 == exec && $* == *"ros2 pkg prefix usb_cam"* ]]; then\n'
                      '  echo "${FAKE_USB_CAM_PREFIX:-/home/pi/car/ros2_ws/install/usb_cam}"\n'
                      'elif [[ $1 == exec && $* == *"ros2 pkg prefix"* ]]; then echo /opt/pkg; fi\n'
                      'if [[ $1 == exec && $* == *"rplidar-c1-scan.patch"* && '
                      '${FAKE_FAIL_RPLIDAR_PATCH:-0} == 1 ]]; then exit 1; fi\n'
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


CCACHE_DIR_IN_CONTAINER = 'CCACHE_DIR=/home/dinoco123/.cache/ccache'


def test_pi_setup_dry_run_builds_with_ccache_by_default():
    done = run(PI_SETUP, '--dry-run', env={'PATH': '/usr/bin:/bin'})
    assert done.returncode == 0, done.stderr
    text = done.stdout
    assert 'apt-get install -y ccache' in text
    assert '-DCMAKE_C_COMPILER_LAUNCHER=ccache' in text
    assert '-DCMAKE_CXX_COMPILER_LAUNCHER=ccache' in text
    assert CCACHE_DIR_IN_CONTAINER in text and 'CCACHE_MAXSIZE=5G' in text
    assert 'ccache is not installed in the container' in text
    assert 'ccache -s' in text + done.stderr
    # BUILD_TESTING handling is unchanged.
    assert '-DBUILD_TESTING=OFF' in text


def test_pi_setup_no_ccache_builds_as_before():
    done = run(PI_SETUP, '--dry-run', '--no-ccache', '--with-tests', env={'PATH': '/usr/bin:/bin'})
    assert done.returncode == 0, done.stderr
    everything = done.stdout + done.stderr
    assert 'ccache' not in everything and 'CCACHE' not in everything
    assert '-DBUILD_TESTING=ON' in done.stdout
    assert any(line.endswith('--cmake-args -DBUILD_TESTING=ON') for line in done.stdout.splitlines())


def test_pi_setup_help_mentions_ccache_and_its_opt_out():
    helped = run(PI_SETUP, '--help').stdout
    assert 'ccache' in helped and '--no-ccache' in helped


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


def test_pi_setup_imports_pi_drivers_repos_on_every_run(fake_docker):
    env, log = fake_docker
    done = run(PI_SETUP, '--skip-build', env=env)
    imports = [line for line in log.read_text().splitlines() if 'vcs import' in line]
    assert len(imports) == 1
    assert 'vcs import src/external < pi-drivers.repos' in imports[0]
    # Unconditional: an existing clone must be moved to the pinned commit, not skipped.
    assert '-d src/external' not in imports[0] and 'rplidar.repos' not in imports[0]
    assert (Path(__file__).resolve().parents[3] / 'pi-drivers.repos').is_file()
    assert not (Path(__file__).resolve().parents[3] / 'rplidar.repos').exists()
    commands = log.read_text()
    assert commands.index('vcs import') < commands.index('rplidar-c1-scan.patch')


def test_pi_setup_patches_the_driver_before_a_build_without_import(fake_docker):
    env, log = fake_docker
    run(PI_SETUP, '--skip-deps', env=env)
    commands = log.read_text()
    assert 'vcs import' not in commands
    assert commands.index('rplidar-c1-scan.patch') < commands.index('colcon build')
    assert 'rev-parse --show-prefix' in commands
    assert '24cc9b6dea97e045bda1408eaa867ce730fd3fc3' in commands


def test_pi_setup_leaves_build_unstarted_when_the_driver_patch_fails(fake_docker):
    env, log = fake_docker
    done = run(PI_SETUP, '--skip-deps', env={**env, 'FAKE_FAIL_RPLIDAR_PATCH': '1'})
    assert done.returncode == 1
    assert 'applying the pinned RPLIDAR C1 scan correction failed' in done.stdout
    assert 'colcon build' not in log.read_text()


def test_pinned_rplidar_patch_bins_only_measured_returns(tmp_path):
    patch = Path(__file__).resolve().parents[3] / 'driver-patches/rplidar-c1-scan.patch'
    # The compiler exercises the actual helper shipped in the patch, without
    # importing the vendor workspace or connecting to the Pi.
    subprocess.run(
        ['git', 'apply', '--include=src/uamc_scan_bins.hpp', str(patch)],
        cwd=tmp_path, check=True,
    )
    fixture = tmp_path / 'check_bins.cpp'
    fixture.write_text(r'''
#include "src/uamc_scan_bins.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>

struct Node
{
    std::uint16_t angle_z_q14;
    std::uint32_t dist_mm_q2;
};

int main()
{
    for (std::size_t multiple : {1, 2}) {
        const auto boundary = std::uint16_t(65536 / (720 * multiple));
        const auto last_center = std::uint16_t(65536 - 65536 / (360 * multiple));
        const Node nodes[]{{0, 8000}, {boundary, 12000},
                           {std::uint16_t(boundary + 1), 6000}, {16384, 16000},
                           {32768, 0}, {last_center, 20000}, {65535, 4000}};
        const auto bins = uamc::compensated_scan_bins(nodes, 7, multiple);
        assert(bins.size() == 360 * multiple);
        assert(uamc::last_bin_degrees(multiple) == 360.0 - 1.0 / multiple);
        assert(bins.front().dist_mm_q2 == 4000);
        assert(bins[1].dist_mm_q2 == 6000);
        assert(bins[90 * multiple].dist_mm_q2 == 16000);
        assert(bins.back().dist_mm_q2 == 20000);
        assert(std::isnan(uamc::scan_range_m(bins[2].dist_mm_q2)));
        assert(std::isnan(uamc::scan_range_m(bins[180 * multiple].dist_mm_q2)));
        assert(uamc::scan_range_m(bins.front().dist_mm_q2) == 1.0f);
        assert(std::count_if(bins.begin(), bins.end(), [](const auto& node) {
            return node.dist_mm_q2 != 0;
        }) == 4);
        const Node invalid[]{{16384, 0}};
        const auto unobserved = uamc::compensated_scan_bins(invalid, 1, multiple);
        assert(std::all_of(unobserved.begin(), unobserved.end(), [](const auto& node) {
            return std::isnan(uamc::scan_range_m(node.dist_mm_q2));
        }));
    }
}
''')
    executable = tmp_path / 'check_bins'
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    str(fixture), '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)


def test_pi_drivers_repos_pins_usb_cam_to_the_fixed_commit():
    text = (Path(__file__).resolve().parents[3] / 'pi-drivers.repos').read_text()
    assert 'rplidar_ros:' in text and 'usb_cam:' in text
    assert 'https://github.com/ros-drivers/usb_cam.git' in text
    assert 'version: 501af3d428513b2fd520b7a087ba5774b4d6181d' in text


def test_pi_setup_fails_when_usb_cam_is_the_apt_build(fake_docker):
    env, _ = fake_docker
    done = run(PI_SETUP, '--check-only',
               env={**env, 'FAKE_USB_CAM_PREFIX': '/opt/ros/jazzy'})
    assert '[FAIL] ros: usb_cam resolves to /opt/ros/jazzy' in done.stdout
    assert 'buggy' in done.stdout and done.returncode == 1


def test_pi_setup_accepts_usb_cam_from_the_workspace_overlay(fake_docker):
    env, _ = fake_docker
    done = run(PI_SETUP, '--check-only', env=env)
    assert '[ ok ] ros: usb_cam at /home/pi/car/ros2_ws/install/usb_cam' in done.stdout
    assert 'usb_cam resolves to' not in done.stdout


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
