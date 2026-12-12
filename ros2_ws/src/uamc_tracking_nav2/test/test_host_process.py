"""Run the Nav2 host in a process of its own, as the mission process would.

tracker_probe starts the host on the test fixture, drives it for 100 cycles on a synthetic
odom -> base_link transform it publishes itself, and exits. The cases check the host's start,
its effective RPP parameters against the A6-sim plan's table, and its shutdown in a process
of its own: after a normal end and after SIGINT while the host is up. Nav2's costmap and
lifecycle nodes segfault at exit upstream when destroyed after rclpp::shutdown(); the host
leaks them on purpose in that case (see the package README), so the exit status must be 0.

Each child runs on this test's own ROS domain with localhost-only discovery, whatever the
environment says, and dies with the test (PR_SET_PDEATHSIG). CMake registers the same domain,
which test_cmake_registers_the_same_domain checks.
"""

import ctypes
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
FIXTURE = PACKAGE / 'test/rpp_params.yaml'
# The test's own ROS domain: the one ament_cmake_ros's isolated runner picked for this run
# (so parallel tests never meet), or 89 when the file is run by hand.
DOMAIN = os.environ.get('ROS_DOMAIN_ID') or '89'

# The A6-sim plan, "RPP parameters in the sim": every value that differs from the Nav2 1.3.14
# default (parameter_handler.cpp:36-110), plus the ones the plan pins to a stated value.
PLAN_TABLE = {
    'desired_linear_vel': 0.16,
    'lookahead_dist': 0.60,
    'use_velocity_scaled_lookahead_dist': False,
    'use_rotate_to_heading': False,
    'allow_reversing': False,
    'use_collision_detection': False,
    'use_cost_regulated_linear_velocity_scaling': False,
    'use_regulated_linear_velocity_scaling': True,
    'regulated_linear_scaling_min_radius': 0.425,
    'regulated_linear_scaling_min_speed': 0.10,
    'use_fixed_curvature_lookahead': False,
    'approach_velocity_scaling_dist': 0.05,
    'min_approach_linear_velocity': 0.05,
    'interpolate_curvature_after_goal': False,
    'transform_tolerance': 0.1,
}
# Every other RPP parameter keeps its 1.3.14 default.
NAV2_DEFAULTS = {
    'min_lookahead_dist': 0.3,
    'max_lookahead_dist': 0.9,
    'lookahead_time': 1.5,
    'rotate_to_heading_angular_vel': 1.8,
    'max_allowed_time_to_collision_up_to_carrot': 1.0,
    'cost_scaling_dist': 0.6,
    'cost_scaling_gain': 1.0,
    'inflation_cost_scaling_factor': 3.0,
    'curvature_lookahead_dist': 0.6,
    'rotate_to_heading_min_angle': 0.785,
    'max_angular_accel': 3.2,
    'use_cancel_deceleration': False,
    'cancel_deceleration': 3.2,
    'stateful': True,
    'max_robot_pose_search_dist': 1.475,  # half the costmap window, less one cell
}


def die_with_parent():
    """Linux: SIGKILL the child if the test process dies, so no node outlives a crash."""
    ctypes.CDLL('libc.so.6').prctl(1, signal.SIGKILL)  # PR_SET_PDEATHSIG


def forced_environment(base):
    """Environment of every child: this test's own domain, localhost only, whatever `base` says."""
    env = dict(base)
    env['ROS_DOMAIN_ID'] = DOMAIN
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env.pop('ROS_STATIC_PEERS', None)
    env.pop('ROS_LOCALHOST_ONLY', None)
    return env


@pytest.fixture(scope='module')
def probe():
    try:
        prefix = Path(get_package_prefix('uamc_tracking_nav2'))
    except PackageNotFoundError as error:
        pytest.fail(f'{error}: build and source the workspace before running this test')
    return prefix / 'lib/uamc_tracking_nav2/tracker_probe'


def start(probe, *arguments):
    return subprocess.Popen(
        [str(probe), str(FIXTURE), *arguments], env=forced_environment(os.environ),
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, preexec_fn=die_with_parent)


def test_forced_environment_overrides_a_hostile_one():
    env = forced_environment({'ROS_DOMAIN_ID': '5', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET',
                              'ROS_STATIC_PEERS': '10.0.0.1', 'ROS_LOCALHOST_ONLY': '0'})
    assert env == {'ROS_DOMAIN_ID': DOMAIN, 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}


def test_cmake_registers_the_test_on_an_isolated_domain():
    # The domain comes from the isolated runner, not from a number pinned in CMake: a pinned
    # one is shared by every checkout and run on the machine that pins the same number.
    registration = re.search(
        r'ament_add_ros_isolated_pytest_test\(nav2_host_process_test[^)]*\)',
        (PACKAGE / 'CMakeLists.txt').read_text(), re.DOTALL)
    assert registration and 'ROS_DOMAIN_ID' not in registration.group(0)


def test_runs_100_cycles_and_exits_cleanly(probe):
    process = start(probe, '--cycles', '100')
    output, _ = process.communicate(timeout=60)
    assert process.returncode == 0, output
    match = re.search(r'cycles=(\d+) steering=(\d+)', output)
    assert match and int(match.group(1)) == 100, output
    # The costmap activates once the transform exists; the first cycles may be "not ready".
    assert int(match.group(2)) >= 90, output


def test_effective_rpp_parameters_are_the_plan_table(probe):
    process = start(probe, '--dump')
    output, _ = process.communicate(timeout=60)
    assert process.returncode == 0, output
    dumped = next(line for line in output.splitlines() if line.startswith('{'))
    effective = {name[len('FollowPath.'):]: value for name, value in json.loads(dumped).items()
                 if name.startswith('FollowPath.')}
    assert effective == pytest.approx({**NAV2_DEFAULTS, **PLAN_TABLE})
    # Spelled out for the three groups the plan says must not differ: no spin, no collision
    # detection, no cost scaling.
    assert effective['use_rotate_to_heading'] is False
    assert effective['use_collision_detection'] is False
    assert effective['use_cost_regulated_linear_velocity_scaling'] is False


def test_the_session_lookahead_overrides_the_file(probe):
    process = start(probe, '--dump', '--lookahead', '0.35')
    output, _ = process.communicate(timeout=60)
    assert process.returncode == 0, output
    dumped = next(line for line in output.splitlines() if line.startswith('{'))
    assert json.loads(dumped)['FollowPath.lookahead_dist'] == pytest.approx(0.35)


@pytest.mark.parametrize('run', range(3))
def test_sigint_while_the_host_is_up_exits_zero_not_by_segfault(probe, run):
    process = start(probe, '--cycles', '20', '--hold')
    deadline = time.monotonic() + 30.0
    lines = []
    while time.monotonic() < deadline:
        line = process.stdout.readline()
        lines.append(line)
        if line.startswith('holding'):
            break
    else:
        process.kill()
        pytest.fail('probe never reached the hold:\n' + ''.join(lines))
    process.send_signal(signal.SIGINT)
    try:
        rest, _ = process.communicate(timeout=20)
    except subprocess.TimeoutExpired:
        process.kill()
        pytest.fail('probe did not exit after SIGINT')
    assert process.returncode == 0, ''.join(lines) + rest
    assert 'done' in rest
