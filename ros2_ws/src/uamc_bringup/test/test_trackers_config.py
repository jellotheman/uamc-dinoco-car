"""config/trackers.yaml: the RPP entry is the A6-sim plan's table, and the host accepts it.

The first cases pin the file against the plan's "RPP parameters in the sim" table. The last runs
the installed Nav2 host (uamc_tracking_nav2's tracker_probe) on the parameters file made from the
entry and compares the parameters the host ends up with, so a parameter that the file misspells
or the host ignores shows up here. The probe runs on this test's own ROS domain with
localhost-only discovery and dies with the test; CMake registers the same domain.
"""

import ctypes
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
import pytest

from uamc_bringup.physical_profile import load_path as load_physical_profile
from uamc_bringup.tracker_params import (
    load_trackers, parameters_file_content, write_parameters_file,
)

BRINGUP = Path(__file__).resolve().parents[1]
# The test's own ROS domain: the one ament_cmake_ros's isolated runner picked for this run
# (so parallel tests never meet), or 92 when the file is run by hand.
DOMAIN = os.environ.get('ROS_DOMAIN_ID') or '92'
TRACKERS = BRINGUP / 'config/trackers.yaml'

# The plan's table, as values the file must hold. `lookahead_dist` is not here: it comes from the
# session (practice_limits.yaml's lookahead_m), not from this file.
PLAN_TABLE = {
    'desired_linear_vel': 0.16,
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
# Every other RPP parameter keeps its Nav2 1.3.14 default (parameter_handler.cpp:36-110).
NAV2_DEFAULTS = {
    'lookahead_dist': 0.6,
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
    'max_robot_pose_search_dist': 1.475,
}
HOST = {
    'controller_class': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
    'controller_name': 'FollowPath',
    'controller_frequency': 33.3,
    'min_tracking_speed': 0.05,
}


@pytest.fixture(scope='module')
def rpp():
    return load_trackers(TRACKERS)['rpp']


@pytest.fixture(scope='module')
def rpp_car():
    return load_trackers(TRACKERS)['rpp_car']


@pytest.fixture(scope='module')
def vehicle():
    return load_physical_profile(BRINGUP / 'config/physical_vehicle.yaml')


def test_the_file_has_the_rpp_entry():
    trackers = load_trackers(TRACKERS)
    assert 'rpp' in trackers
    assert set(trackers['rpp']) == {'class', 'host', 'controller', 'costmap'}
    assert trackers['rpp']['class'] == 'uamc_tracking_nav2/Nav2ControllerTracker'


def test_the_controller_group_is_the_plan_table(rpp):
    assert rpp['controller'] == PLAN_TABLE
    # The three groups that must not differ from the table, named: no spin, no collision
    # detection, no cost scaling.
    assert rpp['controller']['use_rotate_to_heading'] is False
    assert rpp['controller']['use_collision_detection'] is False
    assert rpp['controller']['use_cost_regulated_linear_velocity_scaling'] is False


def test_the_host_group_is_the_plan_table(rpp):
    assert rpp['host'] == HOST


def test_the_costmap_is_an_empty_rolling_window_in_odom(rpp):
    costmap = rpp['costmap']
    assert 'plugins' not in costmap  # the host always starts it with no layers
    assert (costmap['global_frame'], costmap['robot_base_frame']) == ('odom', 'base_link')
    assert costmap['rolling_window'] is True
    assert (costmap['width'], costmap['height'], costmap['resolution']) == (3, 3, 0.1)


def test_the_file_does_not_copy_session_values(rpp):
    # Wheelbase, max_steering and the lookahead come from the session.
    text = (BRINGUP / 'config/trackers.yaml').read_text()
    assert not re.search(r'^\s*(wheelbase|max_steering|lookahead_dist|lookahead_m)\b', text, re.M)


def test_the_parameters_file_has_a_section_per_node(rpp):
    content = parameters_file_content(rpp, 'lane', use_sim_time=True)
    assert set(content) == {'/tracker/lane', '/tracker/lane_costmap'}
    host = content['/tracker/lane']['ros__parameters']
    assert host['FollowPath'] == PLAN_TABLE and host['use_sim_time'] is True
    assert content['/tracker/lane_costmap']['ros__parameters']['use_sim_time'] is True

def test_a_collision_costmap_makes_the_host_mirror_it_and_rpp_check_collisions(rpp):
    content = parameters_file_content(rpp, 'lane', use_sim_time=True, collision_costmap={
        'topic': '/local_costmap/costmap', 'resolution': 0.05})
    host = content['/tracker/lane']['ros__parameters']
    assert host['costmap_mirror_topic'] == '/local_costmap/costmap'
    assert host['FollowPath']['use_collision_detection'] is True
    assert content['/tracker/lane_costmap']['ros__parameters']['resolution'] == 0.05
    plain = parameters_file_content(rpp, 'lane', use_sim_time=True)
    assert 'costmap_mirror_topic' not in plain['/tracker/lane']['ros__parameters']
    assert plain['/tracker/lane']['ros__parameters']['FollowPath'] == PLAN_TABLE
    assert plain['/tracker/lane_costmap']['ros__parameters']['resolution'] == 0.1
    assert rpp['controller']['use_collision_detection'] is False  # the entry is not changed


def die_with_parent():
    """Linux: SIGKILL the child if the test process dies, so no node outlives a crash."""
    ctypes.CDLL('libc.so.6').prctl(1, signal.SIGKILL)  # PR_SET_PDEATHSIG


def forced_environment(base):
    """Environment of the child: this test's own domain, localhost only, whatever `base` says."""
    env = dict(base)
    env['ROS_DOMAIN_ID'] = DOMAIN
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env.pop('ROS_STATIC_PEERS', None)
    env.pop('ROS_LOCALHOST_ONLY', None)
    return env


def test_cmake_registers_the_test_on_an_isolated_domain():
    # The domain comes from the isolated runner, not from a number pinned in CMake: a pinned
    # one is shared by every checkout and run on the machine that pins the same number.
    registration = re.search(
        r'ament_add_ros_isolated_pytest_test\(trackers_config_test[^)]*\)',
        (BRINGUP / 'CMakeLists.txt').read_text(), re.DOTALL)
    assert registration and 'ROS_DOMAIN_ID' not in registration.group(0)


def test_the_host_ends_up_with_the_plan_table(rpp, tmp_path):
    try:
        probe = Path(get_package_prefix('uamc_tracking_nav2')) / \
            'lib/uamc_tracking_nav2/tracker_probe'
    except PackageNotFoundError as error:
        pytest.fail(f'{error}: uamc_tracking_nav2 is an exec dependency of uamc_bringup')
    parameters = tmp_path / 'tracker.yaml'
    write_parameters_file(rpp, 'tracker', parameters)
    result = subprocess.run(
        [str(probe), str(parameters), '--dump', '--lookahead', '0.6'],
        env=forced_environment(os.environ), capture_output=True, text=True, timeout=60,
        preexec_fn=die_with_parent)
    assert result.returncode == 0, result.stdout + result.stderr
    dumped = json.loads(next(line for line in result.stdout.splitlines() if line.startswith('{')))
    effective = {name[len('FollowPath.'):]: value for name, value in dumped.items()
                 if name.startswith('FollowPath.')}
    assert effective == pytest.approx({**NAV2_DEFAULTS, **PLAN_TABLE})
    for name, value in HOST.items():
        assert dumped[name] == pytest.approx(value)


def test_the_sim_rpp_entry_keeps_the_sim_clamp():
    # A6-phys must not change a sim value: 0.232 / tan(0.50 rad).
    rpp = load_trackers(TRACKERS)['rpp']
    assert rpp['controller']['regulated_linear_scaling_min_radius'] == 0.425
    assert rpp['costmap']['footprint'] == '[[-0.1,-0.125],[0.3,-0.125],[0.3,0.125],[-0.1,0.125]]'


def test_rpp_car_is_the_sim_entry_with_the_cars_radius_and_footprint(rpp, rpp_car):
    assert set(rpp_car) == {'class', 'host', 'controller', 'costmap'}
    assert rpp_car['class'] == rpp['class']
    assert rpp_car['host'] == rpp['host']
    controller = dict(rpp_car['controller'])
    # A6-phys D9: the tightest circle the car can drive: the wider (left) lock's 0.485 m measured
    # under drive at the 750 us span (2026-12-14), taken through the rounded-down steering limit
    # 0.446 rad and rounded up to 0.486 m.
    assert controller.pop('regulated_linear_scaling_min_radius') == 0.486
    expected = dict(rpp['controller'])
    expected.pop('regulated_linear_scaling_min_radius')
    assert controller == expected
    costmap = dict(rpp_car['costmap'])
    footprint = costmap.pop('footprint')
    sim_costmap = dict(rpp['costmap'])
    sim_costmap.pop('footprint')
    assert costmap == sim_costmap


def test_rpp_car_radius_is_the_physical_profiles_and_its_steering_limit(rpp_car, vehicle):
    limits = vehicle['vehicle']
    radius = rpp_car['controller']['regulated_linear_scaling_min_radius']
    assert radius == limits['min_turn_radius_m'] == 0.486
    # The radius is the steering limit seen through the wheelbase, rounded up: never shorter than
    # the limit allows.
    assert 0.0 <= radius - limits['wheelbase_m'] / math.tan(limits['max_steering_rad']) < 1e-3


def test_rpp_car_footprint_is_the_physical_profiles_outline(rpp_car, vehicle):
    outline = vehicle['footprint']
    # Nav2 footprint order: the rectangle around base_link, rear axle at the origin.
    corners = [[-outline['rear'], -outline['right']], [outline['front'], -outline['right']],
               [outline['front'], outline['left']], [-outline['rear'], outline['left']]]
    assert json.loads(rpp_car['costmap']['footprint']) == corners


def test_the_host_ends_up_with_the_cars_table(rpp_car, tmp_path):
    try:
        probe = Path(get_package_prefix('uamc_tracking_nav2')) / \
            'lib/uamc_tracking_nav2/tracker_probe'
    except PackageNotFoundError as error:
        pytest.fail(f'{error}: uamc_tracking_nav2 is an exec dependency of uamc_bringup')
    parameters = tmp_path / 'tracker.yaml'
    write_parameters_file(rpp_car, 'tracker', parameters)
    result = subprocess.run(
        [str(probe), str(parameters), '--dump', '--lookahead', '0.6'],
        env=forced_environment(os.environ), capture_output=True, text=True, timeout=60,
        preexec_fn=die_with_parent)
    assert result.returncode == 0, result.stdout + result.stderr
    dumped = json.loads(next(line for line in result.stdout.splitlines() if line.startswith('{')))
    effective = {name[len('FollowPath.'):]: value for name, value in dumped.items()
                 if name.startswith('FollowPath.')}
    assert effective == pytest.approx(
        {**NAV2_DEFAULTS, **PLAN_TABLE, 'regulated_linear_scaling_min_radius': 0.486})
