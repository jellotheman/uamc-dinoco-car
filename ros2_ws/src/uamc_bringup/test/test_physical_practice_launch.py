"""Assemble `practice.launch.py environment:=physical` without starting any process.

The simulator path is covered by test_effective_session.py; these tests cover the car's graph:
its node set and parameters, the session.json it records, and every refusal. The actuator
calibration comes from the real fitter on synthetic recordings and is checked by the real
`calibration_check` (the A2 adapter's loader), so the caps rules under test are the adapter's.
"""

import hashlib
import importlib.util
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
from unittest.mock import patch

from ament_index_python.packages import PackageNotFoundError
from launch import LaunchContext
from launch.actions import ExecuteProcess
import pytest
import yaml

import actuator_synthetic as synth
from uamc_bringup import physical_practice
from uamc_bringup.camera_calibration import write_camera_info
from uamc_bringup.effective_session import DEFAULT_BYPASS_TRACKER
from uamc_bringup.physical_graph import bridge_parameters
from uamc_bringup.physical_profile import load_path
from uamc_bringup.tracker_params import load_trackers, parameters_file_content


BRINGUP = Path(__file__).resolve().parents[1]
SIM = BRINGUP.parent / 'uamc_sim'
FIT = BRINGUP / 'scripts/actuator_fit'


def load_launch():
    spec = importlib.util.spec_from_file_location(
        'practice', BRINGUP / 'launch/practice.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def fit_calibration(directory, *, left_radius=0.30, right_radius=0.33):
    """Fit a calibration to synthetic recordings of a car with the given full-lock radii."""
    wheelbase = synth.WHEELBASE
    truth = synth.Truth(steer_points=(
        (-1.0, math.atan(wheelbase / left_radius)), (-0.5, 0.36), (0.03, 0.0), (0.5, -0.33),
        (1.0, -math.atan(wheelbase / right_radius))))
    directory.mkdir(parents=True, exist_ok=True)
    synth.write_recording(directory / 'throttle.jsonl', truth, synth.Options(
        mode='throttle', steps=synth.throttle_steps(0.15, 0.45, 0.025)))
    synth.write_recording(directory / 'steer.jsonl', truth, synth.Options(
        mode='steer', steps=synth.steer_steps(9), hold_s=4.0, throttle=0.30))
    done = subprocess.run(
        [sys.executable, str(FIT), '--throttle', str(directory / 'throttle.jsonl'),
         '--steer', str(directory / 'steer.jsonl'), '--out', str(directory / 'cal.yaml'),
         '--report', str(directory / 'report.json')], capture_output=True, text=True)
    assert done.returncode == 0, done.stderr
    return directory / 'cal.yaml'


@pytest.fixture(scope='session')
def calibrations(tmp_path_factory):
    root = tmp_path_factory.mktemp('actuator')
    return {
        # Locks of 0.66 and 0.62 rad: beyond the profile's 0.446 rad.
        'good': fit_calibration(root / 'good'),
        # The right lock reaches only 0.343 rad (radius 0.65 m), under the profile's 0.446 rad.
        'short_lock': fit_calibration(root / 'short', right_radius=0.65),
    }


@pytest.fixture
def physical(tmp_path, monkeypatch, calibrations):
    launch = load_launch()
    shares = {}
    for package in (BRINGUP, SIM):
        share = tmp_path / package.name
        shutil.copytree(package / 'config', share / 'config')
        shares[package.name] = str(share)
    config = tmp_path / 'uamc_bringup/config'
    write_camera_info(
        config / 'camera_calibration.yaml', width=640, height=480, camera_name='uamc_camera',
        k=[520.0, 0.0, 322.0, 0.0, 521.0, 241.0, 0.0, 0.0, 1.0],
        d=[-0.05, 0.02, 0.001, -0.002, 0.0])
    shutil.copyfile(calibrations['good'], config / 'actuator_calibration.yaml')
    missing = set()

    def prefix(name):
        if name in missing:
            raise PackageNotFoundError(name)
        return shares.get(name, '/opt/ros/jazzy')

    monkeypatch.setattr(launch, 'get_package_share_directory', shares.__getitem__)
    monkeypatch.setattr(launch, 'get_package_prefix', prefix)
    monkeypatch.setattr(Path, 'home', lambda: tmp_path)
    monkeypatch.setenv('ROS_DOMAIN_ID', '78')
    context = LaunchContext()
    context.launch_configurations.update(
        environment='physical', task='qualification', obstacle='in_path', camera='true',
        lidar='true', headless='true', record_root=str(tmp_path / 'recordings'),
        omit_record_topic='')
    return launch, context, tmp_path, config, missing


def assemble(launch, context):
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        actions = launch.assemble(context)
    return actions, {call.kwargs['executable']: call.kwargs for call in nodes.call_args_list}


def session(directory):
    path, = (directory / 'recordings').glob('*/session.json')
    return path.parent, json.loads(path.read_text())


def test_the_physical_graph_is_the_car_without_any_simulator_node(physical):
    launch, context, _, _, _ = physical
    _, nodes = assemble(launch, context)
    assert list(nodes) == [
        'session_monitor', 'vehicle_link', 'robot_state_publisher', 'ekf_node', 'scan_watchdog',
        'rplidar_node', 'nav2_costmap_2d', 'usb_cam_node_exe', 'lane_perception',
        'stopping_assessment', 'motion_authority', 'practice_mission']
    assert list(nodes) == list(physical_practice.NODE_ORDER[:-1])
    forbidden = {'sim_adapter', 'sim_odom_relay', 'sensor_bridge', 'physical_adapter'}
    assert not forbidden & set(nodes)
    assert 'practice_view' not in nodes  # headless


def test_the_operator_view_starts_unless_headless(physical):
    launch, context, _, _, _ = physical
    context.launch_configurations['headless'] = 'false'
    _, nodes = assemble(launch, context)
    assert list(nodes)[-1] == 'practice_view'
    assert nodes['practice_view']['parameters'][0]['use_sim_time'] is False


def test_children_use_the_wall_clock_and_the_owner_prefix(physical):
    launch, context, _, _, _ = physical
    _, nodes = assemble(launch, context)
    for name, node in nodes.items():
        for parameters in node['parameters']:
            if isinstance(parameters, dict) and 'use_sim_time' in parameters:
                assert parameters['use_sim_time'] is False, name
        assert 'owned_process' in node['prefix'], name
    assert nodes['nav2_costmap_2d']['prefix'].endswith(physical_practice.NO_CORE_DUMP_PREFIX)


def test_vehicle_link_owns_the_esp32_with_the_drive_calibration(physical):
    launch, context, directory, _, _ = physical
    _, nodes = assemble(launch, context)
    record, settings = session(directory)
    profile = settings['profile']
    link = nodes['vehicle_link']
    assert link['name'] == 'vehicle_link'
    parameters = link['parameters'][0]
    assert parameters == {
        **bridge_parameters(profile, reopen_interval=False),
        'use_sim_time': False, 'session_id': settings['session_id'],
        'backend_session_id': settings['backend_session_id'],
        'calibration_file': str(record / 'actuator_calibration.yaml'),
        'max_speed': 0.17, 'max_steering': 0.446, 'status_topic': '/physical/backend',
        'motion_feedback_stale_report_period_ms': 50}
    assert parameters['serial_device'] == profile['serial']['esp32']
    assert 'reopen_interval_ms' not in parameters
    assert settings['session_id'] != settings['backend_session_id']


def test_authority_reads_the_vehicle_links_backend_and_the_cars_limits(physical):
    launch, context, directory, _, _ = physical
    _, nodes = assemble(launch, context)
    _, settings = session(directory)
    authority = nodes['motion_authority']
    assert authority['remappings'] == [('/sim/backend', '/physical/backend')]
    parameters = authority['parameters'][0]
    assert parameters['max_steering'] == 0.446 and parameters['max_speed'] == 0.17
    assert parameters['control_period_ms'] == 50
    assert parameters['wheelbase'] == 0.232
    assert parameters['session_id'] == settings['session_id']
    limits = yaml.safe_load((BRINGUP / 'config/practice_limits.yaml').read_text())
    assert {key: parameters[key] for key in limits} == limits
    assert parameters['cruise_speed_mps'] == 0.16
    assert parameters['footprint_front'] == 0.281 and parameters['footprint_rear'] == 0.049
    assert parameters['footprint_half_width'] == 0.1025
    # Every driving node gets the same values.
    for name in ('lane_perception', 'stopping_assessment', 'practice_mission'):
        for key in ('max_steering', 'max_speed', 'wheelbase', 'session_id', 'sensor_timeout_s'):
            assert nodes[name]['parameters'][0][key] == parameters[key], (name, key)
    assert 'remappings' not in nodes['practice_mission']


def test_perception_gets_the_profiles_physical_group(physical):
    launch, context, _, _, _ = physical
    _, nodes = assemble(launch, context)
    parameters = nodes['lane_perception']['parameters'][0]
    assert parameters['reliable_camera_images'] is True
    assert (parameters['rear_axle_height'], parameters['lane_min_brightness'],
            parameters['paint_center_spacing_m']) == (0.042, 145, 0.37)
    assert type(parameters['lane_min_brightness']) is int
    # The car's marks are white and the lane node has no default paint (T8f-a).
    assert parameters['course_mark_paint'] == 'white'
    assert parameters['footprint_front'] == 0.281


def test_mission_requires_the_vehicle_links_two_input_diagnostics(physical):
    launch, context, _, _, _ = physical
    _, nodes = assemble(launch, context)
    standard, trackers = nodes['practice_mission']['parameters']
    assert standard['required_diagnostics'] == [
        'vehicle_link: imu topic status', 'vehicle_link: wheel topic status']
    assert trackers == {'tracker': 'uamc_tracking/PurePursuitTracker',
                        'bypass_tracker': 'uamc_tracking/PurePursuitTracker'}


def test_commissioning_override_is_recorded_and_wired_to_assessment_and_authority(physical):
    launch, context, directory, _, _ = physical
    context.launch_configurations['allow_unobserved_stopping_corridor'] = 'true'
    actions, nodes = assemble(launch, context)
    assert session(directory)[1]['arguments']['allow_unobserved_stopping_corridor'] is True
    for name in ('motion_authority', 'stopping_assessment'):
        assert nodes[name]['parameters'][0]['allow_unobserved_stopping_corridor'] is True
    assert isinstance(actions[-1], launch.TimerAction)


def test_rpp_runs_the_cars_entry_with_a_wall_clock_parameters_file(physical):
    launch, context, directory, _, _ = physical
    context.launch_configurations['tracker'] = 'rpp'
    _, nodes = assemble(launch, context)
    record, settings = session(directory)
    entry = load_trackers(BRINGUP / 'config/trackers.yaml')['rpp_car']
    assert settings['trackers']['lane'] == {'selection': 'rpp_car', 'entry': entry}
    assert settings['trackers']['bypass']['selection'] == DEFAULT_BYPASS_TRACKER
    assert settings['arguments'] == {
        'task': 'qualification', 'tracker': 'rpp', 'allow_unobserved_stopping_corridor': False}
    _, trackers = nodes['practice_mission']['parameters']
    assert trackers == {
        'tracker': 'uamc_tracking_nav2/Nav2ControllerTracker',
        'bypass_tracker': 'uamc_tracking/PurePursuitTracker',
        'tracker_parameters_file': str(record / 'tracker_lane.yaml')}
    assert yaml.safe_load((record / 'tracker_lane.yaml').read_text()) == parameters_file_content(
        entry, 'lane', use_sim_time=False)
    controller = entry['controller']
    assert controller['regulated_linear_scaling_min_radius'] == 0.486


def test_rpp_car_is_accepted_by_name_too(physical):
    launch, context, directory, _, _ = physical
    context.launch_configurations['tracker'] = 'rpp_car'
    assemble(launch, context)
    assert session(directory)[1]['trackers']['lane']['selection'] == 'rpp_car'


def test_the_camera_runs_from_the_staged_calibration(physical):
    launch, context, directory, _, _ = physical
    _, nodes = assemble(launch, context)
    record, settings = session(directory)
    camera = nodes['usb_cam_node_exe']
    assert (camera['package'], camera['name'], camera['namespace']) == (
        'usb_cam', 'usb_cam', 'camera')
    assert camera['parameters'][0] == {
        'video_device': '/dev/video0', 'image_width': 640, 'image_height': 480,
        'framerate': 30.0, 'pixel_format': 'mjpeg2rgb', 'camera_name': 'uamc_camera',
        'frame_id': 'camera_optical_frame',
        'camera_info_url': 'file://' + str(record / 'camera_calibration.yaml')}
    assert 'respawn' not in camera


def test_static_tf_ekf_lidar_and_costmap_come_from_the_snapshot(physical):
    launch, context, directory, _, _ = physical
    _, nodes = assemble(launch, context)
    _, settings = session(directory)
    urdf = nodes['robot_state_publisher']['parameters'][0]['robot_description']
    assert 'base_link_to_camera_link' in urdf and 'camera_optical_frame' in urdf
    assert nodes['robot_state_publisher']['name'] == 'static_tf'
    assert nodes['ekf_node']['parameters'][0]['twist0'] == '/wheel/twist'
    assert nodes['ekf_node']['remappings'] == [('odometry/filtered', '/odometry/filtered')]
    assert nodes['rplidar_node']['respawn'] is True
    costmap = nodes['nav2_costmap_2d']
    assert (costmap['name'], costmap['namespace']) == ('local_costmap', '/local_costmap')
    assert costmap['parameters'][0]['use_sim_time'] is False
    assert 'footprint' in costmap['parameters'][0]
    assert settings['costmap_footprint'] == {
        'front': 0.281, 'rear': 0.049, 'left': 0.1025, 'right': 0.1025}


def test_session_json_records_the_physical_session(physical, calibrations):
    launch, context, directory, config, _ = physical
    assemble(launch, context)
    record, settings = session(directory)
    profile = load_path(config / 'physical_vehicle.yaml')
    assert settings['environment'] == 'Physical'
    assert settings['mode'] == 'Autonomous practice'
    assert settings['task'] == 'obstacle_stop'
    assert settings['ros_domain_id'] == '78'
    assert settings['profile'] == profile
    assert settings['profile_revision'] == profile['profile_revision']
    assert settings['revision'] == launch.source_revision()
    assert settings['trackers'] == {
        'lane': {'selection': 'lane_steering', 'entry': {'class': 'uamc_tracking/PurePursuitTracker'}},
        'bypass': {'selection': 'lane_steering', 'entry': {'class': 'uamc_tracking/PurePursuitTracker'}}}
    for key in ('gz_partition', 'scene'):
        assert key not in settings
    limits = yaml.safe_load((BRINGUP / 'config/practice_limits.yaml').read_text())
    assert settings['limits'] == limits
    assert settings['parameters']['session_id'] == settings['session_id']
    # Calibration files: where they came from, the copy the children read, and its checksum.
    sources = {'camera': config / 'camera_calibration.yaml',
               'actuator': config / 'actuator_calibration.yaml'}
    for name, source in sources.items():
        entry = settings['calibration'][name]
        digest = hashlib.sha256(source.read_bytes()).hexdigest()
        assert entry['source'] == str(source) and entry['sha256'] == digest
        assert Path(entry['path']).parent == record
        assert hashlib.sha256(Path(entry['path']).read_bytes()).hexdigest() == digest
    profile_entry = settings['calibration']['profile']
    assert profile_entry['path'] == str(config / 'physical_vehicle.yaml')
    assert profile_entry['sha256'] == hashlib.sha256(
        (config / 'physical_vehicle.yaml').read_bytes()).hexdigest()
    check = settings['calibration']['actuator']['check']
    assert check['valid'] is True and check['caps'] == {
        'max_speed': 0.17, 'max_steering': 0.446, 'ok': True}
    assert settings['calibration']['camera']['image_size'] == [640, 480]
    assert json.loads((record / 'session_end.json').read_text()) == {'state': 'open_or_interrupted'}


def test_the_snapshot_exists_before_any_child_starts(physical):
    launch, context, directory, _, _ = physical
    seen = []
    real = launch.Node

    def node(**kwargs):
        seen.append(len(list((directory / 'recordings').glob('*/session.json'))))
        return real(**kwargs)

    with patch.object(launch, 'Node', node):
        launch.assemble(context)
    assert seen and set(seen) == {1}


def test_children_read_the_staged_copies_not_the_originals(physical):
    launch, context, directory, config, _ = physical
    _, nodes = assemble(launch, context)
    record, _ = session(directory)
    # Replacing the original after launch changes nothing the children read.
    before = (record / 'actuator_calibration.yaml').read_bytes()
    (config / 'actuator_calibration.yaml').write_text('changed: true\n')
    assert (record / 'actuator_calibration.yaml').read_bytes() == before
    assert nodes['vehicle_link']['parameters'][0]['calibration_file'].startswith(str(record))


def test_the_recorder_records_the_car_and_keeps_the_wall_clock(physical):
    launch, context, directory, _, _ = physical
    actions, nodes = assemble(launch, context)
    record, _ = session(directory)
    recorder, = (action for action in actions if type(action) is ExecuteProcess)
    command = recorder.cmd
    words = [part[0].text if hasattr(part[0], 'text') else str(part[0]) for part in command]
    assert '--use-sim-time' not in words
    assert '--topics' not in words
    pattern = words[words.index('--regex') + 1]
    assert pattern.startswith('^(') and pattern.endswith(')$')
    topics = [item.replace('\\/', '/') for item in pattern[2:-2].split('|')]
    assert topics == list(physical_practice.RECORD_TOPICS)
    for needed in ('/physical/backend', '/feedback/motion', '/imu/data_raw', '/wheel/twist',
                   '/wheel/encoder', '/diagnostics', '/camera/image_raw', '/camera/camera_info',
                   '/scan', '/local_costmap/costmap', '/odometry/filtered', '/tf_static',
                   '/perception/lane', '/perception/stopping', '/mission/result',
                   '/drive/authorized', '/authority/status', '/session/setup',
                   '/session/recorder', '/mission/task_state', '/mission/decision_record'):
        assert needed in topics
    assert not [topic for topic in topics if topic.startswith('/sim/') or topic == '/clock']
    assert words[words.index('--output') + 1] == str(record / 'bag')
    required = nodes['session_monitor']['parameters'][0]['required_topics']
    assert set(required) == set(topics) - set(physical_practice.OPTIONAL_RECORD_TOPICS)
    monitor = nodes['session_monitor']['parameters'][0]
    assert monitor['environment'] == 'Physical'
    assert monitor['settings_path'] == str(record / 'session.json')


def test_a_recorder_fault_trial_still_works(physical):
    launch, context, directory, _, _ = physical
    context.launch_configurations['omit_record_topic'] = '/scan'
    actions, nodes = assemble(launch, context)
    recorder, = (action for action in actions if type(action) is ExecuteProcess)
    words = [part[0].text for part in recorder.cmd]
    pattern = words[words.index('--regex') + 1]
    topics = [item.replace('\\/', '/') for item in pattern[2:-2].split('|')]
    assert '/scan' not in topics
    assert '/scan' in nodes['session_monitor']['parameters'][0]['required_topics']


def test_the_vehicle_link_exiting_shuts_the_launch_down(physical):
    from launch import LaunchContext as Context
    from launch.actions import EmitEvent, LogInfo, RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch.events.process import ProcessExited
    from launch_ros.actions import Node
    launch, context, _, _, _ = physical
    actions, _ = assemble(launch, context)
    handlers = [action.event_handler for action in actions
                if isinstance(action, RegisterEventHandler)
                and isinstance(action.event_handler, OnProcessExit)]
    link, = (action for action in actions
             if isinstance(action, Node) and action.node_executable == 'vehicle_link')
    recorder, = (action for action in actions if type(action) is ExecuteProcess)

    def exited(action):
        return ProcessExited(action=action, name='x', cmd=[], cwd=None, env=None,
                             returncode=1, pid=1)

    def handle(action):
        results = []
        for handler in handlers:
            event = exited(action)
            if handler.matches(event):
                results.append(handler.handle(event, Context()))
        return results

    link_results = handle(link)
    assert len(link_results) == 1
    assert [type(item) for item in link_results[0]] == [EmitEvent]
    recorder_results = handle(recorder)
    assert len(recorder_results) == 1
    assert [type(item) for item in recorder_results[0]] == [LogInfo]


def test_the_simulator_stays_the_default_and_qualification_is_the_original_task():
    launch = load_launch()
    declared = {action.name: action for action in launch.generate_launch_description().entities
                if hasattr(action, 'default_value') and hasattr(action, 'name')}
    assert declared['environment'].default_value[0].text == 'simulation'
    assert declared['task'].default_value[0].text == 'obstacle_stop'
    assert declared['physical_profile'].default_value[0].text == ''
    assert {'obstacle_stop', 'qualification', 'basic_heat'} <= set(declared['task'].choices)


# Refusals: each message names the fix, and nothing exists afterwards.

def refuse(physical, match, **arguments):
    launch, context, directory, _, _ = physical
    context.launch_configurations.update(arguments)
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        with pytest.raises((ValueError, RuntimeError), match=match):
            launch.assemble(context)
    nodes.assert_not_called()
    assert not (directory / 'recordings').exists()
    assert not (directory / '.cache').exists()


def test_basic_heat_is_refused_on_the_car(physical):
    refuse(physical, r'basic_heat.*physical.*Increment 3', task='basic_heat')


def test_an_unknown_task_is_refused_on_the_car(physical):
    # Not a choice of the argument, but the launch checks what it is given.
    refuse(physical, r'task:=parking', task='parking')


@pytest.mark.parametrize('arguments', [
    {'odom_error': 'car_like'},
])
def test_simulation_only_odom_error_is_refused_on_the_car(physical, arguments):
    refuse(physical, r'odom_error:=car_like.*simulation-only', **arguments)


def test_the_basic_bypass_tracker_is_refused_on_the_car(physical):
    refuse(physical, r'bypass_tracker:=rpp.*Basic', bypass_tracker='rpp')


@pytest.mark.parametrize('name', ['camera', 'lidar'])
def test_sim_fault_options_are_refused_on_the_car(physical, name):
    refuse(physical, rf'{name}:=false', **{name: 'false'})


@pytest.mark.parametrize('name', ['crossing', 'basic_bypass_allowed', 'basic_intersection_allowed'])
def test_basic_options_are_refused_on_the_car(physical, name):
    refuse(physical, rf'{name}.*Basic Heat option', **{name: 'true'})


def test_an_unknown_tracker_names_the_known_ones(physical):
    refuse(physical, r"unknown tracker 'mpc'.*lane_steering.*rpp", tracker='mpc')


def test_the_reserved_replay_domain_is_refused(physical):
    launch, context, directory, _, _ = physical
    context.environment['ROS_DOMAIN_ID'] = '97'
    with pytest.raises(RuntimeError, match='97.*reserved'):
        launch.assemble(context)
    assert not (directory / 'recordings').exists()
    assert not (directory / '.cache').exists()


@pytest.mark.parametrize('domain', ['097', '-1', '233', 'invalid'])
def test_invalid_domains_are_refused(physical, domain):
    launch, context, directory, _, _ = physical
    context.environment['ROS_DOMAIN_ID'] = domain
    with pytest.raises((ValueError, RuntimeError)):
        launch.assemble(context)
    assert not (directory / 'recordings').exists()


def test_a_missing_camera_calibration_is_refused(physical):
    _, _, _, config, _ = physical
    (config / 'camera_calibration.yaml').unlink()
    refuse(physical, r'camera calibration unusable.*camera_calibration\.yaml.*camera_intrinsics')


def test_a_camera_calibration_for_another_image_size_is_refused(physical):
    _, _, _, config, _ = physical
    write_camera_info(
        config / 'camera_calibration.yaml', width=1280, height=720, camera_name='uamc_camera',
        k=[900.0, 0.0, 640.0, 0.0, 900.0, 360.0, 0.0, 0.0, 1.0], d=[0.0, 0.0, 0.0, 0.0])
    refuse(physical, r'camera calibration unusable.*1280x720.*640x480')


def test_a_camera_calibration_for_another_camera_is_refused(physical):
    _, _, _, config, _ = physical
    write_camera_info(
        config / 'camera_calibration.yaml', width=640, height=480, camera_name='other_camera',
        k=[520.0, 0.0, 322.0, 0.0, 521.0, 241.0, 0.0, 0.0, 1.0], d=[0.0, 0.0, 0.0, 0.0])
    refuse(physical, r'camera calibration unusable.*other_camera.*uamc_camera')


def test_a_malformed_camera_calibration_is_refused(physical):
    _, _, _, config, _ = physical
    (config / 'camera_calibration.yaml').write_text('not: a calibration\n')
    refuse(physical, r'camera calibration unusable')


def test_a_missing_actuator_calibration_is_refused(physical):
    _, _, _, config, _ = physical
    (config / 'actuator_calibration.yaml').unlink()
    refuse(physical, r'actuator calibration .*actuator_calibration\.yaml not found.*actuator_sweep')


def test_an_actuator_calibration_the_loader_rejects_is_refused(physical):
    _, _, _, config, _ = physical
    (config / 'actuator_calibration.yaml').write_text('version: 1\n')
    refuse(physical, r'actuator calibration .* is not valid')


def test_a_steering_lock_below_the_profile_limit_says_to_lower_both_limits(physical, calibrations):
    _, _, _, config, _ = physical
    shutil.copyfile(calibrations['short_lock'], config / 'actuator_calibration.yaml')
    refuse(physical,
           r'(?s)measured steering lock is 0\.3\d\d rad but vehicle\.max_steering_rad is 0\.446.*'
           r'lower vehicle\.max_steering_rad and vehicle\.min_turn_radius_m together.*'
           r'max_steering_rad to 0\.3\d\d rad and min_turn_radius_m to 0\.6\d\d m')


def test_a_max_speed_above_the_measured_range_is_refused(physical):
    launch, context, directory, config, _ = physical
    profile = yaml.safe_load((config / 'physical_vehicle.yaml').read_text())
    profile['actuator']['max_speed_mps'] = 0.9
    (config / 'physical_vehicle.yaml').write_text(yaml.safe_dump(profile))
    refuse(physical, r'actuator\.max_speed_mps 0\.9 m/s is above the calibration.s largest')


def test_a_cruise_speed_below_the_minimum_moving_speed_is_refused(physical):
    _, _, _, config, _ = physical
    limits = yaml.safe_load((config / 'practice_limits.yaml').read_text())
    limits['cruise_speed_mps'] = 0.05
    (config / 'practice_limits.yaml').write_text(yaml.safe_dump(limits))
    refuse(physical, r'cruise_speed_mps 0\.05 m/s is below the calibration.s minimum moving '
                     r'speed 0\.0\d+ m/s')


def test_invalid_practice_limits_are_refused(physical):
    _, _, _, config, _ = physical
    limits = yaml.safe_load((config / 'practice_limits.yaml').read_text())
    limits['cruise_speed_mps'] = 0.5  # above max_speed_mps
    (config / 'practice_limits.yaml').write_text(yaml.safe_dump(limits))
    refuse(physical, r'cruise_speed_mps.*must not exceed')


def test_a_bad_profile_is_refused(physical):
    _, _, _, config, _ = physical
    profile = yaml.safe_load((config / 'physical_vehicle.yaml').read_text())
    del profile['actuator']
    (config / 'physical_vehicle.yaml').write_text(yaml.safe_dump(profile))
    refuse(physical, r'actuator')


def test_a_disabled_lidar_is_refused(physical):
    _, _, _, config, _ = physical
    profile = yaml.safe_load((config / 'physical_vehicle.yaml').read_text())
    profile['lidar']['enabled'] = False
    (config / 'physical_vehicle.yaml').write_text(yaml.safe_dump(profile))
    refuse(physical, r'lidar\.enabled false')


@pytest.mark.parametrize('package', ['rplidar_ros', 'usb_cam'])
def test_a_missing_driver_package_is_refused(physical, package):
    _, _, _, _, missing = physical
    missing.add(package)
    refuse(physical, rf'the {package} package is not installed')


def test_a_second_session_in_the_same_domain_is_refused(physical):
    launch, context, directory, _, _ = physical
    first = launch.assemble(context)
    assert first
    with pytest.raises(RuntimeError, match='already owns ROS domain 78'):
        launch.assemble(context)
    assert len(list((directory / 'recordings').glob('*/session.json'))) == 1


def test_a_missing_calibration_check_tool_is_a_clear_refusal(physical, monkeypatch):
    launch, context, directory, _, _ = physical

    def missing_tool(*args, **kwargs):
        raise ValueError('cannot run calibration_check (not installed)')

    monkeypatch.setattr(physical_practice, 'run_calibration_check', missing_tool)
    with pytest.raises(ValueError, match='cannot run calibration_check'):
        launch.assemble(context)
    assert not (directory / 'recordings').exists()


# The same checks without the launch, against the check tool's JSON.

def fake_check(**facts):
    base = {'valid': True, 'min_moving_speed': 0.08, 'max_measured_speed': 0.68,
            'min_measured_steering': -0.6, 'max_measured_steering': 0.6}
    base.update(facts)

    def check(path, max_speed=None, max_steering=None):
        if max_speed is None:
            return base
        if max_steering > min(-base['min_measured_steering'], base['max_measured_steering']) \
                or not base['min_moving_speed'] <= max_speed <= base['max_measured_speed']:
            return {'valid': False, 'error': 'operating caps exceed measured envelope'}
        return {**base, 'caps': {'ok': True}}
    return check


def test_the_steering_message_gives_the_radius_for_the_measured_lock(tmp_path):
    profile = load_path(BRINGUP / 'config/physical_vehicle.yaml')
    file = tmp_path / 'cal.yaml'
    file.write_text('x')
    with pytest.raises(ValueError) as error:
        physical_practice.check_actuator_calibration(
            file, profile, 'physical_vehicle.yaml', {'cruise_speed_mps': 0.16},
            fake_check(min_measured_steering=-0.5, max_measured_steering=0.34))
    text = str(error.value)
    assert 'measured steering lock is 0.340 rad' in text
    # A lock of 0.34 rad is a wider lock radius of 0.232 / tan(0.34) = 0.6559 m; the profile's rule
    # gives the limit rounded down (0.340 rad) and the radius that limit means, rounded up: 0.656 m.
    assert 'wider lock radius is 0.656 m' in text
    assert 'max_steering_rad to 0.340 rad and min_turn_radius_m to 0.656 m' in text
    assert 'together' in text and 'rpp_car' in text


def test_both_a_short_lock_and_a_bad_speed_cap_are_reported_together(tmp_path):
    profile = load_path(BRINGUP / 'config/physical_vehicle.yaml')
    file = tmp_path / 'cal.yaml'
    file.write_text('x')
    with pytest.raises(ValueError) as error:
        physical_practice.check_actuator_calibration(
            file, profile, 'p.yaml', {'cruise_speed_mps': 0.16},
            fake_check(max_measured_steering=0.3, max_measured_speed=0.15))
    text = str(error.value)
    assert 'steering lock' in text and 'above the calibration' in text


def test_a_calibration_that_fits_passes_through(tmp_path):
    profile = load_path(BRINGUP / 'config/physical_vehicle.yaml')
    file = tmp_path / 'cal.yaml'
    file.write_text('x')
    result = physical_practice.check_actuator_calibration(
        file, profile, 'p.yaml', {'cruise_speed_mps': 0.16}, fake_check())
    assert result['caps'] == {'ok': True}


def test_a_cruise_speed_exactly_at_the_minimum_moving_speed_is_allowed(tmp_path):
    profile = load_path(BRINGUP / 'config/physical_vehicle.yaml')
    file = tmp_path / 'cal.yaml'
    file.write_text('x')
    physical_practice.check_actuator_calibration(
        file, profile, 'p.yaml', {'cruise_speed_mps': 0.08}, fake_check())
    with pytest.raises(ValueError, match='below the calibration'):
        physical_practice.check_actuator_calibration(
            file, profile, 'p.yaml', {'cruise_speed_mps': 0.0799}, fake_check())


# A physical session plays back; the scorers refuse it.

def replay_launch(record):
    spec = importlib.util.spec_from_file_location('replay', BRINGUP / 'launch/replay.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    (record / 'bag').mkdir(exist_ok=True)
    (record / 'bag/metadata.yaml').touch()
    context = LaunchContext()
    context.launch_configurations.update(
        record=str(record), recompute_lane='false', start_offset='0.0', headless='true')
    return module, context


def test_replay_plays_a_physical_recording_with_its_own_topics(physical):
    launch, context, directory, _, _ = physical
    assemble(launch, context)
    record, _ = session(directory)
    replay, replay_context = replay_launch(record)
    with (patch.object(replay, 'SequentialReader') as reader,
          patch.object(replay, 'ExecuteProcess', wraps=replay.ExecuteProcess) as player,
          patch.object(replay, 'Node') as nodes):
        reader.return_value.get_all_topics_and_types.return_value = []
        replay.assemble(replay_context)
    nodes.assert_not_called()
    command = player.call_args.kwargs['cmd']
    topics = set(command[command.index('--topics') + 1:command.index('--remap')])
    assert {'/camera/image_raw', '/camera/camera_info', '/tf_static', '/perception/lane',
            '/mission/status', '/feedback/motion', '/physical/backend', '/imu/data_raw',
            '/wheel/twist', '/diagnostics', '/local_costmap/costmap'} <= topics
    assert '/sim/truth' not in topics and '/clock' not in topics
    assert command.count('--clock') == 1


def test_a_simulation_replay_keeps_its_topic_list_exactly(tmp_path):
    record = tmp_path
    (record / 'session.json').write_text(json.dumps({'ros_domain_id': '78'}))
    replay, context = replay_launch(record)
    with (patch.object(replay, 'SequentialReader') as reader,
          patch.object(replay, 'ExecuteProcess', wraps=replay.ExecuteProcess) as player):
        reader.return_value.get_all_topics_and_types.return_value = []
        replay.assemble(context)
    command = player.call_args.kwargs['cmd']
    assert tuple(command[command.index('--topics') + 1:command.index('--remap')]) \
        == replay.HISTORICAL_TOPICS


def test_replay_recomputes_a_physical_lane_with_the_recorded_parameters(physical):
    launch, context, directory, _, _ = physical
    assemble(launch, context)
    record, settings = session(directory)
    replay, replay_context = replay_launch(record)
    replay_context.launch_configurations['recompute_lane'] = 'true'
    with (patch.object(replay, 'SequentialReader') as reader,
          patch.object(replay, 'Node', wraps=replay.Node) as nodes):
        reader.return_value.get_all_topics_and_types.return_value = []
        replay.assemble(replay_context)
    nodes.assert_called_once()
    assert nodes.call_args.kwargs['name'] == 'recompute_lane'
    assert nodes.call_args.kwargs['parameters'] == [{
        'paint_center_spacing_m': 0.37, 'rear_axle_height': 0.042, 'sensor_timeout_s': 0.35,
        'lane_min_brightness': 145, 'use_sim_time': True}]
    assert settings['environment'] == 'Physical'


@pytest.mark.parametrize('scorer', ['score_practice', 'score_basic', 'tracker_benchmark'])
def test_scorers_refuse_a_physical_session_with_a_clear_message(physical, scorer):
    from runpy import run_path
    launch, context, directory, _, _ = physical
    assemble(launch, context)
    record, _ = session(directory)
    shared = run_path(str(BRINGUP / 'scripts/score_practice'))
    with pytest.raises(ValueError, match=r'Physical session is not scored.*/sim/truth'):
        shared['open_record'](record)
    result = subprocess.run(
        [sys.executable, str(BRINGUP / 'scripts' / scorer),
         *(['run'] if scorer == 'tracker_benchmark' else []), str(record),
         *(['--probe', str(record / 'none.json')] if scorer == 'score_basic' else [])],
        capture_output=True, text=True)
    assert result.returncode != 0
    assert 'Physical session is not scored' in result.stdout + result.stderr


def test_the_detector_is_simulation_only_and_refused_before_anything_is_created(physical):
    launch, context, tmp_path, _, _ = physical
    context.launch_configurations['detector'] = 'true'
    with pytest.raises(ValueError, match='detector:=true and observation:=true are simulation only'):
        assemble(launch, context)
    assert not (tmp_path / 'recordings').exists()  # no evidence directory, no domain lock
