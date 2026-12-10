"""Assemble physical_sensors.launch.py without starting any process."""

import importlib.util
import json
import re
import shlex
import subprocess
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import PackageNotFoundError
from launch import LaunchContext
import pytest
import yaml

from uamc_bringup.local_costmap import (
    footprint_polygon, local_costmap_parameters, NO_CORE_DUMP_PREFIX)


BRINGUP = Path(__file__).resolve().parents[1]
PROFILE = BRINGUP / 'config/physical_vehicle.yaml'
# The node declares reopen_interval_ms itself; the rest of its parameters and its publishers live
# in the engine, which vehicle_link shares.
BRIDGE_SOURCES = [BRINGUP / 'src/sensor_bridge/sensor_bridge_node.cpp',
                  BRINGUP / 'src/sensor_bridge/sensor_bridge_engine.cpp']


def bridge_source_text():
    return '\n'.join(path.read_text() for path in BRIDGE_SOURCES)


@pytest.fixture(scope='module')
def launch():
    spec = importlib.util.spec_from_file_location(
        'physical_sensors', BRINGUP / 'launch/physical_sensors.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Recorder:
    """Stands in for launch_ros Node and notes whether the snapshot already existed."""

    def __init__(self, record_root):
        self.record_root = record_root
        self.children = []

    def __call__(self, **kwargs):
        snapshots = list(self.record_root.glob('*/session.json'))
        self.children.append({**kwargs, 'snapshot_present': len(snapshots) == 1})
        return kwargs

    def named(self, name):
        return next(child for child in self.children if child['name'] == name)


def installed(_package):
    return '/opt/ros/jazzy'


def missing(_package):
    raise PackageNotFoundError('rplidar_ros')


def assemble(launch, tmp_path, *, profile=PROFILE, find=installed, env=None):
    recorder = Recorder(tmp_path)
    record_dir, actions = launch.plan(
        profile, tmp_path, env if env is not None else {},
        find_package=find, make_node=recorder)
    return record_dir, recorder


def test_snapshot_is_written_before_any_child(launch, tmp_path):
    record_dir, recorder = assemble(launch, tmp_path)
    snapshot = json.loads((record_dir / 'session.json').read_text())
    assert snapshot['environment'] == 'PhysicalSensors'
    assert snapshot['ros_domain_id'] == '78'
    assert snapshot['session_id'] and snapshot['revision']
    assert snapshot['profile']['profile_revision'] == 'physical-2026-12-10-10'
    assert [child['name'] for child in recorder.children] == [
        'sensor_bridge', 'static_tf', 'ekf_filter_node', 'scan_watchdog', 'rplidar_node',
        'local_costmap']
    assert all(child['snapshot_present'] for child in recorder.children)


def declared_bridge_parameters():
    """Parameter names the node declares, read from its source."""
    names = set(re.findall(
        r'(?:declare_parameter|require_parameter)<[^;]+?>\(\s*(?:\*?\w+,\s*)?"(\w+)"',
        bridge_source_text()))
    assert len(names) >= 12, names  # guards against the pattern silently matching nothing
    return names


def test_launch_passes_every_parameter_the_bridge_declares(launch, tmp_path):
    _, recorder = assemble(launch, tmp_path)
    passed = set(recorder.named('sensor_bridge')['parameters'][0])
    assert passed == declared_bridge_parameters()


def test_children_take_settings_only_from_the_snapshot(launch, tmp_path):
    record_dir, recorder = assemble(launch, tmp_path)
    profile = json.loads((record_dir / 'session.json').read_text())['profile']
    bridge = recorder.named('sensor_bridge')['parameters'][0]
    assert bridge == {
        'serial_device': profile['serial']['esp32'], 'serial_baud': 115200,
        'imu_frame_id': 'imu_link', 'base_frame_id': 'base_link',
        'wheel_forward_sign': -1, 'wheel_m_per_count': 1.4551e-5,
        'wheel_speed_sigma_mps': 0.01, 'wheel_speed_relative_sigma': 0.03,
        'wheel_lateral_sigma_mps': 0.05,
        'gyro_noise_sigma_rad_s': [0.0013, 0.0015, 0.0011],
        'gyro_scale': [1.0, 1.0, 1.07],
        'accel_noise_sigma_m_s2': [0.014, 0.020, 0.023],
        'stale_timeout_ms': 500, 'max_line_bytes': 128, 'reopen_interval_ms': 1000,
        'settle_ms': 200,
        'gyro_bias_enabled': True, 'gyro_bias_dwell_s': 1.0, 'gyro_bias_window_s': 2.0,
        'gyro_bias_rotation_guard_rad_s': 0.02, 'gyro_bias_blend': 0.2,
        'gyro_bias_standstill_max_delta_counts': 1, 'gyro_bias_standstill_max_net_counts': 2,
        'gyro_bias_max_wheel_gap_s': 0.05}
    lidar = recorder.named('rplidar_node')
    assert lidar['parameters'][0] == {
        'serial_port': profile['serial']['lidar'], 'serial_baudrate': 460800,
        'scan_mode': 'Standard', 'angle_compensate': True, 'inverted': False,
        'frame_id': 'laser_link'}
    assert lidar['respawn'] is True
    assert recorder.named('scan_watchdog')['parameters'][0]['stale_timeout_s'] == 1.0


def fused_variables(config):
    names = ['x', 'y', 'z', 'roll', 'pitch', 'yaw', 'vx', 'vy', 'vz', 'vroll', 'vpitch', 'vyaw',
             'ax', 'ay', 'az']
    assert len(config) == len(names)
    return [name for name, used in zip(names, config) if used]


EKF_NOISE = [1.0e-3, 1.0e-3, 1.0e-6, 1.0e-6, 1.0e-6, 1.0e-3, 0.05, 1.0e-6, 1.0e-6,
             1.0e-6, 1.0e-6, 0.05, 0.0, 0.0, 0.0]
EKF_INITIAL = [1.0e-9] * 6 + [1.0e-3, 1.0e-3] + [1.0e-9] * 3 + [1.0e-3] + [1.0e-9] * 3


def test_ekf_parameters_equal_the_snapshot_and_fixed_decisions(launch, tmp_path):
    record_dir, recorder = assemble(launch, tmp_path)
    profile = json.loads((record_dir / 'session.json').read_text())['profile']
    assert profile['localization']['process_noise_covariance'] == EKF_NOISE
    ekf = recorder.named('ekf_filter_node')
    assert (ekf['package'], ekf['executable']) == ('robot_localization', 'ekf_node')
    assert ekf['remappings'] == [('odometry/filtered', '/odometry/filtered')]
    assert len(ekf['parameters']) == 1
    parameters = ekf['parameters'][0]
    assert parameters == {
        'frequency': 50.0, 'sensor_timeout': 0.1, 'two_d_mode': True,
        'predict_to_current_time': True, 'dynamic_process_noise_covariance': True,
        'print_diagnostics': True,
        'process_noise_covariance': EKF_NOISE, 'initial_estimate_covariance': EKF_INITIAL,
        'publish_tf': True, 'smooth_lagged_data': False,
        'map_frame': 'map', 'odom_frame': 'odom', 'base_link_frame': 'base_link',
        'world_frame': 'odom',
        'twist0': '/wheel/twist', 'twist0_config': parameters['twist0_config'],
        'twist0_queue_size': 10,
        'imu0': '/imu/data_raw', 'imu0_config': parameters['imu0_config'],
        'imu0_differential': False, 'imu0_relative': False, 'imu0_queue_size': 10,
        'imu0_remove_gravitational_acceleration': False, 'use_sim_time': False}
    # Forward speed and the bridge's vy = 0 (the non-holonomic constraint), yaw rate from the gyro.
    assert fused_variables(parameters['twist0_config']) == ['vx', 'vy']
    assert fused_variables(parameters['imu0_config']) == ['vyaw']
    # Only one TF owner for odom -> base_link: this node, and nothing publishes map.
    assert parameters['world_frame'] == parameters['odom_frame'] != parameters['map_frame']


def test_ekf_follows_the_profile_file_and_the_snapshot_wins_over_arguments(
        launch, tmp_path, monkeypatch):
    raw = yaml.safe_load(PROFILE.read_text())
    raw['localization'].update(
        frequency=30.0, sensor_timeout=0.2, two_d_mode=True, predict_to_current_time=False,
        dynamic_process_noise_covariance=False, print_diagnostics=False,
        odometry_topic='/car/odom', wheel_queue_size=5, imu_queue_size=7)
    raw['localization']['process_noise_covariance'] = [0.5] * 15
    raw['localization']['initial_estimate_covariance'] = [0.0] * 15
    changed = tmp_path / 'changed.yaml'
    changed.write_text(yaml.safe_dump(raw))
    root = tmp_path / 'records'
    root.mkdir()
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda _name: str(BRINGUP))
    context = LaunchContext()
    context.launch_configurations.update({
        'profile': str(changed), 'record_root': str(root), 'frequency': '999',
        'world_frame': 'map', 'twist0': '/other', 'ekf_params': '/tmp/other.yaml'})
    recorder = Recorder(root)
    launch.assemble(context, find_package=installed, make_node=recorder)
    ekf = recorder.named('ekf_filter_node')
    parameters = ekf['parameters'][0]
    assert ekf['remappings'] == [('odometry/filtered', '/car/odom')]
    assert (parameters['frequency'], parameters['sensor_timeout'],
            parameters['predict_to_current_time'], parameters['print_diagnostics'],
            parameters['dynamic_process_noise_covariance']) == (30.0, 0.2, False, False, False)
    # The input topics are the bridge's, whatever the profile or the arguments say.
    assert (parameters['twist0'], parameters['imu0'], parameters['twist0_queue_size'],
            parameters['imu0_queue_size']) == ('/wheel/twist', '/imu/data_raw', 5, 7)
    assert parameters['process_noise_covariance'] == [0.5] * 15
    assert parameters['world_frame'] == 'odom'


def test_ekf_input_topics_are_the_ones_the_bridge_publishes(launch, tmp_path):
    published = set(re.findall(
        r'create_publisher<[^;]+?>\(\s*"(/[\w/]+)"', bridge_source_text()))
    _, recorder = assemble(launch, tmp_path)
    parameters = recorder.named('ekf_filter_node')['parameters'][0]
    assert {parameters['twist0'], parameters['imu0']} <= published, published


def test_ekf_is_listed_with_the_static_tf_and_works_with_or_without_the_lidar(launch, tmp_path):
    for enabled in (True, False):
        raw = yaml.safe_load(PROFILE.read_text())
        raw['lidar']['enabled'] = enabled
        variant = tmp_path / f'lidar-{enabled}.yaml'
        variant.write_text(yaml.safe_dump(raw))
        root = tmp_path / f'records-{enabled}'
        root.mkdir()
        recorder = Recorder(root)
        _, actions = launch.plan(variant, root, {}, find_package=installed, make_node=recorder)
        names = [child['name'] for child in recorder.children]
        # The list order is not a start order (launch starts children together); the filter
        # waits for the static transform by itself.
        assert names.index('static_tf') < names.index('ekf_filter_node')
        assert names.count('ekf_filter_node') == 1
        # The action list the launch returns keeps the same order.
        assert [a['name'] for a in actions if isinstance(a, dict)] == names


COSTMAP_FOOTPRINT = '[[-0.049,-0.1025],[0.281,-0.1025],[0.281,0.1025],[-0.049,0.1025]]'


def costmap_node(recorder):
    node = recorder.named('local_costmap')
    assert len(node['parameters']) == 1
    return node, node['parameters'][0]


def test_costmap_parameters_equal_the_builder_output_from_the_snapshot(launch, tmp_path):
    record_dir, recorder = assemble(launch, tmp_path)
    profile = json.loads((record_dir / 'session.json').read_text())['profile']
    node, parameters = costmap_node(recorder)
    assert (node['package'], node['executable']) == ('nav2_costmap_2d', 'nav2_costmap_2d')
    assert node['namespace'] == '/local_costmap'
    assert parameters == local_costmap_parameters(
        profile['footprint'], profile['local_costmap'], use_sim_time=False)
    assert parameters['footprint'] == COSTMAP_FOOTPRINT
    assert parameters['footprint_padding'] == 0.02
    assert (parameters['width'], parameters['height'], parameters['resolution']) == (3, 3, 0.05)
    assert (parameters['update_frequency'], parameters['publish_frequency'],
            parameters['transform_tolerance']) == (5.0, 2.0, 0.3)
    assert parameters['use_sim_time'] is False


def test_costmap_runs_with_core_dumps_disabled_so_its_shutdown_crash_leaves_no_core(
        launch, tmp_path):
    # nav2_costmap_2d 1.3.14 segfaults at shutdown (upstream); see NO_CORE_DUMP_PREFIX.
    _, recorder = assemble(launch, tmp_path)
    node, _ = costmap_node(recorder)
    assert node['prefix'] == NO_CORE_DUMP_PREFIX
    # The prefix really lowers the limit for the command it wraps, even from an unlimited parent.
    probe = shlex.split(NO_CORE_DUMP_PREFIX) + ['bash', '-c', 'ulimit -c']
    result = subprocess.run(
        ['bash', '-c', 'ulimit -c unlimited 2>/dev/null; exec "$@"', 'bash', *probe],
        capture_output=True, text=True, check=True)
    assert result.stdout.strip() == '0'


def test_costmap_layers_frames_and_scan_source(launch, tmp_path):
    _, recorder = assemble(launch, tmp_path)
    _, parameters = costmap_node(recorder)
    # An explicit list is what keeps the default static (map) layer from loading.
    assert parameters['plugins'] == ['obstacle_layer', 'inflation_layer']
    assert not any('static' in name for name in parameters['plugins'])
    assert 'static_layer' not in parameters
    assert parameters['obstacle_layer']['plugin'] == 'nav2_costmap_2d::ObstacleLayer'
    assert parameters['inflation_layer']['plugin'] == 'nav2_costmap_2d::InflationLayer'
    assert (parameters['global_frame'], parameters['robot_base_frame']) == ('odom', 'base_link')
    assert parameters['rolling_window'] is True
    assert parameters['track_unknown_space'] is True
    assert parameters['always_send_full_costmap'] is True
    assert parameters['autostart_node'] is True
    assert parameters['initial_transform_timeout'] == 300.0
    assert isinstance(parameters['initial_transform_timeout'], float)
    layer = parameters['obstacle_layer']
    assert layer['observation_sources'] == 'scan'
    assert (layer['min_obstacle_height'], layer['max_obstacle_height']) == (-0.1, 2.0)
    scan = layer['scan']
    assert (scan['topic'], scan['data_type']) == ('/scan', 'LaserScan')
    assert (scan['marking'], scan['clearing'], scan['inf_is_valid']) == (True, True, True)
    assert (scan['min_obstacle_height'], scan['max_obstacle_height']) == (-0.1, 2.0)
    assert (scan['obstacle_max_range'], scan['raytrace_max_range']) == (2.5, 3.0)
    assert (scan['obstacle_min_range'], scan['raytrace_min_range']) == (0.15, 0.15)
    assert scan['expected_update_rate'] == 0.3


def test_costmap_polygon_is_counter_clockwise_and_encloses_base_link():
    polygon = json.loads(footprint_polygon(0.281, 0.049, 0.1025, 0.1025))
    assert polygon == [[-0.049, -0.1025], [0.281, -0.1025], [0.281, 0.1025], [-0.049, 0.1025]]
    area = sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]))
    assert area > 0
    assert min(x for x, _ in polygon) < 0 < max(x for x, _ in polygon)
    assert min(y for _, y in polygon) < 0 < max(y for _, y in polygon)
    assert footprint_polygon(0.3, 0.1, 0.05, 0.2) == '[[-0.1,-0.2],[0.3,-0.2],[0.3,0.05],[-0.1,0.05]]'


def test_costmap_starts_only_with_the_lidar_and_after_the_ekf(launch, tmp_path):
    for enabled in (True, False):
        raw = yaml.safe_load(PROFILE.read_text())
        raw['lidar']['enabled'] = enabled
        variant = tmp_path / f'lidar-{enabled}.yaml'
        variant.write_text(yaml.safe_dump(raw))
        root = tmp_path / f'records-{enabled}'
        root.mkdir()
        recorder = Recorder(root)
        launch.plan(variant, root, {}, find_package=installed, make_node=recorder)
        names = [child['name'] for child in recorder.children]
        if enabled:
            assert names.index('ekf_filter_node') < names.index('local_costmap')
            assert names.count('local_costmap') == 1
        else:
            assert 'local_costmap' not in names


def test_costmap_follows_the_profile_file_and_the_snapshot_wins_over_arguments(
        launch, tmp_path, monkeypatch):
    raw = yaml.safe_load(PROFILE.read_text())
    raw['footprint'].update(front=0.3, rear=0.06, left=0.11, right=0.12)
    raw['local_costmap'].update(
        width_m=4, height_m=5, resolution_m=0.1, update_frequency_hz=4.0,
        publish_frequency_hz=1.0, footprint_padding_m=0.0, obstacle_max_range_m=2.0,
        raytrace_max_range_m=2.2, obstacle_min_range_m=0.0, raytrace_min_range_m=0.0,
        expected_update_rate_s=0.5, inflation_radius_m=0.4, cost_scaling_factor=5.0)
    changed = tmp_path / 'changed.yaml'
    changed.write_text(yaml.safe_dump(raw))
    root = tmp_path / 'records'
    root.mkdir()
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda _name: str(BRINGUP))
    context = LaunchContext()
    context.launch_configurations.update({
        'profile': str(changed), 'record_root': str(root), 'width': '9', 'footprint': '[]',
        'global_frame': 'map', 'plugins': 'static_layer', 'use_sim_time': 'true'})
    recorder = Recorder(root)
    launch.assemble(context, find_package=installed, make_node=recorder)
    _, parameters = costmap_node(recorder)
    assert parameters['footprint'] == '[[-0.06,-0.12],[0.3,-0.12],[0.3,0.11],[-0.06,0.11]]'
    assert (parameters['width'], parameters['height'], parameters['resolution']) == (4, 5, 0.1)
    assert parameters['inflation_layer']['inflation_radius'] == 0.4
    assert parameters['obstacle_layer']['scan']['obstacle_max_range'] == 2.0
    assert (parameters['global_frame'], parameters['plugins'], parameters['use_sim_time']) == (
        'odom', ['obstacle_layer', 'inflation_layer'], False)


def test_bridge_settings_in_the_snapshot_come_from_the_profile_file(launch, tmp_path):
    raw = yaml.safe_load(PROFILE.read_text())
    raw['bridge']['stale_timeout_ms'] = 750
    raw['imu_calibration']['gyro_scale'] = [1.01, 0.95, 1.1]
    raw['wheel']['speed_sigma_mps'] = 0.02
    raw['wheel']['lateral_sigma_mps'] = 0.08
    raw['serial']['esp32_baud'] = 230400
    raw['imu_bias'].update(enabled=False, dwell_s=1.5, window_s=3.0, rotation_guard_rad_s=0.03,
                           blend=0.5, standstill_max_delta_counts=2, standstill_max_net_counts=5,
                           max_wheel_gap_s=0.08)
    changed = tmp_path / 'changed.yaml'
    changed.write_text(yaml.safe_dump(raw))
    root = tmp_path / 'records'
    root.mkdir()
    _, recorder = assemble(launch, root, profile=changed)
    bridge = recorder.named('sensor_bridge')['parameters'][0]
    assert (bridge['stale_timeout_ms'], bridge['wheel_speed_sigma_mps'],
            bridge['serial_baud']) == (750, 0.02, 230400)
    assert bridge['wheel_lateral_sigma_mps'] == 0.08
    assert bridge['gyro_scale'] == [1.01, 0.95, 1.1]
    assert (bridge['gyro_bias_enabled'], bridge['gyro_bias_dwell_s'], bridge['gyro_bias_window_s'],
            bridge['gyro_bias_rotation_guard_rad_s'], bridge['gyro_bias_blend'],
            bridge['gyro_bias_standstill_max_delta_counts'],
            bridge['gyro_bias_standstill_max_net_counts'],
            bridge['gyro_bias_max_wheel_gap_s']) == (False, 1.5, 3.0, 0.03, 0.5, 2, 5, 0.08)


def test_arguments_cannot_override_the_snapshot(launch, tmp_path, monkeypatch):
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda _name: str(BRINGUP))
    # Only two launch arguments exist; every other key is ignored. The ROS domain comes from
    # the environment, like practice.launch.py.
    arguments = {entry.name for entry in launch.generate_launch_description().entities
                 if hasattr(entry, 'name') and hasattr(entry, 'default_value')}
    assert arguments == {'profile', 'record_root'}
    context = LaunchContext()
    context.launch_configurations.update({
        'profile': str(PROFILE), 'record_root': str(tmp_path),
        'wheel_m_per_count': '9.0', 'serial_device': '/dev/ttyUSB9', 'laser_yaw': '1.0'})
    recorder = Recorder(tmp_path)
    launch.assemble(context, find_package=installed, make_node=recorder)
    assert recorder.named('sensor_bridge')['parameters'][0]['wheel_m_per_count'] == 1.4551e-5
    assert recorder.named('sensor_bridge')['parameters'][0]['serial_device'].startswith(
        '/dev/serial/by-id/usb-1a86_')


def test_bad_profile_is_rejected_before_any_child_or_record(launch, tmp_path):
    raw = yaml.safe_load(PROFILE.read_text())
    raw['wheel']['provenance'] = 'TODO'
    bad = tmp_path / 'bad.yaml'
    bad.write_text(yaml.safe_dump(raw))
    root = tmp_path / 'records'
    root.mkdir()
    recorder = Recorder(root)
    with pytest.raises(ValueError, match='provenance'):
        launch.plan(bad, root, {}, find_package=installed, make_node=recorder)
    assert recorder.children == [] and list(root.iterdir()) == []


def test_static_tf_matches_the_profile(launch, tmp_path):
    _, recorder = assemble(launch, tmp_path)
    tf = recorder.named('static_tf')
    assert tf['package'] == 'robot_state_publisher'
    robot = ET.fromstring(tf['parameters'][0]['robot_description'])
    joints = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
    assert set(joints) == {'imu_link', 'laser_link', 'camera_link', 'camera_optical_frame'}
    for name, joint in joints.items():
        assert joint.get('type') == 'fixed'
        assert joint.find('parent').get('link') == (
            'camera_link' if name == 'camera_optical_frame' else 'base_link')
    imu = joints['imu_link'].find('origin')
    assert [float(v) for v in imu.get('xyz').split()] == [0.150, 0.0, 0.083]
    assert [float(v) for v in imu.get('rpy').split()] == [0.0, 0.0, -1.5707963267948966]
    laser = joints['laser_link'].find('origin')
    assert [float(v) for v in laser.get('xyz').split()] == [0.210, 0.0, 0.133]
    assert [float(v) for v in laser.get('rpy').split()] == [0.0, 0.0, 3.141592653589793]
    camera = joints['camera_link'].find('origin')
    assert [float(v) for v in camera.get('xyz').split()] == [0.235, 0.0, 0.163]
    assert [float(v) for v in camera.get('rpy').split()] == [0.0, 0.30, 0.0]
    # The same static TF owner publishes the camera mount, so a camera launch adds no publisher.
    optical = joints['camera_optical_frame'].find('origin')
    assert [float(v) for v in optical.get('rpy').split()] == [
        -1.5707963267948966, 0.0, -1.5707963267948966]
    owners = [child for child in recorder.children
              if child['package'] == 'robot_state_publisher']
    assert len(owners) == 1


def test_missing_lidar_driver_fails_before_any_child(launch, tmp_path):
    with pytest.raises(RuntimeError, match='rplidar_ros'):
        assemble(launch, tmp_path, find=missing)
    assert list(tmp_path.iterdir()) == []


def test_disabled_lidar_needs_no_driver(launch, tmp_path):
    raw = yaml.safe_load(PROFILE.read_text())
    raw['lidar']['enabled'] = False
    off = tmp_path / 'off.yaml'
    off.write_text(yaml.safe_dump(raw))
    root = tmp_path / 'records'
    root.mkdir()
    recorder = Recorder(root)
    launch.plan(off, root, {}, find_package=missing, make_node=recorder)
    # No driver, so nothing publishes /scan and the watchdog would report ERROR forever.
    assert [child['name'] for child in recorder.children] == [
        'sensor_bridge', 'static_tf', 'ekf_filter_node']


@pytest.mark.parametrize('domain,error', [
    ('97', RuntimeError), ('233', ValueError), ('07', ValueError), ('x', ValueError)])
def test_domain_is_validated_like_live_launches(launch, tmp_path, domain, error):
    with pytest.raises(error):
        assemble(launch, tmp_path, env={'ROS_DOMAIN_ID': domain})
    assert list(tmp_path.iterdir()) == []


def test_domain_comes_from_the_environment(launch, tmp_path):
    record_dir, _ = assemble(launch, tmp_path, env={'ROS_DOMAIN_ID': '12'})
    assert json.loads((record_dir / 'session.json').read_text())['ros_domain_id'] == '12'
