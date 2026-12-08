"""Assemble physical_sensors.launch.py without starting any process."""

import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import PackageNotFoundError
import pytest
import yaml


BRINGUP = Path(__file__).resolve().parents[1]
PROFILE = BRINGUP / 'config/physical_vehicle.yaml'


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


def assemble(launch, tmp_path, *, profile=PROFILE, domain='', find=installed, env=None):
    recorder = Recorder(tmp_path)
    record_dir, actions = launch.plan(
        profile, tmp_path, env if env is not None else {}, domain,
        find_package=find, make_node=recorder)
    return record_dir, recorder


def test_snapshot_is_written_before_any_child(launch, tmp_path):
    record_dir, recorder = assemble(launch, tmp_path)
    snapshot = json.loads((record_dir / 'session.json').read_text())
    assert snapshot['environment'] == 'PhysicalSensors'
    assert snapshot['ros_domain_id'] == '78'
    assert snapshot['session_id'] and snapshot['revision']
    assert snapshot['profile']['profile_revision'] == 'physical-2026-12-08-1'
    assert [child['name'] for child in recorder.children] == [
        'sensor_bridge', 'static_tf', 'scan_watchdog', 'rplidar_node']
    assert all(child['snapshot_present'] for child in recorder.children)


def test_children_take_settings_only_from_the_snapshot(launch, tmp_path):
    record_dir, recorder = assemble(launch, tmp_path)
    profile = json.loads((record_dir / 'session.json').read_text())['profile']
    bridge = recorder.named('sensor_bridge')['parameters'][0]
    assert bridge['serial_device'] == profile['serial']['esp32']
    assert bridge['serial_baud'] == 115200
    assert bridge['wheel_forward_sign'] == -1
    assert bridge['wheel_m_per_count'] == 1.4551e-5
    assert bridge['gyro_noise_sigma_rad_s'] == [0.0013, 0.0015, 0.0011]
    assert bridge['accel_noise_sigma_m_s2'] == [0.014, 0.020, 0.023]
    lidar = recorder.named('rplidar_node')
    assert lidar['parameters'][0] == {
        'serial_port': profile['serial']['lidar'], 'serial_baudrate': 460800,
        'scan_mode': 'Standard', 'angle_compensate': True, 'inverted': False,
        'frame_id': 'laser_link'}
    assert lidar['respawn'] is True
    assert recorder.named('scan_watchdog')['parameters'][0]['stale_timeout_s'] == 1.0


def test_arguments_cannot_override_the_snapshot(launch, tmp_path, monkeypatch):
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda _name: str(BRINGUP))
    # Only three launch arguments exist; every other key is ignored.
    arguments = {entry.name for entry in launch.generate_launch_description().entities
                 if hasattr(entry, 'name') and hasattr(entry, 'default_value')}
    assert arguments == {'profile', 'record_root', 'ros_domain_id'}
    context = launch.LaunchContext()
    context.launch_configurations.update({
        'profile': str(PROFILE), 'record_root': str(tmp_path), 'ros_domain_id': '',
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
        launch.plan(bad, root, {}, '', find_package=installed, make_node=recorder)
    assert recorder.children == [] and list(root.iterdir()) == []


def test_static_tf_matches_the_profile(launch, tmp_path):
    _, recorder = assemble(launch, tmp_path)
    tf = recorder.named('static_tf')
    assert tf['package'] == 'robot_state_publisher'
    robot = ET.fromstring(tf['parameters'][0]['robot_description'])
    joints = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
    assert set(joints) == {'imu_link', 'laser_link'}
    for joint in joints.values():
        assert joint.get('type') == 'fixed' and joint.find('parent').get('link') == 'base_link'
    imu = joints['imu_link'].find('origin')
    assert [float(v) for v in imu.get('xyz').split()] == [0.0, 0.0, 0.0]
    assert [float(v) for v in imu.get('rpy').split()] == [0.0, 0.0, -1.5707963267948966]
    laser = joints['laser_link'].find('origin')
    assert [float(v) for v in laser.get('xyz').split()] == [0.210, 0.0, 0.133]
    assert [float(v) for v in laser.get('rpy').split()] == [0.0, 0.0, 3.141592653589793]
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
    launch.plan(off, root, {}, '', find_package=missing, make_node=recorder)
    assert [child['name'] for child in recorder.children] == [
        'sensor_bridge', 'static_tf', 'scan_watchdog']


@pytest.mark.parametrize('domain,error', [
    ('97', RuntimeError), ('233', ValueError), ('07', ValueError), ('x', ValueError)])
def test_domain_is_validated_like_live_launches(launch, tmp_path, domain, error):
    with pytest.raises(error):
        assemble(launch, tmp_path, domain=domain)
    assert list(tmp_path.iterdir()) == []


def test_domain_from_environment_and_argument(launch, tmp_path):
    record_dir, _ = assemble(launch, tmp_path, env={'ROS_DOMAIN_ID': '12'})
    assert json.loads((record_dir / 'session.json').read_text())['ros_domain_id'] == '12'
    other = tmp_path / 'b'
    other.mkdir()
    record_dir, _ = assemble(launch, other, domain='5', env={'ROS_DOMAIN_ID': '12'})
    assert json.loads((record_dir / 'session.json').read_text())['ros_domain_id'] == '5'
