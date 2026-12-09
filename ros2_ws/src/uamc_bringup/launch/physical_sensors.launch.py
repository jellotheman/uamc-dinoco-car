"""Run the physical Dinoco sensors in one launch-owned session.

Settings come only from the validated physical vehicle profile, which is written to
session.json before any child starts. The `profile` argument selects a whole profile file
(validated and snapshotted like the default); nothing else, including the ROS domain, can
override a mount, constant or device. The ROS domain is read from the environment exactly
like practice.launch.py.
"""

import json
import os
from datetime import datetime, timezone
from pathlib import Path
import subprocess
from uuid import uuid4

from ament_index_python.packages import (
    PackageNotFoundError, get_package_prefix, get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from uamc_bringup.physical_profile import load_path, static_tf_urdf
from uamc_sim.domain import live_domain


def source_revision():
    for parent in Path(__file__).resolve().parents:
        if (parent / '.git').exists():
            try:
                sha = subprocess.run(
                    ['git', '-C', str(parent), 'rev-parse', 'HEAD'],
                    check=True, capture_output=True, text=True).stdout.strip()
                dirty = subprocess.run(
                    ['git', '-C', str(parent), 'status', '--porcelain'],
                    check=True, capture_output=True, text=True).stdout.strip()
            except (OSError, subprocess.CalledProcessError):
                break
            return sha + ('+worktree' if dirty else '')
    return 'installed checkout; source revision unavailable'


def plan(profile_path, record_root, environment, *, find_package, make_node):
    """Validate, write the session snapshot, then build the children from the snapshot."""
    profile = load_path(profile_path)
    domain = live_domain(environment, '78')
    if profile['lidar']['enabled']:
        try:
            find_package('rplidar_ros')
        except PackageNotFoundError:
            raise RuntimeError(
                'lidar.enabled is true but the rplidar_ros package is not installed. Build it '
                'from ros2_ws/rplidar.repos (see the bringup README) or set lidar.enabled to '
                'false in a profile copy.') from None

    session = uuid4().hex
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    record_dir = Path(record_root).expanduser().resolve() / f'{stamp}-{session[:8]}'
    record_dir.mkdir(parents=True)
    snapshot_path = record_dir / 'session.json'
    snapshot_path.write_text(json.dumps({
        'environment': 'PhysicalSensors', 'session_id': session, 'revision': source_revision(),
        'ros_domain_id': domain, 'profile': profile,
    }, indent=2) + '\n')

    # Everything below reads the snapshot, never the arguments.
    settings = json.loads(snapshot_path.read_text())['profile']
    noise, bias, wheel, serial, bridge, lidar = (
        settings['imu_noise'], settings['imu_bias'], settings['wheel'], settings['serial'],
        settings['bridge'], settings['lidar'])
    common = {'output': 'screen'}
    nodes = [
        make_node(
            package='uamc_bringup', executable='sensor_bridge', name='sensor_bridge',
            parameters=[{
                'serial_device': serial['esp32'], 'serial_baud': serial['esp32_baud'],
                'imu_frame_id': 'imu_link', 'base_frame_id': 'base_link',
                'wheel_forward_sign': wheel['forward_sign'],
                'wheel_m_per_count': wheel['m_per_count'],
                'wheel_speed_sigma_mps': wheel['speed_sigma_mps'],
                'wheel_speed_relative_sigma': wheel['speed_relative_sigma'],
                'gyro_noise_sigma_rad_s': noise['gyro_sigma_rad_s'],
                'accel_noise_sigma_m_s2': noise['accel_sigma_m_s2'],
                'stale_timeout_ms': bridge['stale_timeout_ms'],
                'max_line_bytes': bridge['max_line_bytes'],
                'reopen_interval_ms': bridge['reopen_interval_ms'],
                'settle_ms': bridge['settle_ms'],
                'gyro_bias_enabled': bias['enabled'],
                'gyro_bias_dwell_s': bias['dwell_s'],
                'gyro_bias_window_s': bias['window_s'],
                'gyro_bias_rotation_guard_rad_s': bias['rotation_guard_rad_s'],
                'gyro_bias_blend': bias['blend'],
            }], **common),
        make_node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='static_tf',
            parameters=[{'robot_description': static_tf_urdf(settings)}], **common),
    ]
    if lidar['enabled']:
        # The watchdog only makes sense with a driver to watch.
        nodes.append(make_node(
            package='uamc_bringup', executable='scan_watchdog', name='scan_watchdog',
            parameters=[{'stale_timeout_s': settings['scan_stale_timeout_s']}], **common))
        nodes.append(make_node(
            package='rplidar_ros', executable='rplidar_node', name='rplidar_node',
            parameters=[{
                'serial_port': serial['lidar'], 'serial_baudrate': lidar['baud'],
                'scan_mode': lidar['scan_mode'], 'angle_compensate': lidar['angle_compensate'],
                'inverted': False, 'frame_id': lidar['frame_id'],
            }],
            # The driver exits on a startup failure (device busy or not yet enumerated).
            respawn=True, respawn_delay=2.0, **common))
    return record_dir, [SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
                        LogInfo(msg=f'Physical sensors in ROS domain {domain}. Session at {record_dir}'),
                        *nodes]


def assemble(context, *, find_package=get_package_prefix, make_node=Node):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    _, actions = plan(
        Path(value('profile')), value('record_root'), context.environment,
        find_package=find_package, make_node=make_node)
    return actions


def generate_launch_description():
    share = get_package_share_directory('uamc_bringup')
    return LaunchDescription([
        DeclareLaunchArgument(
            'profile', default_value=str(Path(share) / 'config/physical_vehicle.yaml'),
            description='Whole physical vehicle profile YAML (validated, then snapshotted)'),
        DeclareLaunchArgument(
            'record_root', default_value=str(Path(os.environ.get(
                'XDG_STATE_HOME', str(Path.home() / '.local' / 'state'))) / 'uamc' / 'sensors')),
        OpaqueFunction(function=assemble),
    ])
