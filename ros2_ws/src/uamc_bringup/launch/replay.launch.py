"""Inspect a practice recording in an isolated ROS domain with no drive sinks."""

import json
import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

from uamc_bringup.effective_session import recorded_lane_parameters
from uamc_bringup.archive import PAIRS, validate_topics


ORIGINAL_INPUTS = ('/tf_static', '/camera/image_raw', '/camera/camera_info')
HISTORICAL_TOPICS = (
    '/tf_static', '/tf', '/camera/image_raw', '/camera/camera_info', '/scan', '/sim/truth',
    '/feedback/motion', '/perception/lane', '/perception/stopping', '/mission/status',
    '/mission/result', '/authority/status', '/session/setup', '/session/recorder',
    '/drive/request', '/drive/authorized',
)

BASIC_DIAGNOSTICS = (
    '/perception/course_features', '/perception/crossing_occupancy', '/mission/basic_state',
)


def capture_end_reason(directory):
    try:
        data = json.loads((directory / 'session_end.json').read_text())
    except (OSError, ValueError):
        data = None
    if isinstance(data, dict) and isinstance(data.get('reason'), str) and data['reason']:
        return data['reason']
    return 'Launch end reason unavailable'


def assemble(context):
    directory = Path(LaunchConfiguration('record').perform(context)).expanduser().resolve()
    settings = directory / 'session.json'
    bag = directory / 'bag'
    if not settings.is_file() or not (bag / 'metadata.yaml').is_file():
        raise ValueError('record must name a practice evidence directory with session.json and a closed bag')
    data = json.loads(settings.read_text())
    if data.get('ros_domain_id') == '97':
        raise ValueError('Recording belongs to the reserved replay domain')
    recompute = LaunchConfiguration('recompute_lane').perform(context) == 'true'
    start_offset = float(LaunchConfiguration('start_offset').perform(context))
    if not math.isfinite(start_offset) or start_offset < 0:
        raise ValueError('start_offset must be finite and nonnegative')
    if recompute and start_offset > 0:
        raise ValueError('Lane recomputation must start at the beginning to receive recorded static TF')
    basic = data.get('task') == 'basic_heat'
    diagnostics = BASIC_DIAGNOSTICS if basic else ()
    topics = tuple(dict.fromkeys((*HISTORICAL_TOPICS, *ORIGINAL_INPUTS, *diagnostics)))
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)), ConverterOptions('', ''))
    recorded = validate_topics(reader.get_all_topics_and_types())
    legacy = [('/historical' + name if name.startswith('/drive/') else name)
              for name in topics if name in PAIRS and
              recorded.get(name) == 'uamc_interfaces/msg/' + PAIRS[name] and
              name in ('/authority/status', '/mission/status', '/mission/result',
                       '/perception/stopping', '/drive/request', '/drive/authorized')]
    player = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'play', str(bag), '--clock', '100', '--delay', '2',
            '--start-offset', str(start_offset), '--disable-keyboard-controls',
            '--topics', *topics,
            '--remap', '/drive/request:=/historical/drive/request',
            '/drive/authorized:=/historical/drive/authorized',
        ], output='screen',
    )
    result = [
        SetEnvironmentVariable('ROS_DOMAIN_ID', '97'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        player,
    ]
    if LaunchConfiguration('headless').perform(context) != 'true':
        viewer_parameters = {
            'replay': True, 'settings_path': str(settings), 'use_sim_time': True,
            'capture_end_reason': capture_end_reason(directory),
        }
        if legacy:
            viewer_parameters['legacy_replay_topics'] = legacy
        result.append(Node(
            package='uamc_operator', executable='practice_view', output='screen',
            parameters=[viewer_parameters],
        ))
    if recompute:
        parameters = recorded_lane_parameters(data)
        remappings = [('/perception/lane', '/recomputed/perception/lane')]
        if basic and data.get('parameters', {}).get('observe_basic_course') is True:
            parameters['observe_basic_course'] = True
            remappings.append(('/perception/course_features', '/recomputed/perception/course_features'))
        result.append(Node(
            package='uamc_perception', executable='lane_perception', name='recompute_lane', output='screen',
            parameters=[parameters],
            remappings=remappings,
        ))
    return result


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('record'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('recompute_lane', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_offset', default_value='0.0'),
        OpaqueFunction(function=assemble),
    ])
