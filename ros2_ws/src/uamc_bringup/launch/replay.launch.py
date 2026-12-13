"""Inspect a practice recording in an isolated ROS domain with no drive sinks."""

import fcntl
import json
import math
import os
from pathlib import Path
import shlex
import stat

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, UnsetEnvironmentVariable)
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

from uamc_bringup import topics as topic_groups
from uamc_bringup.archive import PAIRS, validate_topics
from uamc_bringup.effective_session import recorded_lane_parameters
from uamc_sim import truth_config
from uamc_sim.domain import REPLAY_DOMAIN
from uamc_task import tasks


HISTORICAL_TOPICS = (
    '/tf_static', '/tf', '/camera/image_raw', '/camera/camera_info', '/scan', '/sim/truth',
    '/feedback/motion', '/perception/lane', '/perception/stopping', '/mission/status',
    '/mission/result', '/mission/task_state', '/mission/decision_record', '/authority/status', '/session/setup', '/session/recorder',
    '/drive/request', '/drive/authorized', '/odometry/filtered',
)

# A physical recording also holds the car's sensor, link and costmap topics (practice.launch.py
# environment:=physical); they are replayed with the other recorded inputs. There is no /sim/truth
# or /clock in it, and /perception/lane, /mission/* and the rest come from the same list as above.
PHYSICAL_TOPICS = (
    '/imu/data_raw', '/wheel/twist', '/wheel/encoder', '/diagnostics', '/physical/backend',
    '/local_costmap/costmap',
)

# A course session (sim only, Increment 3) also records the lamp truth and the truth observer's
# observations; they are replayed when the recording has them.
COURSE_TOPICS = topic_groups.COURSE_TOPICS

# The opt-in 2-D detector (T8a, `detector:=true`) records its Detection2DArray; replayed when present.
DETECTOR_TOPICS = truth_config.DETECTOR_TOPICS
# The camera observation node (T8b, `observation:=true`) records its objects, and in a course
# session the truth observer's signs and signals moved to reference topics; replayed when present.
REPLAYED_OBSERVATION_TOPICS = truth_config.REPLAYED_OBSERVATION_TOPICS

# A sim route task records the local costmap (B7); replayed when present. A physical recording
# already replays it with PHYSICAL_TOPICS.
COSTMAP_TOPICS = ('/local_costmap/costmap',)

VERSIONED_VIEW_TOPICS = (
    '/perception/stopping', '/mission/status', '/mission/result', '/authority/status',
    '/drive/request', '/drive/authorized',
)

# /mission/basic_state is the archived Basic state (before /mission/task_state); only older
# recordings carry it.
BASIC_DIAGNOSTICS = topic_groups.ARCHIVED_BASIC_DIAGNOSTICS


def capture_end_reason(directory):
    try:
        data = json.loads((directory / 'session_end.json').read_text())
    except (OSError, ValueError):
        data = None
    if isinstance(data, dict) and isinstance(data.get('reason'), str) and data['reason']:
        return data['reason']
    return 'Launch end reason unavailable'


def _start(context):
    # Use a stable host path even when the operator has set TMPDIR.
    lock_dir = Path(context.environment.get('UAMC_REPLAY_LOCK_DIR', '/tmp'))
    path = lock_dir / f'uamc-replay-{os.getuid()}-{REPLAY_DOMAIN}.lock'
    lock = os.fdopen(os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600), 'r+')
    try:
        info = os.fstat(lock.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid():
            raise RuntimeError(f'Invalid replay lock file: {path}')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError(f'A UAMC replay is active in ROS domain {REPLAY_DOMAIN}') from None
        result = assemble(context)
    except BaseException:
        lock.close()
        raise

    # The launch context retains the file through shutdown and child teardown.
    # Do not close it in the shutdown handler or unlink the shared inode.
    def retain_ownership(_event, _context):
        lock.fileno()

    context.register_event_handler(OnShutdown(on_shutdown=retain_ownership))
    return result


def _player_exited(event, context):
    if event.returncode != 0 and not context.is_shutdown:
        # The launch service returns an error after shutting down its remaining children.
        raise RuntimeError(f'Replay player exited with code {event.returncode}')


def assemble(context):
    directory = Path(LaunchConfiguration('record').perform(context)).expanduser().resolve()
    settings = directory / 'session.json'
    bag = directory / 'bag'
    if not settings.is_file() or not (bag / 'metadata.yaml').is_file():
        raise ValueError('record must name a practice evidence directory with session.json and a closed bag')
    data = json.loads(settings.read_text())
    if data.get('ros_domain_id') == REPLAY_DOMAIN:
        raise ValueError('Recording belongs to the reserved replay domain')
    recompute = LaunchConfiguration('recompute_lane').perform(context) == 'true'
    start_offset = float(LaunchConfiguration('start_offset').perform(context))
    if not math.isfinite(start_offset) or start_offset < 0:
        raise ValueError('start_offset must be finite and nonnegative')
    if recompute and start_offset > 0:
        raise ValueError('Lane recomputation must start at the beginning to receive recorded static TF')
    basic = tasks.course_marks(data.get('task', ''))
    diagnostics = BASIC_DIAGNOSTICS if basic else ()
    physical = data.get('environment') == 'Physical'
    topics = HISTORICAL_TOPICS + diagnostics
    if physical:
        topics = tuple(topic for topic in topics if topic != '/sim/truth') + PHYSICAL_TOPICS
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)), ConverterOptions('', ''))
    recorded = validate_topics(reader.get_all_topics_and_types())
    topics += tuple(name for name in (*COURSE_TOPICS, *DETECTOR_TOPICS, *REPLAYED_OBSERVATION_TOPICS) if name in recorded)
    if not physical:
        topics += tuple(name for name in COSTMAP_TOPICS if name in recorded)
    legacy = [
        '/historical' + name if name.startswith('/drive/') else name
        for name in VERSIONED_VIEW_TOPICS
        if recorded.get(name) == f'uamc_interfaces/msg/{PAIRS[name]}'
    ]
    owner = Path(get_package_prefix('uamc_sim'), 'lib/uamc_sim/owned_process')
    prefix = shlex.join([str(owner), str(os.getpid())])
    player = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'play', str(bag), '--clock', '100', '--delay', '2',
            '--start-offset', str(start_offset), '--disable-keyboard-controls',
            '--topics', *topics,
            '--remap', '/drive/request:=/historical/drive/request',
            '/drive/authorized:=/historical/drive/authorized',
        ], name='replay_player', prefix=prefix, output='screen',
    )
    consumers = []
    if LaunchConfiguration('headless').perform(context) != 'true':
        viewer_parameters = {
            'replay': True, 'settings_path': str(settings), 'use_sim_time': True,
            'capture_end_reason': capture_end_reason(directory),
        }
        if legacy:
            viewer_parameters['legacy_replay_topics'] = legacy
        consumers.append(Node(
            package='uamc_operator', executable='practice_view', prefix=prefix, output='screen',
            parameters=[viewer_parameters],
        ))
    if recompute:
        parameters = recorded_lane_parameters(data)
        remappings = [('/perception/lane', '/recomputed/perception/lane')]
        recorded = data.get('parameters', {})
        # Recordings made before the rename carry the old key.
        if basic and (recorded.get('observe_course_marks') is True
                      or recorded.get('observe_basic_course') is True):
            parameters['observe_course_marks'] = True
            # Recordings made before white marks carry no paint: the rehearsal colours.
            parameters['course_mark_paint'] = recorded.get('course_mark_paint', 'colour')
            remappings.append(('/perception/course_features', '/recomputed/perception/course_features'))
        consumers.append(Node(
            package='uamc_perception', executable='lane_perception', name='recompute_lane',
            prefix=prefix, output='screen',
            parameters=[parameters],
            remappings=remappings,
        ))
    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', REPLAY_DOMAIN),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        UnsetEnvironmentVariable('ROS_STATIC_PEERS'),
        RegisterEventHandler(OnProcessExit(target_action=player, on_exit=_player_exited)),
        *([RegisterEventHandler(OnProcessStart(target_action=player, on_start=consumers))]
          if consumers else []),
        player,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('record'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('recompute_lane', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_offset', default_value='0.0'),
        OpaqueFunction(function=_start),
    ])
