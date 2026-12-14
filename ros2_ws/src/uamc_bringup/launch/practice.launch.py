"""Run a selected rehearsal in one launch-owned session: simulation, or `environment:=physical`."""

import fcntl
import json
import math
import os
import shlex
from pathlib import Path
import subprocess
from datetime import datetime, timezone
from uuid import uuid4
from typing import Callable, NamedTuple
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory, get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, LogInfo,
    OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from uamc_bringup.effective_session import (
    DEFAULT_BYPASS_TRACKER, DEFAULT_ODOM_ERROR, DEFAULT_TRACKER, NAV2_HOST_CLASS, ODOM_ERROR_PRESETS, load,
    validate_route_rules,
)
from uamc_bringup import physical_practice
from uamc_bringup.observation_session import require_detector_model
from uamc_bringup.local_costmap import NAMESPACE, NODE_NAME, local_costmap_parameters
from uamc_bringup.physical_profile import load_path as load_physical_profile
from uamc_bringup.tracker_params import parse_trackers, write_parameters_file
from uamc_bringup import topics as topic_groups
from uamc_sim import truth_config, signal_scenarios, roundabout_scenarios, parking_scenarios, intermediate_scenarios
from uamc_sim.course_route import route_parameters
from uamc_sim.course_world import (
    course_view_for, load_installed_scene, load_manifest, manifest_path, start_pose, task_setting)
from uamc_sim.practice_scene import derive_scene, practice_view
from uamc_sim.domain import live_domain
from uamc_task import tasks


RECORD_TOPICS = (
    '/clock', '/tf_static', '/tf', '/camera/image_raw', '/camera/camera_info', '/scan',
    '/imu/data', '/sim/truth', '/sim/signal_truth', '/sim/odometry', '/sim/cmd_vel', '/sim/backend',
    '/feedback/motion', '/perception/lane', '/perception/stopping',
    '/mission/intent', '/mission/status', '/mission/result', '/mission/task_state', '/mission/decision_record',
    '/drive/request',
    '/drive/authorized', '/authority/status', '/session/setup', '/session/recorder',
    '/odometry/filtered',
)
# A course session also records the observations the truth observer publishes (what the real
# detectors will publish later) and the lamp truth; replay carries them (replay.launch.py).
COURSE_TOPICS = topic_groups.COURSE_TOPICS
# The 2-D detector (T8a) is opt-in (`detector:=true`); with a model it publishes these, without one
# it publishes nothing, so they are optional and recorded only when the detector is on.
DETECTOR_TOPICS = truth_config.DETECTOR_TOPICS
# The camera observation node (T8b, `observation:=true`, needs the detector) publishes the typed
# observations, and in a course session the truth observer's signs and signals move to reference
# topics. Recorded only then, so optional.
CAMERA_OBSERVATION_TOPICS = truth_config.CAMERA_OBSERVATION_TOPICS
ROUTE_OBSERVATION_TOPICS = (*CAMERA_OBSERVATION_TOPICS,
                            '/perception/landmarks', '/perception/zones', '/perception/bays')
BASIC_DIAGNOSTICS = topic_groups.BASIC_DIAGNOSTICS
# The local costmap (A5) is recorded for a route task with the LiDAR on (B7): its bypass and its RPP
# lane tracker read it. Optional: the session monitor does not require it.
LOCAL_COSTMAP_TOPIC = '/local_costmap/costmap'
# /odometry/filtered is recorded for the tracker benchmark (odom against truth), not required.
# /sim/signal_truth only exists in a course scene (sim light scheduler); the Qualification and Basic scenes never publish it.
# The truth observer's topics exist only in a course session (the sim-only truth observer, D11).
OPTIONAL_RECORD_TOPICS = ('/imu/data', '/tf', '/odometry/filtered', '/sim/signal_truth',
                          *truth_config.TOPICS, *truth_config.LOCALIZATION_TOPICS, *DETECTOR_TOPICS,
                          *CAMERA_OBSERVATION_TOPICS, *truth_config.TRUTH_REFERENCE_TOPICS,
                          truth_config.TRUTH_LANDMARKS_TOPIC, LOCAL_COSTMAP_TOPIC)
RECORD_SERVICES = (
    '/authority/arm', '/authority/reset', '/authority/stop', '/authority/register_run',
    '/authority/cancel_run', '/authority/complete_run', '/authority/fault_run',
    '/mission/drive_practice/_action/send_goal',
    '/mission/drive_practice/_action/cancel_goal',
)


def source_revision():
    """Describe the checkout that supplied this installed launch, when discoverable."""
    for parent in Path(__file__).resolve().parents:
        if (parent / '.git').exists():
            sha = subprocess.run(
                ['git', '-C', str(parent), 'rev-parse', 'HEAD'],
                check=True, capture_output=True, text=True,
            ).stdout.strip()
            status = subprocess.run(
                ['git', '-C', str(parent), 'status', '--porcelain'],
                check=True, capture_output=True, text=True,
            ).stdout.strip()
            return sha + ('+worktree' if status else '')
    return 'installed checkout; source revision unavailable'


def read_config(path, parse):
    try:
        with path.open() as stream:
            return parse(stream)
    except (OSError, ValueError, yaml.YAMLError, ET.ParseError) as error:
        raise ValueError(f'{path}: {error}') from error


def validate_simulation_world(world_name, sim_share, scene_name):
    world_path = sim_share / 'worlds/practice_base.sdf'
    world = read_config(world_path, ET.parse).find('world')
    if world is None or not world.get('name'):
        raise ValueError(f'{world_path}: expected a named world')
    expected_world = world.get('name')
    if world_name != expected_world:
        raise ValueError(
            f'{scene_name}.world {world_name!r}: {world_path} defines {expected_world!r}'
        )

    sensor_path = sim_share / 'config/sensors.yaml'
    binding = read_config(sensor_path, yaml.safe_load)
    clock_topics = [entry.get('gz_topic_name') for entry in binding if entry.get('ros_topic_name') == '/clock']
    expected_clock = f'/world/{expected_world}/clock'
    if clock_topics != [expected_clock]:
        raise ValueError(f'{sensor_path}: /clock must bridge {world_path} topic {expected_clock!r}')


def claim_domain(domain):
    """Take the one-practice-per-domain lock; the returned file must stay referenced."""
    (Path.home() / '.cache').mkdir(exist_ok=True)
    lock = open(Path.home() / '.cache' / f'uamc-practice-{domain}.lock', 'a+')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise RuntimeError(f'A UAMC practice session already owns ROS domain {domain}') from None
    return lock


def evidence_handlers(record_dir, bag, end_path, lock):
    """The shutdown and recorder-exit handlers that keep the evidence directory honest."""
    shutdown_recorded = False

    def session_shutdown(event, _context):
        nonlocal shutdown_recorded
        if shutdown_recorded:
            return []
        pending_metadata = end_path.with_suffix('.json.tmp')
        pending_metadata.write_text(json.dumps({
            'state': 'shutdown_requested', 'reason': event.reason,
            'outcome_source': 'Recorded /mission/result, if present',
        }, indent=2) + '\n')
        pending_metadata.replace(end_path)
        shutdown_recorded = True
        # Keep the lock referenced by this handler until the launch process exits.
        _ = lock.fileno()
        return [LogInfo(msg=f'Practice evidence directory {record_dir}')]

    def recorder_exit(event, _context):
        readable = (bag / 'metadata.yaml').is_file()
        (record_dir / 'capture_end.json').write_text(json.dumps({
            'state': 'closed' if readable else 'incomplete',
            'recorder_returncode': event.returncode,
        }, indent=2) + '\n')
        return [LogInfo(msg=f'Practice bag {"closed" if readable else "incomplete"} at {bag}')]

    return session_shutdown, recorder_exit


def assemble_physical(context, value, selections):
    """`environment:=physical`: the car's qualification practice (A6-phys T6).

    Everything that can refuse is checked by `physical_practice.prepare` before the domain lock,
    the evidence directory or any child exists.
    """
    if value('course', ''):
        raise ValueError('course scenes and the truth observer are simulation only')
    own_share = Path(get_package_share_directory('uamc_bringup'))
    profile_path = Path(value('physical_profile', '') or own_share / 'config/physical_vehicle.yaml')
    prepared = physical_practice.prepare(
        selections, profile_path=profile_path,
        limits=read_config(own_share / 'config/practice_limits.yaml', yaml.safe_load),
        trackers=read_config(own_share / 'config/trackers.yaml', parse_trackers),
        find_package=get_package_prefix, headless=value('headless') == 'true')
    domain = live_domain(context.environment, '78')
    owner = Path(get_package_prefix('uamc_sim'), 'lib/uamc_sim/owned_process')
    own_child = [str(owner), str(os.getpid())]
    owner_prefix = shlex.join(own_child)

    lock = claim_domain(domain)
    session = uuid4().hex
    backend = uuid4().hex
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    record_dir = Path(value('record_root')).expanduser().resolve() / f'{stamp}-{session[:8]}'
    record_dir.mkdir(parents=True)
    bag = record_dir / 'bag'
    settings_path = record_dir / 'session.json'
    staged = physical_practice.stage(prepared, record_dir)
    settings_path.write_text(json.dumps(physical_practice.settings_document(
        prepared, session=session, backend=backend, domain=domain,
        revision=source_revision(), staged=staged), indent=2) + '\n')
    # Everything below reads the snapshot, never the arguments.
    settings = json.loads(settings_path.read_text())
    commissioning = settings['arguments'].get('allow_unobserved_stopping_corridor', False)
    omitted = value('omit_record_topic')
    topics = [topic for topic in physical_practice.RECORD_TOPICS if topic != omitted]
    # Written first so a killed launch still leaves an explicitly incomplete capture.
    end_path = record_dir / 'session_end.json'
    end_path.write_text(json.dumps({'state': 'open_or_interrupted'}, indent=2) + '\n')
    session_shutdown, recorder_exit = evidence_handlers(record_dir, bag, end_path, lock)

    def link_exit(_event, launch_context):
        if launch_context.is_shutdown:
            return []
        return [EmitEvent(event=Shutdown(reason='Vehicle link exited'))]

    # The recorder keeps the wall clock: there is no /clock on the car.
    recorder = ExecuteProcess(
        cmd=[
            *own_child, 'ros2', 'bag', 'record', '--node-name', 'uamc_recorder',
            '--disable-keyboard-controls', '--storage-preset-profile', 'zstd_fast',
            '--output', str(bag), '--topics', *topics, '--services', *RECORD_SERVICES,
        ],
        output='screen', name='uamc_recorder', sigterm_timeout='12',
    )
    nodes = physical_practice.build_nodes(
        settings, settings_path=settings_path, bag=bag, record_dir=record_dir, make_node=Node,
        owner_prefix=owner_prefix, omit_record_topic=omitted, headless=prepared.headless)
    children = [recorder, *nodes.values()]
    if commissioning:
        # On the Pi, starting rosbag alongside the nodes left the camera topics
        # unsubscribed. Start discovery after the sensor publishers have come up.
        children = [
            LogInfo(msg='Commissioning override active: unknown LiDAR coverage '
                        'does not block driving. Keep the cutoff within reach.'),
            *nodes.values(), TimerAction(period=4.0, actions=[recorder]),
        ]
    return [
        # Unlike the simulator, the car's graph is not confined to localhost: another machine on
        # the same domain may watch it, as with physical_sensors.launch.py.
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        RegisterEventHandler(OnShutdown(on_shutdown=session_shutdown)),
        RegisterEventHandler(OnProcessExit(
            target_action=nodes['vehicle_link'], on_exit=link_exit)),
        RegisterEventHandler(OnProcessExit(target_action=recorder, on_exit=recorder_exit)),
        LogInfo(msg=f'Physical practice in ROS domain {domain}. Evidence at {record_dir}'),
        *children,
    ]


COURSE_VIEW_FILE = 'course_view.json'


class CaseSetup(NamedTuple):
    """How a route task's scenario is chosen and seen by the truth observer."""
    argument: str       # the launch argument that selects the case, and the session's key for it
    cases: tuple        # the cases the argument accepts besides `normal`
    default: str        # the case `normal` means for the task itself
    label: str          # names the task in the refusal of a case set for another task
    observer: Callable  # (observer parameters, course manifest, snapshot, case) -> parameters


# One row per task that has scenario cases (sim only). Which tasks drive the course reference is
# the registry's `route` flag, not this table; the per-task values (start, bay, matcher gap) are the
# registry's and the course manifest's.
CASE_SETUP = {
    'signal_junction': CaseSetup(
        'signal_case', signal_scenarios.CASES, 'normal', 'signal junction',
        lambda observer, manifest, snapshot, case: signal_scenarios.observer_for_case(observer, case)),
    'roundabout': CaseSetup(
        'roundabout_case', roundabout_scenarios.CASES, 'empty', 'roundabout',
        lambda observer, manifest, snapshot, case: roundabout_scenarios.observer_for_case(
            observer, manifest, case)),
    'parking': CaseSetup(
        'parking_case', parking_scenarios.CASES, 'free', 'parking',
        lambda observer, manifest, snapshot, case: parking_scenarios.observer_for_case(
            observer, manifest, case)),
    'intermediate': CaseSetup(
        'intermediate_case', intermediate_scenarios.CASES, 'nominal', 'intermediate',
        lambda observer, manifest, snapshot, case: intermediate_scenarios.observer_for_case(
            observer, manifest, snapshot, case)),
}


def course_scene(name, sim_share, lane_paint, task_id=None, signal_case='normal', roundabout_case='normal',
                 parking_case='normal', intermediate_case='normal'):
    """The scene entry of a course session: the manifest's start as the spawn (D12) and the
    course's identity. It has no lane segments or obstacle placements; the simulator draws the
    scene from the course snapshot."""
    # What the operator view draws and the scorer reads (the manifest, the planned route) is built
    # here, with the scene, and written beside the session once its directory exists (it is not
    # part of the validated session settings).
    view, manifest, snapshot = course_view_for(name, sim_share, task_id=task_id, signal_case=signal_case,
                                               roundabout_case=roundabout_case, parking_case=parking_case,
                                               intermediate_case=intermediate_case)
    start = start_pose(snapshot, manifest)
    return view, {
        'scene_revision': manifest['scene_revision'], 'world': manifest['world'],
        'spawn': {key: start[key] for key in ('x', 'y', 'z', 'yaw')},
        'clear_lane_width_m': lane_paint['clear_lane_width_m'],
        'paint_width_m': lane_paint['paint_width_m'],
        'segments': [], 'obstacles': {'absent': None},
        'course': {
            'name': name, 'course_id': snapshot['course_id'], 'revision': snapshot['revision'],
            'traffic_side': snapshot['traffic_side'], 'graph_sha256': snapshot['graph_sha256'],
            'overlay_sha256': snapshot['overlay_sha256'], 'start': start,
            'route': {key: manifest['route'][key] for key in ('via', 'to')},
        },
    }


def course_binding(effective, sim_share):
    """The course, route and graph files a node needs to name landmarks (the matcher, the observation
    node): one place builds them from the effective session's declared course."""
    declared = effective.scene['course']
    return route_parameters(
        load_manifest(declared['name'], sim_share),
        route=(declared['start']['start'], declared['route']['via'], declared['route']['to']))


def truth_off_parameters(path):
    """Reject YAML overrides that could change the graph or route declared by this launch."""
    document = read_config(Path(path), yaml.safe_load)
    if not isinstance(document, dict):
        raise ValueError(f'truth_observer:=false: expected a ROS parameter mapping in {path}')
    launch_owned = {'graph_file', 'overlay_file', 'route_id', 'route_observations',
                    'rear_axle_height', 'use_sim_time'}
    canonical_topics = {
        'detections_topic': '/perception/detections', 'image_topic': '/camera/image_raw',
        'camera_info_topic': '/camera/camera_info', 'scan_topic': '/scan',
        'signs_topic': '/perception/signs', 'signals_topic': '/perception/signals',
        'objects_topic': '/perception/objects',
    }

    def inspect(block):
        for key, value in block.items():
            if (key in launch_owned or (key.startswith('route_') and key != 'route_progress_max_age_s') or
                    (key.endswith('_topic') and canonical_topics.get(key) != value) or
                    (key == 'scan_max_skew_s' and value != 0.2)):
                raise ValueError(f'truth_observer:=false disallows {key} overrides in {path}')
            if isinstance(value, dict):
                inspect(value)

    inspect(document)
    return document


def assemble(context):
    def value(name, default=None):
        return LaunchConfiguration(name, default=default).perform(context)

    limit_arguments = {name: value(name, '') for name in ('run_deadline_s', 'route_hold_give_up_s')}
    selected_task = tasks.canonical(value('task', 'obstacle_stop'))
    for name, raw in limit_arguments.items():
        if raw and (value('environment', 'simulation') == 'physical' or not tasks.route(selected_task)):
            raise ValueError(f'{name}: only simulation route tasks accept run limits')
    run_limits = None
    if tasks.route(selected_task) and value('environment', 'simulation') != 'physical':
        durations = {}
        for name, default in (('run_deadline_s', 0.0), ('route_hold_give_up_s', 75.0)):
            raw = limit_arguments[name]
            try:
                duration = float(raw) if raw else default
            except ValueError:
                raise ValueError(f'{name}: expected finite seconds between 0 and 3600') from None
            if not math.isfinite(duration) or not 0.0 <= duration <= 3600.0:
                raise ValueError(f'{name}: expected finite seconds between 0 and 3600')
            durations[name] = duration
        run_limits = {**durations, 'run_deadline_clock': 'steady', 'route_hold_give_up_clock': 'ros'}

    detector = value('detector', 'false') == 'true'
    observation = value('observation', 'false') == 'true'
    truth_off = value('truth_observer', 'true') == 'false'
    oracle = value('oracle_detections', 'false') == 'true'
    if truth_off and (value('environment', 'simulation') != 'simulation' or
                      selected_task != 'intermediate' or value('course', '') != 'intermediate' or
                      not detector or not observation or oracle or value('camera') != 'true' or
                      value('lidar') != 'true' or value('obstacle') != 'absent' or
                      value('intermediate_case', 'normal') == 'crosswalk' or
                      any(value(name, '') for name in truth_config.ARGUMENTS
                          if name not in ('truth_latency_s', 'truth_dropout')) or
                      any(value(name, '') not in ('', '0') for name in ('truth_latency_s', 'truth_dropout'))):
        raise ValueError('truth_observer:=false requires simulation Intermediate with camera, lidar, '
                         'detector and observation, no oracle or synthetic truth schedule')
    allow_unobserved = value('allow_unobserved_stopping_corridor', 'false') == 'true'
    if value('environment', 'simulation') == 'physical':
        if detector or observation:
            raise ValueError('detector:=true and observation:=true are simulation only for now '
                             '(the car run is C5/T12)')
        return assemble_physical(context, value, {
            'task': value('task', 'obstacle_stop'), 'obstacle': value('obstacle'),
            'tracker': value('tracker', DEFAULT_TRACKER),
            'bypass_tracker': value('bypass_tracker', DEFAULT_BYPASS_TRACKER),
            'odom_error': value('odom_error', DEFAULT_ODOM_ERROR),
            'camera': value('camera') == 'true', 'lidar': value('lidar') == 'true',
            'crossing': value('crossing', ''), 'marks': value('marks', ''),
            'basic_intersection_allowed': value('basic_intersection_allowed', ''),
            'basic_bypass_allowed': value('basic_bypass_allowed', ''),
            'allow_unobserved_stopping_corridor': allow_unobserved,
        })
    if allow_unobserved:
        raise ValueError('allow_unobserved_stopping_corridor is for physical Qualification commissioning')
    domain = live_domain(context.environment, '78')

    sim_share = Path(get_package_share_directory('uamc_sim'))
    own_share = Path(get_package_share_directory('uamc_bringup'))
    owner = Path(get_package_prefix('uamc_sim'), 'lib/uamc_sim/owned_process')
    own_child = [str(owner), str(os.getpid())]
    owner_prefix = shlex.join(own_child)
    task = value('task', 'obstacle_stop')
    task = tasks.canonical(task)  # "qualification" is the Qualification task's other name
    # The scenario case of each task's argument; a case set for another task is refused, and
    # `normal` on the task itself means its default case.
    cases = {}
    for owner, setup in CASE_SETUP.items():
        case = value(setup.argument, 'normal')
        if case not in ('normal', *setup.cases) or (case != 'normal' and task != owner):
            raise ValueError(f'{setup.argument} requires the simulation {setup.label} task')
        cases[setup.argument] = setup.default if task == owner and case == 'normal' else case
    selections = {
        'task': task, 'obstacle': value('obstacle'), 'tracker': value('tracker', DEFAULT_TRACKER),
        'bypass_tracker': value('bypass_tracker', DEFAULT_BYPASS_TRACKER),
        'odom_error': value('odom_error', DEFAULT_ODOM_ERROR),
        'camera': value('camera') == 'true', 'lidar': value('lidar') == 'true',
    }
    if crossing := value('crossing', ''):
        selections['crossing'] = crossing
    if marks := value('marks', ''):
        selections['marks'] = marks
    for name in ('basic_intersection_allowed', 'basic_bypass_allowed'):
        if selected := value(name, ''):
            if selected not in ('true', 'false'):
                raise ValueError(f'{name}: expected true or false')
            selections[name] = selected == 'true'

    basic = tasks.course_marks(task)
    course = course_view = None
    if course_name := value('course', ''):
        if basic:
            raise ValueError('course scenes run the Qualification task, not Basic')
        scene_name = manifest_path(course_name, sim_share).name
        # The lane paint widths are the practice lane's (the car's perception reads them).
        course_view, course = course_scene(
            course_name, sim_share, load_manifest('qualification', sim_share)['lane_paint'],
            task_id=task, **cases)
        scene = None
    else:
        # Qualification and Basic Heat run on their practice courses: the scene is derived from the
        # course's snapshot and manifest (T8f-d), the same ones the simulator draws the world from.
        practice = 'basic' if basic else 'qualification'
        scene_name = manifest_path(practice, sim_share).name
        manifest, snapshot, _ = load_installed_scene(practice, sim_share)
        scene = derive_scene(manifest, snapshot)
    effective = load(
        read_config(sim_share / 'config/profile.yaml', yaml.safe_load),
        scene if scene is not None and not basic else None,
        read_config(own_share / 'config/practice_limits.yaml', yaml.safe_load),
        selections,
        trackers=read_config(own_share / 'config/trackers.yaml', parse_trackers),
        basic_scene=scene if basic else None, course_scene=course,
    )
    # The route tasks' mission rules: validated before anything is claimed, then passed to the mission
    # as parameters and recorded in the session (B3b).
    route_rules = validate_route_rules(
        read_config(own_share / 'config/route_rules.yaml', yaml.safe_load)) if tasks.route(task) else None
    # The sim costmap runs the car's layer and window tunables (one shared set, validated by the
    # physical profile's rules); only the footprint is the simulator's. Both are recorded in the
    # session snapshot, which is the evidence of what ran.
    physical = load_physical_profile(own_share / 'config/physical_vehicle.yaml')
    costmap_footprint = {
        'front': effective.profile['footprint_front'], 'rear': effective.profile['footprint_rear'],
        'left': effective.profile['footprint_half_width'],
        'right': effective.profile['footprint_half_width'],
    }
    validate_simulation_world(effective.scene['world'], sim_share, scene_name)
    if course_view is None:
        # The operator draws the lane and marks of a practice course from this, as it does a course
        # session's course.
        course_view = practice_view(manifest, snapshot, sim_share)
    record_topics = (*RECORD_TOPICS, *BASIC_DIAGNOSTICS) if basic else RECORD_TOPICS
    if basic and effective.scene['basic']['marks'] == 'white':
        # The camera's landmark events (T7), published only in the white variant.
        record_topics = (*record_topics, '/perception/landmarks')
    if course:
        record_topics = (*record_topics, *(t for t in COURSE_TOPICS if t not in record_topics))

    if detector:
        if value('camera') == 'false':
            raise ValueError('detector:=true needs the camera')
        record_topics = (*record_topics, *DETECTOR_TOPICS)
    # The lane node's camera landmarks (white Basic marks) and the truth observer's (a course
    # session) must not share a topic: the truth observer's go to the reference topic when both run.
    camera_landmarks = effective.camera_landmarks
    if course and camera_landmarks and not truth_off:
        record_topics = (*record_topics, truth_config.TRUTH_LANDMARKS_TOPIC)
    if observation:
        if not detector:
            raise ValueError('observation:=true reads the detector: it needs detector:=true')
        record_topics = (*record_topics, *(t for t in CAMERA_OBSERVATION_TOPICS if t not in record_topics))
        if course and not truth_off:
            record_topics = (*record_topics, *truth_config.TRUTH_REFERENCE_TOPICS)
    if tasks.route(task) and effective.lidar:
        record_topics = (*record_topics, LOCAL_COSTMAP_TOPIC)

    detector_params = ''
    if detector:
        detector_params = value('detector_params', '') or str(
            get_package_share_path('uamc_perception') / 'config/detector.yaml')
        if not Path(detector_params).is_file():
            raise ValueError(f'detector_params: {detector_params} is not a file')
    observation_params = ''
    if observation:
        observation_params = value('observation_params', '') or str(
            get_package_share_path('uamc_perception') / 'config/observation.yaml')
        if not Path(observation_params).is_file():
            raise ValueError(f'observation_params: {observation_params} is not a file')
        if truth_off:
            model_path = Path(value('detector_params', ''))
            if not model_path.is_absolute():
                raise ValueError('truth_observer:=false requires an absolute detector_params file')
            model_document = truth_off_parameters(model_path)
            root_detector = model_document.get('object_detector', model_document.get('/object_detector', {}))
            model = root_detector.get('ros__parameters', {}) if isinstance(root_detector, dict) else {}
            for key in ('model_param', 'model_bin', 'class_names_file'):
                artifact = Path(str(model.get(key, '')))
                if not artifact.is_absolute() or not artifact.is_file():
                    raise ValueError(f'truth_observer:=false requires an existing absolute {key} file')
            truth_off_parameters(observation_params)
        if course:
            require_detector_model(detector_params, oracle)

    # One practice graph per domain, with a separate Gazebo partition per launch.
    lock = claim_domain(domain)

    session = uuid4().hex
    partition = 'uamc-' + session
    backend = uuid4().hex
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    record_dir = Path(value('record_root')).expanduser().resolve() / f'{stamp}-{session[:8]}'
    record_dir.mkdir(parents=True)
    bag = record_dir / 'bag'
    settings_path = record_dir / 'session.json'
    revision = source_revision()
    # Every node is told the task, so a registry task without course marks cannot run as
    # `obstacle_stop`; the session file keeps its recorded parameters for course-mark tasks only.
    standard_parameters = {**effective.parameters(session_id=session), 'task': effective.task}
    settings = {
        'environment': 'Simulation', 'mode': 'Autonomous practice', 'task': effective.task,
        'session_id': session, 'backend_session_id': backend, 'revision': revision,
        'ros_domain_id': domain, 'gz_partition': partition, 'profile': effective.profile,
        'scene': effective.scene, 'obstacle': effective.obstacle, 'limits': effective.limits,
        'camera': effective.camera, 'lidar': effective.lidar,
        'local_costmap': physical['local_costmap'], 'costmap_footprint': costmap_footprint,
        'local_costmap_source': physical['profile_revision'],
        'trackers': effective.tracker_snapshot(),
        'odom_error': effective.odom_error_snapshot(),
    }
    if basic:
        settings['parameters'] = standard_parameters
    if run_limits is not None:
        settings['run_limits'] = run_limits
    if route_rules:
        settings['route_rules'] = route_rules
    if tasks.route(task):
        selected = {
            'camera_frames': 'camera' if effective.camera else 'missing',
            'route_landmarks': 'truth_observer' if course and not camera_landmarks else 'missing',
            'signal_state': ('oracle' if value('oracle_detections', 'false') == 'true' else
                             'observation_node') if observation else ('truth_observer' if course else 'missing'),
            'conflict_occupancy': 'truth_observer' if course else 'missing',
            'bay_occupancy': 'truth_observer' if course else 'missing',
        }
        if truth_off:
            selected.update({key: 'observation_node' for key in selected if key != 'camera_frames'})
        settings['capability_providers'] = {key: selected[key] for key in tasks.capabilities(task)}
    if truth_off:
        settings['intermediate_case'] = cases['intermediate_case']
        settings['truth_observer'] = {'enabled': False}
        settings['route_parking_recheck'] = True
        settings['route_bypass_refuse_cars'] = False  # Amendment 1: moving-car evidence deferred.
    elif course:
        # D11: the run says it has a truth observer, with its stated noise, so nobody can mistake
        # its observations for perception evidence.
        observer_args = {name: value(name, '') for name in truth_config.ARGUMENTS}
        if tasks.route(task) and not observer_args['truth_area_range_m']:
            observer_args['truth_area_range_m'] = '2.5'
        observer = truth_config.from_arguments(observer_args)
        if setup := CASE_SETUP.get(task):
            observer = setup.observer(
                observer, load_manifest(course_name, sim_share), course_view['snapshot'], cases[setup.argument])
            settings[setup.argument] = cases[setup.argument]
        if tasks.route(task):
            observer['landmarks_on_arm'] = True
        settings['truth_observer'] = truth_config.session_record(observer)
    # The operator view draws the course from this file, beside the session file, so a replay of the
    # recording draws it too (a course session's holds the planned route as well).
    (record_dir / COURSE_VIEW_FILE).write_text(json.dumps(course_view))
    settings['course_view'] = COURSE_VIEW_FILE
    if detector:
        settings['detector'] = {
            'enabled': True, 'params_file': detector_params,
            'topic': DETECTOR_TOPICS[0],
            'note': 'The 2-D detector feeds the route observation node.' if truth_off else
                    'The 2-D detector ran alongside the session. It publishes only when its '
                    'model loads, and no driving node reads it.',
        }
    if observation:
        if oracle:
            settings['oracle'] = True  # replay refuses it as camera evidence (D11)
        settings['observation'] = {
            'enabled': True, 'params_file': observation_params, 'source': 'oracle' if oracle else 'camera',
            'topics': list(ROUTE_OBSERVATION_TOPICS if truth_off else CAMERA_OBSERVATION_TOPICS),
            'truth_reference_topics': list(truth_config.TRUTH_REFERENCE_TOPICS) if course and not truth_off else [],
            'note': 'Camera landmarks/signals and LiDAR-primary occupancy; no truth observations.' if truth_off else
                    'The camera observation node publishes /perception/signs, /perception/signals '
                    'and /perception/objects from the 2-D detector. In a course session the truth '
                    "observer's signs and signals are on the reference topics instead.",
        }
    if camera_landmarks:
        settings['camera_landmarks'] = True
    settings_path.write_text(json.dumps(settings, indent=2) + '\n')
    # Mission is told the trackers from the snapshot just written. The Nav2 host reads its
    # ROS parameters from a file kept with the evidence.
    mission_trackers = {
        'tracker': settings['trackers']['lane']['entry']['class'],
        'bypass_tracker': settings['trackers']['bypass']['entry']['class'],
    }
    if mission_trackers['tracker'] == NAV2_HOST_CLASS:
        tracker_file = record_dir / 'tracker_lane.yaml'
        # The instance name must be mission's TrackerConfig name for the lane tracker.
        # A route task with the LiDAR on gives its RPP lane tracker the local costmap to check collisions
        # against (B7); the bypass tracker and every other task keep the empty costmap.
        collision = ({'topic': LOCAL_COSTMAP_TOPIC, 'resolution': settings['local_costmap']['resolution_m']}
                     if tasks.route(task) and effective.lidar else None)
        write_parameters_file(settings['trackers']['lane']['entry'], 'lane', tracker_file,
                              use_sim_time=True, collision_costmap=collision)
        mission_trackers['tracker_parameters_file'] = str(tracker_file)
    if mission_trackers['bypass_tracker'] == NAV2_HOST_CLASS:
        bypass_file = record_dir / 'tracker_bypass.yaml'
        # Mission names its bypass tracker instance `bypass`: nodes /tracker/bypass and
        # /tracker/bypass_costmap, apart from the lane's.
        write_parameters_file(settings['trackers']['bypass']['entry'], 'bypass', bypass_file,
                              use_sim_time=True)
        mission_trackers['bypass_tracker_parameters_file'] = str(bypass_file)
    # Written first so a killed launch still leaves an explicitly incomplete capture.
    end_path = record_dir / 'session_end.json'
    end_path.write_text(json.dumps({'state': 'open_or_interrupted'}, indent=2) + '\n')

    session_shutdown, recorder_exit = evidence_handlers(record_dir, bag, end_path, lock)

    def adapter_exit(_event, launch_context):
        if launch_context.is_shutdown:
            return []
        return [EmitEvent(event=Shutdown(reason='Simulator adapter exited'))]

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(sim_share / 'launch' / 'practice_sim.launch.py')),
        launch_arguments={
            '_practice_session_settings': str(settings_path),
        }.items(),
    )

    adapter = Node(
        package='uamc_bringup', executable='sim_adapter', exec_name='sim_adapter',
        prefix=owner_prefix, output='screen',
        parameters=[{**standard_parameters, 'backend_session_id': backend}],
    )
    monitor = Node(
        package='uamc_bringup', executable='session_monitor', exec_name='session_monitor',
        prefix=owner_prefix, output='screen',
        parameters=[{
            'use_sim_time': True, 'bag_path': str(bag), 'settings_path': str(settings_path),
            'profile': effective.profile['profile_revision'], 'course': effective.scene['scene_revision'],
            'task': effective.task, 'obstacle': effective.obstacle, 'revision': revision,
            'start_x_m': float(effective.scene['spawn']['x']), 'start_y_m': float(effective.scene['spawn']['y']),
            'start_yaw_rad': float(effective.scene['spawn']['yaw']),
            'required_topics': [
                topic for topic in record_topics
                # A Basic session needs its diagnostics, /perception/zones included (optional in
                # a course session, where only the truth observer publishes it).
                if (topic not in OPTIONAL_RECORD_TOPICS or (basic and topic in BASIC_DIAGNOSTICS))
                and topic != value('omit_record_topic')
            ] + ([value('omit_record_topic')] if value('omit_record_topic') else []),
        }],
    )
    recorder = ExecuteProcess(
        cmd=[
            *own_child, 'ros2', 'bag', 'record', '--node-name', 'uamc_recorder', '--use-sim-time',
            '--disable-keyboard-controls', '--storage-preset-profile', 'zstd_fast',
            '--output', str(bag), '--topics',
            *[topic for topic in record_topics if topic != value('omit_record_topic')],
            '--services', *RECORD_SERVICES,
        ],
        output='screen',
        name='uamc_recorder', sigterm_timeout='12',
    )
    binding = course_binding(effective, sim_share) if course else None
    # The course manifest's per-task values (the block named for the task).
    course_manifest = load_manifest(course_name, sim_share) if course else {}
    parking_bay = task_setting(course_manifest, task, 'bay')
    dead_reckoning_after_m = task_setting(course_manifest, task, 'dead_reckoning_after_m')
    drive = [
        Node(
            package=package, executable=executable, exec_name=executable,
            prefix=owner_prefix, output='screen',
            parameters=[standard_parameters] +
            ([binding] if binding and executable in ('practice_mission', 'motion_authority') else []) +
            ([{'session_environment': 'Simulation', **{
                'capability_providers.' + key: provider
                for key, provider in settings['capability_providers'].items()}}]
             if executable == 'motion_authority' and tasks.route(task) else []) +
            ([{'run_deadline_s': run_limits['run_deadline_s']}] if
             executable == 'motion_authority' and run_limits is not None else []) +
            ([{'route_hold_give_up_s': run_limits['route_hold_give_up_s']}] if
             executable == 'practice_mission' and run_limits is not None else []) +
            ([{'route_parking_recheck': True}] if truth_off and executable == 'practice_mission' else []) +
            ([mission_trackers] if executable == 'practice_mission' else []) +
            ([{'parking_bay': parking_bay}] if executable in ('practice_mission', 'motion_authority')
             and parking_bay else []) +
            ([route_rules] if executable == 'practice_mission' and route_rules else []),
        )
        for package, executable in (
            ('uamc_perception', 'lane_perception'),
            ('uamc_perception', 'stopping_assessment'),
            ('uamc_authority', 'motion_authority'),
            ('uamc_mission', 'practice_mission'),
        )
    ]
    # Sim odom -> base_link and an advisory rolling local costmap (A5). The costmap is recorded for route
    # tasks (B7) and read by their bypass and RPP lane tracker. Nothing in motion authority, stopping
    # assessment or perception reads either, and the odometry topics are not in RECORD_TOPICS (the relay's odom edge does ride on recorded /tf).
    odometry = Node(
        package='uamc_bringup', executable='sim_odom_relay', exec_name='sim_odom_relay',
        prefix=owner_prefix, output='screen', parameters=[{'use_sim_time': True, **settings['odom_error']['parameters']}],
    )
    costmaps = [Node(
        package='nav2_costmap_2d', executable='nav2_costmap_2d', name=NODE_NAME,
        namespace=NAMESPACE, exec_name='local_costmap', prefix=owner_prefix, output='screen',
        parameters=[local_costmap_parameters(
            settings['costmap_footprint'], settings['local_costmap'], use_sim_time=True)],
    )] if effective.lidar else []
    children = [simulation, recorder, monitor, adapter, odometry, *costmaps, *drive]
    if course:
        # The course matcher (T5) localizes the car on the declared route from `odom` and the
        # truth observer's landmark events, and motion authority reads its route progress. It is
        # given the effective start explicitly, the one the car spawns at (the task's start, or the
        # course's for Qualification, which declares none), so the two cannot disagree.
        # The matcher reports dead reckoning, which motion authority refuses, after
        # `dead_reckoning_after_m` of travel past a landmark (default 10 m); a course sets it for a
        # task whose route has a longer stretch with none (the manifest's Intermediate block).
        children.append(Node(
            package='uamc_localization', executable='course_matcher', exec_name='course_matcher',
            prefix=owner_prefix, output='screen',
            parameters=[{'use_sim_time': True, **binding, 'start_id': binding['route_start_id'],
                         **({'dead_reckoning_after_m': dead_reckoning_after_m}
                            if dead_reckoning_after_m is not None else {})}],
        ))
    if detector:
        # Opt-in 2-D detector (T8a). It starts idle, with a logged reason, if no model is configured.
        children.append(Node(
            package='uamc_perception', executable='object_detector', exec_name='object_detector',
            prefix=owner_prefix, output='screen',
            parameters=[detector_params, {'use_sim_time': True}],
        ))
    if observation:
        # Opt-in camera observation node (T8b). A course session also gives it the course and the
        # route, so a confirmed sign or light is bound to the next overlay landmark on it.
        bind = {**(binding or {}), 'route_observations': truth_off}
        if truth_off:
            bind.update(route_id='route',
                        rear_axle_height=effective.profile['rear_axle_height'])
        children.append(Node(
            package='uamc_perception', executable='observation_node', exec_name='observation_node',
            prefix=owner_prefix, output='screen',
            parameters=[observation_params, {'use_sim_time': True, **bind}],
        ))
    if value('headless') != 'true':
        children.append(Node(
            package='uamc_operator', executable='practice_view', exec_name='practice_view',
            prefix=owner_prefix, output='screen',
            parameters=[{'use_sim_time': True, 'settings_path': str(settings_path)}],
        ))

    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('GZ_PARTITION', partition),
        RegisterEventHandler(OnShutdown(on_shutdown=session_shutdown)),
        RegisterEventHandler(OnProcessExit(
            target_action=adapter,
            on_exit=adapter_exit,
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=recorder,
            on_exit=recorder_exit,
        )),
        LogInfo(msg=f'Simulation practice in ROS domain {domain}. Evidence at {record_dir}'),
        *children,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('run_deadline_s', default_value=''),
        DeclareLaunchArgument('route_hold_give_up_s', default_value=''),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('environment', default_value='simulation', choices=['simulation', 'physical'],
                              description='simulation (Gazebo, the default) or physical (the car: '
                                          'qualification only; see the bringup README)'),
        DeclareLaunchArgument('physical_profile', default_value='',
                              description='Physical only: a whole physical vehicle profile YAML '
                                          '(default config/physical_vehicle.yaml); its calibration '
                                          'files are read relative to it'),
        DeclareLaunchArgument('allow_unobserved_stopping_corridor', default_value='false',
                              choices=['true', 'false'],
                              description='Physical Qualification commissioning only: allow driving '
                                          'with unknown coverage from a current assessed scan'),
        DeclareLaunchArgument('task', default_value='obstacle_stop',
                              choices=list(tasks.launch_names()),
                              description='qualification is the Qualification task; obstacle_stop '
                                          'is its original name (the same task)'),
        DeclareLaunchArgument('tracker', default_value=DEFAULT_TRACKER,
                              description='Lane tracker: an entry of config/trackers.yaml '
                                          '(lane_steering or rpp)'),
        DeclareLaunchArgument('bypass_tracker', default_value=DEFAULT_BYPASS_TRACKER,
                              description='Basic bypass tracker: an entry of config/trackers.yaml '
                                          '(lane_steering or rpp), apart from the lane tracker'),
        DeclareLaunchArgument('odom_error', default_value=DEFAULT_ODOM_ERROR,
                              choices=sorted(ODOM_ERROR_PRESETS),
                              description='Sim-only odometry error in sim_odom_relay: none (the '
                                          'rebased measured pose) or car_like (A4-fitted drift)'),
        DeclareLaunchArgument('obstacle', default_value='in_path',
                              choices=['in_path', 'adjacent', 'blocked', 'absent']),
        DeclareLaunchArgument('course', default_value='', choices=['', 'intermediate'],
                              description='Sim-only course scene drawn from the course snapshot '
                                          '(Increment 3), with the truth observer and the light '
                                          'scheduler; needs obstacle:=absent. Empty keeps the '
                                          'Qualification or Basic scene'),
        *[DeclareLaunchArgument(name, default_value='', description=(
            f'Course scenes: truth observer {parameter} (blank keeps the default '
            f'{truth_config.DEFAULTS[parameter]})')) for name, parameter in truth_config.ARGUMENTS.items()],
        DeclareLaunchArgument('signal_case', default_value='normal', choices=list(signal_scenarios.CASES),
                              description='Sim-only signal-junction scenario'),
        DeclareLaunchArgument('parking_case', default_value='normal',
                              choices=['normal', *parking_scenarios.CASES],
                              description='Sim-only parking scenario (blank: free bay)'),
        DeclareLaunchArgument('intermediate_case', default_value='normal',
                              choices=['normal', *intermediate_scenarios.CASES],
                              description='Sim-only Intermediate run scenario (blank: nominal)'),
        DeclareLaunchArgument('roundabout_case', default_value='normal',
                              choices=['normal', *roundabout_scenarios.CASES],
                              description='Sim-only roundabout scenario (blank: empty ring)'),
        DeclareLaunchArgument('crossing', default_value='', choices=['', 'occupied', 'occluded', 'clear'],
                              description='Basic crossing occupancy variant'),
        DeclareLaunchArgument('marks', default_value='', choices=['', 'colour', 'white'],
                              description='Basic paint of the stop line and crosswalk (sim only): '
                                          'colour (rehearsal, the scene default) or white (D6), '
                                          'with lane perception detecting white'),
        DeclareLaunchArgument('basic_intersection_allowed', default_value='', choices=['', 'true', 'false'],
                              description='Override Basic intersection permission'),
        DeclareLaunchArgument('basic_bypass_allowed', default_value='', choices=['', 'true', 'false'],
                              description='Override Basic bypass permission'),
        DeclareLaunchArgument('truth_observer', default_value='true', choices=['true', 'false'],
                              description='Opt out of truth observations in detector-backed Intermediate'),
        DeclareLaunchArgument('detector', default_value='false', choices=['true', 'false'],
                              description='Sim only: also run the 2-D detector (uamc_perception '
                                          'object_detector, T8a), recording /perception/detections. '
                                          'Off by default; the truth observer stays the observation '
                                          'source. Needs a model in detector_params'),
        DeclareLaunchArgument('detector_params', default_value='',
                              description='detector:=true: a ROS parameter YAML for object_detector '
                                          '(default uamc_perception config/detector.yaml, which has no '
                                          'model, so the detector idles)'),
        DeclareLaunchArgument('observation', default_value='false', choices=['true', 'false'],
                              description='Sim only, needs detector:=true: also run the camera '
                                          'observation node (uamc_perception observation_node, T8b): '
                                          'votes, ranges and light states from the detector, published '
                                          'as /perception/signs, /perception/signals and '
                                          '/perception/objects with source camera. In a course session '
                                          "the truth observer's signs and signals move to "
                                          '/sim/truth_signs and /sim/truth_signals'),
        DeclareLaunchArgument('oracle_detections', default_value='false', choices=['true', 'false'],
                              description='Sim check only (test-sim.sh observe): a script publishes '
                                          'the detections from the true poses, so a course session '
                                          'may run observation:=true with an idle detector. The '
                                          'session is marked oracle and is never camera evidence'),
        DeclareLaunchArgument('observation_params', default_value='',
                              description='observation:=true: a ROS parameter YAML for '
                                          'observation_node (default uamc_perception '
                                          'config/observation.yaml)'),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('omit_record_topic', default_value='', description='Recorder fault trial'),
        DeclareLaunchArgument(
            'record_root', default_value=str(Path(os.environ.get(
                'XDG_STATE_HOME', str(Path.home() / '.local' / 'state')
            )) / 'uamc' / 'practice'),
        ),
        OpaqueFunction(function=assemble),
    ])
