"""The physical qualification practice graph (A6-phys T6): refusals, snapshot and node set.

`practice.launch.py environment:=physical` calls `prepare` first. It reads and checks everything the
car needs (profile, camera calibration, actuator calibration, limits, tracker), makes no directory
and starts nothing, and raises `ValueError` with a message that says what to fix. Only then does
the launch claim the ROS domain, create the evidence directory and call `stage`, `settings_document`
and `build_nodes`. Every child reads its settings from the document `settings_document` returns
(which the launch writes as `session.json` before any child starts), never from the arguments.

The simulator path of `practice.launch.py` does not use this module.
"""

from copy import deepcopy
from dataclasses import dataclass
import hashlib
import json
from math import tan
from pathlib import Path
import shutil
import subprocess

from ament_index_python.packages import PackageNotFoundError, get_package_prefix

from uamc_bringup.effective_session import (
    DEFAULT_BYPASS_TRACKER, DEFAULT_ODOM_ERROR, NAV2_HOST_CLASS,
    validate_limits, validate_trackers,
)
from uamc_bringup.local_costmap import (
    NAMESPACE, NO_CORE_DUMP_PREFIX, NODE_NAME, local_costmap_parameters)
from uamc_bringup.physical_graph import (
    bridge_parameters, ekf_parameters, lidar_parameters)
from uamc_bringup.physical_profile import (
    actuator_calibration_path, camera_calibration_path, load_camera_calibration, load_path,
    static_tf_urdf)
from uamc_bringup.steering_limits import radius_for_steering_limit, steering_limit_for_radius
from uamc_bringup.tracker_params import write_parameters_file
from uamc_task import tasks


# The one task the car runs today, from the task registry (its `physical` flag). The session
# records the task ID, so the viewer, replay and every consumer see one name whichever
# environment ran.
TASK = next(task for task in tasks.known_ids() if tasks.physical(task))
# The physical practice names an entry of config/trackers.yaml. `rpp` is the sim's name for Nav2's
# Regulated Pure Pursuit; on the car it means the car's own entry.
PHYSICAL_TRACKERS = {'lane_steering': 'lane_steering', 'rpp': 'rpp_car', 'rpp_car': 'rpp_car'}
VEHICLE_LINK = 'vehicle_link'
BACKEND_STATUS_TOPIC = '/physical/backend'
# vehicle_link's diagnostics are named after the node (README, "Vehicle link"); mission requires
# these two to trust the odometry.
REQUIRED_DIAGNOSTICS = (f'{VEHICLE_LINK}: imu topic status', f'{VEHICLE_LINK}: wheel topic status')
EVIDENCE_CAMERA = 'camera_calibration.yaml'
EVIDENCE_ACTUATOR = 'actuator_calibration.yaml'
PLACEHOLDER_COURSE = 'taped course (physical)'
PLACEHOLDER_OBSTACLE = 'placed by hand'

# The simulator's sim-only topics (/clock, /sim/*, /imu/data) do not exist on the car. The EKF
# input topics, the bridge diagnostics and the backend status are recorded instead.
RECORD_TOPICS = (
    '/tf_static', '/tf', '/camera/image_raw', '/camera/camera_info', '/scan',
    '/imu/data_raw', '/wheel/twist', '/wheel/encoder', '/diagnostics', '/odometry/filtered',
    '/physical/backend', '/local_costmap/costmap', '/feedback/motion',
    '/perception/lane', '/perception/stopping', '/mission/intent', '/mission/status',
    '/mission/result', '/mission/task_state', '/mission/decision_record', '/drive/request',
    '/drive/authorized', '/authority/status',
    '/session/setup', '/session/recorder',
)
# Recorded when published but not needed for the recorder to count as ready.
OPTIONAL_RECORD_TOPICS = ('/tf', '/odometry/filtered', '/local_costmap/costmap')

# build_nodes returns its children by executable, in this order.
NODE_ORDER = (
    'session_monitor', 'vehicle_link', 'robot_state_publisher', 'ekf_node', 'scan_watchdog',
    'rplidar_node', 'nav2_costmap_2d', 'usb_cam_node_exe', 'lane_perception',
    'stopping_assessment', 'motion_authority', 'practice_mission', 'practice_view',
)

_SIM_ONLY_SELECTIONS = ('crossing', 'marks', 'basic_intersection_allowed', 'basic_bypass_allowed')


@dataclass(frozen=True)
class Prepared:
    """Everything `prepare` validated; no side effects have happened yet."""
    profile: dict
    profile_path: Path
    limits: dict
    trackers: dict
    tracker: str
    camera_info: dict
    camera_file: Path
    actuator_file: Path
    actuator_check: dict
    headless: bool
    arguments: dict


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for block in iter(lambda: stream.read(1 << 16), b''):
            digest.update(block)
    return digest.hexdigest()


def refuse_selections(selections):
    """Refuse the arguments the physical practice does not support, naming why."""
    task = selections['task']
    if tasks.course_marks(task) and not tasks.physical(task):
        raise ValueError(
            f"task:={task} is not available with environment:=physical: Basic Heat on the car "
            'moved to Increment 3 (A6-phys D8; the real track marks stop lines and crosswalks in '
            'white, which perception does not read yet). Run Basic in the simulator, or use '
            'task:=qualification on the car.')
    if not tasks.physical(task):
        raise ValueError(
            f'task:={task} is not available with environment:=physical; the car runs '
            'task:=qualification.')
    if selections['odom_error'] != DEFAULT_ODOM_ERROR:
        raise ValueError(
            f"odom_error:={selections['odom_error']} is simulation-only (it injects error into the "
            'simulator odometry relay); the car has the real wheel-plus-IMU EKF. Drop odom_error.')
    if selections['bypass_tracker'] != DEFAULT_BYPASS_TRACKER:
        raise ValueError(
            f"bypass_tracker:={selections['bypass_tracker']} is for the Basic bypass, which the "
            'physical qualification practice does not run (Basic moved to Increment 3). '
            'Drop bypass_tracker.')
    for name in ('camera', 'lidar'):
        if not selections[name]:
            raise ValueError(
                f'{name}:=false is a simulator fault option; on the car the {name} is part of the '
                'physical profile and the stopping assessment needs both. Drop it.')
    for name in _SIM_ONLY_SELECTIONS:
        if selections.get(name):
            raise ValueError(
                f'{name}:={selections[name]} is a Basic Heat option; the physical practice runs '
                'qualification only. Drop it.')


def physical_tracker(name, trackers):
    """The entry of config/trackers.yaml the car runs for the requested `tracker:=` name."""
    if name not in PHYSICAL_TRACKERS:
        raise ValueError(
            f'practice launch tracker: unknown tracker {name!r}; known {sorted(PHYSICAL_TRACKERS)}')
    entry = PHYSICAL_TRACKERS[name]
    if entry not in trackers:
        raise ValueError(f'trackers.yaml has no entry {entry!r} for the physical car')
    return entry


def run_calibration_check(path, *, max_speed=None, max_steering=None, executable=None):
    """Run the installed `calibration_check` tool (the A2 adapter's own loader) and return its JSON.

    With both caps it also runs `validate_caps`, which the adapter does at start-up. A file the
    loader rejects comes back as {"valid": false, "error": ...}; a tool that cannot run or prints
    no JSON raises ValueError.
    """
    if executable is None:
        try:
            prefix = get_package_prefix('uamc_bringup')
        except PackageNotFoundError:
            raise ValueError('cannot run calibration_check: the uamc_bringup install is not on '
                             'the ament prefix path (source install/setup.bash)') from None
        executable = Path(prefix) / 'lib/uamc_bringup/calibration_check'
    command = [str(executable), str(path)]
    if max_speed is not None and max_steering is not None:
        command += ['--max-speed', repr(float(max_speed)), '--max-steering', repr(float(max_steering))]
    try:
        done = subprocess.run(command, capture_output=True, text=True, timeout=30, check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise ValueError(f'cannot run calibration_check ({executable}): {error}') from error
    lines = done.stdout.strip().splitlines()
    try:
        result = json.loads(lines[-1])
    except (IndexError, ValueError):
        raise ValueError(
            f'calibration_check printed no result (exit {done.returncode}): '
            f'{(done.stderr or done.stdout).strip()}') from None
    return result


def check_actuator_calibration(path, profile, profile_path, limits, check):
    """The checks the adapter makes at start-up, as launch refusals with a way out.

    `check(path, max_speed=None, max_steering=None)` returns calibration_check's JSON. Returns the
    result of the capped check (the facts about the file) when everything holds.
    """
    path = Path(path)
    if not path.is_file():
        raise ValueError(
            f'actuator calibration {path} not found. The car does not drive without a measured '
            'calibration: run actuator_sweep (throttle and steer) and actuator_fit (A6-phys T10), '
            f'and put the result there (profile actuator.calibration_file in {profile_path}).')
    max_speed = profile['actuator']['max_speed_mps']
    max_steering = profile['vehicle']['max_steering_rad']
    plain = check(path)
    if not plain.get('valid'):
        raise ValueError(
            f"actuator calibration {path} is not valid: {plain.get('error', 'unknown error')}")
    problems = []
    lock = min(-plain['min_measured_steering'], plain['max_measured_steering'])
    if lock < max_steering:
        wheelbase = profile['vehicle']['wheelbase_m']
        # The profile's rule (uamc_bringup.steering_limits): the limit comes from the wider lock
        # radius, rounded down, and the minimum radius from the limit, rounded up.
        measured_radius = wheelbase / tan(lock) if lock > 0 else float('inf')
        limit = steering_limit_for_radius(wheelbase, measured_radius) if lock > 0 else 0.0
        radius = radius_for_steering_limit(wheelbase, limit) if limit > 0 else float('inf')
        problems.append(
            f'the measured steering lock is {lock:.3f} rad but vehicle.max_steering_rad is '
            f'{max_steering:.3f} rad: lower vehicle.max_steering_rad and vehicle.min_turn_radius_m '
            f'together in {profile_path}. The profile derives both from the wider lock radius '
            f'(max_steering_rad = atan(wheelbase_m / radius) rounded down, min_turn_radius_m = '
            f'wheelbase_m / tan(max_steering_rad) rounded up). For this calibration the wider lock '
            f'radius is {measured_radius:.3f} m, so set turning_radius_left_m or '
            f'turning_radius_right_m (the wider one) to it, max_steering_rad to {limit:.3f} rad and '
            f'min_turn_radius_m to {radius:.3f} m, and change the rpp_car entry of trackers.yaml '
            '(regulated_linear_scaling_min_radius) to the same radius. Never widen the calibration '
            'by hand')
    if max_speed < plain['min_moving_speed']:
        problems.append(
            f"actuator.max_speed_mps {max_speed:g} m/s is below the calibration's minimum moving "
            f"speed {plain['min_moving_speed']:.3f} m/s: raise actuator.max_speed_mps")
    if max_speed > plain['max_measured_speed']:
        problems.append(
            f"actuator.max_speed_mps {max_speed:g} m/s is above the calibration's largest "
            f"measured speed {plain['max_measured_speed']:.3f} m/s: lower actuator.max_speed_mps")
    capped = check(path, max_speed=max_speed, max_steering=max_steering)
    if not problems and not capped.get('valid'):
        problems.append(capped.get('error', 'the operating caps exceed the measured envelope'))
    if problems:
        raise ValueError(f'actuator calibration {path}: ' + '; '.join(problems))
    cruise = limits['cruise_speed_mps']
    if cruise < plain['min_moving_speed']:
        raise ValueError(
            f'practice cruise_speed_mps {cruise:g} m/s is below the calibration\'s minimum moving '
            f"speed {plain['min_moving_speed']:.3f} m/s ({path}): the adapter commands neutral "
            'for any slower speed, so the car would not move. Raise cruise_speed_mps in '
            'practice_limits.yaml (and actuator.max_speed_mps if needed) or recalibrate.')
    return capped


def prepare(selections, *, profile_path, limits, trackers, find_package=get_package_prefix,
            check=None, headless=False):
    """Validate everything the physical practice needs; creates nothing and starts nothing."""
    check = check or run_calibration_check
    refuse_selections(selections)
    profile = load_path(profile_path)
    validate_limits(limits, profile['actuator']['max_speed_mps'])
    validate_trackers(trackers)
    tracker = physical_tracker(selections['tracker'], trackers)
    if not profile['lidar']['enabled']:
        raise ValueError(
            'the physical profile has lidar.enabled false: the stopping assessment and the '
            'authority need /scan, so the physical practice does not run without the LiDAR')
    for package, hint in (
            ('rplidar_ros', 'Build it from ros2_ws/pi-drivers.repos (bringup README, "Physical sensors '
                            'launch").'),
            ('usb_cam', 'Install it with rosdep (scripts/pi-setup.sh does) or apt install '
                        'ros-jazzy-usb-cam.')):
        try:
            find_package(package)
        except PackageNotFoundError:
            raise ValueError(f'the {package} package is not installed. {hint}') from None
    try:
        camera_info = load_camera_calibration(profile, profile_path)
    except ValueError as error:
        raise ValueError(
            f'camera calibration unusable: {error}. The camera needs its calibration (A6-phys T9: '
            'camera_capture, camera_intrinsics; bringup README, "Camera calibration tools").'
        ) from error
    camera_file = camera_calibration_path(profile, profile_path)
    actuator_file = actuator_calibration_path(profile, profile_path)
    actuator_check = check_actuator_calibration(
        actuator_file, profile, profile_path, limits, check)
    return Prepared(
        profile=profile, profile_path=Path(profile_path), limits=dict(limits),
        trackers=deepcopy(trackers), tracker=tracker, camera_info=camera_info,
        camera_file=camera_file, actuator_file=actuator_file, actuator_check=actuator_check,
        headless=headless,
        arguments={
            **{name: selections[name] for name in ('task', 'tracker')},
            'allow_unobserved_stopping_corridor': selections.get(
                'allow_unobserved_stopping_corridor', False),
        })


def stage(prepared, record_dir):
    """Copy the two calibration files into the evidence directory and describe the copies.

    The children read the copies, so what ran is what the evidence holds. Raises ValueError if a
    file changed since `prepare` read it.
    """
    result = {}
    for name, source, target in (
            ('camera', prepared.camera_file, EVIDENCE_CAMERA),
            ('actuator', prepared.actuator_file, EVIDENCE_ACTUATOR)):
        before = sha256(source)
        copy = Path(record_dir) / target
        shutil.copyfile(source, copy)
        if sha256(copy) != before:
            raise ValueError(f'{source} changed while it was being copied into the evidence')
        result[name] = {'source': str(source), 'path': str(copy), 'sha256': before}
    return result


def practice_parameters(profile, limits, session_id):
    """The parameters the driving nodes share, from the profile and practice_limits.yaml."""
    footprint, vehicle, perception = profile['footprint'], profile['vehicle'], profile['perception']
    return {
        'use_sim_time': False, 'session_id': session_id,
        'wheelbase': vehicle['wheelbase_m'], 'max_steering': vehicle['max_steering_rad'],
        'max_speed': profile['actuator']['max_speed_mps'],
        'rear_axle_height': perception['rear_axle_height'],
        'lane_min_brightness': perception['lane_min_brightness'],
        'paint_center_spacing_m': perception['paint_center_spacing_m'],
        # Read by the lane node once it observes course marks (the car's Basic run, T12).
        'course_mark_paint': perception['course_mark_paint'],
        'footprint_front': footprint['front'], 'footprint_rear': footprint['rear'],
        # The assessment takes one half width; the profile's two sides are 0.1025 m each.
        'footprint_half_width': max(footprint['left'], footprint['right']),
        **limits,
    }


def settings_document(prepared, *, session, backend, domain, revision, staged):
    """session.json for a physical session. Replay, the operator view and the session monitor read
    it; nothing here is read back as a launch argument."""
    profile = prepared.profile
    trackers = {
        'lane': {'selection': prepared.tracker, 'entry': deepcopy(prepared.trackers[prepared.tracker])},
        'bypass': {'selection': DEFAULT_BYPASS_TRACKER,
                   'entry': deepcopy(prepared.trackers[DEFAULT_BYPASS_TRACKER])},
    }
    footprint = profile['footprint']
    return {
        'environment': 'Physical', 'mode': 'Autonomous practice', 'task': TASK,
        'session_id': session, 'backend_session_id': backend, 'revision': revision,
        'ros_domain_id': domain, 'arguments': dict(prepared.arguments),
        'profile': profile, 'profile_revision': profile['profile_revision'],
        'calibration': {
            'profile': {'path': str(prepared.profile_path), 'sha256': sha256(prepared.profile_path)},
            'camera': {**staged['camera'], 'camera_name': prepared.camera_info['camera_name'],
                       'image_size': [prepared.camera_info['width'], prepared.camera_info['height']]},
            'actuator': {**staged['actuator'], 'check': prepared.actuator_check},
        },
        'limits': prepared.limits,
        'parameters': practice_parameters(profile, prepared.limits, session),
        'obstacle': PLACEHOLDER_OBSTACLE, 'camera': True, 'lidar': True,
        'local_costmap': profile['local_costmap'],
        'costmap_footprint': {key: footprint[key] for key in ('front', 'rear', 'left', 'right')},
        'local_costmap_source': profile['profile_revision'],
        'trackers': trackers,
        'odom_error': {'selection': DEFAULT_ODOM_ERROR, 'parameters': {}},
    }


def mission_trackers(settings, record_dir):
    """Mission's tracker parameters from the snapshot; writes the Nav2 host's parameters file."""
    classes = {
        'tracker': settings['trackers']['lane']['entry']['class'],
        'bypass_tracker': settings['trackers']['bypass']['entry']['class'],
    }
    if classes['tracker'] == NAV2_HOST_CLASS:
        tracker_file = Path(record_dir) / 'tracker_lane.yaml'
        # The instance name must be mission's TrackerConfig name for the lane tracker.
        write_parameters_file(
            settings['trackers']['lane']['entry'], 'lane', tracker_file, use_sim_time=False)
        classes['tracker_parameters_file'] = str(tracker_file)
    return classes


def build_nodes(settings, *, settings_path, bag, record_dir, make_node, owner_prefix,
                omit_record_topic='', headless=False):
    """The children of the physical practice by executable (`NODE_ORDER`), from the snapshot
    `settings` (never the arguments).

    The recorder is not here: the launch builds it with its lifecycle handlers.
    """
    profile = settings['profile']
    parameters = settings['parameters']
    camera, localization = profile['camera'], profile['localization']
    session, backend = settings['session_id'], settings['backend_session_id']
    common = {'prefix': owner_prefix, 'output': 'screen'}
    required = [topic for topic in RECORD_TOPICS
                if topic not in OPTIONAL_RECORD_TOPICS and topic != omit_record_topic]
    if omit_record_topic:
        required.append(omit_record_topic)
    nodes = [
        make_node(
            package='uamc_bringup', executable='session_monitor', exec_name='session_monitor',
            parameters=[{
                'use_sim_time': False, 'environment': 'Physical', 'bag_path': str(bag),
                'settings_path': str(settings_path), 'profile': profile['profile_revision'],
                'course': PLACEHOLDER_COURSE, 'task': settings['task'],
                'obstacle': settings['obstacle'], 'revision': settings['revision'],
                'start_x_m': 0.0, 'start_y_m': 0.0, 'start_yaw_rad': 0.0,
                'required_topics': required,
            }], **common),
        make_node(
            package='uamc_bringup', executable='vehicle_link', name=VEHICLE_LINK,
            parameters=[{
                **bridge_parameters(profile, reopen_interval=False),
                'use_sim_time': False, 'session_id': session, 'backend_session_id': backend,
                'calibration_file': settings['calibration']['actuator']['path'],
                'max_speed': parameters['max_speed'], 'max_steering': parameters['max_steering'],
                'status_topic': BACKEND_STATUS_TOPIC,
                'motion_feedback_stale_report_period_ms':
                    profile['motion_feedback']['stale_report_period_ms'],
            }], **common),
        make_node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='static_tf', parameters=[{'robot_description': static_tf_urdf(profile)}],
            **common),
        make_node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            parameters=[ekf_parameters(localization)],
            remappings=[('odometry/filtered', localization['odometry_topic'])], **common),
        make_node(
            package='uamc_bringup', executable='scan_watchdog', name='scan_watchdog',
            parameters=[{'stale_timeout_s': profile['scan_stale_timeout_s']}], **common),
        make_node(
            package='rplidar_ros', executable='rplidar_node', name='rplidar_node',
            parameters=[lidar_parameters(profile)],
            # The driver exits on a startup failure (device busy or not yet enumerated).
            respawn=True, respawn_delay=2.0, **common),
        # The A5 local costmap runs and is recorded; nothing steers from it (A6-phys D3).
        make_node(
            package='nav2_costmap_2d', executable='nav2_costmap_2d', name=NODE_NAME,
            namespace=NAMESPACE, exec_name='local_costmap',
            parameters=[local_costmap_parameters(
                settings['costmap_footprint'], settings['local_costmap'], use_sim_time=False)],
            prefix=f'{owner_prefix} {NO_CORE_DUMP_PREFIX}', output='screen'),
        # usb_cam cannot be respawned usefully: it throws on device loss, and a black or missing
        # frame already reads as "no lane" downstream (research doc, section 1.2).
        make_node(
            package='usb_cam', executable='usb_cam_node_exe', name='usb_cam', namespace='camera',
            parameters=[{
                'video_device': camera['device'], 'image_width': camera['width'],
                'image_height': camera['height'], 'framerate': camera['framerate'],
                'pixel_format': camera['pixel_format'], 'camera_name': camera['camera_name'],
                'frame_id': camera['frame_id'],
                'camera_info_url': 'file://' + settings['calibration']['camera']['path'],
            }], **common),
    ]
    mission = mission_trackers(settings, record_dir)
    for package, executable in (
            ('uamc_perception', 'lane_perception'), ('uamc_perception', 'stopping_assessment'),
            ('uamc_authority', 'motion_authority'), ('uamc_mission', 'practice_mission')):
        extra = {}
        if executable == 'motion_authority':
            # The authority reads the simulator's backend topic by name; here it reads the
            # vehicle's. Both come from the same adapter, so one remap binds it.
            extra['remappings'] = [('/sim/backend', BACKEND_STATUS_TOPIC)]
        node_parameters = parameters
        if executable == 'lane_perception':
            node_parameters = {**node_parameters, 'reliable_camera_images': True}
        if executable in ('motion_authority', 'stopping_assessment'):
            node_parameters = {
                **node_parameters,
                'allow_unobserved_stopping_corridor': settings['arguments'].get(
                    'allow_unobserved_stopping_corridor', False),
            }
        if executable == 'motion_authority':
            # Match the 20 Hz drive cadence verified on the ESP32 during T8/T10.
            node_parameters = {**node_parameters, 'control_period_ms': 50}
        parameter_sources = [node_parameters]
        if executable == 'practice_mission':
            parameter_sources = [{
                **parameters, 'required_diagnostics': list(REQUIRED_DIAGNOSTICS),
            }, mission]
        nodes.append(make_node(
            package=package, executable=executable, exec_name=executable,
            parameters=parameter_sources, **common, **extra))
    if not headless:
        nodes.append(make_node(
            package='uamc_operator', executable='practice_view', exec_name='practice_view',
            parameters=[{'use_sim_time': False, 'settings_path': str(settings_path)}], **common))
    return dict(zip(NODE_ORDER if not headless else NODE_ORDER[:-1], nodes))

