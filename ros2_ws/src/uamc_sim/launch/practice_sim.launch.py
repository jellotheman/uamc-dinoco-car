"""Default headless Gazebo scene, vehicle, and one-way ROS bridges."""
import fcntl
import json
import os
import shlex
from pathlib import Path
from tempfile import TemporaryDirectory, gettempdir

import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess
from launch.actions import OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from uamc_sim import backdrop, equirect2dds, sim_assets, truth_config
from uamc_sim.course_route import route_parameters
from uamc_sim.course_world import is_course_scene, load_course_scene, write_course_world
from uamc_sim.domain import live_domain
from uamc_task import tasks


def _shutdown_if_exited(action, name):
    return RegisterEventHandler(OnProcessExit(
        target_action=action,
        on_exit=[EmitEvent(event=Shutdown(reason=f'{name} exited'))],
    ))


def _shutdown_if_spawn_failed(event, _context):
    if event.returncode != 0:
        return [EmitEvent(event=Shutdown(reason='Gazebo vehicle spawn failed'))]
    return []


def _start(context):
    share = get_package_share_path('uamc_sim')
    settings_path = LaunchConfiguration('_practice_session_settings', default='').perform(context)
    settings = json.loads(Path(settings_path).read_text()) if settings_path else None
    obstacle = settings['obstacle'] if settings is not None else LaunchConfiguration('obstacle').perform(context)
    if obstacle == 'blocked' and not (
        settings and tasks.course_marks(settings.get('task', '')) and
        settings.get('obstacle') == obstacle and 'basic' in settings['scene']
    ):
        raise ValueError('blocked obstacle requires the selected Basic practice session snapshot')
    camera = settings['camera'] if settings is not None else LaunchConfiguration('camera').perform(context) == 'true'
    lidar = settings['lidar'] if settings is not None else LaunchConfiguration('lidar').perform(context) == 'true'

    domain = live_domain(context.environment, '0')
    lock = Path(gettempdir(), f'uamc-practice-{os.getuid()}-{domain}.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise RuntimeError(f'A UAMC practice simulator is active in ROS domain {domain}')

    temporary = TemporaryDirectory(prefix='uamc-practice-')
    work = Path(temporary.name)

    def cleanup(_context):
        temporary.cleanup()
        # Release the lock only once launch exits, after subprocess teardown.
        return []

    # Which course the world is drawn from. A combined session names it in the snapshot it passes
    # (like its scene, profile and obstacle: the snapshot wins over an inherited argument, since the
    # include shares the parent's): an Intermediate course session names it, a Basic session has the
    # Basic scene, anything else the Qualification scene. The standalone simulator takes `course:=`.
    if settings is not None:
        scene = settings['scene']
        course = scene.get('course', {}).get('name', '') or ('basic' if 'basic' in scene else 'qualification')
    else:
        course = LaunchConfiguration('course').perform(context) or 'qualification'
    manifest, snapshot, data = load_course_scene(
        course, share, get_package_share_path('uamc_course'),
        Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'),
        task_id=settings.get('task') if settings else None,
        signal_case=settings.get('signal_case', 'normal') if settings else 'normal',
        roundabout_case=settings.get('roundabout_case', 'normal') if settings else 'normal',
        parking_case=settings.get('parking_case', 'normal') if settings else 'normal',
        intermediate_case=settings.get('intermediate_case', 'normal') if settings else 'normal')
    # Only the Intermediate course is a course scene (truth observer, light scheduler, course
    # topics); Qualification and Basic are practice courses drawn from the same writer without them.
    course_scene = is_course_scene(manifest)

    if settings is not None:
        profile = work / 'profile.yaml'
        profile.write_text(yaml.safe_dump(settings['profile']))
    else:
        profile = (share / 'config/profile.yaml').resolve()
    world = work / 'practice.sdf'
    if course_scene:
        (work / 'course_snapshot.json').write_text(json.dumps(snapshot))
        (work / 'scene_manifest.json').write_text(json.dumps(manifest))
        # Opt-in looks (T8d): a textured ground and a sky picture. Both default to the plain scene.
        cache = sim_assets.Cache()
        ground = backdrop.prepare_ground(LaunchConfiguration('ground').perform(context), cache, work / 'ground')
        sky_id = LaunchConfiguration('sky').perform(context)
        if sky_id:
            panorama = work / 'sky.dds'
            equirect2dds.convert(cache.ensure_hdri(sky_id), panorama)
            sky_media = backdrop.make_sky_media(work / 'sky_media', panorama)
        index = write_course_world(share / 'worlds/practice_base.sdf', world, snapshot, manifest,
                                   share / 'textures', ground=ground, sky=bool(sky_id),
                                   ground_dir=work / 'ground')
    else:
        if LaunchConfiguration('ground').perform(context) != backdrop.DEFAULT_GROUND or \
                LaunchConfiguration('sky').perform(context):
            raise ValueError('ground:= and sky:= apply to course scenes only (course:=intermediate)')
        # The session's choices for this run: the obstacle, the crossing and the marks.
        variant = {'obstacle': obstacle}
        if settings is not None and 'basic' in settings['scene']:
            variant.update(crossing=settings['scene']['basic']['crossing'],
                           style=f"basic_{settings['scene']['basic']['marks']}")
        index = write_course_world(share / 'worlds/practice_base.sdf', world, snapshot, manifest,
                                   share / 'textures', variant=variant)
    (work / 'course_world_index.json').write_text(json.dumps(index, indent=1))
    scene = {'world': manifest['world'], 'spawn': {key: index['spawn'][key] for key in ('x', 'y', 'z', 'yaw')}}

    robot_description = xacro.process_file(
        str(share / 'urdf/vehicle.urdf.xacro'),
        mappings={'profile_file': str(profile)},
    ).toxml()
    pose = scene['spawn']
    partition = context.environment.get('GZ_PARTITION', f'uamc_practice_{domain}')
    gazebo_env = {'GZ_PARTITION': partition}
    if course_scene and LaunchConfiguration('sky').perform(context):
        gazebo_env[backdrop.RESOURCE_ENV] = str(sky_media)
    owner = Path(get_package_prefix('uamc_sim'), 'lib/uamc_sim/owned_process')
    own_child = [str(owner), str(os.getpid())]
    owner_prefix = shlex.join(own_child)
    gz_args = [*own_child, 'gz', 'sim', '-r', '-s']
    if LaunchConfiguration('headless_rendering').perform(context) == 'true':
        gz_args.append('--headless-rendering')
    gazebo = ExecuteProcess(cmd=[*gz_args, str(world)], name='practice_gazebo',
                            additional_env=gazebo_env, output='screen')
    spawn = Node(package='ros_gz_sim', executable='create', name='spawn_practice_vehicle', prefix=owner_prefix,
                 arguments=['-world', scene['world'], '-name', 'uamc',
                            '-topic', 'robot_description', '-x', str(pose['x']),
                            '-y', str(pose['y']), '-z', str(pose['z']),
                            '-Y', str(pose['yaw'])],
                 additional_env=gazebo_env, output='screen')
    state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='practice_robot_state_publisher', prefix=owner_prefix,
                 parameters=[{'robot_description': ParameterValue(robot_description, value_type=str),
                              'use_sim_time': True}], output='screen')

    hidden_topics = set()
    if not camera:
        hidden_topics.update(('/camera/image_raw', '/camera/camera_info'))
    if not lidar:
        hidden_topics.add('/scan')
    binding = yaml.safe_load((share / 'config/sensors.yaml').read_text())
    sensor_config = work / 'sensors.yaml'
    sensor_config.write_text(yaml.safe_dump(
        [entry for entry in binding if entry['ros_topic_name'] not in hidden_topics]))
    sensors = Node(package='ros_gz_bridge', executable='parameter_bridge',
                   name='practice_sensor_bridge', prefix=owner_prefix,
                   parameters=[{'config_file': str(sensor_config)}],
                   additional_env=gazebo_env, output='screen')
    command = Node(package='ros_gz_bridge', executable='parameter_bridge',
                   name='practice_command_bridge', prefix=owner_prefix,
                   parameters=[{'config_file': str(share / 'config/command.yaml')}],
                   additional_env=gazebo_env, output='screen')
    lights = []
    observer = None
    scoring_truth = None
    if course_scene:
        if settings is not None and not settings['truth_observer']['enabled']:
            session_file = Path(settings_path)
            scoring_truth = Node(
                package='uamc_sim', executable='route_truth', name='route_truth',
                prefix=owner_prefix, output='screen',
                parameters=[{'use_sim_time': True, 'session_file': str(session_file),
                             **route_parameters(manifest)}],
                additional_env=gazebo_env)
            lights.append(scoring_truth)
        else:
            # Sim-only: the truth observer (D11) reads this simulation's own session file and refuses to
            # start unless it says "Simulation". The combined session records the observer's parameters
            # in its session.json; the standalone simulator writes a small session file of its own.
            if settings is not None:
                observer_parameters = settings['truth_observer']['parameters']
                session_file = Path(settings_path)
            else:
                observer_parameters = truth_config.from_arguments({
                    name: LaunchConfiguration(name).perform(context) for name in truth_config.ARGUMENTS})
                session_file = work / 'simulator_session.json'
                session_file.write_text(json.dumps({
                    'environment': 'Simulation', 'mode': 'Standalone simulator component',
                    'scene': manifest['scene_revision'], 'gz_partition': partition,
                    'truth_observer': truth_config.session_record(observer_parameters),
                }, indent=2) + '\n')
            # The camera observation node (T8b) publishes /perception/signs and /perception/signals; the
            # truth observer's copies then go to the reference topics.
            camera_observes = (settings.get('observation', {}).get('enabled', False) if settings is not None
                               else LaunchConfiguration('camera_observations').perform(context) == 'true')
            reference = truth_config.TRUTH_REFERENCE_PARAMETERS if camera_observes else {}
            # The lane node's camera landmarks (T7) and the truth observer's never share a topic.
            camera_landmarks = (settings.get('camera_landmarks', False) if settings is not None
                                else LaunchConfiguration('camera_landmarks').perform(context) == 'true')
            reference = {**reference, **truth_config.truth_landmark_parameters(camera_landmarks)}
            observer = Node(
                package='uamc_sim', executable='truth_observer', name='truth_observer',
                prefix=owner_prefix, output='screen',
                parameters=[{
                    **observer_parameters, **reference, 'use_sim_time': True, 'session_file': str(session_file),
                    **route_parameters(manifest),
                    'world_index': str(work / 'course_world_index.json'),
                    'profile_file': str(profile)}],
                additional_env=gazebo_env)
            lights.append(observer)
        # Sim-only: switches the lamps on the schedule and publishes /sim/signal_truth. The dataset
        # generator (T8c) sets the lamps itself (`light_scheduler:=false`) so each state is shown
        # equally often and its label is the state it applied.
        if LaunchConfiguration('light_scheduler').perform(context) == 'true':
            lights.append(Node(
                package='uamc_sim', executable='light_scheduler',
                name='sim_light_scheduler', prefix=owner_prefix,
                parameters=[{'session_file': str(session_file),
                             'snapshot_json': str(work / 'course_snapshot.json'),
                             'scene_manifest': str(work / 'scene_manifest.json'),
                             'use_sim_time': True}],
                additional_env=gazebo_env, output='screen'))
    # Capture the lock for lifetime of launch. Closing the descriptor releases
    # it after all launched processes have finished.
    def on_shutdown(_event, _context):
        lock.fileno()
        return [OpaqueFunction(function=cleanup)]

    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', domain),
        *([_shutdown_if_exited(observer, 'Truth observer')] if observer is not None else []),
        *([_shutdown_if_exited(scoring_truth, 'Route scoring truth')] if scoring_truth is not None else []),
        _shutdown_if_exited(gazebo, 'Gazebo'),
        _shutdown_if_exited(command, 'Gazebo command bridge'),
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                          on_exit=_shutdown_if_spawn_failed)),
        RegisterEventHandler(OnShutdown(on_shutdown=on_shutdown)),
        gazebo, sensors, command, state, spawn, *lights,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('course', default_value='', choices=['', 'intermediate'],
                              description='Sim-only course scene drawn from the course snapshot; '
                                          'empty keeps the Qualification scene.'),
        DeclareLaunchArgument('obstacle', default_value='in_path',
                              choices=['in_path', 'adjacent', 'blocked', 'absent']),
        *[DeclareLaunchArgument(name, default_value='', description=(
            f'Course scenes: truth observer {parameter} (blank keeps the default '
            f'{truth_config.DEFAULTS[parameter]})')) for name, parameter in truth_config.ARGUMENTS.items()],
        DeclareLaunchArgument('camera_landmarks', default_value='false', choices=['true', 'false'],
                              description='Set when the lane node publishes camera landmark events: the '
                                          "truth observer's move to /sim/truth_landmarks"),
        DeclareLaunchArgument('camera_observations', default_value='false', choices=['true', 'false'],
                              description='Course scenes: the camera observation node publishes '
                                          '/perception/signs and /perception/signals (T8b), so the '
                                          'truth observer publishes its copies on /sim/truth_signs and '
                                          '/sim/truth_signals instead. Off by default'),
        DeclareLaunchArgument('light_scheduler', default_value='true', choices=['true', 'false'],
                              description='Course scenes: run the light scheduler (the default). '
                                          'The dataset generator (T8c) turns it off and sets the '
                                          'lamps itself.'),
        DeclareLaunchArgument('ground', default_value=backdrop.DEFAULT_GROUND, choices=list(backdrop.GROUND_NAMES),
                              description='Course scenes: the ground look. default is the flat dark plane '
                                          '(unchanged); asphalt and slate are tiled CC0 PBR textures fetched '
                                          'into ~/.cache/uamc (T8d).'),
        DeclareLaunchArgument('sky', default_value='', description=(
            'Course scenes: a Poly Haven HDRI id (CC0, fetched into ~/.cache/uamc, e.g. '
            f'{sim_assets.SKIES[0]}) drawn as the sky behind the scene; empty keeps the flat background '
            '(T8d). Background only: it does not light the scene.')),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('headless_rendering', default_value='true',
                              choices=['true', 'false']),
        OpaqueFunction(function=_start),
    ])
