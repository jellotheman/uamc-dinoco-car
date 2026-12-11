"""SIMULATION ONLY: the course matcher's sim check (Increment 3, T5).

Started beside the standalone simulator (`practice_sim.launch.py course:=intermediate`, which
brings the truth observer and the light scheduler), it adds what the course session lacks, which
is a car that drives the route: the odometry relay (with the injected error of `odom_error`), the
course matcher, and `sim_route_driver`, which steers the car along the connected route through
the tracker seam from the simulator's true pose. It has no mission, motion authority or recorder;
`uamc_bringup/test/localize_smoke.py` records and scores the run. It does not drive on the car:
the car's route driving comes with T9 onward.

    ros2 launch uamc_bringup localize_sim.launch.py session_file:=/path/session.json odom_error:=car_like

`declared_start:=start_junction` declares a start the car was not placed at (the wrong-start check).
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from uamc_bringup.effective_session import ODOM_ERROR_PRESETS
from uamc_bringup.tracker_params import load_trackers, write_parameters_file
from uamc_sim.course_route import route_parameters
from uamc_sim.course_world import load_manifest


def assemble(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    odom_error = value('odom_error')
    if odom_error not in ODOM_ERROR_PRESETS:
        raise ValueError(f'odom_error: expected one of {sorted(ODOM_ERROR_PRESETS)}')
    session_file = value('session_file')
    if not session_file:
        raise ValueError('session_file is required: the route driver refuses to start without a '
                         'Simulation session file')
    share = get_package_share_path('uamc_sim')
    manifest = load_manifest(value('course'), share)
    # One route setup for the matcher and the driver: the same files, route and reference path.
    route = route_parameters(manifest)
    # The driver's steering geometry is the simulator vehicle's: the node has no default for it.
    profile = yaml.safe_load((share / 'config/profile.yaml').read_text())
    declared = value('declared_start') or manifest['start']
    # The tracker is an entry of config/trackers.yaml, as in the practice launch (the route
    # driver's instance is named `route`).
    entry = load_trackers(get_package_share_path('uamc_bringup') / 'config/trackers.yaml')[value('tracker')]
    driver = {'tracker_class': entry['class'], 'wheelbase': profile['wheelbase'],
              'max_steering': profile['max_steering']}
    if 'host' in entry:
        tracker_file = Path(session_file).with_name('tracker_route.yaml')
        write_parameters_file(entry, 'route', tracker_file, use_sim_time=True)
        driver['tracker_parameters_file'] = str(tracker_file)
    return [
        Node(package='uamc_bringup', executable='sim_odom_relay', name='sim_odom_relay',
             output='screen', parameters=[{'use_sim_time': True, **ODOM_ERROR_PRESETS[odom_error]}]),
        Node(package='uamc_localization', executable='course_matcher', name='course_matcher',
             output='screen',
             parameters=[{'use_sim_time': True, **route, 'start_id': declared,
                          # No authority in this check: the run starts at the first odometry.
                          'start_on_arm': False}]),
        Node(package='uamc_mission', executable='sim_route_driver', name='sim_route_driver',
             output='screen',
             parameters=[{'use_sim_time': True, **route, 'session_file': session_file, **driver}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('course', default_value='intermediate',
                              description='The course scene (config/course_<name>.json) the '
                                          'simulator was started with'),
        DeclareLaunchArgument('session_file', default_value='',
                              description='A session file whose environment is Simulation (guard '
                                          'of the sim-only route driver)'),
        DeclareLaunchArgument('odom_error', default_value='car_like',
                              description='Sim-only odometry error in sim_odom_relay: none or car_like'),
        DeclareLaunchArgument('tracker', default_value='rpp',
                              description='Tracker of the route driver: an entry of config/trackers.yaml'),
        DeclareLaunchArgument('declared_start', default_value='',
                              description="Overlay start the matcher is told (blank: the scene's "
                                          'start; another one is the wrong-start check)'),
        OpaqueFunction(function=assemble),
    ])
