"""Exercise the practice and replay configuration without starting ROS processes."""

from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import ExecuteProcess, IncludeLaunchDescription
import pytest
import yaml

from uamc_bringup.effective_session import load, validate_route_rules
from uamc_bringup.local_costmap import local_costmap_parameters
from uamc_bringup.physical_profile import load_path as load_physical_profile
from uamc_bringup.tracker_params import load_trackers, parameters_file_content, parse_trackers
from uamc_sim.practice_scene import derive_scene, practice_scene
from uamc_sim import course_world


BRINGUP = Path(__file__).resolve().parents[1]
SIM = BRINGUP.parent / 'uamc_sim'


def load_launch(package, name):
    spec = importlib.util.spec_from_file_location(
        name, package / 'launch' / f'{name}.launch.py',
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def practice(tmp_path, monkeypatch):
    launch = load_launch(BRINGUP, 'practice')
    shares = {}
    for package in (BRINGUP, SIM):
        share = tmp_path / package.name
        shutil.copytree(package / 'config', share / 'config')
        shares[package.name] = str(share)
    shutil.copytree(SIM / 'worlds', tmp_path / 'uamc_sim/worlds')
    shutil.copytree(SIM / 'textures', tmp_path / 'uamc_sim/textures')
    monkeypatch.setattr(launch, 'get_package_share_directory', shares.__getitem__)
    monkeypatch.setattr(launch, 'get_package_prefix', shares.__getitem__)
    monkeypatch.setattr(Path, 'home', lambda: tmp_path)
    monkeypatch.setenv('ROS_DOMAIN_ID', '78')
    context = LaunchContext()
    context.launch_configurations.update(
        obstacle='in_path', camera='true', lidar='true', headless='true',
        record_root=str(tmp_path / 'recordings'), omit_record_topic='',
    )
    return launch, context, tmp_path


@pytest.fixture
def simulator(tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix, get_package_share_path
    launch = load_launch(SIM, 'practice_sim')
    # Only the simulator package comes from the source tree. Every scene is drawn from a course
    # (Qualification and Basic too, T8f-d), so the course data and exporter are the built ones.
    monkeypatch.setattr(launch, 'get_package_share_path',
                        lambda name: SIM if name == 'uamc_sim' else get_package_share_path(name))
    monkeypatch.setattr(launch, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else str(tmp_path)))
    monkeypatch.setattr(launch, 'gettempdir', lambda: str(tmp_path))
    monkeypatch.setattr(launch, 'TemporaryDirectory',
                        lambda **kwargs: TemporaryDirectory(dir=tmp_path, **kwargs))
    monkeypatch.setenv('ROS_DOMAIN_ID', '42')
    return launch, LaunchContext()


def simulator_artifacts(launch, context):
    # Only evaluate the launch description to produce actions and their inputs.
    with (
        patch.object(launch, 'Node', wraps=launch.Node) as nodes,
        patch.object(launch, 'ExecuteProcess', wraps=ExecuteProcess) as processes,
    ):
        children = [action.execute(context) for action in launch.generate_launch_description().entities]
        assert children[-1]
        gazebo, = processes.call_args_list
        world = ET.parse(gazebo.kwargs['cmd'][-1]).find('world')
        by_name = {node.kwargs['name']: node.kwargs for node in nodes.call_args_list}
        bridge = by_name['practice_sensor_bridge']['parameters'][0]['config_file']
        sensors = yaml.safe_load(Path(bridge).read_text())
    return world, by_name, {entry['ros_topic_name'] for entry in sensors}


@pytest.fixture
def replay(tmp_path):
    launch = load_launch(BRINGUP, 'replay')
    context = LaunchContext()
    context.launch_configurations.update(
        record=str(tmp_path), recompute_lane='false', start_offset='0.0', headless='true',
    )
    (tmp_path / 'session.json').write_text(json.dumps({'ros_domain_id': '78'}))
    (tmp_path / 'bag').mkdir()
    # Only the presence gate is real; the test always replaces the bag reader.
    (tmp_path / 'bag/metadata.yaml').touch()
    return launch, context, tmp_path


@pytest.fixture
def inputs():
    return {
        'profile': yaml.safe_load((SIM / 'config/profile.yaml').read_text()),
        'scene': practice_scene('qualification', SIM),
        'limits': yaml.safe_load((BRINGUP / 'config/practice_limits.yaml').read_text()),
        'trackers': load_trackers(BRINGUP / 'config/trackers.yaml'),
        'overrides': {'obstacle': 'in_path', 'camera': True, 'lidar': True},
    }


LANE_STEERING_SNAPSHOT = {
    'lane': {'selection': 'lane_steering', 'entry': {'class': 'uamc_tracking/PurePursuitTracker'}},
    'bypass': {'selection': 'lane_steering', 'entry': {'class': 'uamc_tracking/PurePursuitTracker'}},
}


def test_practice_rejects_reserved_replay_domain_before_creating_a_session(practice, monkeypatch):
    launch, context, directory = practice
    context.environment['ROS_DOMAIN_ID'] = '97'
    with pytest.raises(RuntimeError, match='97.*reserved'):
        launch.assemble(context)
    assert not (directory / 'recordings').exists()
    assert not (directory / '.cache').exists()


@pytest.mark.parametrize('domain', ['097', '+97', ' 97', '-1', '233', 'invalid'])
def test_live_launches_reject_reserved_or_invalid_domains(practice, simulator, domain):
    bringup, context, directory = practice
    context.environment['ROS_DOMAIN_ID'] = domain
    with pytest.raises((ValueError, RuntimeError)):
        bringup.assemble(context)
    assert not (directory / 'recordings').exists()
    sim, sim_context = simulator
    sim_context.launch_configurations.update(obstacle='in_path', camera='true', lidar='true')
    sim_context.environment['ROS_DOMAIN_ID'] = domain
    with pytest.raises((ValueError, RuntimeError)):
        sim._start(sim_context)


@pytest.mark.parametrize(('source', 'edit', 'diagnostic'), [
    ('uamc_bringup/config/practice_limits.yaml', 'lookahed_m: 0.60', r'unknown.*lookahed_m'),
    ('uamc_sim/config/profile.yaml', 'max_speed: 0.10', r'cruise_speed_mps.*max_speed'),
    ('uamc_sim/config/profile.yaml', 'camera_width: 2147483648', r'camera_width.*2147483647'),
    ('uamc_sim/config/profile.yaml', 'camera_height: 2147483648', r'camera_height.*2147483647'),
    ('uamc_sim/config/profile.yaml', 'laser_samples: 4294967296', r'laser_samples.*4294967295'),
    ('uamc_sim/config/profile.yaml', 'camera_horizontal_fov: 0.05', r'camera_horizontal_fov.*0.1'),
    ('uamc_sim/config/profile.yaml', 'camera_horizontal_fov: 6.3', r'camera_horizontal_fov.*6.283186'),
])
def test_invalid_config_is_rejected_before_launch_side_effects(practice, source, edit, diagnostic):
    launch, context, directory = practice
    # Replace existing keys where present so any rejection is for the effective value.
    config = directory / source
    key = edit.split(':')[0]
    lines = [line for line in config.read_text().splitlines() if not line.startswith(f'{key}:')]
    config.write_text('\n'.join([*lines, edit]) + '\n')

    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        with pytest.raises(ValueError, match=diagnostic):
            launch.assemble(context)

    nodes.assert_not_called()
    assert not (directory / 'recordings').exists()
    assert not (directory / '.cache').exists()


def test_scene_world_must_match_the_simulator_before_recording(practice):
    launch, context, directory = practice
    path = directory / 'uamc_sim/config/course_qualification.json'
    manifest = json.loads(path.read_text())
    manifest['world'] = 'pratice'
    path.write_text(json.dumps(manifest))

    with pytest.raises(ValueError, match=r'course_qualification.json.world.*pratice.*practice_base.sdf.*practice'):
        launch.assemble(context)

    assert not (directory / 'recordings').exists()


def test_clock_bridge_must_match_the_simulator_before_recording(practice):
    launch, context, directory = practice
    path = directory / 'uamc_sim/config/sensors.yaml'
    path.write_text(path.read_text().replace('/world/practice/clock', '/world/pratice/clock'))

    with pytest.raises(ValueError, match=r'sensors.yaml.*clock.*practice_base.sdf.*practice'):
        launch.assemble(context)

    assert not (directory / 'recordings').exists()


def test_nominal_returns_compatible_flat_parameters(inputs):
    effective = load(**inputs)
    parameters = effective.parameters(session_id='selected-run')
    assert parameters == {
        **{key: value for key, value in inputs['profile'].items() if key != 'profile_revision'},
        **inputs['limits'],
        'paint_center_spacing_m': 0.37, 'use_sim_time': True, 'session_id': 'selected-run',
    }


def test_practice_passes_resolved_values_and_keeps_recorded_fields(practice, inputs):
    launch, context, directory = practice
    physical = load_physical_profile(BRINGUP / 'config/physical_vehicle.yaml')
    inputs['profile']['max_speed'] = 0.21
    inputs['limits'].update(cruise_speed_mps=0.13, lookahead_m=0.72)
    # The lane's width is the course manifest's: the session's scene follows it.
    manifest_path = directory / 'uamc_sim/config/course_qualification.json'
    manifest = json.loads(manifest_path.read_text())
    manifest['lane_paint']['clear_lane_width_m'] = 0.36
    manifest_path.write_text(json.dumps(manifest))
    inputs['scene'] = practice_scene('qualification', directory / 'uamc_sim')
    assert inputs['scene']['clear_lane_width_m'] == 0.36
    (directory / 'uamc_sim/config/profile.yaml').write_text(yaml.safe_dump(inputs['profile']))
    (directory / 'uamc_bringup/config/practice_limits.yaml').write_text(yaml.safe_dump(inputs['limits']))
    context.launch_configurations.update(obstacle='absent', camera='false', lidar='false')
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        actions = launch.assemble(context)

    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    expected = {
        'environment': 'Simulation', 'mode': 'Autonomous practice',
        'task': 'obstacle_stop', 'ros_domain_id': '78',
        'profile': inputs['profile'], 'scene': inputs['scene'], 'limits': inputs['limits'],
        'obstacle': 'absent', 'camera': False, 'lidar': False,
        'session_id': settings['session_id'], 'backend_session_id': settings['backend_session_id'],
        'gz_partition': 'uamc-' + settings['session_id'], 'revision': launch.source_revision(),
        'local_costmap': physical['local_costmap'], 'local_costmap_source': physical['profile_revision'],
        'costmap_footprint': {
            'front': inputs['profile']['footprint_front'], 'rear': inputs['profile']['footprint_rear'],
            'left': inputs['profile']['footprint_half_width'],
            'right': inputs['profile']['footprint_half_width'],
        },
        'trackers': LANE_STEERING_SNAPSHOT,
        'odom_error': {'selection': 'none', 'parameters': {}},
        'course_view': 'course_view.json',
    }
    assert settings == expected
    # No LiDAR, so no costmap; the odometry relay stays.
    assert 'nav2_costmap_2d' not in {node.kwargs['package'] for node in nodes.call_args_list}
    assert 'sim_odom_relay' in {node.kwargs['executable'] for node in nodes.call_args_list}
    assert settings['scene']['obstacles']['absent'] is None
    parameters = {node.kwargs['executable']: node.kwargs['parameters'][0] for node in nodes.call_args_list}
    for name in ('lane_perception', 'stopping_assessment', 'motion_authority', 'practice_mission'):
        assert parameters[name]['max_speed'] == 0.21
        assert parameters[name]['cruise_speed_mps'] == 0.13
        assert parameters[name]['lookahead_m'] == 0.72
        assert parameters[name]['paint_center_spacing_m'] == 0.38
        assert parameters[name]['session_id'] == settings['session_id']
    assert parameters['sim_adapter'] == {
        **parameters['practice_mission'], 'backend_session_id': settings['backend_session_id'],
    }
    assert parameters['session_monitor']['settings_path'] == str(settings_path)
    simulation, = (action for action in actions if isinstance(action, IncludeLaunchDescription))
    assert dict(simulation.launch_arguments)['_practice_session_settings'] == str(settings_path)


@pytest.mark.parametrize(('task', 'name', 'edges'), [('obstacle_stop', 'qualification', 40), ('basic_heat', 'basic', 1)])
def test_a_practice_session_writes_its_course_view_for_the_operator(practice, task, name, edges):
    launch, context, directory = practice
    context.launch_configurations.update(task=task, obstacle='in_path')
    launch.assemble(context)
    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    assert settings['course_view'] == 'course_view.json'
    view = json.loads((settings_path.parent / 'course_view.json').read_text())
    assert view['schema'] == 'uamc.course_view/1' and view['scene_manifest']['scene_revision'] == settings['scene']['scene_revision']
    assert len(view['snapshot']['edges']) == edges
    # A practice course is not a course session: the scene has no `course` entry.
    assert 'course' not in settings['scene']


def test_practice_runs_the_sim_odometry_relay_and_the_shared_costmap_from_the_snapshot(practice):
    launch, context, directory = practice
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    settings, = (json.loads(path.read_text()) for path in (directory / 'recordings').glob('*/session.json'))
    by_package = {call.kwargs['package'] + '/' + call.kwargs['executable']: call.kwargs
                  for call in nodes.call_args_list}
    relay = by_package['uamc_bringup/sim_odom_relay']
    assert relay['parameters'] == [{'use_sim_time': True}]
    costmap = by_package['nav2_costmap_2d/nav2_costmap_2d']
    assert (costmap['name'], costmap['namespace']) == ('local_costmap', '/local_costmap')
    expected = local_costmap_parameters(
        settings['costmap_footprint'], settings['local_costmap'], use_sim_time=True)
    assert costmap['parameters'] == [expected]
    assert expected['use_sim_time'] is True
    # The sim footprint is the sim profile's, and the tunables are the car's.
    assert settings['costmap_footprint']['front'] == settings['profile']['footprint_front']
    assert settings['local_costmap'] == load_physical_profile(
        BRINGUP / 'config/physical_vehicle.yaml')['local_costmap']
    # The costmap's own topics are not recorded; the odometry is, but the session monitor does
    # not require it.
    assert not any('costmap' in topic for topic in launch.RECORD_TOPICS)
    assert '/odometry/filtered' in launch.RECORD_TOPICS
    assert '/odometry/filtered' in launch.OPTIONAL_RECORD_TOPICS
    required = by_package['uamc_bringup/session_monitor']['parameters'][0]['required_topics']
    assert set(required) == set(launch.RECORD_TOPICS) - set(launch.OPTIONAL_RECORD_TOPICS)


@pytest.mark.parametrize(('task', 'variant'), [
    ('obstacle_stop', 'in_path'), ('obstacle_stop', 'adjacent'), ('basic_heat', 'blocked'),
])
def test_combined_simulator_artifacts_agree_with_the_recorded_session(practice, simulator, task, variant):
    bringup, context, directory = practice
    config = directory / 'uamc_sim/config'
    profile = yaml.safe_load((config / 'profile.yaml').read_text())
    profile.update(max_speed=0.21, max_steering=0.41)
    (config / 'profile.yaml').write_text(yaml.safe_dump(profile))
    context.launch_configurations.update(task=task, obstacle=variant, camera='false', lidar='true')
    simulation, = (action for action in bringup.assemble(context)
                   if isinstance(action, IncludeLaunchDescription))
    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())

    launch, sim_context = simulator
    sim_context.launch_configurations.update(dict(simulation.launch_arguments))
    sim_context.launch_configurations.update(obstacle='absent', camera='true', lidar='false')
    original_settings = settings_path.read_text()
    world, nodes, sensors = simulator_artifacts(launch, sim_context)
    assert settings_path.read_text() == original_settings

    assert settings['obstacle'] == variant
    obstacle = settings['scene']['obstacles'][variant]
    model = world.find(f"model[@name='{obstacle['name']}']")
    assert [float(value) for value in model.findtext('pose').split()[:2]] == pytest.approx(obstacle['pose'][:2])
    # The session's start is the practice course's overlay start: the scene derives it from the snapshot.
    assert settings['scene']['spawn']['x'] == 0.0
    spawn = nodes['spawn_practice_vehicle']['arguments']
    assert float(spawn[spawn.index('-x') + 1]) == settings['scene']['spawn']['x']
    robot = nodes['practice_robot_state_publisher']['parameters'][0]['robot_description']
    root = ET.fromstring(robot.evaluate(sim_context))
    assert float(root.findtext('.//max_velocity')) == settings['profile']['max_speed'] == 0.21
    assert float(root.findtext('.//steering_limit')) == settings['profile']['max_steering'] == 0.41
    assert settings['camera'] is False and settings['lidar'] is True
    assert sensors.isdisjoint({'/camera/image_raw', '/camera/camera_info'})
    assert {'/clock', '/scan'} <= sensors


def test_standalone_simulator_applies_obstacle_and_sensor_arguments(simulator):
    launch, context = simulator
    context.launch_configurations.update(obstacle='absent', camera='true', lidar='false')
    world, _, sensors = simulator_artifacts(launch, context)

    assert world.find("model[@name='practice_obstacle']") is None
    assert {'/clock', '/camera/image_raw', '/camera/camera_info'} <= sensors
    assert sensors.isdisjoint({'/scan', '/sim/cmd_vel'})


def test_course_scene_is_drawn_from_the_snapshot_and_starts_the_light_scheduler(
        simulator, tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix, get_package_share_path
    launch, context = simulator
    # Only the simulator package comes from the source tree; the course data and exporter are the built ones.
    monkeypatch.setattr(launch, 'get_package_share_path',
                        lambda name: SIM if name == 'uamc_sim' else get_package_share_path(name))
    monkeypatch.setattr(launch, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else str(tmp_path)))
    context.launch_configurations.update(course='intermediate')
    # Keep the launch's work directory alive so its generated files can be read afterwards.
    kept = []
    monkeypatch.setattr(launch, 'TemporaryDirectory', lambda **kwargs: kept.append(
        TemporaryDirectory(dir=tmp_path, **kwargs)) or kept[-1])
    world, nodes, sensors = simulator_artifacts(launch, context)

    assert world.attrib['name'] == 'practice'
    models = {model.attrib['name'] for model in world.findall('model')}
    assert {'signal_tl_junction', 'sign_sign_roundabout_342'} <= models
    # The floor is the organiser's drawing in textured tiles (T8g), not paint boxes.
    assert world.find("model[@name='ground']/link/visual[@name='floor_3_0']") is not None
    assert world.find("model[@name='practice_obstacle']") is None
    scheduler = nodes['sim_light_scheduler']
    parameters, = scheduler['parameters']
    assert parameters['use_sim_time'] is True
    assert json.loads(Path(parameters['snapshot_json']).read_text())['traffic_side'] == 'keep_left'
    assert json.loads(Path(parameters['scene_manifest']).read_text())['signals']['tl_junction']
    assert {'/clock', '/camera/image_raw', '/camera/camera_info', '/scan', '/sim/truth'} <= sensors
    start, = (s for s in json.loads(Path(parameters['snapshot_json']).read_text())['starts']
              if s['id'] == 'start_route')
    spawn = nodes['spawn_practice_vehicle']['arguments']
    assert float(spawn[spawn.index('-x') + 1]) == pytest.approx(start['x'])
    assert float(spawn[spawn.index('-Y') + 1]) == pytest.approx(start['yaw_rad'])

    # The sim-only truth observer starts with the scene, reads a simulation session file and the
    # stated noise defaults, and is part of the same launch.
    observer, = nodes['truth_observer']['parameters']
    assert observer['use_sim_time'] is True
    session = json.loads(Path(observer['session_file']).read_text())
    assert session['environment'] == 'Simulation'
    assert session['truth_observer']['sim_only'] is True
    assert session['truth_observer']['parameters'] == {
        key: observer[key] for key in session['truth_observer']['parameters']}
    assert observer['seed'] == 1 and observer['dropout_probability'] == 0.02
    assert json.loads(Path(observer['world_index']).read_text())['spawn']['start'] == 'start_route'


def test_course_session_records_the_truth_observer_and_the_declared_start(
        practice, simulator, tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix, get_package_share_path
    bringup, context, directory = practice
    # The course data and exporter are the built ones; the configs are the fixture's copies.
    fixture_prefix = bringup.get_package_prefix
    monkeypatch.setattr(bringup, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else fixture_prefix(name)))
    context.launch_configurations.update(obstacle='absent', course='intermediate', truth_seed='5')
    with (patch.object(bringup, 'Node', wraps=bringup.Node) as nodes,
          patch.object(bringup, 'ExecuteProcess', wraps=ExecuteProcess) as processes):
        actions = bringup.assemble(context)
    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())

    # D11/D12: the session file says what ran, with the stated noise, and where the car starts.
    assert settings['environment'] == 'Simulation'
    observer = settings['truth_observer']
    assert observer['sim_only'] is True and observer['source'] == 'truth'
    assert observer['parameters']['seed'] == 5 and observer['parameters']['dropout_probability'] == 0.02
    course = settings['scene']['course']
    assert course['name'] == 'intermediate' and course['traffic_side'] == 'keep_left'
    assert course['start']['start'] == 'start_route'
    assert course['route']['to'] == '227'
    assert settings['scene']['spawn'] == {key: course['start'][key] for key in ('x', 'y', 'z', 'yaw')}
    assert settings['scene']['segments'] == [] and settings['obstacle'] == 'absent'

    # The operator view draws the course from a file beside the session: the section of the
    # snapshot, the world index and the planned route (so a replay draws it too).
    assert settings['course_view'] == 'course_view.json'
    view = json.loads((settings_path.parent / settings['course_view']).read_text())
    assert view['schema'] == 'uamc.course_view/1' and view['revision'] == course['revision']
    assert set(view['index']['edges']) == {e['id'] for e in view['snapshot']['edges']}
    assert len(view['snapshot']['edges']) < 556
    assert {'bay_s1', 'bay_s2'} <= set(view['index']['parking_bays'])
    route = view['snapshot']['planned_route']
    assert route['start'] == 'start_route' and route['to'] == '227'
    assert set(route['edges']) <= set(view['index']['edges'])
    assert route['path'][-1][3] == pytest.approx(route['length_m'])

    # The recorder carries the lamp truth and the observations; the monitor does not require them.
    recorder, = processes.call_args_list
    recorded = recorder.kwargs['cmd']
    for topic in ('/sim/signal_truth', '/perception/signs', '/perception/signals',
                  '/perception/bays', '/perception/zones', '/perception/landmarks'):
        assert topic in recorded
    monitor = next(c.kwargs for c in nodes.call_args_list if c.kwargs['executable'] == 'session_monitor')
    assert not {'/perception/landmarks', '/sim/signal_truth'} & set(monitor['parameters'][0]['required_topics'])
    assert monitor['parameters'][0]['start_x_m'] == pytest.approx(course['start']['x'])

    # The simulator launched by the session starts the observer on that same session file.
    simulation, = (a for a in actions if isinstance(a, IncludeLaunchDescription))
    launch, sim_context = simulator
    monkeypatch.setattr(launch, 'get_package_share_path',
                        lambda name: SIM if name == 'uamc_sim' else get_package_share_path(name))
    monkeypatch.setattr(launch, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else str(tmp_path)))
    sim_context.launch_configurations.update(dict(simulation.launch_arguments))
    # The include shares the parent's configurations, so the course argument arrives too; the
    # session snapshot is what chooses the scene.
    sim_context.launch_configurations.update(
        obstacle='absent', camera='true', lidar='false', course='intermediate')
    world, sim_nodes, _ = simulator_artifacts(launch, sim_context)
    parameters, = sim_nodes['truth_observer']['parameters']
    assert parameters['session_file'] == str(settings_path)
    assert {key: parameters[key] for key in observer['parameters']} == observer['parameters']
    assert world.find("model[@name='signal_tl_junction']") is not None
    spawn = sim_nodes['spawn_practice_vehicle']['arguments']
    assert float(spawn[spawn.index('-y') + 1]) == pytest.approx(settings['scene']['spawn']['y'])


def test_a_course_observation_session_needs_a_model_or_the_oracle_flag(practice, tmp_path, monkeypatch):
    # Stage B review S11: the idle default detector would starve /perception/signs and signals.
    from ament_index_python.packages import get_package_prefix
    bringup, context, directory = practice
    fixture_prefix = bringup.get_package_prefix
    monkeypatch.setattr(bringup, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else fixture_prefix(name)))
    context.launch_configurations.update(
        obstacle='absent', course='intermediate', detector='true', observation='true')
    with pytest.raises(ValueError, match='names no model'):
        bringup.assemble(context)
    context.launch_configurations['oracle_detections'] = 'true'
    bringup.assemble(context)
    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    assert settings['oracle'] is True and settings['observation']['source'] == 'oracle'


def test_observation_session_runs_the_camera_node_and_moves_the_truth_signs_aside(
        practice, simulator, tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix, get_package_share_path
    bringup, context, directory = practice
    fixture_prefix = bringup.get_package_prefix
    monkeypatch.setattr(bringup, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else fixture_prefix(name)))
    model_yaml = tmp_path / 'model_detector.yaml'
    model_yaml.write_text('object_detector:\n  ros__parameters:\n    model_param: /models/m.param\n')
    context.launch_configurations.update(
        obstacle='absent', course='intermediate', detector='true', observation='true',
        detector_params=str(model_yaml))
    with (patch.object(bringup, 'Node', wraps=bringup.Node) as nodes,
          patch.object(bringup, 'ExecuteProcess', wraps=ExecuteProcess) as processes):
        actions = bringup.assemble(context)
    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())

    # The session says the camera node ran and where the truth observer's copies went.
    observation = settings['observation']
    assert observation['enabled'] and observation['source'] == 'camera'
    assert observation['truth_reference_topics'] == ['/sim/truth_signs', '/sim/truth_signals']
    assert Path(observation['params_file']).name == 'observation.yaml'

    # Recorded (the camera's signs and signals, the objects, the truth reference) and optional.
    recorder, = processes.call_args_list
    recorded = recorder.kwargs['cmd']
    for topic in ('/perception/signs', '/perception/signals', '/perception/objects',
                  '/sim/truth_signs', '/sim/truth_signals', '/perception/detections'):
        assert topic in recorded
    monitor = next(c.kwargs for c in nodes.call_args_list if c.kwargs['executable'] == 'session_monitor')
    assert not {'/perception/objects', '/sim/truth_signs', '/sim/truth_signals', '/perception/signs'} & set(
        monitor['parameters'][0]['required_topics'])

    # The node is started with the course and the route, so it can bind to the overlay.
    node = next(c.kwargs for c in nodes.call_args_list if c.kwargs['executable'] == 'observation_node')
    assert node['package'] == 'uamc_perception'
    file, parameters = node['parameters']
    assert file == observation['params_file'] and parameters['use_sim_time'] is True
    course = settings['scene']['course']
    assert parameters['route_to'] == course['route']['to'] and parameters['route_via'] == course['route']['via']
    assert Path(parameters['overlay_file']).is_file() and Path(parameters['graph_file']).is_file()

    # The simulator started by the session publishes the truth observer's signs and signals aside.
    simulation, = (a for a in actions if isinstance(a, IncludeLaunchDescription))
    launch, sim_context = simulator
    monkeypatch.setattr(launch, 'get_package_share_path',
                        lambda name: SIM if name == 'uamc_sim' else get_package_share_path(name))
    monkeypatch.setattr(launch, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else str(tmp_path)))
    sim_context.launch_configurations.update(dict(simulation.launch_arguments))
    sim_context.launch_configurations.update(
        obstacle='absent', camera='true', lidar='false', course='intermediate')
    _, sim_nodes, _ = simulator_artifacts(launch, sim_context)
    parameters, = sim_nodes['truth_observer']['parameters']
    assert parameters['signs_topic'] == '/sim/truth_signs'
    assert parameters['signals_topic'] == '/sim/truth_signals'


def test_the_truth_observer_keeps_the_perception_topics_when_the_camera_node_is_off(simulator, tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix, get_package_share_path
    launch, context = simulator
    monkeypatch.setattr(launch, 'get_package_share_path',
                        lambda name: SIM if name == 'uamc_sim' else get_package_share_path(name))
    monkeypatch.setattr(launch, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else str(tmp_path)))
    context.launch_configurations.update(course='intermediate')
    _, nodes, _ = simulator_artifacts(launch, context)
    parameters, = nodes['truth_observer']['parameters']
    assert 'signs_topic' not in parameters and 'signals_topic' not in parameters


def test_observation_needs_the_detector_and_the_simulator(practice):
    bringup, context, directory = practice
    context.launch_configurations.update(observation='true')
    with pytest.raises(ValueError, match='needs detector:=true'):
        bringup.assemble(context)
    context.launch_configurations.update(environment='physical', detector='true')
    with pytest.raises(ValueError, match='simulation only'):
        bringup.assemble(context)
    assert not (directory / 'recordings').exists()


def test_course_session_needs_the_qualification_task_and_no_obstacle(practice, monkeypatch):
    from ament_index_python.packages import get_package_prefix
    bringup, context, directory = practice
    fixture_prefix = bringup.get_package_prefix
    monkeypatch.setattr(bringup, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else fixture_prefix(name)))
    context.launch_configurations.update(course='intermediate', obstacle='in_path')
    with pytest.raises(ValueError, match='obstacle must be absent'):
        bringup.assemble(context)
    context.launch_configurations.update(obstacle='absent', task='basic_heat')
    with pytest.raises(ValueError, match='not Basic'):
        bringup.assemble(context)
    assert not (directory / 'recordings').exists()


def test_physical_launch_refuses_a_course_scene(practice):
    bringup, context, directory = practice
    context.launch_configurations.update(environment='physical', course='intermediate')
    with pytest.raises(ValueError, match='simulation only'):
        bringup.assemble(context)
    assert not (directory / 'recordings').exists()


def test_default_simulator_scene_has_no_light_scheduler_or_truth_observer(simulator):
    launch, context = simulator
    _, nodes, _ = simulator_artifacts(launch, context)
    assert 'sim_light_scheduler' not in nodes
    assert 'truth_observer' not in nodes


def test_missing_limit_does_not_silently_fall_back(inputs):
    del inputs['limits']['lookahead_m']
    with pytest.raises(ValueError, match=r'missing.*lookahead_m'):
        load(**inputs)


@pytest.mark.parametrize(('source', 'key', 'value'), [
    ('profile', 'camera_width', True),
    ('profile', 'max_speed', 1),
    ('profile', 'max_steering', float('inf')),
    ('profile', 'max_steering', 1.4),
    ('scene', 'clear_lane_width_m', []),
    ('scene', 'paint_width_m', float('-inf')),
    ('limits', 'stop_target_m', float('nan')),
    ('limits', 'lookahead_m', True),
    ('limits', 'lookahead_m', '0.60'),
    ('limits', 'command_timeout_s', 0.0),
    ('limits', 'assessment_horizon_m', 3.01),
    ('overrides', 'obstacle', 'unsupported'),
])
def test_malformed_and_out_of_range_inputs_identify_the_field(inputs, source, key, value):
    inputs[source][key] = value
    with pytest.raises(ValueError, match=key):
        load(**inputs)


@pytest.mark.parametrize('target', [0.12, 0.32, 0.33])
def test_stop_target_is_strictly_between_near_and_far(inputs, target):
    inputs['limits']['stop_target_m'] = target
    with pytest.raises(ValueError, match=r'stop_near_m.*stop_target_m.*stop_far_m'):
        load(**inputs)


def test_cruise_can_equal_profile_speed_but_cannot_exceed_it(inputs):
    inputs['profile']['max_speed'] = 0.16
    effective = load(**inputs)
    assert effective.parameters(session_id='selected-run')['max_speed'] == 0.16

    inputs['limits']['cruise_speed_mps'] = 0.17
    with pytest.raises(ValueError, match=r'cruise_speed_mps.*max_speed'):
        load(**inputs)


@pytest.mark.parametrize('missing', ['session.json', 'bag/metadata.yaml'])
def test_replay_requires_closed_evidence_before_opening_the_bag(replay, missing):
    launch, context, directory = replay
    (directory / missing).unlink()
    with patch.object(launch, 'SequentialReader') as reader:
        with pytest.raises(ValueError, match='session.json and a closed bag'):
            launch.assemble(context)
    reader.assert_not_called()


@pytest.mark.parametrize(('offset', 'recompute', 'reason'), [
    ('-1', 'false', 'finite and nonnegative'),
    ('nan', 'false', 'finite and nonnegative'),
    ('inf', 'false', 'finite and nonnegative'),
    ('1.5', 'true', 'must start at the beginning'),
])
def test_replay_validates_offset_before_opening_the_bag(replay, offset, recompute, reason):
    launch, context, _ = replay
    context.launch_configurations.update(start_offset=offset, recompute_lane=recompute)
    with patch.object(launch, 'SequentialReader') as reader:
        with pytest.raises(ValueError, match=reason):
            launch.assemble(context)
    reader.assert_not_called()


def test_replay_rejects_invalid_metadata_before_building_playback_actions(replay):
    launch, context, _ = replay
    context.launch_configurations['headless'] = 'false'
    topic = SimpleNamespace(name='/drive/authorized', type='uamc_interfaces/msg/AuthorizedDriveV2',
                            serialization_format='cdr', type_description_hash='')
    with (
        patch.object(launch, 'SequentialReader') as reader,
        patch.object(launch, 'ExecuteProcess') as player,
        patch.object(launch, 'Node') as nodes,
    ):
        reader.return_value.get_all_topics_and_types.return_value = [topic]
        with pytest.raises(ValueError, match=r'hash for /drive/authorized'):
            launch.assemble(context)
    player.assert_not_called()
    nodes.assert_not_called()


def test_headless_seek_assembles_only_the_read_only_player(replay):
    launch, context, directory = replay
    context.launch_configurations['start_offset'] = '1.5'
    with (
        patch.object(launch, 'SequentialReader') as reader,
        patch.object(launch, 'ExecuteProcess', wraps=ExecuteProcess) as player,
        patch.object(launch, 'Node') as nodes,
    ):
        reader.return_value.get_all_topics_and_types.return_value = []
        launch.assemble(context)
    player.assert_called_once()
    nodes.assert_not_called()
    command = player.call_args.kwargs['cmd']
    assert command[:4] == ['ros2', 'bag', 'play', str(directory / 'bag')]
    assert command[command.index('--start-offset') + 1] == '1.5'
    assert command.count('--clock') == 1
    topics = set(command[command.index('--topics') + 1:command.index('--remap')])
    assert topics.isdisjoint({'/clock', '/sim/cmd_vel', '/mission/intent'})
    assert not any(topic.endswith('/_service_event') for topic in topics)
    assert '--services' not in command
    assert '--publish-service-requests' not in command


def test_replay_assembles_read_only_actions_with_recorded_lane_settings(inputs, replay):
    launch, context, directory = replay
    context.launch_configurations['recompute_lane'] = 'true'
    archive = deepcopy(inputs)
    del archive['overrides']
    del archive['limits']['standstill_dwell_s']
    archive['limits']['sensor_timeout_s'] = 0.32
    archive['profile']['rear_axle_height'] = 0.06
    archive['profile']['max_speed'] = 0.10
    archive['scene']['clear_lane_width_m'] = 0.30
    archive['ros_domain_id'] = '78'
    (directory / 'session.json').write_text(json.dumps(archive))

    with (
        patch.object(launch, 'Node', wraps=launch.Node) as nodes,
        patch.object(launch, 'ExecuteProcess', wraps=launch.ExecuteProcess) as player,
        patch.object(launch, 'SetEnvironmentVariable', wraps=launch.SetEnvironmentVariable) as environment,
        patch.object(launch, 'SequentialReader') as reader,
    ):
        reader.return_value.get_all_topics_and_types.return_value = []
        launch.assemble(context)

    environment.assert_any_call('ROS_DOMAIN_ID', '97')
    environment.assert_any_call('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    nodes.assert_called_once_with(
        package='uamc_perception', executable='lane_perception', name='recompute_lane',
        prefix=player.call_args.kwargs['prefix'], output='screen',
        parameters=[{
            'use_sim_time': True, 'sensor_timeout_s': 0.32,
            'rear_axle_height': 0.06, 'paint_center_spacing_m': 0.32,
        }],
        remappings=[('/perception/lane', '/recomputed/perception/lane')],
    )
    player.assert_called_once()
    assert player.call_args.kwargs['cmd'][-3:] == [
        '--remap', '/drive/request:=/historical/drive/request',
        '/drive/authorized:=/historical/drive/authorized',
    ]


@pytest.mark.parametrize('crossing', ['clear', 'occluded'])
def test_basic_launch_binds_scene_task_permissions_and_recorder(practice, crossing):
    launch, context, directory = practice
    context.launch_configurations.update(
        task='basic_heat', obstacle='blocked', crossing=crossing,
        basic_intersection_allowed='false', basic_bypass_allowed='true',
    )
    with (
        patch.object(launch, 'Node', wraps=launch.Node) as nodes,
        patch.object(launch, 'ExecuteProcess', wraps=launch.ExecuteProcess) as processes,
    ):
        actions = launch.assemble(context)

    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    assert settings['task'] == 'basic_heat'
    assert settings['scene']['scene_revision'] == 'basic_practice_2'
    assert settings['scene']['basic']['crossing'] == crossing
    assert settings['scene']['basic']['intersection_allowed'] is False
    assert settings['scene']['basic']['bypass_allowed'] is True
    assert settings['obstacle'] == 'blocked'
    by_name = {call.kwargs['executable']: call.kwargs['parameters'][0] for call in nodes.call_args_list}
    for executable in ('motion_authority', 'practice_mission', 'lane_perception', 'stopping_assessment'):
        assert by_name[executable] == settings['parameters']
    assert by_name['session_monitor']['task'] == 'basic_heat'
    assert by_name['session_monitor']['settings_path'] == str(settings_path)
    basic_topics = ['/perception/course_features', '/perception/zones']
    assert '/mission/task_state' in launch.RECORD_TOPICS
    assert '/mission/decision_record' in launch.RECORD_TOPICS
    assert '/mission/basic_state' not in launch.RECORD_TOPICS
    recorder = processes.call_args.kwargs['cmd']
    start, end = recorder.index('--topics') + 1, recorder.index('--services')
    assert recorder[start:end] == [*launch.RECORD_TOPICS, *basic_topics]
    assert all(topic in by_name['session_monitor']['required_topics'] for topic in basic_topics)
    simulation, = (action for action in actions if isinstance(action, IncludeLaunchDescription))
    assert dict(simulation.launch_arguments)['_practice_session_settings'] == str(settings_path)


def test_every_task_node_is_told_the_task_but_the_session_file_keeps_its_old_parameters(practice):
    launch, context, directory = practice
    context.launch_configurations.update(task='qualification', obstacle='absent',
                                         camera='false', lidar='false')
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    by_name = {call.kwargs['executable']: call.kwargs['parameters'][0] for call in nodes.call_args_list}
    for executable in ('motion_authority', 'practice_mission', 'lane_perception', 'stopping_assessment'):
        assert by_name[executable]['task'] == 'obstacle_stop', executable
    settings_path, = (directory / 'recordings').glob('*/session.json')
    assert 'parameters' not in json.loads(settings_path.read_text())


@pytest.mark.parametrize(('choices', 'reason'), [
    ({'task': 'no_such_task'}, 'unknown task'),
    ({'task': 'obstacle_stop', 'obstacle': 'blocked'}, 'unknown practice obstacle variant'),
    ({'task': 'obstacle_stop', 'basic_bypass_allowed': 'true'}, 'unknown.*basic_bypass_allowed'),
    ({'task': 'basic_heat', 'obstacle': 'adjacent'}, 'unknown practice obstacle variant'),
    ({'task': 'basic_heat', 'basic_bypass_allowed': 'maybe'}, 'basic_bypass_allowed'),
])
def test_incompatible_basic_settings_precede_session_creation(practice, choices, reason):
    launch, context, directory = practice
    context.launch_configurations.update(choices)
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        with pytest.raises(ValueError, match=reason):
            launch.assemble(context)
    nodes.assert_not_called()
    assert not (directory / 'recordings').exists()
    assert not (directory / '.cache').exists()


def test_basic_replay_selects_recorded_diagnostics_and_remaps_recomputation(inputs, replay):
    launch, context, directory = replay
    context.launch_configurations.update(recompute_lane='true', headless='false')
    archive = deepcopy(inputs)
    del archive['overrides']
    archive.update(
        task='basic_heat', ros_domain_id='78',
        parameters={'observe_course_marks': True},
    )
    (directory / 'session.json').write_text(json.dumps(archive))
    with (
        patch.object(launch, 'Node', wraps=launch.Node) as nodes,
        patch.object(launch, 'ExecuteProcess', wraps=launch.ExecuteProcess) as player,
        patch.object(launch, 'SetEnvironmentVariable', wraps=launch.SetEnvironmentVariable) as environment,
        patch.object(launch, 'SequentialReader') as reader,
    ):
        reader.return_value.get_all_topics_and_types.return_value = []
        launch.assemble(context)

    environment.assert_any_call('ROS_DOMAIN_ID', '97')
    by_name = {call.kwargs['executable']: call.kwargs for call in nodes.call_args_list}
    assert by_name.keys() == {'practice_view', 'lane_perception'}
    assert by_name['practice_view']['parameters'][0]['replay'] is True
    recompute = by_name['lane_perception']
    assert recompute['parameters'][0]['observe_course_marks'] is True
    assert recompute['remappings'] == [
        ('/perception/lane', '/recomputed/perception/lane'),
        ('/perception/course_features', '/recomputed/perception/course_features'),
    ]
    playback = player.call_args.kwargs['cmd']
    topics = playback[playback.index('--topics') + 1:playback.index('--remap')]
    assert topics == [*launch.HISTORICAL_TOPICS, '/perception/course_features', '/perception/zones',
                      '/perception/crossing_occupancy', '/mission/basic_state']
    assert '/sim/cmd_vel' not in topics
    assert '--services' not in playback


def test_basic_replay_accepts_the_pre_rename_mark_key(inputs, replay):
    launch, context, directory = replay
    context.launch_configurations.update(recompute_lane='true', headless='false')
    archive = deepcopy(inputs)
    del archive['overrides']
    archive.update(
        task='basic_heat', ros_domain_id='78',
        parameters={'observe_basic_course': True},
    )
    (directory / 'session.json').write_text(json.dumps(archive))
    with (
        patch.object(launch, 'Node', wraps=launch.Node) as nodes,
        patch.object(launch, 'ExecuteProcess', wraps=launch.ExecuteProcess) as player,
        patch.object(launch, 'SetEnvironmentVariable', wraps=launch.SetEnvironmentVariable) as environment,
        patch.object(launch, 'SequentialReader') as reader,
    ):
        reader.return_value.get_all_topics_and_types.return_value = []
        launch.assemble(context)

    environment.assert_any_call('ROS_DOMAIN_ID', '97')
    by_name = {call.kwargs['executable']: call.kwargs for call in nodes.call_args_list}
    assert by_name.keys() == {'practice_view', 'lane_perception'}
    assert by_name['practice_view']['parameters'][0]['replay'] is True
    recompute = by_name['lane_perception']
    assert recompute['parameters'][0]['observe_course_marks'] is True
    assert 'observe_basic_course' not in recompute['parameters'][0]
    assert recompute['remappings'] == [
        ('/perception/lane', '/recomputed/perception/lane'),
        ('/perception/course_features', '/recomputed/perception/course_features'),
    ]
    playback = player.call_args.kwargs['cmd']
    topics = playback[playback.index('--topics') + 1:playback.index('--remap')]
    assert topics == [*launch.HISTORICAL_TOPICS, '/perception/course_features', '/perception/zones',
                      '/perception/crossing_occupancy', '/mission/basic_state']
    assert '/sim/cmd_vel' not in topics
    assert '--services' not in playback


def test_simulator_requires_the_basic_snapshot_to_accept_blocked(tmp_path, simulator):
    launch, context = simulator
    context.launch_configurations['obstacle'] = 'blocked'
    with pytest.raises(ValueError, match='blocked obstacle requires.*Basic practice session snapshot'):
        launch._start(context)
    assert list(tmp_path.iterdir()) == []


# Tracker selection (A6-sim T4).

def test_the_default_tracker_is_lane_steering_for_lane_and_bypass(inputs):
    effective = load(**inputs)
    assert effective.tracker_snapshot() == LANE_STEERING_SNAPSHOT
    assert effective.parameters(session_id='s')  # selection adds no flat parameter


def test_rpp_selects_the_nav2_host_entry_for_the_lane_only(inputs):
    inputs['overrides']['tracker'] = 'rpp'
    snapshot = load(**inputs).tracker_snapshot()
    assert snapshot['lane'] == {'selection': 'rpp', 'entry': inputs['trackers']['rpp']}
    assert snapshot['lane']['entry']['class'] == 'uamc_tracking_nav2/Nav2ControllerTracker'
    assert snapshot['bypass'] == LANE_STEERING_SNAPSHOT['bypass']  # a separate selection


def test_rpp_car_is_a_selectable_entry_with_the_cars_radius(inputs):
    inputs['overrides']['tracker'] = 'rpp_car'
    lane = load(**inputs).tracker_snapshot()['lane']
    assert lane['selection'] == 'rpp_car'
    assert lane['entry']['controller']['regulated_linear_scaling_min_radius'] == 0.592
    # The simulator's entry is a different one, with the sim's clamp.
    assert inputs['trackers']['rpp']['controller']['regulated_linear_scaling_min_radius'] == 0.425


def test_the_bypass_tracker_is_a_separate_selection(inputs):
    inputs['overrides']['bypass_tracker'] = 'rpp'
    snapshot = load(**inputs).tracker_snapshot()
    assert snapshot['bypass'] == {'selection': 'rpp', 'entry': inputs['trackers']['rpp']}
    assert snapshot['lane'] == LANE_STEERING_SNAPSHOT['lane']
    inputs['overrides']['tracker'] = 'rpp'
    both = load(**inputs).tracker_snapshot()
    assert both['lane']['selection'] == both['bypass']['selection'] == 'rpp'


@pytest.mark.parametrize('name', ['pure_pursuit', '', 'RPP'])
def test_an_unknown_bypass_tracker_names_the_known_ones(inputs, name):
    inputs['overrides']['bypass_tracker'] = name
    with pytest.raises(ValueError, match=r"unknown bypass tracker .*known.*lane_steering.*rpp"):
        load(**inputs)


def test_the_snapshot_is_a_copy_of_the_entry(inputs):
    inputs['overrides']['tracker'] = 'rpp'
    snapshot = load(**inputs).tracker_snapshot()
    snapshot['lane']['entry']['controller']['desired_linear_vel'] = 9.0
    assert inputs['trackers']['rpp']['controller']['desired_linear_vel'] == 0.16


@pytest.mark.parametrize('name', ['pure_pursuit', '', 'RPP'])
def test_an_unknown_tracker_names_the_known_ones(inputs, name):
    inputs['overrides']['tracker'] = name
    with pytest.raises(ValueError, match=r"unknown tracker .*known.*lane_steering.*rpp"):
        load(**inputs)


def test_a_missing_lane_steering_entry_is_rejected(inputs):
    del inputs['trackers']['lane_steering']
    with pytest.raises(ValueError, match=r'trackers.yaml.*missing.*lane_steering'):
        load(**inputs)


@pytest.mark.parametrize(('edit', 'diagnostic'), [
    (lambda t: t['rpp'].pop('host'), r"rpp.*missing keys \['host'\]"),
    (lambda t: t['rpp'].pop('class'), r"rpp.*missing keys \['class'\]"),
    (lambda t: t['rpp'].update(extra={}), r'rpp.*unknown keys.*extra'),
    (lambda t: t['rpp']['host'].pop('min_tracking_speed'), r'rpp.host.*min_tracking_speed'),
    (lambda t: t['rpp']['host'].update(lookahead_dist=0.6), r"rpp.host.*unknown keys.*lookahead_dist"),
    (lambda t: t['rpp']['host'].update(odometry_timeout_s=0.35),
     r"rpp.host.*unknown keys.*odometry_timeout_s"),
    (lambda t: t['rpp']['controller'].update(lookahead_dist=0.6),
     r'rpp.controller.lookahead_dist.*session'),
    (lambda t: t['rpp']['costmap'].update(plugins=['obstacle_layer']), r'rpp.costmap.*plugins'),
    (lambda t: t['rpp'].update(controller={}), r'rpp.controller.*nonempty'),
    (lambda t: t['rpp']['controller'].update(nested={'a': 1}), r'rpp.controller.nested.*scalar'),
    (lambda t: t['rpp']['host'].update(min_tracking_speed='fast'), r'min_tracking_speed.*double'),
    (lambda t: t['rpp']['host'].update(min_tracking_speed=0.0), r'min_tracking_speed.*positive'),
    (lambda t: t['rpp'].update(**{'class': 'nonsense'}), r'rpp.class'),
    (lambda t: t['lane_steering'].update(host={}), r'lane_steering.*unknown keys.*host'),
    (lambda t: t.update(bad='x'), r'bad.*mapping'),
])
def test_tracker_entries_are_validated_strictly(inputs, edit, diagnostic):
    edit(inputs['trackers'])
    with pytest.raises(ValueError, match=diagnostic):
        load(**inputs)


def test_an_unselected_bad_entry_is_still_rejected(inputs):
    inputs['trackers']['rpp']['bogus'] = 1
    with pytest.raises(ValueError, match='bogus'):
        load(**inputs)


def test_duplicate_keys_in_trackers_yaml_are_rejected():
    with pytest.raises(yaml.YAMLError, match=r"duplicate key 'rpp'"):
        parse_trackers('rpp: {class: a}\nrpp: {class: b}\n')
    with pytest.raises(yaml.YAMLError, match=r"duplicate key 'class'"):
        parse_trackers('rpp: {class: a, class: b}\n')


def test_trackers_yaml_holds_its_selectable_entries():
    trackers = load_trackers(BRINGUP / 'config/trackers.yaml')
    assert set(trackers) == {'lane_steering', 'rpp', 'rpp_car'}
    assert trackers['lane_steering'] == {'class': 'uamc_tracking/PurePursuitTracker'}


def mission_parameters(nodes):
    calls = [call.kwargs for call in nodes.call_args_list if call.kwargs['executable'] == 'practice_mission']
    mission, = calls
    return mission['parameters']


def test_the_tracker_argument_defaults_to_lane_steering_and_is_declared():
    launch = load_launch(BRINGUP, 'practice')
    declared = {action.name: action for action in launch.generate_launch_description().entities
                if hasattr(action, 'default_value') and hasattr(action, 'name')}
    assert declared['tracker'].default_value[0].text == 'lane_steering'


def test_default_launch_gives_mission_pure_pursuit_and_no_parameters_file(practice):
    launch, context, directory = practice
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    settings, = (json.loads(path.read_text()) for path in (directory / 'recordings').glob('*/session.json'))
    assert settings['trackers'] == LANE_STEERING_SNAPSHOT
    standard, tracker = mission_parameters(nodes)
    assert tracker == {
        'tracker': 'uamc_tracking/PurePursuitTracker',
        'bypass_tracker': 'uamc_tracking/PurePursuitTracker',
    }
    assert 'tracker' not in standard
    assert not list((directory / 'recordings').glob('*/tracker_*.yaml'))


def test_rpp_launch_gives_mission_the_nav2_host_and_the_recorded_parameters_file(practice):
    launch, context, directory = practice
    context.launch_configurations['tracker'] = 'rpp'
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    record, = (directory / 'recordings').glob('*')
    settings = json.loads((record / 'session.json').read_text())
    entry = load_trackers(BRINGUP / 'config/trackers.yaml')['rpp']
    assert settings['trackers']['lane'] == {'selection': 'rpp', 'entry': entry}
    assert settings['trackers']['bypass'] == LANE_STEERING_SNAPSHOT['bypass']
    _, tracker = mission_parameters(nodes)
    assert tracker == {
        'tracker': 'uamc_tracking_nav2/Nav2ControllerTracker',
        'bypass_tracker': 'uamc_tracking/PurePursuitTracker',
        'tracker_parameters_file': str(record / 'tracker_lane.yaml'),
    }
    # The file the host reads is the entry as sim-time ROS parameters, kept with the evidence.
    assert yaml.safe_load((record / 'tracker_lane.yaml').read_text()) == parameters_file_content(
        entry, 'lane', use_sim_time=True)


def test_rpp_applies_to_the_basic_task_lane_following_too(practice):
    launch, context, directory = practice
    context.launch_configurations.update(task='basic_heat', obstacle='in_path', tracker='rpp')
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    _, tracker = mission_parameters(nodes)
    assert tracker['tracker'] == 'uamc_tracking_nav2/Nav2ControllerTracker'
    assert tracker['bypass_tracker'] == 'uamc_tracking/PurePursuitTracker'


def test_the_bypass_tracker_argument_defaults_to_lane_steering_and_is_declared():
    launch = load_launch(BRINGUP, 'practice')
    declared = {action.name: action for action in launch.generate_launch_description().entities
                if hasattr(action, 'default_value') and hasattr(action, 'name')}
    assert declared['bypass_tracker'].default_value[0].text == 'lane_steering'


def test_rpp_bypass_gives_mission_its_own_host_parameters_file(practice):
    launch, context, directory = practice
    context.launch_configurations.update(task='basic_heat', obstacle='in_path', bypass_tracker='rpp')
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    record, = (directory / 'recordings').glob('*')
    settings = json.loads((record / 'session.json').read_text())
    entry = load_trackers(BRINGUP / 'config/trackers.yaml')['rpp']
    assert settings['trackers']['lane'] == LANE_STEERING_SNAPSHOT['lane']
    assert settings['trackers']['bypass'] == {'selection': 'rpp', 'entry': entry}
    _, tracker = mission_parameters(nodes)
    # Lane following stays pure pursuit: the bypass selection is not the lane's.
    assert tracker == {
        'tracker': 'uamc_tracking/PurePursuitTracker',
        'bypass_tracker': 'uamc_tracking_nav2/Nav2ControllerTracker',
        'bypass_tracker_parameters_file': str(record / 'tracker_bypass.yaml'),
    }
    assert not (record / 'tracker_lane.yaml').exists()
    # The instance name is the one mission gives its bypass tracker: nodes /tracker/bypass*.
    assert yaml.safe_load((record / 'tracker_bypass.yaml').read_text()) == parameters_file_content(
        entry, 'bypass', use_sim_time=True)


def test_both_rpp_selections_get_separate_files_and_instances(practice):
    launch, context, directory = practice
    context.launch_configurations.update(task='basic_heat', obstacle='in_path', tracker='rpp',
                                         bypass_tracker='rpp')
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    record, = (directory / 'recordings').glob('*')
    _, tracker = mission_parameters(nodes)
    assert tracker['tracker_parameters_file'] == str(record / 'tracker_lane.yaml')
    assert tracker['bypass_tracker_parameters_file'] == str(record / 'tracker_bypass.yaml')
    assert set(yaml.safe_load((record / 'tracker_lane.yaml').read_text())) == {
        '/tracker/lane', '/tracker/lane_costmap'}
    assert set(yaml.safe_load((record / 'tracker_bypass.yaml').read_text())) == {
        '/tracker/bypass', '/tracker/bypass_costmap'}


def test_an_unknown_bypass_tracker_argument_precedes_session_creation(practice):
    launch, context, directory = practice
    context.launch_configurations['bypass_tracker'] = 'nonsense'
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        with pytest.raises(ValueError, match=r'unknown bypass tracker.*nonsense'):
            launch.assemble(context)
    nodes.assert_not_called()
    assert not (directory / 'recordings').exists()


def test_an_unknown_tracker_argument_precedes_session_creation(practice):
    launch, context, directory = practice
    context.launch_configurations['tracker'] = 'nonsense'
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        with pytest.raises(ValueError, match=r'unknown tracker.*nonsense'):
            launch.assemble(context)
    nodes.assert_not_called()
    assert not (directory / 'recordings').exists()


def test_a_malformed_trackers_file_precedes_session_creation(practice):
    launch, context, directory = practice
    path = directory / 'uamc_bringup/config/trackers.yaml'
    path.write_text(path.read_text() + 'rpp:\n  class: x\n')  # a duplicate entry
    with pytest.raises(ValueError, match=r'trackers.yaml.*duplicate key'):
        launch.assemble(context)
    assert not (directory / 'recordings').exists()


def test_odometry_is_replayed_with_the_other_recorded_inputs(replay):
    launch, context, directory = replay
    with (
        patch.object(launch, 'SequentialReader') as reader,
        patch.object(launch, 'ExecuteProcess', wraps=ExecuteProcess) as player,
        patch.object(launch, 'Node'),
    ):
        reader.return_value.get_all_topics_and_types.return_value = []
        launch.assemble(context)
    command = player.call_args.kwargs['cmd']
    topics = set(command[command.index('--topics') + 1:command.index('--remap')])
    assert '/odometry/filtered' in topics


def relay_parameters(nodes):
    calls = [call.kwargs for call in nodes.call_args_list if call.kwargs['executable'] == 'sim_odom_relay']
    relay, = calls
    return relay['parameters'][0]


def test_the_odom_error_argument_defaults_to_none_and_is_declared():
    launch = load_launch(BRINGUP, 'practice')
    declared = {action.name: action for action in launch.generate_launch_description().entities
                if hasattr(action, 'default_value') and hasattr(action, 'name')}
    assert declared['odom_error'].default_value[0].text == 'none'


def test_default_launch_gives_the_relay_no_error_parameters_and_records_none(practice):
    launch, context, directory = practice
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    settings, = (json.loads(path.read_text()) for path in (directory / 'recordings').glob('*/session.json'))
    assert settings['odom_error'] == {'selection': 'none', 'parameters': {}}
    assert relay_parameters(nodes) == {'use_sim_time': True}


def test_car_like_carries_the_preset_into_the_relay_and_the_session_file(practice):
    launch, context, directory = practice
    context.launch_configurations['odom_error'] = 'car_like'
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    settings, = (json.loads(path.read_text()) for path in (directory / 'recordings').glob('*/session.json'))
    assert settings['odom_error'] == {'selection': 'car_like', 'parameters': {
        'curvature_speed_shortfall': 0.13, 'shortfall_curvature_gain': 0.410,
        'yaw_rate_scale': 0.935, 'yaw_rate_bias_rps': 0.002}}
    assert relay_parameters(nodes) == {'use_sim_time': True, **settings['odom_error']['parameters']}


def test_car_like_applies_to_the_basic_task_too(practice):
    launch, context, directory = practice
    context.launch_configurations.update(task='basic_heat', obstacle='in_path', odom_error='car_like')
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    assert relay_parameters(nodes)['yaw_rate_scale'] == 0.935


@pytest.mark.parametrize('name', ['nonsense', '', 'Car_Like'])
def test_an_unknown_odom_error_names_the_known_presets(inputs, name):
    inputs['overrides']['odom_error'] = name
    with pytest.raises(ValueError, match=r"unknown preset .*known.*car_like.*none"):
        load(**inputs)


def test_an_unknown_odom_error_argument_precedes_session_creation(practice):
    launch, context, directory = practice
    context.launch_configurations['odom_error'] = 'nonsense'
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        with pytest.raises(ValueError, match=r'unknown preset.*nonsense'):
            launch.assemble(context)
    nodes.assert_not_called()
    assert not (directory / 'recordings').exists()


def test_the_car_like_preset_is_valid_relay_input_and_selection_is_snapshotted(inputs):
    inputs['overrides']['odom_error'] = 'car_like'
    assert load(**inputs).odom_error_snapshot()['selection'] == 'car_like'


@pytest.mark.parametrize('selected', [{}, {'environment': 'simulation'},
                                      {'environment': 'simulation', 'task': 'qualification'}])
def test_the_simulator_is_the_default_environment_and_qualification_is_its_original_task(
        practice, selected):
    launch, context, directory = practice
    context.launch_configurations.update(selected)
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        actions = launch.assemble(context)
    settings, = (json.loads(path.read_text()) for path in (directory / 'recordings').glob('*/session.json'))
    assert settings['environment'] == 'Simulation' and settings['task'] == 'obstacle_stop'
    executables = {call.kwargs['executable'] for call in nodes.call_args_list}
    assert {'sim_adapter', 'sim_odom_relay'} <= executables
    assert not executables & {'vehicle_link', 'usb_cam_node_exe', 'rplidar_node'}
    assert any(isinstance(action, IncludeLaunchDescription) for action in actions)
    assert 'calibration' not in settings and 'arguments' not in settings


def test_signal_task_binds_mission_and_authority_to_the_matcher_route(practice, monkeypatch):
    from ament_index_python.packages import get_package_prefix
    bringup, context, _ = practice
    fixture_prefix = bringup.get_package_prefix
    monkeypatch.setattr(bringup, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else fixture_prefix(name)))
    context.launch_configurations.update(
        obstacle='absent', course='intermediate', task='signal_junction')
    with patch.object(bringup, 'Node', wraps=bringup.Node) as nodes:
        bringup.assemble(context)
    by_executable = {call.kwargs['executable']: call.kwargs for call in nodes.call_args_list}
    matcher_params, = by_executable['course_matcher']['parameters']
    assert matcher_params['route_to'] == '330'
    assert matcher_params['route_via'] == ['56']
    for executable in ('practice_mission', 'motion_authority'):
        params = by_executable[executable]['parameters']
        merged = {key: value for group in params if isinstance(group, dict) for key, value in group.items()}
        for key in ('graph_file', 'overlay_file', 'route_start_id', 'route_via', 'route_to',
                    'route_min_radius_m', 'route_spacing_m'):
            assert merged[key] == matcher_params[key]


def test_signal_scenario_is_recorded_and_configures_the_observer(practice, simulator, tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix
    bringup, context, directory = practice
    fixture_prefix = bringup.get_package_prefix
    monkeypatch.setattr(bringup, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else fixture_prefix(name)))
    context.launch_configurations.update(obstacle='absent', course='intermediate',
                                         task='signal_junction', signal_case='blocked')
    actions = bringup.assemble(context)
    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    assert settings['signal_case'] == 'blocked'
    assert settings['truth_observer']['parameters']['occupied_zones'] == ['z_junction_north_exit']
    view = json.loads((settings_path.parent / settings['course_view']).read_text())
    assert view['scene_manifest']['signals']['tl_junction']['phases'][0]['state'] == 'green'
    from ament_index_python.packages import get_package_share_path
    simulation, = (action for action in actions if isinstance(action, IncludeLaunchDescription))
    launch, sim_context = simulator
    monkeypatch.setattr(launch, 'get_package_share_path',
                        lambda name: SIM if name == 'uamc_sim' else get_package_share_path(name))
    monkeypatch.setattr(launch, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else str(tmp_path)))
    kept = []
    monkeypatch.setattr(launch, 'TemporaryDirectory', lambda **kwargs: kept.append(
        TemporaryDirectory(dir=tmp_path, **kwargs)) or kept[-1])
    sim_context.launch_configurations.update(dict(simulation.launch_arguments))
    sim_context.launch_configurations.update(obstacle='absent', camera='true', lidar='true', course='intermediate')
    _, sim_nodes, _ = simulator_artifacts(launch, sim_context)
    observer, = sim_nodes['truth_observer']['parameters']
    assert observer['occupied_zones'] == ['z_junction_north_exit']
    assert observer['route_via'] == ['56'] and observer['route_to'] == '330'
    scheduler, = sim_nodes['sim_light_scheduler']['parameters']
    assert json.loads(Path(scheduler['scene_manifest']).read_text())['signals']['tl_junction']['phases'][0]['state'] == 'green'


def test_roundabout_scenario_is_recorded_and_routes_to_the_assigned_exit(practice, simulator, tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix
    bringup, context, directory = practice
    fixture_prefix = bringup.get_package_prefix
    monkeypatch.setattr(bringup, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else fixture_prefix(name)))
    context.launch_configurations.update(obstacle='absent', course='intermediate',
                                         task='roundabout', roundabout_case='wait')
    with patch.object(bringup, 'Node', wraps=bringup.Node) as nodes:
        bringup.assemble(context)
    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    assert settings['roundabout_case'] == 'wait'
    observer = settings['truth_observer']['parameters']
    assert observer['occupied_until_zones'] == ['z_rb1_ring'] and observer['landmarks_on_arm'] is True
    assert settings['scene']['course']['start']['start'] == 'start_ring_318'
    by_executable = {call.kwargs['executable']: call.kwargs for call in nodes.call_args_list}
    matcher_params, = by_executable['course_matcher']['parameters']
    assert matcher_params['route_start_id'] == 'start_ring_318'
    assert matcher_params['route_via'] == ['318'] and matcher_params['route_to'] == '405'


def test_parking_scenario_is_recorded_with_parked_cars_and_the_observers_view(practice, simulator, tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix
    bringup, context, directory = practice
    fixture_prefix = bringup.get_package_prefix
    monkeypatch.setattr(bringup, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else fixture_prefix(name)))
    context.launch_configurations.update(obstacle='absent', course='intermediate',
                                         task='parking', parking_case='uncertain')
    with patch.object(bringup, 'Node', wraps=bringup.Node) as nodes:
        bringup.assemble(context)
    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    assert settings['parking_case'] == 'uncertain' and settings['task'] == 'parking'
    observer = settings['truth_observer']['parameters']
    assert observer['occupied_bays'] == ['bay_s1', 'bay_s3'] and observer['unknown_bays'] == ['bay_s2']
    assert observer['area_range_m'] == 2.5 and observer['landmarks_on_arm'] is True
    assert settings['scene']['course']['start']['start'] == 'start_bays'
    view = json.loads((settings_path.parent / settings['course_view']).read_text())
    assert [car['name'] for car in view['scene_manifest']['parked_cars']] == ['parked_bay_s1', 'parked_bay_s3']
    by_executable = {call.kwargs['executable']: call.kwargs for call in nodes.call_args_list}
    assert {'parking_bay': 'bay_s2'} in by_executable['practice_mission']['parameters']
    matcher_params, = by_executable['course_matcher']['parameters']
    assert matcher_params['route_via'] == ['230'] and matcher_params['route_start_id'] == 'start_bays' and matcher_params['route_to'] == '226'


def test_intermediate_scenario_runs_the_connected_route_with_the_cases_crossing(practice, simulator, tmp_path, monkeypatch):
    from ament_index_python.packages import get_package_prefix
    bringup, context, directory = practice
    fixture_prefix = bringup.get_package_prefix
    monkeypatch.setattr(bringup, 'get_package_prefix', lambda name: (
        get_package_prefix(name) if name == 'uamc_course' else fixture_prefix(name)))
    context.launch_configurations.update(obstacle='absent', course='intermediate',
                                         task='intermediate', intermediate_case='crosswalk')
    with patch.object(bringup, 'Node', wraps=bringup.Node) as nodes:
        bringup.assemble(context)
    settings_path, = (directory / 'recordings').glob('*/session.json')
    settings = json.loads(settings_path.read_text())
    assert settings['intermediate_case'] == 'crosswalk' and settings['task'] == 'intermediate'
    observer = settings['truth_observer']['parameters']
    assert observer['occupied_until_zones'] == ['z_cw_junction_south'] and observer['occupied_until_s'] == 45.0
    assert observer['occupied_bays'] == ['bay_s1', 'bay_s3'] and 'unknown_bays' not in observer
    assert observer['area_range_m'] == 2.5 and observer['landmarks_on_arm'] is True
    assert settings['scene']['course']['start']['start'] == 'start_route'
    view = json.loads((settings_path.parent / settings['course_view']).read_text())
    assert [car['name'] for car in view['scene_manifest']['parked_cars']] == ['parked_bay_s1', 'parked_bay_s3']
    assert [p['state'] for p in view['scene_manifest']['signals']['tl_junction']['phases']] == ['green']
    by_executable = {call.kwargs['executable']: call.kwargs for call in nodes.call_args_list}
    assert {'parking_bay': 'bay_s2'} in by_executable['practice_mission']['parameters']
    matcher_params, = by_executable['course_matcher']['parameters']
    assert matcher_params['route_start_id'] == 'start_route'
    assert matcher_params['route_via'] == ['318', '333'] and matcher_params['route_to'] == '227'
    # The route's longest stretch with no landmark (12.2 m) must not end localization.
    assert matcher_params['dead_reckoning_after_m'] == 13.0


ROUTE_RULES = BRINGUP / 'config/route_rules.yaml'


def route_rules():
    return yaml.safe_load(ROUTE_RULES.read_text())


def test_route_rules_yaml_validates():
    rules = route_rules()
    assert validate_route_rules(rules) == rules


def test_the_lane_source_route_rules_are_positive_numbers():
    rules = route_rules()
    assert rules['route_lane_max_age_s'] == 0.25
    assert rules['route_lane_entry_margin_m'] == 0.20
    assert rules['route_lane_exit_margin_m'] == 0.50
    for name in ('route_lane_max_age_s', 'route_lane_entry_margin_m', 'route_lane_exit_margin_m'):
        broken = dict(rules, **{name: 0.0})
        with pytest.raises(ValueError, match=name):
            validate_route_rules(broken)


def _without(key):
    rules = route_rules()
    del rules[key]
    return rules


def _with(**changes):
    return {**route_rules(), **changes}


@pytest.mark.parametrize('rules', [
    _without('crosswalk_release_window_m'),
    _with(extra_rule_m=1.0),
    _with(crosswalk_release_window_m=1),
    _with(crosswalk_release_window_m=0.0),
    _with(route_bypass_offset_m=-0.1),
    _with(route_bypass_hold_distance_m=float('nan')),
    _with(route_bypass_return_start_m=2.55),
    _with(route_bypass_length_m=3.5),
    _without('route_margin_m'),
    _with(route_margin_m=0.0),
], ids=['missing', 'extra', 'int', 'zero', 'negative', 'nan', 'bypass-order', 'too-long',
        'missing-margin', 'zero-margin'])
def test_malformed_route_rules_are_refused(rules):
    with pytest.raises(ValueError):
        validate_route_rules(rules)


def test_route_rules_require_a_boolean_crosswalk_full_stop():
    rules = route_rules()
    assert validate_route_rules(rules)['crosswalk_full_stop'] is True
    for value in (1, 'true'):
        with pytest.raises(ValueError):
            validate_route_rules({**rules, 'crosswalk_full_stop': value})
    rules.pop('crosswalk_full_stop')
    with pytest.raises(ValueError):
        validate_route_rules(rules)
