"""Exercise the practice and replay configuration without starting ROS processes."""

from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import shutil
from unittest.mock import patch
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import ExecuteProcess, IncludeLaunchDescription
import pytest
import yaml

from uamc_bringup.effective_session import load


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
def inputs():
    return {
        'profile': yaml.safe_load((SIM / 'config/profile.yaml').read_text()),
        'scene': json.loads((SIM / 'config/practice.json').read_text()),
        'limits': yaml.safe_load((BRINGUP / 'config/practice_limits.yaml').read_text()),
        'overrides': {'obstacle': 'in_path', 'camera': True, 'lidar': True},
    }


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
    path = directory / 'uamc_sim/config/practice.json'
    scene = json.loads(path.read_text())
    scene['world'] = 'pratice'
    path.write_text(json.dumps(scene))

    with pytest.raises(ValueError, match=r'practice.json.world.*pratice.*practice_base.sdf.*practice'):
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
    inputs['profile']['max_speed'] = 0.21
    inputs['limits'].update(cruise_speed_mps=0.13, lookahead_m=0.72)
    inputs['scene']['clear_lane_width_m'] = 0.36
    (directory / 'uamc_sim/config/profile.yaml').write_text(yaml.safe_dump(inputs['profile']))
    (directory / 'uamc_bringup/config/practice_limits.yaml').write_text(yaml.safe_dump(inputs['limits']))
    (directory / 'uamc_sim/config/practice.json').write_text(json.dumps(inputs['scene']))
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
    }
    assert settings == expected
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
    assert dict(simulation.launch_arguments) == {
        'obstacle': 'absent', 'camera': 'false', 'lidar': 'false',
        '_practice_session_settings': str(settings_path),
    }


@pytest.mark.parametrize('basic', [False, True])
def test_simulator_uses_the_recorded_profile_and_scene(inputs, tmp_path, monkeypatch, basic):
    launch = load_launch(SIM, 'practice_sim')
    monkeypatch.setattr(launch, 'get_package_share_path', lambda _: SIM)
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    monkeypatch.setattr(launch, 'gettempdir', lambda: str(tmp_path))
    context = LaunchContext()
    settings = tmp_path / 'session.json'
    inputs['profile'].update(max_speed=0.21, max_steering=0.41)
    if basic:
        inputs['scene'] = json.loads((SIM / 'config/basic_practice.json').read_text())
        context.launch_configurations['obstacle'] = 'blocked'
    inputs['scene']['spawn']['x'] = 0.2
    settings.write_text(json.dumps({
        'profile': inputs['profile'], 'scene': inputs['scene'],
        **({'task': 'basic_heat', 'obstacle': 'blocked'} if basic else {}),
    }))
    context.launch_configurations['_practice_session_settings'] = str(settings)

    description = launch.generate_launch_description()
    with (
        patch.object(launch, 'Node', wraps=launch.Node) as nodes,
        patch.object(launch, 'ExecuteProcess', wraps=ExecuteProcess) as processes,
    ):
        children = [action.execute(context) for action in description.entities]

    assert children[-1]
    if basic:
        world = ET.parse(processes.call_args.kwargs['cmd'][-1]).find('world')
        post = world.find("model[@name='basic_obstacle']")
        assert post.findtext('pose').split()[:2] == ['3.6', '-0.046']

    by_executable = {node.kwargs['executable']: node.kwargs for node in nodes.call_args_list}
    spawn_arguments = by_executable['create']['arguments']
    assert spawn_arguments[spawn_arguments.index('-x') + 1] == '0.2'
    robot = by_executable['robot_state_publisher']['parameters'][0]['robot_description']
    root = ET.fromstring(robot.evaluate(context))
    assert root.findtext('.//max_velocity') == '0.21'
    assert root.findtext('.//steering_limit') == '0.41'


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


def test_archive_can_be_replayed_in_isolation_with_recorded_lane_settings(inputs, tmp_path):
    launch = load_launch(BRINGUP, 'replay')
    context = LaunchContext()
    context.launch_configurations.update(
        record=str(tmp_path), recompute_lane='true', start_offset='0.0', headless='true',
    )
    (tmp_path / 'bag').mkdir()
    (tmp_path / 'bag/metadata.yaml').touch()
    archive = deepcopy(inputs)
    del archive['overrides']
    del archive['limits']['standstill_dwell_s']
    archive['limits']['sensor_timeout_s'] = 0.32
    archive['profile']['rear_axle_height'] = 0.06
    archive['profile']['max_speed'] = 0.10
    archive['scene']['clear_lane_width_m'] = 0.30
    archive['ros_domain_id'] = '78'
    (tmp_path / 'session.json').write_text(json.dumps(archive))

    with (
        patch.object(launch, 'Node', wraps=launch.Node) as nodes,
        patch.object(launch, 'ExecuteProcess', wraps=launch.ExecuteProcess) as player,
        patch.object(launch, 'SetEnvironmentVariable', wraps=launch.SetEnvironmentVariable) as environment,
        patch.object(launch, 'SequentialReader') as reader,
    ):
        reader.return_value.get_all_topics_and_types.return_value = []
        launch.assemble(context)

    environment.assert_any_call('ROS_DOMAIN_ID', '97')
    nodes.assert_called_once_with(
        package='uamc_perception', executable='lane_perception', name='recompute_lane', output='screen',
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
    assert settings['scene']['scene_revision'] == 'basic_practice_1'
    assert settings['scene']['basic']['crossing'] == crossing
    assert settings['scene']['basic']['intersection_allowed'] is False
    assert settings['scene']['basic']['bypass_allowed'] is True
    assert settings['obstacle'] == 'blocked'
    by_name = {call.kwargs['executable']: call.kwargs['parameters'][0] for call in nodes.call_args_list}
    for executable in ('motion_authority', 'practice_mission', 'lane_perception', 'stopping_assessment'):
        assert by_name[executable] == settings['parameters']
    assert by_name['session_monitor']['task'] == 'basic_heat'
    assert by_name['session_monitor']['settings_path'] == str(settings_path)
    basic_topics = [
        '/perception/course_features', '/perception/crossing_occupancy', '/mission/basic_state',
    ]
    recorder = processes.call_args.kwargs['cmd']
    start, end = recorder.index('--topics') + 1, recorder.index('--services')
    assert recorder[start:end] == [*launch.RECORD_TOPICS, *basic_topics]
    assert all(topic in by_name['session_monitor']['required_topics'] for topic in basic_topics)
    simulation, = (action for action in actions if isinstance(action, IncludeLaunchDescription))
    assert dict(simulation.launch_arguments)['obstacle'] == 'blocked'
    assert dict(simulation.launch_arguments)['_practice_session_settings'] == str(settings_path)


@pytest.mark.parametrize(('choices', 'reason'), [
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


def test_basic_replay_plays_recorded_diagnostics_and_remaps_recomputation(inputs, tmp_path):
    launch = load_launch(BRINGUP, 'replay')
    context = LaunchContext()
    context.launch_configurations.update(
        record=str(tmp_path), recompute_lane='true', start_offset='0.0', headless='false',
    )
    (tmp_path / 'bag').mkdir()
    (tmp_path / 'bag/metadata.yaml').touch()
    archive = deepcopy(inputs)
    del archive['overrides']
    archive.update(
        task='basic_heat', ros_domain_id='78',
        parameters={'observe_basic_course': True},
    )
    (tmp_path / 'session.json').write_text(json.dumps(archive))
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
    assert recompute['parameters'][0]['observe_basic_course'] is True
    assert recompute['remappings'] == [
        ('/perception/lane', '/recomputed/perception/lane'),
        ('/perception/course_features', '/recomputed/perception/course_features'),
    ]
    playback = player.call_args.kwargs['cmd']
    topics = playback[playback.index('--topics') + 1:playback.index('--remap')]
    assert topics == [*launch.HISTORICAL_TOPICS, '/perception/course_features',
                      '/perception/crossing_occupancy', '/mission/basic_state']
    assert '/sim/cmd_vel' not in topics
    assert '--services' not in playback


def test_simulator_requires_the_basic_snapshot_to_accept_blocked(tmp_path, monkeypatch):
    launch = load_launch(SIM, 'practice_sim')
    monkeypatch.setattr(launch, 'get_package_share_path', lambda _: SIM)
    monkeypatch.setattr(launch, 'gettempdir', lambda: str(tmp_path))
    context = LaunchContext()
    context.launch_configurations['obstacle'] = 'blocked'
    with pytest.raises(ValueError, match='blocked obstacle requires.*Basic practice session snapshot'):
        launch._start(context)
    assert list(tmp_path.iterdir()) == []
