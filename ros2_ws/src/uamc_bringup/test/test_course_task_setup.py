"""Characterisation of the course session's task setup (B3').

For every task and scenario case the launch resolves the same few facts: where the car spawns and
which start the course matcher is told, the route, the parking bay the mission is told, the
matcher's dead-reckoning gap and the truth observer's case parameters. This test assembles
`practice.launch.py` (no process starts) and pins them against `data/course_task_setup.json`,
which was written from the launch before the setup moved into tables. A change here is a change
in what a session runs; it is never a refactor.
"""
import importlib.util
import json
from pathlib import Path
from unittest.mock import patch

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import pytest
import yaml

from uamc_task import tasks
from uamc_sim import intermediate_scenarios, parking_scenarios, roundabout_scenarios, signal_scenarios

BRINGUP = Path(__file__).resolve().parents[1]
FIXTURE = Path(__file__).parent / 'data' / 'course_task_setup.json'

# (task, launch argument that selects the case, the cases to run). 'normal' is the launch default
# and stands for each task's own default case.
SESSIONS = (
    [('obstacle_stop', None, ['normal'])]
    + [('signal_junction', 'signal_case', list(signal_scenarios.CASES))]
    + [('roundabout', 'roundabout_case', ['normal', *roundabout_scenarios.CASES])]
    + [('parking', 'parking_case', ['normal', *parking_scenarios.CASES])]
    + [('intermediate', 'intermediate_case', ['normal', *intermediate_scenarios.CASES])]
)
ROWS = [(task, argument, case) for task, argument, cases in SESSIONS for case in cases]


def load_launch():
    spec = importlib.util.spec_from_file_location('practice', BRINGUP / 'launch/practice.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def assemble(tmp_path, monkeypatch, task, argument, case, **overrides):
    """Assemble one launch of the task and case: the nodes it builds by executable, and session.json."""
    launch = load_launch()
    monkeypatch.setattr(Path, 'home', lambda: tmp_path)
    monkeypatch.setenv('ROS_DOMAIN_ID', '78')
    context = LaunchContext()
    context.launch_configurations.update(
        environment='simulation', task=task, obstacle='absent', course='intermediate', camera='true',
        lidar='true', headless='true', record_root=str(tmp_path / 'recordings'), omit_record_topic='')
    context.launch_configurations.update(overrides)
    if argument:
        context.launch_configurations[argument] = case
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes:
        launch.assemble(context)
    built = {call.kwargs['executable']: call.kwargs for call in nodes.call_args_list}
    settings_path, = (tmp_path / 'recordings').glob('*/session.json')
    return built, json.loads(settings_path.read_text())


def launched(tmp_path, monkeypatch, task, argument, case, **configurations):
    """Assemble one launch with extra launch arguments: the Node and ExecuteProcess calls it made."""
    launch = load_launch()
    monkeypatch.setattr(Path, 'home', lambda: tmp_path)
    monkeypatch.setenv('ROS_DOMAIN_ID', '78')
    context = LaunchContext()
    context.launch_configurations.update(
        environment='simulation', task=task, obstacle='absent', course='intermediate', camera='true',
        lidar='true', headless='true', record_root=str(tmp_path / 'recordings'), omit_record_topic='',
        **configurations)
    if argument:
        context.launch_configurations[argument] = case
    with patch.object(launch, 'Node', wraps=launch.Node) as nodes, \
            patch.object(launch, 'ExecuteProcess', wraps=launch.ExecuteProcess) as processes:
        launch.assemble(context)
    return nodes.call_args_list, processes.call_args_list


def effective_setup(tmp_path, monkeypatch, task, argument, case):
    """The setup one launch of the task and case resolves, read from what the launch builds."""
    built, settings = assemble(tmp_path, monkeypatch, task, argument, case)
    course = settings['scene']['course']
    matcher = built['course_matcher']['parameters'][0]
    mission = [p for p in built['practice_mission']['parameters'] if 'parking_bay' in p]
    return {
        'spawn': settings['scene']['spawn'],
        'start': course['start']['start'],
        'route': {'start': matcher['route_start_id'], 'via': matcher['route_via'], 'to': matcher['route_to']},
        'recorded_route': course['route'],
        'matcher_start_id': matcher['start_id'],
        'matcher_dead_reckoning_after_m': matcher.get('dead_reckoning_after_m'),
        'mission_parking_bay': mission[0]['parking_bay'] if mission else None,
        'cases': {key: settings[key] for key in (
            'signal_case', 'roundabout_case', 'parking_case', 'intermediate_case') if key in settings},
        'truth_observer': settings['truth_observer']['parameters'],
    }


def key_of(task, case):
    return f'{task}/{case}'


@pytest.mark.parametrize('task,argument,case', ROWS, ids=[key_of(t, c) for t, _, c in ROWS])
def test_the_task_setup_is_what_the_launch_resolved_before_the_tables(
        tmp_path, monkeypatch, task, argument, case):
    pinned = json.loads(FIXTURE.read_text())
    assert effective_setup(tmp_path, monkeypatch, task, argument, case) == pinned[key_of(task, case)]


def test_the_fixture_covers_every_task_and_case_and_nothing_else():
    assert sorted(json.loads(FIXTURE.read_text())) == sorted(key_of(t, c) for t, _, c in ROWS)


@pytest.mark.parametrize('task,argument,case', ROWS, ids=[key_of(t, c) for t, _, c in ROWS])
def test_route_tasks_record_the_route_rules_they_pass_to_the_mission(
        tmp_path, monkeypatch, task, argument, case):
    built, settings = assemble(tmp_path, monkeypatch, task, argument, case)
    dicts = built['practice_mission']['parameters']
    if tasks.route(task):
        installed = Path(get_package_share_directory('uamc_bringup')) / 'config/route_rules.yaml'
        rules = yaml.safe_load(installed.read_text())
        assert settings['route_rules'] == rules
        assert rules in dicts
    else:
        assert 'route_rules' not in settings
        assert not any('crosswalk_release_window_m' in d for d in dicts if isinstance(d, dict))


@pytest.mark.parametrize('task,expected', [
    ('signal_junction', {'camera_frames': 'camera', 'route_landmarks': 'truth_observer',
                         'signal_state': 'truth_observer', 'conflict_occupancy': 'truth_observer'}),
    ('roundabout', {'camera_frames': 'camera', 'route_landmarks': 'truth_observer',
                    'conflict_occupancy': 'truth_observer'}),
    ('parking', {'camera_frames': 'camera', 'route_landmarks': 'truth_observer',
                 'bay_occupancy': 'truth_observer'}),
    ('intermediate', {'camera_frames': 'camera', 'route_landmarks': 'truth_observer',
                      'signal_state': 'truth_observer', 'conflict_occupancy': 'truth_observer',
                      'bay_occupancy': 'truth_observer'}),
])
def test_route_capability_providers_match_authority_parameters(tmp_path, monkeypatch, task, expected):
    built, settings = assemble(tmp_path, monkeypatch, task, None, 'normal')
    assert settings['capability_providers'] == expected
    params = {k: v for p in built['motion_authority']['parameters'] if isinstance(p, dict)
              for k, v in p.items()}
    assert params['session_environment'] == 'Simulation'
    assert {k.removeprefix('capability_providers.'): v for k, v in params.items()
            if k.startswith('capability_providers.')} == expected


@pytest.mark.parametrize('oracle,expected', [('false', 'observation_node'), ('true', 'oracle')])
def test_observation_signal_provider_selection(tmp_path, monkeypatch, oracle, expected):
    detector = tmp_path / 'detector.yaml'
    detector.write_text('object_detector:\n  ros__parameters:\n    model_param: /models/m.param\n')
    built, settings = assemble(tmp_path, monkeypatch, 'intermediate', None, 'normal', detector='true',
                               observation='true', detector_params=str(detector), oracle_detections=oracle)
    assert settings['capability_providers']['signal_state'] == expected
    assert any(p.get('capability_providers.signal_state') == expected
               for p in built['motion_authority']['parameters'] if isinstance(p, dict))


def test_missing_route_camera_is_recorded(tmp_path, monkeypatch):
    _, settings = assemble(tmp_path, monkeypatch, 'parking', None, 'normal', camera='false')
    assert settings['capability_providers']['camera_frames'] == 'missing'


@pytest.mark.parametrize('task', ['obstacle_stop', 'basic_heat'])
def test_nonroute_has_no_provider_claims(tmp_path, monkeypatch, task):
    built, settings = assemble(tmp_path, monkeypatch, task, None, 'normal', course='')
    assert 'capability_providers' not in settings
    assert not any('session_environment' in p for p in built['motion_authority']['parameters']
                   if isinstance(p, dict))


@pytest.mark.parametrize('task', ['signal_junction', 'roundabout', 'parking', 'intermediate'])
def test_route_run_limit_defaults_and_parameters(tmp_path, monkeypatch, task):
    built, settings = assemble(tmp_path, monkeypatch, task, None, 'normal')
    assert settings['run_limits'] == {'run_deadline_s': 0.0, 'run_deadline_clock': 'steady',
                                      'route_hold_give_up_s': 75.0, 'route_hold_give_up_clock': 'ros'}
    for executable, parameter, expected in [('motion_authority', 'run_deadline_s', 0.0),
                                             ('practice_mission', 'route_hold_give_up_s', 75.0)]:
        assert any(p.get(parameter) == expected for p in built[executable]['parameters'] if isinstance(p, dict))


def test_route_run_limit_overrides_round_trip_and_zero_disables(tmp_path, monkeypatch):
    built, settings = assemble(tmp_path, monkeypatch, 'parking', None, 'normal',
                               run_deadline_s='12.5', route_hold_give_up_s='0')
    assert settings['run_limits']['run_deadline_s'] == 12.5
    assert settings['run_limits']['route_hold_give_up_s'] == 0.0
    assert any(p.get('run_deadline_s') == 12.5 for p in built['motion_authority']['parameters']
               if isinstance(p, dict))
    assert any(p.get('route_hold_give_up_s') == 0.0 for p in built['practice_mission']['parameters']
               if isinstance(p, dict))


@pytest.mark.parametrize('name', ['run_deadline_s', 'route_hold_give_up_s'])
def test_physical_rejects_run_limits_before_physical_assembly(name):
    launch = load_launch()
    context = LaunchContext()
    context.launch_configurations.update({'environment': 'physical', 'task': 'obstacle_stop', name: '0'})
    with patch.object(launch, 'assemble_physical') as physical:
        with pytest.raises(ValueError, match=name):
            launch.assemble(context)
        physical.assert_not_called()


@pytest.mark.parametrize('name', ['run_deadline_s', 'route_hold_give_up_s'])
@pytest.mark.parametrize('value', ['bad', 'nan', 'inf', '-1', '3600.01'])
def test_invalid_route_limits_are_rejected_before_session_creation(tmp_path, monkeypatch, name, value):
    with pytest.raises(ValueError, match=name):
        assemble(tmp_path, monkeypatch, 'parking', None, 'normal', **{name: value})
    assert not (tmp_path / 'recordings').exists()


@pytest.mark.parametrize('task', ['basic_heat', 'obstacle_stop'])
@pytest.mark.parametrize('name', ['run_deadline_s', 'route_hold_give_up_s'])
def test_nonroute_rejects_even_zero_limit(tmp_path, monkeypatch, task, name):
    with pytest.raises(ValueError, match=name):
        assemble(tmp_path, monkeypatch, task, None, 'normal', course='', **{name: '0'})


def test_basic_is_not_a_route_task():
    assert not tasks.route('basic_heat')


COSTMAP_ROWS = [('obstacle_stop', None, 'normal'), ('signal_junction', 'signal_case', 'green'),
                ('parking', 'parking_case', 'free'), ('intermediate', 'intermediate_case', 'nominal')]


@pytest.mark.parametrize('task,argument,case', COSTMAP_ROWS, ids=[key_of(t, c) for t, _, c in COSTMAP_ROWS])
def test_route_tasks_record_the_local_costmap_and_do_not_require_it(
        tmp_path, monkeypatch, task, argument, case):
    nodes, processes = launched(tmp_path, monkeypatch, task, argument, case)
    command, = (call.kwargs['cmd'] for call in processes if call.kwargs.get('name') == 'uamc_recorder')
    topics = command[command.index('--topics') + 1:command.index('--services')]
    monitor, = (call.kwargs for call in nodes if call.kwargs['executable'] == 'session_monitor')
    assert ('/local_costmap/costmap' in topics) == tasks.route(task)
    assert '/local_costmap/costmap' not in monitor['parameters'][0]['required_topics']


@pytest.mark.parametrize('task,argument,case,mirrored', [
    ('obstacle_stop', None, 'normal', False), ('intermediate', 'intermediate_case', 'nominal', True)])
def test_with_rpp_only_a_route_task_mirrors_the_local_costmap_for_collisions(
        tmp_path, monkeypatch, task, argument, case, mirrored):
    launched(tmp_path, monkeypatch, task, argument, case, tracker='rpp')
    lane_file, = (tmp_path / 'recordings').glob('*/tracker_lane.yaml')
    host = yaml.safe_load(lane_file.read_text())['/tracker/lane']['ros__parameters']
    assert ('costmap_mirror_topic' in host) == mirrored
    assert host['FollowPath']['use_collision_detection'] is mirrored


@pytest.mark.parametrize('task,argument,case', ROWS, ids=[key_of(t, c) for t, _, c in ROWS])
def test_authority_receives_the_mission_parking_bay(tmp_path, monkeypatch, task, argument, case):
    built, _ = assemble(tmp_path, monkeypatch, task, argument, case)
    def bay_for(executable):
        return [p['parking_bay'] for p in built[executable]['parameters']
                if isinstance(p, dict) and 'parking_bay' in p]
    assert bay_for('motion_authority') == bay_for('practice_mission')

@pytest.fixture
def truth_off_args(tmp_path):
    paths = {}
    for key in ('model_param', 'model_bin', 'class_names_file'):
        artifact = tmp_path / key
        artifact.write_text('assembly fixture only')
        paths[key] = str(artifact)
    detector = tmp_path / 'detector.yaml'
    detector.write_text(yaml.safe_dump({'object_detector': {'ros__parameters': paths}}))
    return dict(truth_observer='false', detector='true', observation='true', detector_params=str(detector))


def test_truth_off_has_exclusive_providers_and_sim_profile_ground(tmp_path, monkeypatch, truth_off_args):
    built, settings = assemble(tmp_path, monkeypatch, 'intermediate', None, 'normal', **truth_off_args)
    assert settings['truth_observer'] == {'enabled': False}
    assert settings['intermediate_case'] == 'nominal'
    expected = {key: 'camera' if key == 'camera_frames' else 'observation_node'
                for key in tasks.capabilities('intermediate')}
    assert settings['capability_providers'] == expected
    assert {k.removeprefix('capability_providers.'): v
            for p in built['motion_authority']['parameters'] if isinstance(p, dict)
            for k, v in p.items() if k.startswith('capability_providers.')} == expected
    assert settings['observation']['truth_reference_topics'] == []
    assert set(settings['observation']['topics']) == {
        '/perception/signs', '/perception/signals', '/perception/objects',
        '/perception/landmarks', '/perception/zones', '/perception/bays'}
    assert built['observation_node']['parameters'][-1]['route_observations'] is True
    assert built['observation_node']['parameters'][-1]['rear_axle_height'] == settings['profile']['rear_axle_height']
    assert any(p.get('route_parking_recheck') for p in built['practice_mission']['parameters'])
    required = built['session_monitor']['parameters'][0]['required_topics']
    assert '/sim/truth' in required
    assert not any(t.startswith('/sim/truth_') for t in required)
    assert '/perception/landmarks' not in required  # event, not an admission heartbeat


@pytest.mark.parametrize('overrides', [
    {'detector': 'false'}, {'observation': 'false'}, {'camera': 'false'}, {'lidar': 'false'},
    {'oracle_detections': 'true'}, {'intermediate_case': 'crosswalk'}, {'course': ''},
    {'environment': 'physical'}, {'truth_dropout': '0.1'}, {'detector_params': ''},
])
def test_truth_off_rejects_inconsistent_graph_before_writing(
        tmp_path, monkeypatch, truth_off_args, overrides):
    with pytest.raises(ValueError, match='truth_observer'):
        assemble(tmp_path, monkeypatch, 'intermediate', None, 'normal', **(truth_off_args | overrides))
    assert not (tmp_path / 'recordings').exists()


@pytest.mark.parametrize('parameter', ['signals_topic', 'route_observations', 'route_id', 'rear_axle_height'])
def test_truth_off_rejects_yaml_overrides_of_launch_owned_parameters(
        tmp_path, monkeypatch, truth_off_args, parameter):
    observation = tmp_path / 'observation.yaml'
    observation.write_text(yaml.safe_dump({'/**': {'ros__parameters': {parameter: 'wrong'}}}))
    with pytest.raises(ValueError, match=parameter):
        assemble(tmp_path, monkeypatch, 'intermediate', None, 'normal', **truth_off_args,
                 observation_params=str(observation))
    assert not (tmp_path / 'recordings').exists()


def test_truth_off_simulator_constructs_scoring_and_lamps_but_no_truth_observer(
        tmp_path, monkeypatch, truth_off_args):
    built, _ = assemble(tmp_path, monkeypatch, 'intermediate', None, 'normal', **truth_off_args)
    settings_path, = (tmp_path / 'recordings').glob('*/session.json')
    simulator = BRINGUP.parent / 'uamc_sim/launch/practice_sim.launch.py'
    spec = importlib.util.spec_from_file_location('practice_sim', simulator)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(_practice_session_settings=str(settings_path),
                                         ground=module.backdrop.DEFAULT_GROUND, sky='',
                                         headless_rendering='true', light_scheduler='true')
    with patch.object(module, 'Node', wraps=module.Node) as nodes:
        module._start(context)
    children = {call.kwargs['executable']: call.kwargs for call in nodes.call_args_list}
    assert 'truth_observer' not in children
    for name in ('route_truth', 'light_scheduler'):
        assert children[name]['parameters'][0]['session_file'] == str(settings_path)
    scoring = children['route_truth']['parameters'][0]
    matcher = built['course_matcher']['parameters'][0]
    assert all(scoring[key] == matcher[key] for key in scoring if key.startswith('route_'))
