"""The launch layer reads the task registry the C++ definitions write (uamc_task)."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from uamc_task import tasks


def test_the_registry_lists_tasks_with_their_launch_names():
    assert tasks.known_ids() == ('obstacle_stop', 'basic_heat', 'signal_junction', 'roundabout', 'parking', 'intermediate')
    assert tasks.launch_names() == ('obstacle_stop', 'qualification', 'basic_heat', 'signal_junction', 'roundabout', 'parking',
                                   'intermediate')


def test_an_alias_resolves_to_the_task_id_and_unknown_names_pass_through():
    assert tasks.canonical('qualification') == 'obstacle_stop'
    assert tasks.canonical('basic_heat') == 'basic_heat'
    assert tasks.canonical('unknown') == 'unknown'
    assert tasks.find('unknown') is None


def test_the_flags_replace_the_task_name_checks():
    assert tasks.course_marks('basic_heat') and not tasks.course_marks('obstacle_stop')
    assert tasks.physical('qualification') and tasks.physical('obstacle_stop')
    assert not tasks.physical('basic_heat')
    assert not tasks.physical('signal_junction')
    assert not tasks.physical('roundabout')
    assert not tasks.physical('parking')
    assert not tasks.physical('intermediate')
    assert not tasks.course_marks('unknown') and not tasks.physical('unknown')


def test_the_registry_file_names_the_handlers_of_each_task():
    path = Path(get_package_share_directory('uamc_task')) / 'tasks.json'
    entries = {entry['id']: entry for entry in json.loads(path.read_text())['tasks']}
    assert entries['obstacle_stop']['handlers'] == ['obstacle_stop']
    assert entries['basic_heat']['handlers'] == ['stop_line', 'crosswalk', 'bypass', 'finish_marker']
    assert entries['signal_junction']['handlers'] == ['signal', 'route_finish']
    assert entries['intermediate']['handlers'] == ['crosswalk', 'signal', 'roundabout', 'bypass', 'parking']


def test_capabilities_match_the_registry_and_aliases():
    assert tasks.capabilities('qualification') == ()
    assert tasks.capabilities('basic_heat') == ()
    assert tasks.capabilities('parking') == ('camera_frames', 'route_landmarks', 'bay_occupancy')
    assert tasks.capabilities('roundabout') == ('camera_frames', 'route_landmarks', 'conflict_occupancy')
    assert tasks.capabilities('signal_junction') == ('camera_frames', 'route_landmarks', 'signal_state',
                                                     'conflict_occupancy')
    assert tasks.capabilities('intermediate') == ('camera_frames', 'route_landmarks', 'signal_state',
                                                  'conflict_occupancy', 'bay_occupancy')


def test_the_bay_pose_criteria_come_from_the_parking_task_definition():
    criteria = tasks.bay_pose('parking')
    assert criteria['min_clearance_m'] == 0.01
    assert criteria['max_heading_deg'] == 8.0
    assert tasks.bay_pose('intermediate') == criteria
    assert tasks.bay_pose('signal_junction') is None
    assert tasks.bay_pose('unknown') is None
