"""Basic scene/profile fixtures at the settings and world-rendering interfaces."""

from copy import deepcopy
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from uamc_bringup.effective_session import load
from uamc_bringup.tracker_params import load_trackers
from ament_index_python.packages import get_package_prefix, get_package_share_path
from uamc_sim import course_world
from uamc_sim.practice_scene import practice_scene


BRINGUP = Path(__file__).resolve().parents[1]
SIM = BRINGUP.parent / 'uamc_sim'


def write_world(path, effective):
    """The world a Basic session's simulator writes: the Basic practice course drawn with the
    session's obstacle, crossing and marks (what `practice_sim.launch.py` does)."""
    manifest = course_world.load_manifest('basic', SIM)
    data = get_package_share_path('uamc_course') / 'data'
    exporter = Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export')
    snapshot = course_world.export_snapshot(
        data / manifest['course']['graph'], data / manifest['course']['overlay'], exporter)
    basic = effective.scene['basic']
    course_world.write_course_world(
        SIM / 'worlds/practice_base.sdf', path, snapshot, manifest, SIM / 'textures',
        variant={'obstacle': effective.obstacle, 'crossing': basic['crossing'],
                 'style': f"basic_{basic['marks']}"})


@pytest.fixture
def inputs():
    return {
        'profile': yaml.safe_load((SIM / 'config/profile.yaml').read_text()),
        'scene': practice_scene('qualification', SIM),
        'basic_scene': practice_scene('basic', SIM),
        'limits': yaml.safe_load((BRINGUP / 'config/practice_limits.yaml').read_text()),
        'trackers': load_trackers(BRINGUP / 'config/trackers.yaml'),
        'overrides': {'task': 'basic_heat', 'obstacle': 'in_path', 'camera': True, 'lidar': True},
    }


def test_selected_variant_is_rendered_from_the_recordable_scene(inputs, tmp_path):
    inputs['overrides']['obstacle'] = 'blocked'
    effective = load(**inputs)
    assert effective.task == 'basic_heat'
    assert effective.scene['scene_revision'] == 'basic_practice_2'
    assert effective.scene['basic']['crossing'] == 'occupied'
    assert effective.parameters(session_id='basic-1')['observe_course_marks'] is True
    assert effective.parameters(session_id='basic-1')['course_crosswalk_length_m'] == pytest.approx(0.27)

    path = tmp_path / 'world.sdf'
    write_world(path, effective)
    world = ET.parse(path).find('world')
    markings = world.find("model[@name='lane']/link[@name='markings']")
    names = ('basic_stop_line', 'basic_crosswalk', 'basic_finish')
    elements = [markings.find(f"visual[@name='{name}']") for name in names]
    assert len({mark.findtext('material/diffuse') for mark in elements}) == 3
    assert [float(mark.findtext('pose').split()[0]) for mark in elements] == [1.18, 2.33, 6.03]
    assert world.find("model[@name='basic_crossing_occupant']/link/collision") is not None
    post = world.find("model[@name='basic_obstacle']")
    assert post.findtext('pose').split()[:2] == ['3.6', '-0.046']
    assert post.findtext('link/collision/geometry/box/size') == '0.03 0.014 0.31'


def test_clear_crossing_preserves_the_source_scene_and_removes_only_the_prop(inputs, tmp_path):
    source_scene = deepcopy(inputs['basic_scene'])
    inputs['overrides']['crossing'] = 'clear'
    effective = load(**inputs)
    assert inputs['basic_scene'] == source_scene
    path = tmp_path / 'world.sdf'
    write_world(path, effective)
    world = ET.parse(path).find('world')
    assert world.find("model[@name='basic_crossing_occupant']") is None
    assert world.find("model[@name='basic_obstacle']").findtext('pose').split()[:2] == ['3.6', '-0.112']
    assert world.find(".//visual[@name='basic_crosswalk']") is not None


@pytest.mark.parametrize(('key', 'value'), [
    ('crosswalk_exit_x_m', 1.75),
    ('finish_x_m', 4.98),
    ('conflict_region_width_m', float('nan')),
    ('mark_width_m', 0.45),
])
def test_invalid_basic_geometry_is_rejected_at_settings_load(inputs, key, value):
    inputs['basic_scene']['basic'][key] = value
    with pytest.raises(ValueError, match=key):
        load(**inputs)


def test_conflict_zone_ids_reach_perception_and_mission_and_must_differ(inputs):
    parameters = load(**inputs).parameters(session_id='zones')
    assert parameters['course_intersection_zone_id'] == 'basic_intersection'
    assert parameters['course_crosswalk_zone_id'] == 'basic_crosswalk'
    inputs['basic_scene']['basic']['conflict_zones']['crosswalk'] = 'basic_intersection'
    with pytest.raises(ValueError, match='conflict_zones'):
        load(**inputs)
    del inputs['basic_scene']['basic']['conflict_zones']
    with pytest.raises(ValueError, match='conflict_zones'):
        load(**inputs)


def test_task_selection_does_not_change_legacy_parameters(inputs):
    inputs['overrides'].pop('task')
    effective = load(**inputs)
    assert effective.task == 'obstacle_stop'
    assert effective.scene['scene_revision'] == 'qualification_practice_2'
    assert 'observe_course_marks' not in effective.parameters(session_id='qualification-1')


def test_run_permissions_are_resolved_and_recorded(inputs):
    inputs['overrides'].update(basic_intersection_allowed=False, basic_bypass_allowed=False)
    effective = load(**inputs)
    parameters = effective.parameters(session_id='denied')
    assert parameters['basic_intersection_allowed'] is False
    assert parameters['basic_bypass_allowed'] is False
    assert effective.scene['basic']['intersection_allowed'] is False
    assert effective.scene['basic']['bypass_allowed'] is False
    assert inputs['basic_scene']['basic']['bypass_allowed'] is True

    inputs['overrides']['basic_bypass_allowed'] = 'false'
    with pytest.raises(ValueError, match='bypass_allowed'):
        load(**inputs)


def test_basic_seek_fallbacks_leave_the_vehicle_before_unobserved_boundaries(inputs):
    effective = load(**inputs)
    parameters = effective.parameters(session_id='bounded-seek')
    assert [parameters[f'basic_{event}_search_limit_m'] for event in (
        'stop', 'crosswalk', 'obstruction', 'finish',
    )] == [0.70, 1.24, 1.18, 0.25]
    inputs['basic_scene']['basic']['crosswalk_search_limit_m'] = 1.45
    with pytest.raises(ValueError, match='crosswalk_search_limit_m'):
        load(**inputs)


def test_occluded_crossing_renders_raised_panel_with_the_removable_name(inputs, tmp_path):
    inputs['overrides']['crossing'] = 'occluded'
    effective = load(**inputs)
    assert effective.scene['basic']['crossing'] == 'occluded'
    path = tmp_path / 'world.sdf'
    write_world(path, effective)
    world = ET.parse(path).find('world')
    models = world.findall("model[@name='basic_crossing_occupant']")
    assert len(models) == 1
    assert [float(part) for part in models[0].findtext('pose').split()[:3]] == [2.135, 0.19, 0.27]
    assert models[0].findtext('link/collision/geometry/box/size') == '0.05 0.1 0.08'
    assert world.find(".//visual[@name='basic_crosswalk']") is not None


@pytest.mark.parametrize(('key', 'value'), [
    ('pose', [2.31, 0.19, 0.0]),  # In the declared crossing.
    ('pose', [2.135, 0.15, 0.0]),  # Inside the straight footprint.
    ('base_z_m', 0.18),  # Below the camera lens.
    ('base_z_m', 0.27),  # Above the scan plane.
])
def test_occluder_needs_physical_lane_separation_and_lidar_only_height(inputs, key, value):
    inputs['overrides']['crossing'] = 'occluded'
    inputs['basic_scene']['basic']['crossing_occluder'][key] = value
    with pytest.raises(ValueError, match='crossing_occluder'):
        load(**inputs)


def test_basic_selects_the_lane_tracker_and_keeps_the_bypass_on_pure_pursuit(inputs):
    default = load(**inputs).tracker_snapshot()
    assert default['lane']['selection'] == default['bypass']['selection'] == 'lane_steering'
    inputs['overrides']['tracker'] = 'rpp'
    selected = load(**inputs).tracker_snapshot()
    assert selected['lane']['selection'] == 'rpp'
    assert selected['bypass'] == default['bypass']


def test_basic_selects_the_bypass_tracker_apart_from_the_lane_tracker(inputs):
    inputs['overrides']['bypass_tracker'] = 'rpp'
    selected = load(**inputs).tracker_snapshot()
    assert selected['bypass']['selection'] == 'rpp'
    assert selected['lane']['selection'] == 'lane_steering'


def test_unknown_tracker_is_rejected_for_basic_too(inputs):
    inputs['overrides']['tracker'] = 'nonsense'
    with pytest.raises(ValueError, match='unknown tracker'):
        load(**inputs)


def test_marks_default_to_colour_and_say_so_in_the_parameters(inputs):
    effective = load(**inputs)
    parameters = effective.parameters(session_id='colour')
    assert effective.scene['basic']['marks'] == 'colour'
    assert parameters['course_mark_paint'] == 'colour'
    assert parameters['publish_landmarks'] is False


def test_white_variant_is_a_selection_of_the_same_scene_and_turns_on_white_detection(inputs, tmp_path):
    source_scene = deepcopy(inputs['basic_scene'])
    inputs['overrides']['marks'] = 'white'
    effective = load(**inputs)
    assert inputs['basic_scene'] == source_scene
    # Same scene, same event geometry; only the paint differs.
    assert effective.scene['scene_revision'] == 'basic_practice_2'
    assert effective.scene['basic']['stop_line_x_m'] == pytest.approx(1.15)
    parameters = effective.parameters(session_id='white')
    assert parameters['course_mark_paint'] == 'white'
    assert parameters['publish_landmarks'] is True
    assert parameters['observe_course_marks'] is True

    path = tmp_path / 'world.sdf'
    write_world(path, effective)
    markings = ET.parse(path).find("world/model[@name='lane']/link[@name='markings']")
    visual = {v.get('name'): v for v in markings.findall('visual')}
    lane_paint = visual['left_1'].findtext('material/diffuse')
    assert visual['basic_stop_line'].findtext('material/diffuse') == lane_paint
    assert 'basic_crosswalk' not in visual
    stripes = [visual[f'basic_crosswalk_{i}'] for i in range(3)]
    assert {v.findtext('material/diffuse') for v in stripes} == {lane_paint}
    # The crosswalk's near edge is where the colour variant's mark began (x = 2.30 m), and the
    # stripes end inside its declared region (through x = 2.57 m).
    centres = [float(v.findtext('pose').split()[0]) for v in stripes]
    depths = [float(v.findtext('geometry/box/size').split()[0]) for v in stripes]
    assert centres[0] - depths[0] / 2 == pytest.approx(2.30)
    assert centres[-1] + depths[-1] / 2 <= 2.57 + 1e-9
    assert all(b - a > d for a, b, d in zip(centres, centres[1:], depths))
    # The finish keeps its magenta paint.
    assert visual['basic_finish'].findtext('material/diffuse') != lane_paint


@pytest.mark.parametrize('marks', ['green', 'WHITE', ''])
def test_unknown_marks_selection_is_rejected(inputs, marks):
    inputs['overrides']['marks'] = marks
    with pytest.raises(ValueError, match='marks'):
        load(**inputs)


def test_marks_selection_belongs_to_the_basic_task(inputs):
    inputs['overrides'].pop('task')
    inputs['overrides']['marks'] = 'white'
    with pytest.raises(ValueError, match='marks'):
        load(**inputs)


@pytest.mark.parametrize(('key', 'value'), [
    ('count', 2),  # fewer than a crosswalk's three stripes
    ('count', 4),  # runs past the crossing's exit
    ('stripe_depth_m', 0.11),  # stripes touch
    ('pitch_m', 0.20),  # runs past the crossing's exit
])
def test_white_crosswalk_must_fit_its_region_with_gaps(inputs, key, value):
    inputs['overrides']['marks'] = 'white'
    inputs['basic_scene']['basic']['white_crosswalk'][key] = value
    with pytest.raises(ValueError, match='white_crosswalk'):
        load(**inputs)


def test_a_missing_basic_task_number_is_refused_by_name(inputs):
    del inputs['basic_scene']['basic']['bypass_length_m']
    with pytest.raises(ValueError, match='bypass_length_m'):
        load(**inputs)


@pytest.mark.parametrize(('edit', 'message'), [
    (lambda events: events.update(finish='basic_stop_line'), 'different IDs'),
    (lambda events: events.update(crosswalk='basic_other'), r'events.crosswalk.*conflict_zones'),
    (lambda events: events.pop('finish'), r'events.*finish'),
    (lambda events: events.update(stop_line=''), r'events.stop_line'),
])
def test_the_events_name_three_different_overlay_items_and_the_crossing_of_the_conflict_zones(
        inputs, edit, message):
    edit(inputs['basic_scene']['basic']['events'])
    with pytest.raises(ValueError, match=message):
        load(**inputs)
