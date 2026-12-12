"""The session scene of Qualification and Basic, derived from the course snapshot and the manifest (T8f-d).

Needs the built workspace (`course_export`, the installed course data). `test/data/legacy_*_scene.json`
are the scene JSON files the session read before the scene was derived (they are what an archived
recording's `scene` block holds): the derived scene must say the same about the course.
"""
import json
import math
from pathlib import Path

import pytest
from uamc_sim import course_world, practice_scene

SIM = Path(__file__).resolve().parents[1]


def legacy(name):
    return json.loads((SIM / f'test/data/legacy_{name}_scene.json').read_text())


@pytest.fixture(scope='module')
def derived():
    return {name: practice_scene.practice_scene(name, SIM) for name in ('qualification', 'basic')}


@pytest.mark.parametrize('name', ['qualification', 'basic'])
def test_the_derived_scene_describes_the_same_course_as_the_scene_json(derived, name):
    scene, old = derived[name], legacy(name)
    for key in ('world', 'clear_lane_width_m', 'paint_width_m'):
        assert scene[key] == old[key]
    assert scene['spawn'] == pytest.approx(old['spawn'])
    # The revision moved with the course (the manifest's, _2, since the world is drawn from the overlay).
    assert scene['scene_revision'] == old['scene_revision'].replace('_1', '_2')
    assert scene['obstacles'] == old['obstacles']


def test_the_qualification_lane_runs_edge_by_edge_through_the_arc_chords(derived):
    segments = derived['qualification']['segments']
    old = legacy('qualification')['segments']
    assert len(segments) == 40 and all(s['kind'] == 'straight' for s in segments)
    # The lane is continuous (position; each chord has its own heading) and starts and ends where the scene JSON's did.
    for earlier, later in zip(segments, segments[1:]):
        assert earlier['end'][:2] == later['start'][:2]
    assert segments[0]['start'] == pytest.approx(old[0]['start'])
    assert segments[-1]['end'] == pytest.approx(old[-1]['end'], abs=1e-6)
    # Its straights are the old ones and the chords add up to the arc to a hundredth of a millimetre.
    assert segments[0]['length_m'] == pytest.approx(2.0) and segments[-1]['length_m'] == pytest.approx(2.55)
    assert sum(s['length_m'] for s in segments[1:-1]) == pytest.approx(1.125, abs=2e-5)
    for segment in segments:
        assert segment['length_m'] == pytest.approx(math.dist(segment['start'][:2], segment['end'][:2]))


def test_the_basic_lane_is_the_one_straight_along_world_x(derived):
    segment, = derived['basic']['segments']
    assert segment == {'kind': 'straight', 'start': [-0.5, 0.0, 0.0], 'end': [7.15, 0.0, 0.0],
                       'length_m': pytest.approx(7.65)}
    assert 'basic' not in derived['qualification']


def test_the_basic_block_takes_its_geometry_from_the_overlay_and_the_rest_from_the_manifest(derived):
    basic, old = derived['basic']['basic'], legacy('basic')['basic']
    assert set(basic) == set(old) | {'events'}
    for key, value in old.items():
        assert basic[key] == pytest.approx(value), key
    assert basic['conflict_zones'] == {'intersection': 'basic_intersection', 'crosswalk': 'basic_crosswalk'}
    assert basic['events'] == {'stop_line': 'basic_stop_line', 'crosswalk': 'basic_crosswalk',
                               'finish': 'basic_finish'}
    assert basic['marks'] == 'colour'


def test_a_moved_overlay_item_moves_the_scene():
    manifest, snapshot, _ = _installed('basic')
    for landmark in snapshot['landmarks']:
        if landmark['id'] == 'basic_finish':
            landmark['x'] = 6.25
    scene = practice_scene.derive_scene(manifest, snapshot)
    assert scene['basic']['finish_x_m'] == 6.25


def _installed(name):
    from ament_index_python.packages import get_package_prefix, get_package_share_path
    return course_world.load_course_scene(
        name, SIM, get_package_share_path('uamc_course'),
        Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'))


def test_a_practice_overlay_with_two_stop_lines_is_refused():
    manifest, snapshot, _ = _installed('basic')
    snapshot['stop_lines'].append({**snapshot['stop_lines'][0], 'id': 'second'})
    with pytest.raises(course_world.SceneError, match='stop line'):
        practice_scene.derive_scene(manifest, snapshot)


def test_the_conflict_area_must_start_at_the_stop_line():
    manifest, snapshot, _ = _installed('basic')
    snapshot['zones'][0]['polygon'][0][0] = snapshot['zones'][0]['polygon'][3][0] = 1.10
    with pytest.raises(course_world.SceneError, match='conflict area'):
        practice_scene.derive_scene(manifest, snapshot)


def test_the_operator_view_of_a_practice_course_holds_its_lane_and_marks():
    for name, edges in (('qualification', 40), ('basic', 1)):
        manifest, snapshot, _ = _installed(name)
        view = practice_scene.practice_view(manifest, snapshot, SIM)
        assert view['schema'] == 'uamc.course_view/1' and view['course_id'] == snapshot['course_id']
        assert len(view['snapshot']['edges']) == edges and 'planned_route' not in view['snapshot']
        assert view['scene_manifest'] == manifest
    index = practice_scene.practice_view(*_installed('basic')[:2], SIM)['index']
    assert set(index['stop_lines']) == {'basic_stop_line'} and set(index['finish_lines']) == {'basic_finish'}
    assert index['crosswalks']['basic_crosswalk']['length_m'] == 0.27
