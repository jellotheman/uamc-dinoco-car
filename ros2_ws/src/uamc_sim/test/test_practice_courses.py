"""The Qualification and Basic practice worlds drawn from their overlay courses (T8f-d).

Needs the built workspace (`course_export`, the installed course data). Their geometry was
proved equal to the old scene writer's (`scene.py`, deleted in T8f-d step 3) by top-down renders of
every variant (Basic pixel-identical; Qualification one-pixel fringes). That writer's output is
frozen in `test/data/practice_world_reference.json` (`test/freeze_practice_reference.py` made it) and
the last block of tests compares every variant with it, so a change cannot move a mark unnoticed.
"""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_path
import cv2
import numpy as np
import pytest
from uamc_sim import course_world, topdown

SIM = Path(__file__).resolve().parents[1]
BASE = SIM / 'worlds/practice_base.sdf'
TEXTURES = SIM / 'textures'
WHITE = '0.96 0.96 0.94 1'


def snapshot_of(name):
    manifest = course_world.load_manifest(name, SIM)
    data = get_package_share_path('uamc_course') / 'data'
    exporter = Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export')
    return manifest, course_world.export_snapshot(
        data / manifest['course']['graph'], data / manifest['course']['overlay'], exporter)


def write(tmp_path, name, **variant):
    manifest, snapshot = snapshot_of(name)
    path = tmp_path / f'{name}.sdf'
    index = course_world.write_course_world(BASE, path, snapshot, manifest, TEXTURES, variant=variant)
    return ET.parse(path).getroot().find('world'), index


def numbers(element, tag):
    return [float(v) for v in element.find(tag).text.split()]


def visuals(world, model_name='lane'):
    model = next(m for m in world.findall('model') if m.attrib['name'] == model_name)
    return {v.attrib['name']: v for v in model.iter('visual')}


def models(world):
    return {m.attrib['name'] for m in world.findall('model')}


def test_the_practice_manifests_are_practice_courses_on_the_base_ground():
    for name in ('qualification', 'basic'):
        manifest = course_world.load_manifest(name, SIM)
        assert manifest['ground'] == 'base' and not course_world.is_course_scene(manifest)
    assert course_world.is_course_scene(course_world.load_manifest('intermediate', SIM))


def test_the_practice_world_keeps_the_base_ground_and_has_no_floor_tiles(tmp_path):
    world, index = write(tmp_path, 'basic', obstacle='absent', crossing='clear')

    def ground_of(root):
        model = next(m for m in root.findall('model') if m.attrib['name'] == 'ground')
        return [(e.tag, e.attrib.get('name'), (e.text or '').strip()) for e in model.iter()]

    assert ground_of(world) == ground_of(ET.parse(BASE).getroot().find('world'))
    assert 'floor_tile' not in ET.tostring(world, encoding='unicode')


def test_the_lane_lines_run_along_the_straight_graph_edge_either_side_of_the_centre(tmp_path):
    world, _ = write(tmp_path, 'basic', obstacle='absent', crossing='clear')
    left, right = visuals(world)['left_1'], visuals(world)['right_1']
    # Centre line y = 0 from x = -0.5 to 7.15; lines (0.35 + 0.02) / 2 = 0.185 m off it, 2 cm wide.
    assert numbers(left, 'pose')[:2] == pytest.approx([3.325, 0.185])
    assert numbers(right, 'pose')[:2] == pytest.approx([3.325, -0.185])
    assert numbers(left, 'geometry/box/size') == pytest.approx([7.65 + 0.001, 0.02, 0.001])


def test_basic_marks_sit_at_their_overlay_items_in_colour(tmp_path):
    world, index = write(tmp_path, 'basic', obstacle='absent', crossing='clear')
    marks = visuals(world)
    assert {n for n in marks if n.startswith('basic_')} == {'basic_stop_line', 'basic_crosswalk', 'basic_finish'}
    for name, x in (('basic_stop_line', 1.15), ('basic_crosswalk', 2.30), ('basic_finish', 6.00)):
        assert numbers(marks[name], 'pose')[:2] == pytest.approx([x + 0.03, 0.0])
        assert numbers(marks[name], 'geometry/box/size') == pytest.approx([0.06, 0.28, 0.001])
    assert marks['basic_stop_line'].find('material/diffuse').text == '0.035 0.12 0.82 1'
    assert marks['basic_crosswalk'].find('material/diffuse').text == '0.05 0.66 0.09 1'
    assert marks['basic_finish'].find('material/diffuse').text == '0.73 0.037 0.78 1'
    assert index['stop_lines']['basic_stop_line']['x'] == pytest.approx(1.15)
    assert index['crosswalks']['basic_crosswalk']['x'] == pytest.approx(2.30 + 0.27 / 2)
    assert index['finish_lines']['basic_finish']['x'] == pytest.approx(6.0)
    assert index['spawn']['x'] == pytest.approx(0.0) and index['spawn']['z'] == pytest.approx(0.052)


def test_white_basic_marks_are_one_stop_bar_and_three_crosswalk_stripes(tmp_path):
    world, _ = write(tmp_path, 'basic', obstacle='absent', crossing='clear', style='basic_white')
    marks = visuals(world)
    assert {n for n in marks if n.startswith('basic_')} == {
        'basic_stop_line', 'basic_crosswalk_0', 'basic_crosswalk_1', 'basic_crosswalk_2', 'basic_finish'}
    for index, edge in enumerate((2.30, 2.41, 2.52)):
        stripe = marks[f'basic_crosswalk_{index}']
        assert numbers(stripe, 'pose')[0] == pytest.approx(edge + 0.025)
        assert numbers(stripe, 'geometry/box/size')[0] == pytest.approx(0.05)
        assert stripe.find('material/diffuse').text == WHITE
    assert marks['basic_stop_line'].find('material/diffuse').text == WHITE
    assert marks['basic_finish'].find('material/diffuse').text == '0.73 0.037 0.78 1'


def test_qualification_draws_only_lane_lines_and_the_chosen_obstacle(tmp_path):
    world, index = write(tmp_path, 'qualification', obstacle='in_path')
    lines = visuals(world)
    assert len(lines) == 2 * 40 and all(n.startswith(('left_', 'right_')) for n in lines)
    assert 'practice_obstacle' in models(world)
    assert not index['stop_lines'] and not index['crosswalks'] and not index['finish_lines']
    absent, _ = write(tmp_path, 'qualification', obstacle='absent')
    assert 'practice_obstacle' not in models(absent)


def test_basic_props_are_the_variants_obstacle_and_crossing_box(tmp_path):
    for crossing, present in (('occupied', True), ('occluded', True), ('clear', False)):
        world, _ = write(tmp_path, 'basic', obstacle='blocked', crossing=crossing)
        assert 'basic_obstacle' in models(world)
        assert ('basic_crossing_occupant' in models(world)) is present
    occluder = next(m for m in write(tmp_path, 'basic', obstacle='absent', crossing='occluded')[0]
                    .findall('model') if m.attrib['name'] == 'basic_crossing_occupant')
    assert numbers(occluder, 'pose') == pytest.approx([2.135, 0.19, 0.23 + 0.04, 0, 0, 0])


def test_a_practice_course_needs_a_valid_variant(tmp_path):
    manifest, snapshot = snapshot_of('qualification')
    with pytest.raises(course_world.SceneError, match='variant'):
        course_world.write_course_world(BASE, tmp_path / 'q.sdf', snapshot, manifest, TEXTURES)
    with pytest.raises(course_world.SceneError, match='obstacle'):
        course_world.write_course_world(BASE, tmp_path / 'q.sdf', snapshot, manifest, TEXTURES,
                                        variant={'obstacle': 'nope'})
    with pytest.raises(course_world.SceneError, match='style'):
        course_world.write_course_world(BASE, tmp_path / 'q.sdf', snapshot, manifest, TEXTURES,
                                        variant={'obstacle': 'absent', 'style': 'course'})
    with pytest.raises(course_world.SceneError, match='ground'):
        course_world.write_course_world(BASE, tmp_path / 'q.sdf', snapshot, manifest, TEXTURES,
                                        ground=object(), variant={'obstacle': 'absent'})


def test_style_and_ground_must_agree(tmp_path):
    manifest, snapshot = snapshot_of('qualification')
    for style, ground in (('course', 'base'), ('basic_colour', 'track'), ('nope', 'base')):
        with pytest.raises(course_world.SceneError):
            course_world.write_course_world(BASE, tmp_path / 'q.sdf', snapshot,
                                            {**manifest, 'style': style, 'ground': ground}, TEXTURES,
                                            variant={'obstacle': 'absent'})


def test_the_qualification_lane_lines_follow_the_arcs_circle(tmp_path):
    world, _ = write(tmp_path, 'qualification', obstacle='absent')
    stripes = visuals(world)
    # The arc turns left about (1.5, 1.5): the left line is the inner one, 0.185 m nearer the centre.
    for side, radius in (('left', 1.5 - 0.185), ('right', 1.5 + 0.185)):
        for edge in range(2, 40):   # edges 2..39 are the chords
            x, y, _, _, _, yaw = numbers(stripes[f'{side}_{edge}'], 'pose')
            half = (numbers(stripes[f'{side}_{edge}'], 'geometry/box/size')[0] - 0.001) / 2
            for sign in (-1, 1):
                end = (x + sign * half * math.cos(yaw), y + sign * half * math.sin(yaw))
                assert math.hypot(end[0] - 1.5, end[1] - 1.5) == pytest.approx(radius, abs=2e-4)


def test_the_qualification_arc_lies_on_the_circle_of_radius_1_5(tmp_path):
    _, snapshot = snapshot_of('qualification')
    nodes = {n['id']: n for n in snapshot['nodes']}
    for edge in snapshot['edges'][1:-1]:
        node = nodes[edge['to']]
        assert math.hypot(node['x'] - 1.5, node['y'] - 1.5) == pytest.approx(1.5, abs=1e-9)


# --- until step 4 of T8f-d (the session scene derives from the snapshot and manifest) the scene
# JSON files still describe the same courses for the session, the scorers and the validator; the
# manifests must say the same thing. Remove this block with the scene JSON's duplicate numbers. ---

def scene_json(name):
    return json.loads((SIM / ('config/practice.json' if name == 'qualification'
                              else 'config/basic_practice.json')).read_text())


@pytest.mark.parametrize('name', ['qualification', 'basic'])
def test_the_manifest_repeats_the_scene_json_until_it_derives_from_it(name):
    manifest, scene = course_world.load_manifest(name, SIM), scene_json(name)
    assert manifest['lane_paint']['clear_lane_width_m'] == scene['clear_lane_width_m']
    assert manifest['lane_paint']['paint_width_m'] == scene['paint_width_m']
    assert manifest['world'] == scene['world']
    assert manifest['spawn_z_m'] == scene['spawn']['z']
    expected = {key: box for key, box in scene['obstacles'].items() if box is not None}
    assert manifest['props']['obstacles'] == expected
    if name == 'basic':
        basic = scene['basic']
        assert manifest['props']['crossing'] == {
            'occupied': basic['crossing_occupant'], 'occluded': basic['crossing_occluder']}
        assert manifest['marks']['width_m'] == basic['mark_width_m']
        assert manifest['marks']['length_m'] == basic['mark_length_m']
        assert manifest['marks']['white']['crosswalk_stripes'] == {
            'count': basic['white_crosswalk']['count'],
            'stripe_depth_m': basic['white_crosswalk']['stripe_depth_m'],
            'pitch_m': basic['white_crosswalk']['pitch_m']}


# --- the frozen reference: the worlds as the old scene writer drew them ---

REFERENCE = json.loads((SIM / 'test/data/practice_world_reference.json').read_text())


def reference_world(path, case):
    """The base world plus the reference's lane paint boxes, for `topdown.render` (the ground is there
    because the renderer's background changes how an anti-aliased edge reads as paint)."""
    tree = ET.parse(BASE)
    root = tree.getroot()
    world = root.find('world')
    link = ET.SubElement(ET.SubElement(world, 'model', name='lane'), 'link', name='markings')
    for box in REFERENCE[case]['lane']:
        visual = ET.SubElement(link, 'visual', name=box['name'])
        ET.SubElement(visual, 'pose').text = ' '.join(f'{v:.10g}' for v in box['pose'])
        geometry = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
        ET.SubElement(geometry, 'size').text = ' '.join(f'{v:.10g}' for v in box['size'])
        ET.SubElement(ET.SubElement(visual, 'material'), 'diffuse').text = box['colour']
    tree.write(path)


def new_world(tmp_path, case):
    name, obstacle, marks, crossing = case.split('/')
    variant = {'obstacle': obstacle}
    if name == 'basic':
        variant.update(crossing=crossing, style=f'basic_{marks}')
    manifest, snapshot = snapshot_of(name)
    path = tmp_path / 'course.sdf'
    course_world.write_course_world(BASE, path, snapshot, manifest, TEXTURES, variant=variant)
    return path


def new_models(path):
    world = ET.parse(path).getroot().find('world')
    found = {}
    for model in world.findall('model'):
        if model.attrib['name'] not in ('ground', 'lane'):
            found[model.attrib['name']] = {
                'pose': numbers(model, 'pose'),
                'sizes': sorted(numbers(e, 'geometry/box/size') for e in model.iter()
                                if e.tag in ('collision', 'visual'))}
    return found


@pytest.mark.parametrize('case', sorted(REFERENCE))
def test_the_worlds_props_match_the_frozen_reference_exactly(tmp_path, case):
    expected = REFERENCE[case]['models']
    found = new_models(new_world(tmp_path, case))
    assert set(found) == set(expected)
    for name, model in expected.items():
        assert found[name]['pose'] == pytest.approx(model['pose'], abs=1e-9), name
        assert found[name]['sizes'] == model['sizes'], name


@pytest.mark.parametrize('case', sorted(REFERENCE))
def test_the_worlds_paint_matches_the_frozen_reference_top_down(tmp_path, case):
    new = new_world(tmp_path, case)
    reference = tmp_path / 'reference.sdf'
    reference_world(reference, case)
    grid = (topdown.Grid(-1.0, -1.0, 8.0, 1.0, 2.0) if case.startswith('basic')
            else topdown.Grid(-1.0, -1.0, 5.5, 3.0, 2.0))
    # The reference holds the paint boxes alone (the props are compared by the test above): render
    # the new world without its props too.
    world = ET.parse(new)
    root = world.getroot()
    for model in list(root.find('world').findall('model')):
        if model.attrib['name'] not in ('ground', 'lane'):
            root.find('world').remove(model)
    lane_only = tmp_path / 'lane_only.sdf'
    world.write(lane_only)
    a, b = topdown.render(reference, grid), topdown.render(lane_only, grid)
    painted_reference, painted_new = topdown.paint_mask(a), topdown.paint_mask(b)
    assert painted_reference.sum() > 0
    agreement = topdown.paint_agreement(painted_new, painted_reference, 1)
    assert agreement.precision == 1.0 and agreement.recall == 1.0, agreement
    differing = int((a != b).any(axis=2).sum())
    if case.startswith('basic'):
        assert differing == 0   # Basic is identical to the pixel
    else:
        assert differing <= 0.002 * a.shape[0] * a.shape[1], differing


def test_the_qualification_arc_agrees_with_the_frozen_reference_to_half_a_millimetre(tmp_path):
    case = 'qualification/absent/colour/clear'
    reference = tmp_path / 'reference.sdf'
    reference_world(reference, case)
    grid = topdown.Grid(1.3, -0.3, 4.6, 2.3, 0.5)
    old_paint = topdown.paint_mask(topdown.render(reference, grid))
    new_paint = topdown.paint_mask(topdown.render(new_world(tmp_path, case), grid))
    assert topdown.paint_agreement(new_paint, old_paint, 1).precision == 1.0
    assert topdown.paint_agreement(new_paint, old_paint, 1).recall == 1.0
    difference = (old_paint ^ new_paint).astype(np.uint8)
    # A one-pixel fringe along the edges (the rasteriser; the lines' ends move under 0.5 mm along
    # the lane): nothing survives a two-pixel erosion.
    assert cv2.erode(difference, np.ones((2, 2), np.uint8)).sum() == 0
    assert difference.sum() <= 0.01 * old_paint.sum()
