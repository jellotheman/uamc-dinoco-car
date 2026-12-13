"""World writer: a small snapshot gives the expected entities at the expected poses."""
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from uamc_sim import course_world, track_paint

SIM = Path(__file__).resolve().parents[1]
BASE = SIM / 'worlds/practice_base.sdf'
TEXTURES = SIM / 'textures'


def snapshot(side='keep_left'):
    """One straight road 3 m east, then a junction-free second edge (dotted)."""
    return {
        'schema': 'uamc.course_snapshot/1', 'course_id': 'unit', 'revision': '1',
        'traffic_side': side,
        'nodes': [{'id': 'a', 'x': 0.0, 'y': 0.0}, {'id': 'b', 'x': 3.0, 'y': 0.0},
                  {'id': 'c', 'x': 6.0, 'y': 0.0}],
        'edges': [{'id': 1000, 'from': 'a', 'to': 'b', 'dotted': False, 'length_m': 3.0,
                   'reversed': False},
                  {'id': 1001, 'from': 'b', 'to': 'c', 'dotted': True, 'length_m': 3.0,
                   'reversed': False}],
        'starts': [{'id': 's', 'node': 'a', 'x': 0.0, 'y': 0.0, 'yaw_rad': 0.0}],
        'stop_lines': [{'id': 'sl', 'edge': 1000, 'offset_m': 2.0, 'kind': 'signal'}],
        'signals': [{'id': 'tl', 'stop_line': 'sl', 'movements': [
            {'id': 'tl_m1', 'from_edge': 1000, 'to_edge': 1001}]}],
        'crosswalks': [{'id': 'cw', 'edge': 1000, 'offset_m': 1.0, 'length_m': 0.2}],
        'signs': [{'id': 'sg', 'type': 'stop', 'edge': 1000, 'offset_m': 1.5}],
        'parking_bays': [{'id': 'bay', 'edge': 1001, 'side': 'left', 'x': 4.5, 'y': 0.6,
                          'yaw_rad': 0.0, 'length_m': 0.8, 'width_m': 0.4, 'entry': 'either'}],
        # uamc_course places landmarks and finds junctions; the writer only draws them.
        'landmarks': [
            {'id': 'sl', 'kind': 'stop_line', 'edge': 1000, 'offset_m': 2.0, 'x': 2.0, 'y': 0.0,
             'yaw_rad': 0.0},
            {'id': 'cw', 'kind': 'crosswalk', 'edge': 1000, 'offset_m': 1.0, 'x': 1.0, 'y': 0.0,
             'yaw_rad': 0.0},
            {'id': 'sg', 'kind': 'sign', 'edge': 1000, 'offset_m': 1.5, 'x': 1.5, 'y': 0.0,
             'yaw_rad': 0.0},
            {'id': 'bay', 'kind': 'parking_bay', 'edge': 1001, 'offset_m': 1.5, 'x': 4.5,
             'y': 0.6, 'yaw_rad': 0.0}],
        'junctions': [],
        'finish_lines': [],
        'roundabouts': [], 'zones': [], 'speed_hints': [], 'closures': [],
    }


def manifest():
    return {'world': 'practice', 'style': 'course', 'ground': 'track', 'start': 's',
            'section': {'boxes': [[-1, -1, 7, 1]], 'exclude_nodes': ['zz']},
            'signals': {'tl': {'phases': [{'state': 'red', 'duration_s': 1}]}}}


def write(tmp_path, snap=None, man=None):
    out = tmp_path / 'world.sdf'
    index = course_world.write_course_world(
        BASE, out, snap or snapshot(), man or manifest(), TEXTURES)
    return ET.parse(out).getroot().find('world'), index


def pose(element):
    return [float(v) for v in element.find('pose').text.split()]


def model(world, name):
    return next(m for m in world.findall('model') if m.attrib['name'] == name)


def test_entities_are_named_by_overlay_id_at_their_poses(tmp_path):
    world, index = write(tmp_path)
    sign = model(world, 'sign_sg')
    # Keep-left: furniture stands on the left of travel (+y for travel along +x).
    assert pose(sign)[:2] == pytest.approx([1.5, course_world.SIDE_OFFSET_M])
    assert pose(sign)[5] == pytest.approx(0.0)
    head = model(world, 'signal_tl')
    assert pose(head)[:2] == pytest.approx([2.0, course_world.SIDE_OFFSET_M])
    lamps = {v.attrib['name'] for v in head.find('link').findall('visual')}
    assert {'lamp_red', 'lamp_yellow', 'lamp_green', 'housing'} == lamps
    # Stop lines, crosswalks and bays are logic objects: indexed, not drawn (the floor is the paint).
    assert all(m.attrib['name'] != 'course_markings' for m in world.findall('model'))
    assert index['stop_lines']['sl'] == {'x': 2.0, 'y': 0.0, 'yaw': 0.0, 'kind': 'signal'}
    assert index['crosswalks']['cw']['x'] == pytest.approx(1.1)
    assert index['parking_bays']['bay']['x'] == pytest.approx(4.5)
    assert index['signals']['tl']['movements'] == ['tl_m1']
    assert index['signals']['tl']['lamps']['red'] == 'lamp_red'
    assert index['spawn'] == {'start': 's', 'x': 0.0, 'y': 0.0, 'z': 0.052, 'yaw': 0.0}


def test_parked_cars_of_the_manifest_stand_as_static_boxes_in_a_course_scene(tmp_path):
    cars = [{'name': 'parked_bay', 'pose': [4.5, 0.6, 0.0], 'size_m': [0.36, 0.2, 0.1]}]
    world, _ = write(tmp_path, man={**manifest(), 'parked_cars': cars})
    car = model(world, 'parked_bay')
    assert car.find('static').text == 'true'
    assert pose(car) == pytest.approx([4.5, 0.6, 0.05, 0.0, 0.0, 0.0])
    assert car.find('link/collision/geometry/box/size').text.split() == ['0.36', '0.2', '0.1']
    # A scene without them draws none.
    plain, _ = write(tmp_path)
    assert not [m for m in plain.findall('model') if m.attrib['name'].startswith('parked_')]


def test_route_obstacles_of_the_manifest_stand_as_static_boxes_in_a_course_scene(tmp_path):
    boxes = [{'name': 'route_obstacle', 'pose': [4.0, 0.1, 0.0], 'size_m': [0.03, 0.014, 0.31]}]
    world, _ = write(tmp_path, man={**manifest(), 'route_obstacles': boxes})
    post = model(world, 'route_obstacle')
    assert post.find('static').text == 'true'
    assert pose(post) == pytest.approx([4.0, 0.1, 0.155, 0.0, 0.0, 0.0])
    assert post.find('link/collision/geometry/box/size').text.split() == ['0.03', '0.014', '0.31']


def test_pedestrians_of_the_manifest_stand_as_static_boxes_with_collision(tmp_path):
    dolls = [{'name': 'pedestrian', 'pose': [1.2, 0.0, 0.0], 'size_m': [0.05, 0.05, 0.25]}]
    world, _ = write(tmp_path, man={**manifest(), 'pedestrians': dolls})
    doll = model(world, 'pedestrian')
    assert doll.find('static').text == 'true'
    assert pose(doll) == pytest.approx([1.2, 0.0, 0.125, 0.0, 0.0, 0.0])
    assert doll.find('link/collision/geometry/box/size').text.split() == ['0.05', '0.05', '0.25']
    plain, _ = write(tmp_path)
    assert not [m for m in plain.findall('model') if m.attrib['name'] == 'pedestrian']


def test_sign_face_carries_the_texture_and_looks_at_the_car(tmp_path):
    world, _ = write(tmp_path)
    face = next(v for v in model(world, 'sign_sg').find('link').findall('visual')
                if v.attrib['name'] == 'face')
    assert Path(face.find('material/pbr/metal/albedo_map').text) == TEXTURES / 'stop.png'
    assert face.find('geometry/box/size').text.split()[0] == '0.002'


def test_signal_head_can_be_placed_forward_of_its_stop_line(tmp_path):
    scene = manifest()
    scene['signals']['tl']['head_forward_m'] = 0.35
    world, index = write(tmp_path, man=scene)
    assert pose(model(world, 'signal_tl'))[:2] == pytest.approx([2.35, 0.30])
    assert index['signals']['tl']['x'] == pytest.approx(2.35)
    assert index['stop_lines']['sl']['x'] == pytest.approx(2.0)


def test_keep_left_mirrors_keep_right(tmp_path):
    (tmp_path / 'l').mkdir()
    (tmp_path / 'r').mkdir()
    left, _ = write(tmp_path / 'l', snapshot('keep_left'))
    right, _ = write(tmp_path / 'r', snapshot('keep_right'))
    for name in ('sign_sg', 'signal_tl'):
        assert pose(model(left, name))[1] == pytest.approx(course_world.SIDE_OFFSET_M)
        assert pose(model(right, name))[1] == pytest.approx(-course_world.SIDE_OFFSET_M)


def floor_visuals(world):
    link = model(world, 'ground').find('link')
    return [v for v in link.findall('visual') if v.attrib['name'] != 'far_ground']


def test_the_floor_is_the_organisers_paint_in_tiles_covering_the_section(tmp_path):
    world, index = write(tmp_path)
    x0, y0, x1, y1 = index['bounds']
    assert (x0, x1) == (-1.0, 7.0)
    ground = model(world, 'ground')
    # Collision stays one plane over the bounds; the visual is one textured quad per tile.
    size = ground.find('link/collision/geometry/plane/size').text.split()
    assert [float(s) for s in size] == pytest.approx([x1 - x0, y1 - y0])
    visuals = floor_visuals(world)
    assert visuals and all(v.attrib['name'].startswith('floor_') for v in visuals)
    origin = pose(ground)[:2]
    covered = []
    for v in visuals:
        col, row = (int(n) for n in v.attrib['name'].split('_')[1:])
        cx, cy = pose(v)[0] + origin[0], pose(v)[1] + origin[1]
        assert (cx, cy) == pytest.approx(track_paint.FloorTile(col, row, 0, Path()).centre)
        texture = Path(v.find('material/pbr/metal/albedo_map').text)
        assert texture.is_absolute() and texture.is_file()
        assert Path(v.find('geometry/mesh/uri').text.removeprefix('file://')).is_file()
        covered.append(((col) * track_paint.BLOCK_M, row * track_paint.BLOCK_M,
                        (col + 1) * track_paint.BLOCK_M, (row + 1) * track_paint.BLOCK_M))
    assert min(b[0] for b in covered) <= x0 and max(b[2] for b in covered) >= x1
    assert min(b[1] for b in covered) <= y0 and max(b[3] for b in covered) >= y1
    assert index['paint']['tiles'] == len(visuals)


def test_signs_use_the_organisers_pole_and_base_and_the_drawn_face_height(tmp_path):
    world, _ = write(tmp_path)
    link = model(world, 'sign_sg').find('link')
    parts = {v.attrib['name']: v for v in link.findall('visual')}
    assert set(parts) == {'base', 'pole', 'face'}
    for name, stl in (('base', 'SignPole_Base.STL'), ('pole', 'SignPole.STL')):
        uri = Path(parts[name].find('geometry/mesh/uri').text.removeprefix('file://'))
        assert uri.name == stl and uri.is_file()
        assert parts[name].find('geometry/mesh/scale').text == '0.001 0.001 0.001'
    # Organiser drawing: face top 205 mm, so a 60 mm face is centred at 175 mm.
    assert pose(parts['face'])[2] + course_world.SIGN_FACE_M / 2 == pytest.approx(0.205)


def test_section_must_cover_overlay_items(tmp_path):
    man = copy.deepcopy(manifest())
    man['section']['boxes'] = [[-1, -1, 3.5, 1]]
    with pytest.raises(course_world.SceneError, match='does not cover'):
        write(tmp_path, snapshot(), man)


def test_excluded_nodes_cannot_be_drawn(tmp_path):
    man = copy.deepcopy(manifest())
    man['section']['exclude_nodes'] = ['b']
    with pytest.raises(course_world.SceneError, match='excluded nodes'):
        write(tmp_path, snapshot(), man)


def test_every_signal_needs_a_schedule(tmp_path):
    man = copy.deepcopy(manifest())
    man['signals'] = {}
    with pytest.raises(course_world.SceneError, match='schedules'):
        write(tmp_path, snapshot(), man)


def test_sign_without_a_texture_is_an_error(tmp_path):
    snap = snapshot()
    snap['signs'][0]['type'] = 'no_such_sign'
    with pytest.raises(course_world.SceneError, match='No texture'):
        write(tmp_path, snap)


def test_the_manifest_path_is_built_in_one_place():
    path = course_world.manifest_path('intermediate', SIM)
    assert path == SIM / 'config/course_intermediate.json'
    assert course_world.load_manifest('intermediate', SIM)['world'] == 'practice'


def test_default_ground_and_sky_arguments_leave_the_world_byte_identical(tmp_path):
    plain = tmp_path / 'plain.sdf'
    explicit = tmp_path / 'explicit.sdf'
    course_world.write_course_world(BASE, plain, snapshot(), manifest(), TEXTURES)
    course_world.write_course_world(BASE, explicit, snapshot(), manifest(), TEXTURES, ground=None, sky=False)
    assert plain.read_bytes() == explicit.read_bytes()
    assert b'<sky' not in plain.read_bytes()


def test_a_prepared_ground_and_the_sky_change_only_the_floor_textures_and_the_scene(tmp_path):
    from uamc_sim import backdrop
    import cv2
    import numpy as np
    albedo = tmp_path / 'a.png'
    cv2.imwrite(str(albedo), np.full((64, 64, 3), (10, 200, 30), np.uint8))
    prepared = backdrop.PreparedGround('asphalt', 0.5, albedo, tmp_path / 'n.jpg', tmp_path / 'r.jpg')
    (tmp_path / 'plain').mkdir()
    plain, _ = write(tmp_path / 'plain')
    out = tmp_path / 'looks.sdf'
    course_world.write_course_world(BASE, out, snapshot(), manifest(), TEXTURES, ground=prepared, sky=True,
                                    ground_dir=tmp_path / 'ground')
    world = ET.parse(out).getroot().find('world')
    assert model(world, 'ground').find('link/collision/geometry/plane') is not None
    assert world.find('scene/sky') is not None
    textures = [Path(v.find('material/pbr/metal/albedo_map').text) for v in floor_visuals(world)]
    assert all(t.parent == (tmp_path / 'ground').resolve() for t in textures)
    # The ground shows through where there is no paint (the albedo's BGR 10, 200, 30).
    corner = cv2.imread(str(textures[0]))
    assert tuple(int(v) for v in np.median(corner.reshape(-1, 3), axis=0)) == (10, 200, 30)
    # signs and signals are the same as without the looks
    for name in ('sign_sg', 'signal_tl'):
        assert ET.tostring(model(world, name)) == ET.tostring(model(plain, name))
