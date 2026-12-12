"""World writer: a small snapshot gives the expected entities at the expected poses."""
import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from uamc_sim import course_world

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
        'roundabouts': [], 'zones': [], 'speed_hints': [], 'closures': [],
    }


def manifest():
    return {'world': 'practice', 'start': 's',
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


def visuals(world):
    link = model(world, 'course_markings').find('link')
    return {v.attrib['name']: pose(v) for v in link.findall('visual')}


def ends(world, name):
    """Both end points of a marking box."""
    link = model(world, 'course_markings').find('link')
    v = next(v for v in link.findall('visual') if v.attrib['name'] == name)
    x, y, _, _, _, yaw = pose(v)
    half = float(v.find('geometry/box/size').text.split()[0]) / 2
    return ((x - half * math.cos(yaw), y - half * math.sin(yaw)),
            (x + half * math.cos(yaw), y + half * math.sin(yaw)))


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
    marks = visuals(world)
    assert marks['stop_sl'][:2] == pytest.approx([2.0, 0.0])
    assert [n for n in marks if n.startswith('cw_cw_')] and len(
        [n for n in marks if n.startswith('cw_cw_')]) == 9
    assert len([n for n in marks if n.startswith('bay_bay_')]) == 4
    assert index['signals']['tl']['movements'] == ['tl_m1']
    assert index['signals']['tl']['lamps']['red'] == 'lamp_red'
    assert index['spawn'] == {'start': 's', 'x': 0.0, 'y': 0.0, 'z': 0.052, 'yaw': 0.0}


def test_sign_face_carries_the_texture_and_looks_at_the_car(tmp_path):
    world, _ = write(tmp_path)
    face = next(v for v in model(world, 'sign_sg').find('link').findall('visual')
                if v.attrib['name'] == 'face')
    assert Path(face.find('material/pbr/metal/albedo_map').text) == TEXTURES / 'stop.png'
    assert face.find('geometry/box/size').text.split()[0] == '0.002'


def test_keep_left_mirrors_keep_right(tmp_path):
    (tmp_path / 'l').mkdir()
    (tmp_path / 'r').mkdir()
    left, _ = write(tmp_path / 'l', snapshot('keep_left'))
    right, _ = write(tmp_path / 'r', snapshot('keep_right'))
    for name in ('sign_sg', 'signal_tl'):
        assert pose(model(left, name))[1] == pytest.approx(course_world.SIDE_OFFSET_M)
        assert pose(model(right, name))[1] == pytest.approx(-course_world.SIDE_OFFSET_M)


def test_dashes_are_on_the_oncoming_side(tmp_path):
    for side, expected_y in (('keep_left', -course_world.LINE_OFFSET_M),
                             ('keep_right', course_world.LINE_OFFSET_M)):
        d = tmp_path / side
        d.mkdir()
        world, _ = write(d, snapshot(side))
        marks = visuals(world)
        # Edge 1001 is dotted: dashes (many short pieces) on the centre side, one solid on the other.
        by_side = {}
        for n, p in marks.items():
            if n.startswith('lane_1001_'):
                by_side.setdefault(round(p[1], 3), []).append(p)
        assert len(by_side[round(expected_y, 3)]) > 10
        assert len(by_side[round(-expected_y, 3)]) == 1


def test_lane_lines_straddle_the_edge_and_the_ground_covers_the_section(tmp_path):
    world, index = write(tmp_path)
    ys = {round(p[1], 3) for n, p in visuals(world).items() if n.startswith('lane_1000')}
    assert ys == {round(course_world.LINE_OFFSET_M, 3), round(-course_world.LINE_OFFSET_M, 3)}
    x0, y0, x1, y1 = index['bounds']
    assert (x0, x1) == (-1.0, 7.0)
    size = model(world, 'ground').find('link/visual/geometry/plane/size').text.split()
    assert [float(s) for s in size] == pytest.approx([x1 - x0, y1 - y0])


def test_junction_clears_lane_paint(tmp_path):
    snap = snapshot()
    # Three nodes at one point (c, j0, j1) make a junction centre; paint stops short of it.
    snap['nodes'] += [{'id': 'j0', 'x': 6.0, 'y': 0.0}, {'id': 'j1', 'x': 6.0, 'y': 0.0},
                      {'id': 'd', 'x': 8.0, 'y': 0.0}, {'id': 'e', 'x': 6.0, 'y': 2.0}]
    snap['edges'] += [{'id': 1002, 'from': 'j0', 'to': 'd', 'dotted': False, 'length_m': 2.0,
                       'reversed': False},
                      {'id': 1003, 'from': 'j1', 'to': 'e', 'dotted': False, 'length_m': 2.0,
                       'reversed': False}]
    snap['junctions'] = [{'x': 6.0, 'y': 0.0, 'nodes': ['c', 'j0', 'j1']}]
    man = manifest()
    man['section']['boxes'] = [[-1, -1, 9, 3]]
    world, _ = write(tmp_path, snap, man)
    inbound = [e for n in visuals(world) if n.startswith('lane_1001_') for e in ends(world, n)]
    outbound = [e for n in visuals(world) if n.startswith('lane_1002_') for e in ends(world, n)]
    assert max(x for x, _ in inbound) < 6.0
    assert all(math.dist(p, (6.0, 0.0)) >= course_world.JUNCTION_CLEAR_M - 0.02
               for p in inbound + outbound)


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


def test_ring_leaves_a_gap_in_the_outer_line_at_a_port(tmp_path):
    # Three ring edges (counter-clockwise on a 0.7 m circle) and a road leaving node r0.
    r = 0.7
    nodes = [{'id': f'r{i}', 'x': 10 + r * math.cos(i * math.pi / 2),
              'y': r * math.sin(i * math.pi / 2)} for i in range(4)]
    nodes.append({'id': 'out', 'x': 11.5, 'y': 0.0})
    edges = [{'id': 2000 + i, 'from': f'r{i}', 'to': f'r{(i + 1) % 4}', 'dotted': False,
              'length_m': 1.0, 'reversed': False} for i in range(3)]
    edges.append({'id': 2010, 'from': 'r0', 'to': 'out', 'dotted': False, 'length_m': 0.8,
                  'reversed': False})
    snap = snapshot()
    snap['nodes'] += nodes
    snap['edges'] += edges
    snap['roundabouts'] = [{'id': 'rb', 'ring_zone': '', 'ring_edges': [2000, 2001, 2002],
                            'entries': [], 'exits': [], 'centre_x': 10.0, 'centre_y': 0.0,
                            'radius_m': r}]
    man = manifest()
    man['section']['boxes'] = [[-1, -1, 12, 2]]
    world, _ = write(tmp_path, snap, man)
    port = (10 + r, 0.0)
    # Travel is counter-clockwise, so the right-hand line is the outer one.
    outer = [min(math.dist(e, port) for e in ends(world, n))
             for n in visuals(world) if n.startswith('lane_2000_R_')]
    inner = [min(math.dist(e, port) for e in ends(world, n))
             for n in visuals(world) if n.startswith('lane_2000_L_')]
    assert min(outer) >= course_world.RING_PORT_CLEAR_M - 0.05
    assert min(inner) < 0.25
    # The spur road's paint stops short of the ring.
    spur = [min(math.dist(e, port) for e in ends(world, n))
            for n in visuals(world) if n.startswith('lane_2010_')]
    assert min(spur) >= course_world.SPUR_CLEAR_M - 0.05


def test_a_junction_outside_the_section_does_not_clear_paint(tmp_path):
    # The snapshot lists every junction of the graph; only those the section holds three nodes of
    # clear paint (a road passed straight beside a junction the section does not contain).
    snap = snapshot()
    snap['junctions'] = [{'x': 3.0, 'y': 0.0, 'nodes': ['b', 'x1', 'x2']}]
    world, _ = write(tmp_path, snap)
    inbound = [e for n in visuals(world) if n.startswith('lane_1000_') for e in ends(world, n)]
    assert max(x for x, _ in inbound) > 2.9
    assert course_world.section_junctions(snap, ['a', 'b', 'c']) == []
    assert len(course_world.section_junctions(snap, ['b', 'x1', 'x2'])) == 1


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
    assert b'<sky' not in plain.read_bytes() and b'<mesh' not in plain.read_bytes()


def test_a_prepared_ground_and_the_sky_change_only_the_ground_visual_and_the_scene(tmp_path):
    from uamc_sim import backdrop
    prepared = backdrop.PreparedGround('asphalt', 0.5, tmp_path / 'a.jpg', tmp_path / 'n.jpg', tmp_path / 'r.jpg')
    plain, _ = write(tmp_path)
    out = tmp_path / 'looks.sdf'
    course_world.write_course_world(BASE, out, snapshot(), manifest(), TEXTURES, ground=prepared, sky=True,
                                    ground_dir=tmp_path / 'ground')
    world = ET.parse(out).getroot().find('world')
    ground = model(world, 'ground')
    assert ground.find('link/visual/geometry/mesh') is not None
    assert ground.find('link/collision/geometry/plane') is not None
    assert world.find('scene/sky') is not None
    assert (tmp_path / 'ground/ground.obj').is_file()
    # lane paint, signs and signals are the same as without the looks
    for name in ('course_markings', 'sign_sg', 'signal_tl'):
        assert ET.tostring(model(world, name)) == ET.tostring(model(plain, name))
