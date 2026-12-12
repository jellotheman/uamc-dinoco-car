"""Write a Gazebo world from a course snapshot (sim only).

The snapshot is the JSON from `uamc_course`'s `course_export`; only T1's C++
code reads GraphML or the overlay. The scene manifest picks a section of the
graph, the start, the sign textures and the light schedules. The world frame is
the course frame, so a position in the snapshot is the same position in the
simulator and `/sim/truth` can be compared with it directly.

Everything drawn is keyed by overlay ID: model names are `sign_<id>` and
`signal_<id>`, and the returned index lists every ID with its pose.
"""
import json
import math
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_path

from uamc_sim import backdrop

CLEAR_LANE_M = 0.35
PAINT_M = 0.02
# Lane boundary lines sit this far either side of a lane centreline (an edge).
LINE_OFFSET_M = (CLEAR_LANE_M + PAINT_M) / 2
Z_MARK = 0.001
JUNCTION_CLEAR_M = 0.43   # radius around a junction centre with no lane paint
RING_PORT_CLEAR_M = 0.30  # gap in the ring's outer line at an entry or exit
SPUR_CLEAR_M = 0.22       # a road's paint stops this far from the ring
DASH_M = 0.08
DASH_GAP_M = 0.08
SIGN_FACE_M = 0.06
SIGN_FACE_Z_M = 0.20
HOUSING_SIZE_M = (0.04, 0.06, 0.24)  # depth, width, height of a signal head's housing, on the floor
SIDE_OFFSET_M = 0.30      # signs and signal heads stand this far from the lane centre
STOP_BAR_DEPTH_M = 0.04
COLOURS = ('red', 'yellow', 'green')
LAMP_Z_M = {'red': 0.20, 'yellow': 0.12, 'green': 0.04}
LAMP_OFF = {'red': (0.15, 0.0, 0.0), 'yellow': (0.15, 0.12, 0.0), 'green': (0.0, 0.15, 0.0)}
PAINT_COLOUR = '0.96 0.96 0.94 1'


class SceneError(ValueError):
    """The snapshot, manifest and section do not describe a drawable scene."""


def lamp_visual(colour):
    return f'lamp_{colour}'


def signal_model(signal_id):
    return f'signal_{signal_id}'


def sign_model(sign_id):
    return f'sign_{sign_id}'


def _fmt(values):
    return ' '.join(f'{v:.10g}' for v in values)


def _sub(parent, tag, text=None, **attrs):
    element = ET.SubElement(parent, tag, **attrs)
    if text is not None:
        element.text = text
    return element


def _material(visual, rgb):
    material = _sub(visual, 'material')
    _sub(material, 'ambient', rgb)
    _sub(material, 'diffuse', rgb)
    return material


def _box(link, name, size, pose, rgb):
    visual = _sub(link, 'visual', name=name)
    _sub(visual, 'pose', _fmt(pose))
    _sub(_sub(visual, 'geometry'), 'box').append(_text('size', _fmt(size)))
    _material(visual, rgb)
    return visual


def _text(tag, text):
    element = ET.Element(tag)
    element.text = text
    return element


def export_snapshot(graph_path, overlay_path, executable, route=None):
    """Run uamc_course's exporter and return the snapshot document. `route` is (start id, via
    nodes, to node): the document then also holds `planned_route` (edges and the drawn path),
    planned by the same code the truth observer and the course matcher use."""
    command = [str(executable), '--graph', str(graph_path), '--overlay', str(overlay_path)]
    if route is not None:
        start, via, to = route
        command += ['--route-start', start, '--route-via', ','.join(via), '--route-to', to]
    done = subprocess.run(command, capture_output=True, text=True, check=False)
    if done.returncode != 0:
        raise SceneError(f'course_export failed: {done.stderr.strip()}')
    return json.loads(done.stdout)


def manifest_path(name, sim_share=None):
    """The scene manifest of the named course: the one place its path is built. Everyone who
    needs it (the launches, the smokes, the scorer's fallback for an old recording) asks here."""
    share = Path(sim_share) if sim_share else get_package_share_path('uamc_sim')
    return share / f'config/course_{name}.json'


def load_manifest(name, sim_share=None):
    return json.loads(manifest_path(name, sim_share).read_text())


def load_course_scene(name, sim_share, course_share, exporter, with_route=False):
    """(manifest, snapshot, data_dir) of the named course scene: the manifest plus the snapshot
    its graph and overlay export to (with the manifest's planned route if `with_route`)."""
    manifest = load_manifest(name, sim_share)
    data = Path(course_share) / 'data'
    route = (manifest['start'], manifest['route']['via'], manifest['route']['to']) \
        if with_route else None
    snapshot = export_snapshot(
        data / manifest['course']['graph'], data / manifest['course']['overlay'], exporter, route)
    return manifest, snapshot, data


def course_view_for(name, sim_share=None):
    """(view, manifest, snapshot) of the named course as a session records it: the snapshot with
    the manifest's planned route, and `course_view.json`'s document built from them (see
    `course_view_document`). The one place a session's course files are assembled."""
    share = Path(sim_share) if sim_share else get_package_share_path('uamc_sim')
    manifest, snapshot, _ = load_course_scene(
        name, share, get_package_share_path('uamc_course'),
        Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'), with_route=True)
    view = course_view_document(snapshot, manifest, share / 'worlds/practice_base.sdf',
                                share / 'textures')
    return view, manifest, snapshot


def start_pose(snapshot, manifest):
    """The car's declared start (D12) in the course frame: the overlay start the manifest names."""
    start_id = manifest['start']
    for s in snapshot['starts']:
        if s['id'] == start_id:
            return {'start': start_id, 'x': s['x'], 'y': s['y'],
                    'z': manifest.get('spawn_z_m', 0.052), 'yaw': s['yaw_rad']}
    raise SceneError(f"Unknown start '{start_id}'")


# --- geometry -------------------------------------------------------------

def _sub2(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _unit(v):
    n = math.hypot(*v)
    return (v[0] / n, v[1] / n)


def _left(d):
    return (-d[1], d[0])


def _add(p, d, s):
    return (p[0] + d[0] * s, p[1] + d[1] * s)


def _clip(a, b, discs):
    """Pieces of segment a-b outside every disc (cx, cy, r)."""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    if length == 0.0:
        return []
    d = ((b[0] - a[0]) / length, (b[1] - a[1]) / length)
    cuts = []
    for cx, cy, r in discs:
        fx, fy = a[0] - cx, a[1] - cy
        t_mid = -(fx * d[0] + fy * d[1])
        miss2 = fx * fx + fy * fy - t_mid * t_mid
        if miss2 >= r * r:
            continue
        half = math.sqrt(r * r - miss2)
        cuts.append((t_mid - half, t_mid + half))
    cuts.sort()
    pieces, cursor = [], 0.0
    for start, end in cuts:
        if start > cursor:
            pieces.append((cursor, min(start, length)))
        cursor = max(cursor, end)
    if cursor < length:
        pieces.append((cursor, length))
    return [(_add(a, d, s), _add(a, d, e)) for s, e in pieces if e - s > 0.005]


def _dashes(a, b):
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    d = ((b[0] - a[0]) / length, (b[1] - a[1]) / length)
    out, s = [], 0.0
    while s < length - 1e-9:
        out.append((_add(a, d, s), _add(a, d, min(s + DASH_M, length))))
        s += DASH_M + DASH_GAP_M
    return out


def section_junctions(snapshot, node_ids):
    """The snapshot's junctions that three or more of `node_ids` belong to: the ones a section
    (a part of the graph) actually contains."""
    nodes = set(node_ids)
    return [j for j in snapshot['junctions'] if len(nodes & set(j['nodes'])) >= 3]


# --- the writer -----------------------------------------------------------

class CourseWorld:
    """One drawable scene: a section of a snapshot plus the manifest's extras."""

    def __init__(self, snapshot, manifest):
        if snapshot.get('schema') != 'uamc.course_snapshot/1':
            raise SceneError('Unsupported course snapshot schema')
        self.snapshot = snapshot
        self.manifest = manifest
        self.keep_left = snapshot['traffic_side'] == 'keep_left'
        self.nodes = {n['id']: (n['x'], n['y']) for n in snapshot['nodes']}
        self.edges = {e['id']: e for e in snapshot['edges']}
        self.landmarks = {landmark['id']: landmark for landmark in snapshot['landmarks']}
        self.boxes = [tuple(b) for b in manifest['section']['boxes']]
        self.section_edges = [
            e for e in snapshot['edges']
            if self._in_section(self.nodes[e['from']]) and self._in_section(self.nodes[e['to']])]
        if not self.section_edges:
            raise SceneError('The section contains no edges')
        self.section_ids = {e['id'] for e in self.section_edges}
        refused = {str(n) for n in manifest['section'].get('exclude_nodes', ())}
        used = {n for e in self.section_edges for n in (e['from'], e['to'])}
        if used & refused:
            raise SceneError(f'Section uses excluded nodes {sorted(used & refused)}')
        self._check_items()

    def _in_section(self, p):
        return any(b[0] <= p[0] <= b[2] and b[1] <= p[1] <= b[3] for b in self.boxes)

    def _check_items(self):
        s = self.snapshot
        missing = []
        for kind in ('stop_lines', 'crosswalks', 'signs', 'parking_bays'):
            for item in s[kind]:
                if item['edge'] not in self.section_ids:
                    missing.append(f"{kind[:-1]} '{item['id']}' (edge {item['edge']})")
        for r in s['roundabouts']:
            for edge in r['ring_edges']:
                if edge not in self.section_ids:
                    missing.append(f"roundabout '{r['id']}' (edge {edge})")
        if missing:
            raise SceneError('Section does not cover: ' + ', '.join(missing))
        schedules = self.manifest.get('signals', {})
        ids = {sig['id'] for sig in s['signals']}
        if ids != set(schedules):
            raise SceneError(
                f'Light schedules {sorted(schedules)} do not match overlay signals {sorted(ids)}')

    def lane_point(self, landmark_id):
        """(point, travel direction) of an overlay landmark on its lane centre, as the snapshot
        places it (uamc_course owns landmark poses; the writer only draws them)."""
        landmark = self.landmarks[landmark_id]
        return ((landmark['x'], landmark['y']),
                (math.cos(landmark['yaw_rad']), math.sin(landmark['yaw_rad'])))

    def lateral_side(self):
        """+1 for the left of the travel direction, -1 for the right."""
        return 1.0 if self.keep_left else -1.0

    # lane paint
    def lane_segments(self):
        """(name, a, b) for every lane line piece, after junction and ring trimming."""
        s = self.snapshot
        ring_edges = {e for r in s['roundabouts'] for e in r['ring_edges']}
        ring_nodes = {n for e in ring_edges for n in (self.edges[e]['from'], self.edges[e]['to'])}
        used_nodes = {n for e in self.section_edges for n in (e['from'], e['to'])}
        junction_discs = [(j['x'], j['y'], JUNCTION_CLEAR_M)
                          for j in section_junctions(s, used_nodes)]
        port_nodes = set()
        for e in self.section_edges:
            if e['id'] in ring_edges:
                continue
            for n in (e['from'], e['to']):
                if n in ring_nodes:
                    port_nodes.add(n)
        centres = {}
        for r in s['roundabouts']:
            for e in r['ring_edges']:
                centres[e] = (r['centre_x'], r['centre_y'])
        port_discs = [(*self.nodes[n], RING_PORT_CLEAR_M) for n in port_nodes]
        spur_discs = [(*self.nodes[n], SPUR_CLEAR_M) for n in port_nodes]
        centre_side = -self.lateral_side()
        out, seen = [], set()
        for e in sorted(self.section_edges, key=lambda e: e['id']):
            a, b = self.nodes[e['from']], self.nodes[e['to']]
            if math.dist(a, b) < 1e-6:
                continue  # co-located nodes: nothing to draw
            d = _unit(_sub2(b, a))
            n = _left(d)
            for side, label in ((1.0, 'L'), (-1.0, 'R')):
                p = (a[0] + side * LINE_OFFSET_M * n[0], a[1] + side * LINE_OFFSET_M * n[1])
                q = (b[0] + side * LINE_OFFSET_M * n[0], b[1] + side * LINE_OFFSET_M * n[1])
                discs = list(junction_discs)
                if e['id'] in ring_edges:
                    c = centres[e['id']]
                    mid = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)
                    mid0 = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
                    if math.dist(mid, c) > math.dist(mid0, c):
                        discs += port_discs
                else:
                    discs += spur_discs
                # Extend slightly so chords of a curve do not leave gaps at the joints.
                p2 = _add(p, d, -0.01)
                q2 = _add(q, d, 0.01)
                pieces = _dashes(p2, q2) if (e['dotted'] and side == centre_side) \
                    else [(p2, q2)]
                for index, (u, v) in enumerate(pieces):
                    for k, (c0, c1) in enumerate(_clip(u, v, discs)):
                        key = tuple(sorted(((round(c0[0], 3), round(c0[1], 3)),
                                            (round(c1[0], 3), round(c1[1], 3)))))
                        if key in seen:
                            continue
                        seen.add(key)
                        out.append((f"lane_{e['id']}_{label}_{index}_{k}", c0, c1))
        return out

    def bounds(self):
        xs, ys = [], []
        for e in self.section_edges:
            for n in (e['from'], e['to']):
                xs.append(self.nodes[n][0])
                ys.append(self.nodes[n][1])
        margin = 1.0
        return (min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin)

    def spawn(self):
        return start_pose(self.snapshot, self.manifest)


def _marking_box(link, name, a, b, width, z=Z_MARK):
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    _box(link, name, (length, width, 0.001),
         ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, z, 0.0, 0.0, yaw), PAINT_COLOUR)


def _stop_line(link, world, line):
    p, d = world.lane_point(line['id'])
    n = _left(d)
    half = CLEAR_LANE_M / 2
    if line['kind'] == 'yield':
        # A dashed bar across the lane.
        count = 4
        step = CLEAR_LANE_M / (2 * count - 1)
        for i in range(count):
            lo = -half + 2 * i * step
            a = (p[0] + n[0] * lo, p[1] + n[1] * lo)
            b = (p[0] + n[0] * (lo + step), p[1] + n[1] * (lo + step))
            _marking_box(link, f"stop_{line['id']}_{i}", a, b, STOP_BAR_DEPTH_M / 2)
    else:
        a = (p[0] - n[0] * half, p[1] - n[1] * half)
        b = (p[0] + n[0] * half, p[1] + n[1] * half)
        _marking_box(link, f"stop_{line['id']}", a, b, STOP_BAR_DEPTH_M)
    return {'x': p[0], 'y': p[1], 'yaw': math.atan2(d[1], d[0]), 'kind': line['kind']}


def _crosswalk(link, world, cw):
    p, d = world.lane_point(cw['id'])
    n = _left(d)
    half = CLEAR_LANE_M / 2 - 0.02
    count = 9
    for i in range(count):
        lateral = -half + i * (2 * half / (count - 1))
        a = (p[0] + n[0] * lateral, p[1] + n[1] * lateral)
        b = _add(a, d, cw['length_m'])
        _marking_box(link, f"cw_{cw['id']}_{i}", a, b, 0.02)
    centre = _add(p, d, cw['length_m'] / 2)
    return {'x': centre[0], 'y': centre[1], 'yaw': math.atan2(d[1], d[0]),
            'length_m': cw['length_m'], 'width_m': CLEAR_LANE_M}


def _bay(link, bay):
    c, s = math.cos(bay['yaw_rad']), math.sin(bay['yaw_rad'])
    hl, hw = bay['length_m'] / 2, bay['width_m'] / 2

    def corner(u, v):
        return (bay['x'] + u * c - v * s, bay['y'] + u * s + v * c)
    corners = [corner(-hl, -hw), corner(hl, -hw), corner(hl, hw), corner(-hl, hw)]
    for i in range(4):
        _marking_box(link, f"bay_{bay['id']}_{i}", corners[i], corners[(i + 1) % 4], PAINT_M)
    return {'x': bay['x'], 'y': bay['y'], 'yaw': bay['yaw_rad'],
            'length_m': bay['length_m'], 'width_m': bay['width_m']}


def _sign_model(parent, name, texture, x, y, yaw):
    """One sign (pole plus textured 6 cm face) as a static model under `parent`: the one place a
    sign's geometry is written (the course world and the dataset generator's extra signs)."""
    model = _sub(parent, 'model', name=name)
    _sub(model, 'static', 'true')
    _sub(model, 'pose', _fmt((x, y, 0.0, 0.0, 0.0, yaw)))
    link = _sub(model, 'link', name='link')
    pole = _sub(link, 'visual', name='pole')
    _sub(pole, 'pose', _fmt((0, 0, 0.09, 0, 0, 0)))
    cyl = _sub(_sub(pole, 'geometry'), 'cylinder')
    _sub(cyl, 'radius', '0.006')
    _sub(cyl, 'length', '0.18')
    _material(pole, '0.5 0.5 0.5 1')
    # The face's -x side looks back at the oncoming car (the car travels along +x of the model).
    face = _sub(link, 'visual', name='face')
    _sub(face, 'pose', _fmt((0, 0, SIGN_FACE_Z_M, 0, 0, 0)))
    _sub(_sub(face, 'geometry'), 'box').append(
        _text('size', _fmt((0.002, SIGN_FACE_M, SIGN_FACE_M))))
    material = _sub(face, 'material')
    _sub(material, 'diffuse', '1 1 1 1')
    metal = _sub(_sub(material, 'pbr'), 'metal')
    _sub(metal, 'albedo_map', str(texture))
    _sub(metal, 'metalness', '0')
    _sub(metal, 'roughness', '1')
    return model


def sign_model_sdf(name, sign_type, x, y, yaw, textures):
    """An SDF document with one sign model, for spawning into a running world (the dataset
    generator's extra signs of types the scene does not place)."""
    texture = Path(textures) / f'{sign_type}.png'
    if not texture.is_file():
        raise SceneError(f"No texture for sign type '{sign_type}' ({texture})")
    root = ET.Element('sdf', version='1.9')
    _sign_model(root, name, texture, x, y, yaw)
    return ET.tostring(root, encoding='unicode')


def _sign(world_el, world, sign, textures):
    texture = Path(textures) / f"{sign['type']}.png"
    if not texture.is_file():
        raise SceneError(f"No texture for sign type '{sign['type']}' ({texture})")
    p, d = world.lane_point(sign['id'])
    n = _left(d)
    side = world.lateral_side() * SIDE_OFFSET_M
    x, y = p[0] + n[0] * side, p[1] + n[1] * side
    yaw = math.atan2(d[1], d[0])
    _sign_model(world_el, sign_model(sign['id']), texture, x, y, yaw)
    return {'model': sign_model(sign['id']), 'type': sign['type'], 'edge': sign['edge'],
            'x': x, 'y': y, 'yaw': yaw}


def _signal(world_el, world, signal, stop_lines):
    line = stop_lines[signal['stop_line']]
    p, d = world.lane_point(line['id'])
    n = _left(d)
    side = world.lateral_side() * SIDE_OFFSET_M
    x, y = p[0] + n[0] * side, p[1] + n[1] * side
    yaw = math.atan2(d[1], d[0])
    model = _sub(world_el, 'model', name=signal_model(signal['id']))
    _sub(model, 'static', 'true')
    _sub(model, 'pose', _fmt((x, y, 0.0, 0.0, 0.0, yaw)))
    link = _sub(model, 'link', name='link')
    housing = _sub(link, 'visual', name='housing')
    _sub(housing, 'pose', _fmt((0, 0, 0.12, 0, 0, 0)))
    _sub(_sub(housing, 'geometry'), 'box').append(_text('size', _fmt(HOUSING_SIZE_M)))
    _material(housing, '0.03 0.03 0.03 1')
    for colour in COLOURS:
        lamp = _sub(link, 'visual', name=lamp_visual(colour))
        _sub(lamp, 'pose', _fmt((-0.022, 0, LAMP_Z_M[colour], 0, 0, 0)))
        _sub(_sub(_sub(lamp, 'geometry'), 'sphere'), 'radius', '0.0225')
        rgb = _fmt(LAMP_OFF[colour]) + ' 1'
        material = _sub(lamp, 'material')
        _sub(material, 'ambient', rgb)
        _sub(material, 'diffuse', rgb)
        _sub(material, 'emissive', '0 0 0 1')
    return {'model': signal_model(signal['id']), 'x': x, 'y': y, 'yaw': yaw,
            'stop_line': signal['stop_line'],
            'movements': [m['id'] for m in signal['movements']],
            'lamps': {c: lamp_visual(c) for c in COLOURS}}


def course_view_document(snapshot, manifest, base, textures):
    """What the operator view draws for a course session (`course_view.json`): the section's
    part of the snapshot (nodes, edges and every overlay item), the planned route with where each
    landmark is on it, the world index (the pose of every sign, signal head, stop line, crosswalk
    and bay as the simulator drew them) and the scene manifest the run was set up with, which the
    scorer reads so a recording scores the same later. The world is built in a scratch file and
    thrown away."""
    with tempfile.TemporaryDirectory(prefix='uamc-course-view-') as scratch:
        index = write_course_world(base, Path(scratch) / 'view.sdf', snapshot, manifest, textures)
    keep = set(index['edges'])
    edges = [e for e in snapshot['edges'] if e['id'] in keep]
    nodes = {n for e in edges for n in (e['from'], e['to'])}
    section = {key: value for key, value in snapshot.items() if key not in ('nodes', 'edges')}
    section['nodes'] = [n for n in snapshot['nodes'] if n['id'] in nodes]
    section['edges'] = edges
    section['junctions'] = section_junctions(snapshot, nodes)
    return {'schema': 'uamc.course_view/1', 'course_id': snapshot['course_id'],
            'revision': snapshot['revision'], 'snapshot': section, 'index': index,
            'scene_manifest': manifest}


def write_course_world(base, destination, snapshot, manifest, textures, ground=None, sky=False,
                       ground_dir=None):
    """Write the SDF to `destination`; return the index of what it holds. `ground` is a
    `backdrop.PreparedGround` (its mesh is written to `ground_dir`) and `sky` adds the sky element;
    the defaults draw the scene exactly as before."""
    world = CourseWorld(snapshot, manifest)
    root = ET.parse(base)
    world_el = root.find('world')
    if world_el.attrib['name'] != manifest['world']:
        raise SceneError('Manifest and base world names differ')

    x0, y0, x1, y1 = world.bounds()
    ground_model = next(m for m in world_el.findall('model') if m.attrib['name'] == 'ground')
    for plane in ground_model.iter('plane'):
        plane.find('size').text = f'{x1 - x0:.6g} {y1 - y0:.6g}'
    pose = ground_model.find('pose')
    if pose is None:
        pose = ET.Element('pose')
        ground_model.insert(1, pose)
    pose.text = _fmt(((x0 + x1) / 2, (y0 + y1) / 2, 0.0, 0.0, 0.0, 0.0))
    if ground is not None:
        backdrop.apply_ground(ground_model, ground, x1 - x0, y1 - y0,
                              ground_dir if ground_dir is not None else Path(destination).parent)
    if sky:
        backdrop.enable_sky(world_el)

    markings = _sub(world_el, 'model', name='course_markings')
    _sub(markings, 'static', 'true')
    link = _sub(markings, 'link', name='markings')
    for name, a, b in world.lane_segments():
        _marking_box(link, name, a, b, PAINT_M)
    stop_lines = {s['id']: s for s in snapshot['stop_lines']}
    index = {
        'course_id': snapshot['course_id'], 'traffic_side': snapshot['traffic_side'],
        'frame': 'course (world frame equals course frame)',
        'bounds': [x0, y0, x1, y1], 'spawn': world.spawn(),
        'edges': sorted(world.section_ids),
        'stop_lines': {s['id']: _stop_line(link, world, s) for s in snapshot['stop_lines']},
        'crosswalks': {c['id']: _crosswalk(link, world, c) for c in snapshot['crosswalks']},
        'parking_bays': {b['id']: _bay(link, b) for b in snapshot['parking_bays']},
        'signs': {s['id']: _sign(world_el, world, s, textures) for s in snapshot['signs']},
        'signals': {s['id']: _signal(world_el, world, s, stop_lines) for s in snapshot['signals']},
    }
    ET.indent(root, space='  ')
    root.write(destination, encoding='utf-8', xml_declaration=True)
    return index
