"""Write a Gazebo world from a course snapshot (sim only).

The snapshot is the JSON from `uamc_course`'s `course_export`; only T1's C++
code reads GraphML or the overlay. The scene manifest picks a section of the
graph, the start, the sign textures and the light schedules. The world frame is
the course frame, so a position in the snapshot is the same position in the
simulator and `/sim/truth` can be compared with it directly.

Everything placed is keyed by overlay ID: model names are `sign_<id>` and
`signal_<id>`, and the returned index lists every ID with its pose.

The manifest's `style` says how the course is painted:

- `course` (the Intermediate scene): the floor paint is not drawn from the snapshot. It is the
  organiser's own track drawing (`track_paint`, T8g), laid out as textured floor tiles in the same
  frame. The overlay's stop lines, crosswalks and bays are logic objects only (index entries);
  `test_track_paint.py` checks them against that paint. The manifest's `ground` is `track`.
- `basic_colour` and `basic_white` (the Qualification and Basic practice courses, T8f-d): the base
  world's plane stays (`ground: base`, 20 x 20 m) and the paint is boxes: two lane lines along the
  graph's edges (`lane_paint`), and, for Basic, a bar across the lane at every overlay stop line,
  crosswalk and finish line (`marks`). `basic_colour` draws one saturated bar per event; `basic_white`
  (D6) draws the stop line as one white bar and the crosswalk as repeated white stripes. The
  manifest's `props` are the boxes that stand on the course: the obstacle variants and Basic's
  crossing occupant or occluder; a run's `variant` picks which. Qualification has no stop line,
  crosswalk or finish line, so it draws only its lane lines. These courses are practice courses:
  they have no truth observer, light scheduler or course topics (`is_course_scene`).
"""
import json
import math
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_path
import cv2

from uamc_sim import backdrop, track_paint
from uamc_sim.course_route import reference_config

CLEAR_LANE_M = 0.35
# style -> ground: how a manifest paints its course and what it stands on.
STYLES = {'course': 'track', 'basic_colour': 'base', 'basic_white': 'base'}
PROP_COLOUR = '0.57 0.08 0.055 1'
LINE_Z_M = 0.001          # paint boxes are 1 mm thick, centred 1 mm up (visual only, no wheel contact)
LINE_OVERLAP_M = 0.001    # a stripe is this much longer than its edge, so joints show no gap
SIGN_FACE_M = 0.06
# The organiser's mounting drawing: support top 185 +- 5 mm, installed face top 205 +- 5 mm, so the 60 mm
# face's centre is at 175 mm. The pole and base are the organiser's own 3-D models (STL, millimetres).
SIGN_FACE_Z_M = 0.175
SIGN_POLE_STL = 'SignPole.STL'          # 26.9 x 181 x 11.7 mm, file y up
SIGN_BASE_STL = 'SignPole_Base.STL'     # 50 x 4 x 44.8 mm plate, file y up
SIGN_POLE_DEPTH_M = 0.0117
SIGN_BASE_HEIGHT_M = 0.004
HOUSING_SIZE_M = (0.04, 0.06, 0.24)  # depth, width, height of a signal head's housing, on the floor
SIDE_OFFSET_M = 0.30      # signs and signal heads stand this far from the lane centre
COLOURS = ('red', 'yellow', 'green')
LAMP_Z_M = {'red': 0.20, 'yellow': 0.12, 'green': 0.04}
LAMP_OFF = {'red': (0.15, 0.0, 0.0), 'yellow': (0.15, 0.12, 0.0), 'green': (0.0, 0.15, 0.0)}


class SceneError(ValueError):
    """The snapshot, manifest and section do not describe a drawable scene."""


def is_course_scene(manifest):
    """True for a course scene (the Intermediate track), which has a truth observer, a light
    scheduler and the course topics; False for a small practice course (Qualification or Basic)."""
    return manifest['style'] == 'course'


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


def export_snapshot(graph_path, overlay_path, executable, route=None, reference=None):
    """Run uamc_course's exporter and return the snapshot document. `route` is (start id, via
    nodes, to node): the document then also holds `planned_route` (edges and the drawn path),
    planned by the same code the truth observer and the course matcher use, with `reference` (the
    radius and spacing of uamc_course's config/reference.yaml, read when not given)."""
    command = [str(executable), '--graph', str(graph_path), '--overlay', str(overlay_path)]
    if route is not None:
        start, via, to = route
        reference = reference or reference_config()
        command += ['--route-start', start, '--route-via', ','.join(via), '--route-to', to,
                    '--min-radius', str(reference['min_radius_m']),
                    '--spacing', str(reference['spacing_m'])]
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


def task_start(manifest, task_id):
    """The overlay start the task begins at (D12): the manifest's own block for the task (`start`,
    an override for this course), else the task registry's `start_id`, else the manifest's `start`
    (a task with no declared start, such as Qualification)."""
    from uamc_task import tasks
    return manifest.get(task_id, {}).get('start') or tasks.start_id(task_id) or manifest['start']


def task_setting(manifest, task_id, key, default=None):
    """A per-task value of the manifest, from the block named for the task (`parking`'s `bay`,
    `intermediate`'s `dead_reckoning_after_m`); `default` when the course does not set it."""
    return manifest.get(task_id, {}).get(key, default)


def load_course_scene(name, sim_share, course_share, exporter, with_route=False, task_id=None,
                      signal_case='normal', roundabout_case='normal', parking_case='normal',
                      intermediate_case='normal'):
    """(manifest, snapshot, data_dir) of the named course scene: the manifest plus the snapshot
    its graph and overlay export to (with the manifest's planned route if `with_route`)."""
    manifest = load_manifest(name, sim_share)
    if task_id:
        manifest['start'] = task_start(manifest, task_id)
    if signal_case != 'normal':
        from uamc_sim.signal_scenarios import manifest_for_case
        manifest = manifest_for_case(manifest, signal_case)
    if task_id and task_id in manifest.get('task_routes', {}):
        manifest['route'] = dict(manifest['task_routes'][task_id])
    data = Path(course_share) / 'data'
    if roundabout_case != 'normal':
        # The case's start and route come from the course itself (the exits along the ring).
        from uamc_sim.roundabout_scenarios import manifest_for_case as roundabout_manifest
        plain = export_snapshot(data / manifest['course']['graph'], data / manifest['course']['overlay'],
                                exporter)
        manifest = roundabout_manifest(manifest, plain, roundabout_case)
    if parking_case != 'normal':
        # The case's start, route and parked cars come from the manifest's parking block.
        from uamc_sim.parking_scenarios import manifest_for_case as parking_manifest
        plain = export_snapshot(data / manifest['course']['graph'], data / manifest['course']['overlay'],
                                exporter)
        manifest = parking_manifest(manifest, plain, parking_case)
    if intermediate_case != 'normal':
        # The case's light timing and parked cars; the start and route stay the manifest's (T12).
        from uamc_sim.intermediate_scenarios import manifest_for_case as intermediate_manifest
        plain = export_snapshot(data / manifest['course']['graph'], data / manifest['course']['overlay'],
                                exporter)
        manifest = intermediate_manifest(manifest, plain, intermediate_case)
    route = (manifest['start'], manifest['route']['via'], manifest['route']['to']) \
        if with_route else None
    snapshot = export_snapshot(
        data / manifest['course']['graph'], data / manifest['course']['overlay'], exporter, route,
        reference_config(course_share) if route else None)
    return manifest, snapshot, data


def load_installed_scene(name, sim_share=None, with_route=False, task_id=None, signal_case='normal',
                         roundabout_case='normal', parking_case='normal', intermediate_case='normal'):
    """`load_course_scene` of the installed packages: the manifest of the named course (from
    `sim_share`, default the installed uamc_sim) and the snapshot the installed `course_export`
    makes of its graph and overlay. The one place that finds the installed course files."""
    share = Path(sim_share) if sim_share else get_package_share_path('uamc_sim')
    return load_course_scene(
        name, share, get_package_share_path('uamc_course'),
        Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'),
        with_route=with_route, task_id=task_id, signal_case=signal_case, roundabout_case=roundabout_case,
        parking_case=parking_case, intermediate_case=intermediate_case)


def course_view_for(name, sim_share=None, task_id=None, signal_case='normal', roundabout_case='normal',
                    parking_case='normal', intermediate_case='normal'):
    """(view, manifest, snapshot) of the named course as a session records it: the snapshot with
    the manifest's planned route, and `course_view.json`'s document built from them (see
    `course_view_document`). The one place a session's course files are assembled."""
    share = Path(sim_share) if sim_share else get_package_share_path('uamc_sim')
    manifest, snapshot, _ = load_installed_scene(name, share, with_route=True, task_id=task_id,
                                                 signal_case=signal_case, roundabout_case=roundabout_case,
                                                 parking_case=parking_case, intermediate_case=intermediate_case)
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

def _left(d):
    return (-d[1], d[0])


def _add(p, d, s):
    return (p[0] + d[0] * s, p[1] + d[1] * s)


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
        if manifest.get('style') not in STYLES:
            raise SceneError(f"The manifest's style must be one of {sorted(STYLES)}")
        if manifest.get('ground') != STYLES[manifest['style']]:
            raise SceneError(f"Style '{manifest['style']}' stands on ground '{STYLES[manifest['style']]}', "
                             f"not '{manifest.get('ground')}'")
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
        for kind in ('stop_lines', 'crosswalks', 'finish_lines', 'signs', 'parking_bays'):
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


def _stop_line(world, line):
    p, d = world.lane_point(line['id'])
    return {'x': p[0], 'y': p[1], 'yaw': math.atan2(d[1], d[0]), 'kind': line['kind']}


def _crosswalk(world, cw):
    p, d = world.lane_point(cw['id'])
    centre = _add(p, d, cw['length_m'] / 2)
    return {'x': centre[0], 'y': centre[1], 'yaw': math.atan2(d[1], d[0]),
            'length_m': cw['length_m'], 'width_m': CLEAR_LANE_M}


def _bay(bay):
    return {'x': bay['x'], 'y': bay['y'], 'yaw': bay['yaw_rad'],
            'length_m': bay['length_m'], 'width_m': bay['width_m']}


def _finish_line(world, finish):
    p, d = world.lane_point(finish['id'])
    return {'x': p[0], 'y': p[1], 'yaw': math.atan2(d[1], d[0])}


def _floor(ground_model, tiles, mesh, origin):
    """Replace the ground model's visual with one textured quad per floor tile (collision untouched).
    `origin` is the ground model's position: visual poses are relative to it."""
    link = ground_model.find('link')
    for visual in link.findall('visual'):
        link.remove(visual)
    for tile in tiles:
        visual = _sub(link, 'visual', name=tile.visual_name)
        cx, cy = tile.centre
        _sub(visual, 'pose', _fmt((cx - origin[0], cy - origin[1], track_paint.FLOOR_Z_M, 0.0, 0.0, 0.0)))
        _sub(_sub(_sub(visual, 'geometry'), 'mesh'), 'uri', f'file://{mesh}')
        material = _sub(visual, 'material')
        _sub(material, 'diffuse', '1 1 1 1')
        metal = _sub(_sub(material, 'pbr'), 'metal')
        _sub(metal, 'albedo_map', str(tile.texture))
        _sub(metal, 'metalness', '0')
        _sub(metal, 'roughness', '1')


FAR_GROUND_M = 200.0      # the flat plane that carries the ground to the horizon
FAR_GROUND_DROP_M = 0.003


def _far_ground(ground_model, ground):
    """One flat plane far wider than the painted floor, a little below it, in the ground's average colour
    (the default dark surface when there is no named ground), so the floor's edge never shows at the horizon.
    Visual only: the ground model's collision plane is untouched."""
    if ground is None:
        rgb = (0.10, 0.11, 0.12)
    else:
        blue, green, red = cv2.mean(cv2.imread(str(ground.albedo)))[:3]
        rgb = (red / 255, green / 255, blue / 255)
    link = ground_model.find('link')
    visual = _sub(link, 'visual', name='far_ground')
    _sub(visual, 'pose', _fmt((0.0, 0.0, track_paint.FLOOR_Z_M - FAR_GROUND_DROP_M, 0.0, 0.0, 0.0)))
    plane = _sub(_sub(visual, 'geometry'), 'plane')
    _sub(plane, 'normal', '0 0 1')
    _sub(plane, 'size', f'{FAR_GROUND_M:g} {FAR_GROUND_M:g}')
    material = _sub(visual, 'material')
    colour = ' '.join(f'{v:.4f}' for v in rgb)
    _sub(material, 'ambient', f'{colour} 1')
    _sub(material, 'diffuse', f'{colour} 1')


def organiser_asset(name):
    """A file copied from the organiser's documentation (`assets/organiser/`, MIT): the installed copy
    in the package share directory, or the source tree's."""
    try:
        installed = get_package_share_path('uamc_sim') / 'assets/organiser' / name
        if installed.is_file():
            return installed
    except Exception:  # not installed (running from a checkout)
        pass
    return Path(__file__).resolve().parents[1] / 'assets/organiser' / name


def _mesh_visual(link, name, stl, pose, rgb):
    """An organiser STL (millimetres, y up) turned so file x runs along model y, file y up and file z
    along model x (roll and yaw of 90 degrees), placed so its corner lands at `pose`."""
    visual = _sub(link, 'visual', name=name)
    _sub(visual, 'pose', _fmt((*pose, math.pi / 2, 0.0, math.pi / 2)))
    mesh = _sub(_sub(visual, 'geometry'), 'mesh')
    _sub(mesh, 'uri', f'file://{organiser_asset(stl)}')
    _sub(mesh, 'scale', '0.001 0.001 0.001')
    _material(visual, rgb)
    return visual


def _sign_model(parent, name, texture, x, y, yaw):
    """One sign (the organiser's base and pole, plus the textured 6 cm face) as a static model under
    `parent`: the one place a sign's geometry is written (the course world and the dataset generator's
    extra signs)."""
    model = _sub(parent, 'model', name=name)
    _sub(model, 'static', 'true')
    _sub(model, 'pose', _fmt((x, y, 0.0, 0.0, 0.0, yaw)))
    link = _sub(model, 'link', name='link')
    # Centred on the model origin: the plate is 44.8 mm along x and 50 mm along y, the pole 11.7 x 26.9.
    _mesh_visual(link, 'base', SIGN_BASE_STL, (-0.0224, -0.025, 0.0), '0.15 0.15 0.15 1')
    _mesh_visual(link, 'pole', SIGN_POLE_STL, (-SIGN_POLE_DEPTH_M / 2, -0.01345, SIGN_BASE_HEIGHT_M),
                 '0.15 0.15 0.15 1')
    # The face's -x side looks back at the oncoming car (the car travels along +x of the model); it
    # sits on the pole's front.
    face = _sub(link, 'visual', name='face')
    _sub(face, 'pose', _fmt((-(SIGN_POLE_DEPTH_M / 2 + 0.001), 0, SIGN_FACE_Z_M, 0, 0, 0)))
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
    forward = float(world.manifest['signals'][signal['id']].get('head_forward_m', 0.0))
    if not math.isfinite(forward) or forward < 0.0:
        raise SceneError('Signal head forward offset must be finite and non-negative')
    x = p[0] + n[0] * side + d[0] * forward
    y = p[1] + n[1] * side + d[1] * forward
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


# --- the practice courses' paint and props --------------------------------

def _prop(world_el, box):
    """One static box standing on the floor (an obstacle or a crossing's occupant): collision and a
    visible shell, named by `box['name']`; `base_z_m` lifts it off the floor."""
    model = _sub(world_el, 'model', name=box['name'])
    _sub(model, 'static', 'true')
    x, y, yaw = box['pose']
    size = box['size_m']
    _sub(model, 'pose', _fmt((x, y, box.get('base_z_m', 0.0) + size[2] / 2, 0.0, 0.0, yaw)))
    link = _sub(model, 'link', name='obstruction')
    collision = _sub(link, 'collision', name='box')
    _sub(_sub(collision, 'geometry'), 'box').append(_text('size', _fmt(size)))
    shell = _sub(link, 'visual', name='shell')
    _sub(_sub(shell, 'geometry'), 'box').append(_text('size', _fmt(size)))
    _material(shell, PROP_COLOUR)


def _stripe(link, name, start, end, width, rgb):
    length = math.hypot(end[0] - start[0], end[1] - start[1])
    yaw = math.atan2(end[1] - start[1], end[0] - start[0])
    _box(link, name, (length + LINE_OVERLAP_M, width, 0.001),
         ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2, LINE_Z_M, 0.0, 0.0, yaw), rgb)


def lane_chain(world):
    """The section's edges as one chain from the lane's start to its end, and the node positions
    along it. A practice course is one lane, so a node with two ways on is refused."""
    outgoing = {}
    for edge in world.section_edges:
        if edge['from'] in outgoing:
            raise SceneError(f"Node {edge['from']} starts two edges: lane lines draw a single lane")
        outgoing[edge['from']] = edge
    ends = {edge['to'] for edge in world.section_edges}
    starts = [n for n in outgoing if n not in ends]
    if len(starts) != 1 or len(ends - set(outgoing)) != 1:
        raise SceneError('The lane must be one chain of edges from a start node to an end node')
    chain, node = [], starts[0]
    while node in outgoing:
        edge = outgoing[node]
        chain.append(edge)
        node = edge['to']
    return chain, [world.nodes[chain[0]['from']]] + [world.nodes[e['to']] for e in chain]


def _lane_lines(markings, world, spec):
    """The two lane lines, one stripe per graph edge, each `(clear lane width + paint width) / 2` to
    either side of the centre line; neighbouring stripes meet at the bisector of the two edges (a
    mitre), so an arc drawn as short chords gives a smooth line."""
    chain, points = lane_chain(world)
    width = spec['paint_width_m']
    centre = (spec['clear_lane_width_m'] + width) / 2
    normals = []
    for a, b in zip(points, points[1:]):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        normals.append((-(b[1] - a[1]) / length, (b[0] - a[0]) / length))
    for side, offset in (('left', centre), ('right', -centre)):
        offset_points = []
        for index, point in enumerate(points):
            before = normals[max(index - 1, 0)]
            after = normals[min(index, len(normals) - 1)]
            k = offset / (1.0 + before[0] * after[0] + before[1] * after[1])
            offset_points.append((point[0] + (before[0] + after[0]) * k,
                                  point[1] + (before[1] + after[1]) * k))
        for edge, start, end in zip(chain, offset_points, offset_points[1:]):
            _stripe(markings, f"{side}_{edge['id']}", start, end, width, spec['colour'])


def _marks(markings, world, spec, style):
    """Basic's event marks: one bar across the lane at each overlay stop line, crosswalk and finish
    line, starting at the item's near edge. `basic_white`: the stop line one white bar, the crosswalk
    repeated white stripes; the finish stays magenta in both (the organiser's finish marking is not
    known yet)."""
    white = style == 'basic_white'
    colours = spec['colours']

    def bar(name, landmark_id, depth, rgb, ahead=0.0):
        p, d = world.lane_point(landmark_id)
        centre = _add(p, d, ahead + depth / 2)
        _box(markings, name, (depth, spec['width_m'], 0.001),
             (centre[0], centre[1], LINE_Z_M, 0.0, 0.0, math.atan2(d[1], d[0])), rgb)

    for line in world.snapshot['stop_lines']:
        bar(line['id'], line['id'], spec['length_m'],
            spec['white']['colour'] if white else colours['stop_line'])
    for crosswalk in world.snapshot['crosswalks']:
        if white:
            stripes = spec['white']['crosswalk_stripes']
            for index in range(stripes['count']):
                bar(f"{crosswalk['id']}_{index}", crosswalk['id'], stripes['stripe_depth_m'],
                    spec['white']['colour'], index * stripes['pitch_m'])
        else:
            bar(crosswalk['id'], crosswalk['id'], spec['length_m'], colours['crosswalk'])
    for finish in world.snapshot['finish_lines']:
        bar(finish['id'], finish['id'], spec['length_m'], colours['finish'])


def _place_props(world_el, manifest, variant):
    """The variant's obstacle ('absent': none) and, when the manifest has crossing props, its
    crossing's occupant or occluder ('clear': neither)."""
    props = manifest['props']
    obstacle = variant['obstacle']
    if obstacle != 'absent':
        if obstacle not in props['obstacles']:
            raise SceneError(f"Unknown obstacle variant '{obstacle}'")
        _prop(world_el, props['obstacles'][obstacle])
    if 'crossing' in props:
        crossing = variant['crossing']
        if crossing != 'clear':
            if crossing not in props['crossing']:
                raise SceneError(f"Unknown crossing variant '{crossing}'")
            _prop(world_el, props['crossing'][crossing])


def course_view_document(snapshot, manifest, base, textures, variant=None):
    """What the operator view draws for a course session (`course_view.json`): the section's
    part of the snapshot (nodes, edges and every overlay item), the planned route with where each
    landmark is on it, the world index (the pose of every sign, signal head, stop line, crosswalk
    and bay as the simulator drew them) and the scene manifest the run was set up with, which the
    scorer reads so a recording scores the same later. The world is built in a scratch file and
    thrown away (a practice course needs the `variant` its writer requires; none of it is kept)."""
    with tempfile.TemporaryDirectory(prefix='uamc-course-view-') as scratch:
        index = write_course_world(base, Path(scratch) / 'view.sdf', snapshot, manifest, textures,
                                   variant=variant)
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
                       ground_dir=None, variant=None):
    """Write the SDF to `destination`; return the index of what it holds.

    A `course` style scene: the floor (the organiser's paint over the ground) is composed into
    `ground_dir` (default: a `floor` directory beside `destination`); `ground` is a
    `backdrop.PreparedGround` (None: the flat default ground) and `sky` adds the sky element.

    A practice course (`basic_colour`, `basic_white`; a variant is for these only): the base ground stays, so `ground` and `sky`
    do not apply; `variant` is required and picks `obstacle` (a name in the manifest's props or
    'absent'), for Basic `crossing` (occupied, occluded or clear), and optionally `style` (the run's
    marks, `basic_colour` or `basic_white`, in place of the manifest's)."""
    style = manifest['style'] if variant is None else variant.get('style', manifest['style'])
    if variant is not None and style not in ('basic_colour', 'basic_white'):
        raise SceneError(f"A practice run's style must be basic_colour or basic_white, not {style!r}")
    world = CourseWorld(snapshot, {**manifest, 'style': style})
    root = ET.parse(base)
    world_el = root.find('world')
    if world_el.attrib['name'] != manifest['world']:
        raise SceneError('Manifest and base world names differ')

    x0, y0, x1, y1 = world.bounds()
    tiles = []
    if is_course_scene(world.manifest):
        ground_model = next(m for m in world_el.findall('model') if m.attrib['name'] == 'ground')
        for plane in ground_model.iter('plane'):
            plane.find('size').text = f'{x1 - x0:.6g} {y1 - y0:.6g}'
        pose = ground_model.find('pose')
        if pose is None:
            pose = ET.Element('pose')
            ground_model.insert(1, pose)
        pose.text = _fmt(((x0 + x1) / 2, (y0 + y1) / 2, 0.0, 0.0, 0.0, 0.0))
        floor_dir = (Path(ground_dir) if ground_dir is not None
                     else Path(destination).parent / 'floor').resolve()
        tiles = track_paint.write_floor((x0, y0, x1, y1), world.boxes, floor_dir, ground)
        _floor(ground_model, tiles, floor_dir / track_paint.FLOOR_MESH, ((x0 + x1) / 2, (y0 + y1) / 2))
        _far_ground(ground_model, ground)
        # The parking task's cars in the bays (a case of the manifest; none otherwise).
        for car in world.manifest.get('parked_cars', []):
            _prop(world_el, car)
        # The Intermediate run's static obstruction on its straight stretch (a case of the manifest).
        for box in world.manifest.get('route_obstacles', []):
            _prop(world_el, box)
        # A pedestrian with a body in a crosswalk (S-12; a case of the manifest, none otherwise).
        for doll in world.manifest.get('pedestrians', []):
            _prop(world_el, doll)
        if sky:
            backdrop.enable_sky(world_el)
    else:
        if ground is not None or sky:
            raise SceneError('A practice course keeps the base ground and sky; ground and sky do not apply')
        if variant is None:
            raise SceneError('A practice course needs a variant (obstacle, and for Basic crossing)')
        lane = _sub(world_el, 'model', name='lane')
        _sub(lane, 'static', 'true')
        markings = _sub(lane, 'link', name='markings')
        _lane_lines(markings, world, manifest['lane_paint'])
        if 'marks' in manifest:
            _marks(markings, world, manifest['marks'], style)
        _place_props(world_el, manifest, variant)

    stop_lines = {s['id']: s for s in snapshot['stop_lines']}
    index = {
        'course_id': snapshot['course_id'], 'traffic_side': snapshot['traffic_side'],
        'frame': 'course (world frame equals course frame)',
        'bounds': [x0, y0, x1, y1], 'spawn': world.spawn(),
        'edges': sorted(world.section_ids),
        'paint': ({'source': 'organiser track drawing (uamc_sim assets/organiser/Track.svg)',
                   'tiles': len(tiles)} if is_course_scene(world.manifest) else
                  {'source': 'lane lines and marks drawn from the graph and overlay (manifest lane_paint, marks)'}),
        'stop_lines': {s['id']: _stop_line(world, s) for s in snapshot['stop_lines']},
        'crosswalks': {c['id']: _crosswalk(world, c) for c in snapshot['crosswalks']},
        'finish_lines': {f['id']: _finish_line(world, f) for f in snapshot['finish_lines']},
        'parking_bays': {b['id']: _bay(b) for b in snapshot['parking_bays']},
        'signs': {s['id']: _sign(world_el, world, s, textures) for s in snapshot['signs']},
        'signals': {s['id']: _signal(world_el, world, s, stop_lines) for s in snapshot['signals']},
    }
    ET.indent(root, space='  ')
    root.write(destination, encoding='utf-8', xml_declaration=True)
    return index
