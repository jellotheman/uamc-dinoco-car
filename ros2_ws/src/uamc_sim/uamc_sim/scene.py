"""Generate the Gazebo rehearsal from the same scene used for scoring."""
import math
import xml.etree.ElementTree as ET


def _element(parent, tag, value):
    ET.SubElement(parent, tag).text = value


def _format(values):
    return ' '.join(f'{value:.10g}' for value in values)


def _box(link, kind, name, size, material=None):
    part = ET.SubElement(link, kind, name=name)
    box = ET.SubElement(ET.SubElement(part, 'geometry'), 'box')
    _element(box, 'size', _format(size))
    if material is not None:
        colors = ET.SubElement(part, 'material')
        _element(colors, 'ambient', material)
        _element(colors, 'diffuse', material)
    return part


def _line(markings, name, start, end, stripe_width):
    start_x, start_y = start
    end_x, end_y = end
    length = math.hypot(end_x - start_x, end_y - start_y)
    yaw = math.atan2(end_y - start_y, end_x - start_x)
    # Tiny overlap prevents gaps at the joints between short arc chords.
    # Markings are visual only and must not affect wheel contact.
    stripe = _box(markings, 'visual', name,
                  (length + 0.001, stripe_width, 0.001), '0.96 0.96 0.94 1')
    _element(stripe, 'pose', _format(((start_x + end_x) / 2, (start_y + end_y) / 2,
                                     0.001, 0.0, 0.0, yaw)))


def _points(segment, offset):
    x, y, yaw = segment['start']
    if segment['kind'] == 'straight':
        return [(px - offset * math.sin(yaw), py + offset * math.cos(yaw))
                for px, py, yaw in (segment['start'], segment['end'])]
    radius = segment['radius_m']
    turn = segment['turn_rad']
    # Steps of at most 0.02 rad keep the normal error below 0.1 mm.
    steps = math.ceil(abs(turn) / 0.02)
    center_x = x - radius * math.sin(yaw)
    center_y = y + radius * math.cos(yaw)
    return [(center_x + (radius - offset) * math.sin(yaw + turn * step / steps),
             center_y - (radius - offset) * math.cos(yaw + turn * step / steps))
            for step in range(steps + 1)]


def write_world(base, destination, scene, obstacle_name):
    """Render the selected obstacle placement into the shared practice world."""
    root = ET.parse(base)
    world = root.find('world')
    if world.attrib['name'] != scene['world']:
        raise ValueError('Practice manifest and Gazebo world names differ')
    lane = ET.SubElement(world, 'model', name='lane')
    _element(lane, 'static', 'true')
    markings = ET.SubElement(lane, 'link', name='markings')
    width = scene['paint_width_m']
    center_offset = (scene['clear_lane_width_m'] + width) / 2
    for side, offset in (('left', center_offset), ('right', -center_offset)):
        for index, segment in enumerate(scene['segments']):
            points = _points(segment, offset)
            for step, (start, end) in enumerate(zip(points, points[1:])):
                _line(markings, f'{side}_{index}_{step}', start, end, width)

    obstacle = scene['obstacles'][obstacle_name]
    if obstacle is not None:
        model = ET.SubElement(world, 'model', name=obstacle['name'])
        _element(model, 'static', 'true')
        x, y, yaw = obstacle['pose']
        size = obstacle['size_m']
        _element(model, 'pose', _format((x, y, size[2] / 2, 0.0, 0.0, yaw)))
        link = ET.SubElement(model, 'link', name='obstruction')
        _box(link, 'collision', 'box', size)
        _box(link, 'visual', 'shell', size, '0.57 0.08 0.055 1')

    ET.indent(root, space='  ')
    root.write(destination, encoding='utf-8', xml_declaration=True)
