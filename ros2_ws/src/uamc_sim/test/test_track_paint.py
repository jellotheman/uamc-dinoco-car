"""The Intermediate floor paint is the organiser's track drawing, registered to the course frame (T8g).

These are the checks that would have caught the old box paint: the generated world's floor is compared
with the drawing pixel by pixel, the GraphML's lane centres are measured against the painted lines, and
every overlay mark and sign is checked against the paint. Measured residuals are in the uamc_sim README.
"""
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_path
import cv2
import numpy as np
import pytest
from uamc_sim import course_world, topdown, track_paint

SIM = Path(__file__).resolve().parents[1]
MANIFEST = json.loads((SIM / 'config/course_intermediate.json').read_text())
ASSET = SIM / track_paint.ASSET_RELATIVE
SVG = SIM / 'assets/organiser/Track.svg'
# Overlay stop lines the drawing has no bar for. The drawing's ring bars sit on the keep-right entry
# half of each arm; the keep-left overlay (D10) puts its yield lines on the other half, at about the same
# distance from the ring (measured: sl_ring_318 4.3 cm beyond the drawn bar). sl_ring_342 is inside the
# ring's corner (its edge 1366 is under review in T8f). The two `kind: stop` lines are the drawing's
# keep-right approach bars mirrored to the keep-left route's own lane (T12 rules), so the drawing has no
# bar where they are.
# B9 (S-10): a crosswalk zone reaches this far past each kerb line, so a pedestrian waiting at
# the kerb is in it (provisional: the officials are asked on 16 December).
KERB_STRIP_M = 0.125

UNPAINTED_STOP_LINES = {'sl_ring_318', 'sl_ring_342', 'sl_junction_north', 'sl_bottom_road'}


@pytest.fixture(scope='module')
def asset():
    return track_paint.PaintAsset(ASSET)


@pytest.fixture(scope='module')
def snapshot():
    data = get_package_share_path('uamc_course') / 'data'
    exporter = Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export')
    return course_world.export_snapshot(
        data / MANIFEST['course']['graph'], data / MANIFEST['course']['overlay'], exporter)


@pytest.fixture(scope='module')
def coverage(asset):
    image, origin = asset.coverage(0.0, 0.0, 20.7, 13.8)
    return image, origin


def sample(coverage, x, y):
    image, (ox, oy) = coverage
    px = track_paint.MM_PER_PX / 1000.0
    col, row = int((x - ox) / px), image.shape[0] - 1 - int((y - oy) / px)
    if 0 <= row < image.shape[0] and 0 <= col < image.shape[1]:
        return float(image[row, col])
    return 0.0


def paint_runs(coverage, start, direction, length, step=0.002, threshold=0.5):
    """[(s0, s1)] of painted stretches along a ray."""
    runs, s0 = [], None
    for k in range(int(length / step) + 1):
        s = k * step
        on = sample(coverage, start[0] + direction[0] * s, start[1] + direction[1] * s) > threshold
        if on and s0 is None:
            s0 = s
        elif not on and s0 is not None:
            runs.append((s0, s))
            s0 = None
    if s0 is not None:
        runs.append((s0, length))
    return runs


def test_the_frame_puts_the_drawing_corners_at_the_course_corners():
    # The drawing's stated size in mm and its viewBox agree to 0.01 units (3 micrometres).
    assert track_paint.course_to_svg(0.0, 0.0) == pytest.approx((0.0, 52149.738), abs=0.02)
    assert track_paint.course_to_svg(20.64785, 13.79795) == pytest.approx((78039.111, 0.0), abs=0.02)
    assert track_paint.svg_to_course(*track_paint.course_to_svg(15.3, 2.9)) == pytest.approx((15.3, 2.9))


def test_the_committed_tiles_are_the_vendored_drawings(asset):
    index = asset.index
    assert index['source_sha256'] == hashlib.sha256(SVG.read_bytes()).hexdigest()
    assert index['mm_per_px'] <= 2.0
    for col, row in index['tiles']:
        assert (ASSET / track_paint.tile_name(col, row)).is_file()


def test_the_committed_tiles_regenerate_from_the_drawing(asset, tmp_path):
    pytest.importorskip('cairosvg', reason='CairoSVG is an offline tool (see track_raster)')
    from uamc_sim import track_raster
    track_raster.rasterise(SVG, tmp_path)
    fresh = track_paint.PaintAsset(tmp_path)
    assert fresh.tiles == asset.tiles
    for col, row in sorted(asset.tiles):
        a = asset.tile(col, row)[:, :, 3].astype(int)
        b = fresh.tile(col, row)[:, :, 3].astype(int)
        assert np.abs(a - b).max() <= 8, (col, row)


def lane_centre_offsets(snapshot, coverage):
    """(node id, offset of the painted lane centre from the node along the left normal, line spacing)
    for every node on a straight-through run of the graph that has a painted line on both sides."""
    nodes = {n['id']: (n['x'], n['y']) for n in snapshot['nodes']}
    directions = {}
    for e in snapshot['edges']:
        a, b = nodes[e['from']], nodes[e['to']]
        length = math.dist(a, b)
        if length > 0.05:
            d = ((b[0] - a[0]) / length, (b[1] - a[1]) / length)
            for n in (e['from'], e['to']):
                directions.setdefault(n, []).append(d)
    out = []
    for node, ds in directions.items():
        if len(ds) > 2:
            continue   # a junction or roundabout port
        sx = sum(d[0] * (1 if d[0] * ds[0][0] + d[1] * ds[0][1] >= 0 else -1) for d in ds)
        sy = sum(d[1] * (1 if d[0] * ds[0][0] + d[1] * ds[0][1] >= 0 else -1) for d in ds)
        norm = math.hypot(sx, sy)
        if norm < 1.0:
            continue   # a sharp turn: no single normal
        n = (-sy / norm, sx / norm)
        p = nodes[node]
        sides = []
        for sign in (1.0, -1.0):
            start = (p[0] + sign * n[0] * 0.02, p[1] + sign * n[1] * 0.02)
            runs = paint_runs(coverage, start, (sign * n[0], sign * n[1]), 0.31)
            if not runs or runs[0][1] - runs[0][0] > 0.04:
                break
            sides.append(sign * (0.02 + (runs[0][0] + runs[0][1]) / 2))
        if len(sides) == 2:
            out.append((node, n, p, (sides[0] + sides[1]) / 2, sides[0] - sides[1]))
    return out


def test_graph_lane_centres_lie_between_the_painted_lines(snapshot, coverage):
    rows = lane_centre_offsets(snapshot, coverage)
    assert len(rows) > 250
    offsets = np.array([r[3] for r in rows])
    spacing = np.array([r[4] for r in rows])
    # Measured 2026-12-12: median -1.5 mm, RMS 2.1 cm, 95 % within 4.7 cm, worst 7.6 cm (where the GraphML
    # and the drawing disagree, e.g. the top road at y 13.45, 6 cm).
    assert abs(np.median(offsets)) < 0.01
    assert np.percentile(np.abs(offsets), 95) < 0.05
    assert np.abs(offsets).max() < 0.08
    # 0.35 m clear plus a 2 cm line: the scale is one to one.
    assert np.median(spacing) == pytest.approx(0.37, abs=0.005)
    # A similarity correction fitted to the residuals is negligible: no rotation, no scale, and a shift
    # below the GraphML's 1 cm rounding.
    rows = [r for r in rows if 0.33 < r[4] < 0.42]
    m = np.array([[n[0], n[1], n[0] * (p[0] - 10.3) + n[1] * (p[1] - 6.9),
                   -n[0] * (p[1] - 6.9) + n[1] * (p[0] - 10.3)] for _, n, p, _, _ in rows])
    tx, ty, scale, rotation = np.linalg.lstsq(m, np.array([r[3] for r in rows]), rcond=None)[0]
    assert math.hypot(tx, ty) < 0.02 and abs(scale) < 1e-3 and abs(rotation) < 1e-3


def _inside(polygon, x, y):
    """Even-odd point in polygon; polygon is a list of [x, y] or {x, y} vertices."""
    pts = [(p['x'], p['y']) if isinstance(p, dict) else tuple(p) for p in polygon]
    inside = False
    for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def test_lane_following_zones_have_painted_lines_on_both_sides(snapshot, coverage):
    """Every measurable node of a lane_following zone's edges has painted lines on both sides at the
    lane spacing, centred on the graph within the measured bound."""
    zones = [z for z in snapshot['zones'] if z['kind'] == 'lane_following']
    assert {z['id'] for z in zones} == {
        'z_lane_junction_south_approach', 'z_lane_ring_318_approach', 'z_lane_north_road'}
    edges = {e['id']: e for e in snapshot['edges']}
    positions = {n['id']: (n['x'], n['y']) for n in snapshot['nodes']}
    crosswalks = [z['polygon'] for z in snapshot['zones'] if z['kind'] == 'crosswalk']
    rows = {node: (offset, spacing) for node, _, _, offset, spacing in lane_centre_offsets(snapshot, coverage)}
    for zone in zones:
        nodes = {n for edge in zone['edges'] for n in (edges[edge]['from'], edges[edge]['to'])}
        # lane_centre_offsets cannot measure curve (sharp-turn) or port nodes, and crosswalk bars
        # corrupt the line measurement, so those nodes are skipped.
        measured = [rows[n] for n in nodes if n in rows
                    and not any(_inside(c, *positions[n]) for c in crosswalks)]
        assert len(measured) >= min(4, len(nodes) / 2), zone['id']
        for offset, spacing in measured:
            assert abs(offset) < 0.08, zone['id']
            assert spacing == pytest.approx(0.37, abs=0.03), zone['id']


def test_the_painted_island_is_inside_the_graph_ring(snapshot, asset):
    ring = snapshot['roundabouts'][0]
    image, (ox, oy) = asset.coverage(ring['centre_x'] - 0.7, ring['centre_y'] - 0.7,
                                     ring['centre_x'] + 0.7, ring['centre_y'] + 0.7)
    rows, cols = np.nonzero(image > 0.5)
    x = ox + (cols + 0.5) * 0.002
    y = oy + (image.shape[0] - rows - 0.5) * 0.002
    r = np.hypot(x - ring['centre_x'], y - ring['centre_y'])
    keep = (r > 0.3) & (r < 0.6)
    a = np.c_[2 * x[keep], 2 * y[keep], np.ones(keep.sum())]
    cx, cy, c = np.linalg.lstsq(a, x[keep] ** 2 + y[keep] ** 2, rcond=None)[0]
    radius = math.sqrt(c + cx * cx + cy * cy)
    assert radius == pytest.approx(0.46, abs=0.01)     # 90 cm inside the 2 cm line
    # Measured: the graph ring's least-squares centre is 6.7 cm from the drawn island's centre (its
    # nodes are not concentric with the drawing); every ring node is in the circulating lane.
    assert math.hypot(cx - ring['centre_x'], cy - ring['centre_y']) < 0.08
    nodes = {n['id']: (n['x'], n['y']) for n in snapshot['nodes']}
    edges = {e['id']: e for e in snapshot['edges']}
    for edge in ring['ring_edges']:
        d = math.dist(nodes[edges[edge]['from']], (cx, cy))
        assert radius + 0.06 < d < radius + 0.37, edge


def landmark(snapshot, landmark_id):
    return next(item for item in snapshot['landmarks'] if item['id'] == landmark_id)


def test_overlay_stop_lines_are_painted_bars_or_listed(snapshot, coverage):
    for line in snapshot['stop_lines']:
        if line['id'] in UNPAINTED_STOP_LINES:
            continue
        mark = landmark(snapshot, line['id'])
        d = (math.cos(mark['yaw_rad']), math.sin(mark['yaw_rad']))
        n = (-d[1], d[0])
        # A 4 cm bar; the crosswalk before it ends 3.6 cm earlier, so look 5 cm either side.
        for lateral in (-0.12, 0.0, 0.12):
            start = (mark['x'] + n[0] * lateral - d[0] * 0.05, mark['y'] + n[1] * lateral - d[1] * 0.05)
            runs = paint_runs(coverage, start, d, 0.10)
            assert len(runs) == 1, (line['id'], lateral, runs)
            assert runs[0][1] - runs[0][0] == pytest.approx(0.04, abs=0.006), (line['id'], runs)
            assert (runs[0][0] + runs[0][1]) / 2 - 0.05 == pytest.approx(0.0, abs=0.01), line['id']


def red_at(asset, x, y):
    """Whether the drawing is painted red (the bus lane, #ff0000) at a course point."""
    px = track_paint.MM_PER_PX / 1000.0
    c, r = int(x / px), int(y / px)
    b, g, red, a = (int(v) for v in asset.window(c, r, c + 1, r + 1)[0, 0])
    return a > 200 and red > 200 and g < 80 and b < 80


def test_the_overlays_bus_lane_zone_is_the_drawings_red_band(asset, snapshot):
    zone = next(z for z in snapshot['zones'] if z['kind'] == 'bus_lane')
    xs, ys = ([p[i] for p in zone['polygon']] for i in (0, 1))
    assert len(zone['polygon']) == 4 and zone['rules'][0]['params']['allowed'] == 'bus_only'
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    # Red just inside the polygon everywhere but the lane's own white marking (about 0.2 m wide, near
    # x 9.1 to 9.3), and not red 3 cm outside it on every side.
    points = [(x0 + 0.01 + k * (x1 - x0 - 0.02) / 40, y0 + 0.01 + m * (y1 - y0 - 0.02) / 8)
              for k in range(41) for m in range(9)]
    unpainted = [point for point in points if not red_at(asset, *point)]
    assert len(unpainted) <= 8 and all(9.0 < x < 9.4 for x, _ in unpainted), unpainted
    for k in range(41):
        x = x0 + k * (x1 - x0) / 40
        assert not red_at(asset, x, y0 - 0.03) and not red_at(asset, x, y1 + 0.03)
    for m in range(9):
        y = y0 + m * (y1 - y0) / 8
        assert not red_at(asset, x0 - 0.03, y) and not red_at(asset, x1 + 0.03, y)


def test_overlay_crosswalks_are_the_painted_ones(snapshot, coverage):
    assert snapshot['crosswalks']
    for cw in snapshot['crosswalks']:
        mark = landmark(snapshot, cw['id'])
        d = (math.cos(mark['yaw_rad']), math.sin(mark['yaw_rad']))
        n = (-d[1], d[0])
        found = []
        for k in range(-80, 81):   # find the stripes across the lane, then measure one along travel
            lateral = k * 0.002
            start = (mark['x'] + n[0] * lateral - d[0] * 0.1, mark['y'] + n[1] * lateral - d[1] * 0.1)
            runs = [r for r in paint_runs(coverage, start, d, 0.6) if r[1] - r[0] > 0.2]
            if runs:
                found.append(runs[0])
        assert len(found) > 40, cw['id']   # five stripes of about 34 mm
        near, far = np.median([r[0] for r in found]) - 0.1, np.median([r[1] for r in found]) - 0.1
        assert near == pytest.approx(0.0, abs=0.02), cw['id']
        assert far - near == pytest.approx(cw['length_m'], abs=0.02), cw['id']


def test_crosswalk_zones_are_derived_from_their_crosswalks(snapshot):
    """T12: each crosswalk's zone is the crossing in the car's lane: from the near edge for the
    crosswalk's length along travel, the crossing kerb to kerb plus a kerb strip either side."""
    zones = {zone['id']: zone for zone in snapshot['zones']}
    for cw in snapshot['crosswalks']:
        assert cw['zone'], cw['id']
        zone = zones[cw['zone']]
        assert zone['kind'] == 'crosswalk', cw['id']
        mark = landmark(snapshot, cw['id'])
        d = (math.cos(mark['yaw_rad']), math.sin(mark['yaw_rad']))
        n = (-d[1], d[0])
        half = course_world.CLEAR_LANE_M / 2 + KERB_STRIP_M
        expected = {(round(mark['x'] + d[0] * along + n[0] * side, 3), round(mark['y'] + d[1] * along + n[1] * side, 3))
                    for along in (0.0, cw['length_m']) for side in (-half, half)}
        corners = {(round(x, 3), round(y, 3)) for x, y in zone['polygon']}
        assert len(zone['polygon']) == 4, cw['id']
        assert all(min(math.dist(corner, wanted) for corner in corners) <= 0.002 for wanted in expected), cw['id']


def test_overlay_bays_are_painted_outlines(snapshot, coverage):
    for bay in snapshot['parking_bays']:
        c, s = math.cos(bay['yaw_rad']), math.sin(bay['yaw_rad'])
        hl, hw = bay['length_m'] / 2 + 0.01, bay['width_m'] / 2 + 0.01   # on the line centres
        corners = [(bay['x'] + u * c - v * s, bay['y'] + u * s + v * c)
                   for u, v in ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))]
        painted = []
        for i in range(4):
            a, b = corners[i], corners[(i + 1) % 4]
            points = [(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t) for t in np.linspace(0.05, 0.95, 50)]
            painted.append(np.mean([sample(coverage, *p) > 0.3 for p in points]))
        ends, long_sides = (painted[1], painted[3]), sorted((painted[0], painted[2]))
        # Both ends and the back are solid lines; the side open to the lane is the road's dashed edge.
        assert min(ends) > 0.9 and long_sides[1] > 0.9 and long_sides[0] > 0.4, (bay['id'], painted)


def test_signs_and_signal_heads_stand_beside_the_road_off_the_paint(snapshot, coverage, tmp_path):
    index = course_world.write_course_world(
        SIM / 'worlds/practice_base.sdf', tmp_path / 'w.sdf', snapshot, MANIFEST, SIM / 'textures')
    for kind in ('signs', 'signals'):
        for item_id, item in index[kind].items():
            # No paint under the 5 cm base.
            for dx in (-0.03, 0.0, 0.03):
                for dy in (-0.03, 0.0, 0.03):
                    assert sample(coverage, item['x'] + dx, item['y'] + dy) < 0.5, item_id
            # A painted road edge between the item and the lane it annotates (it stands outside it).
            yaw = item['yaw']
            n = (-math.sin(yaw), math.cos(yaw))
            side = 1.0 if snapshot['traffic_side'] == 'keep_left' else -1.0
            # Look across from the lane centre at a few places along the road: next to a stop bar or a
            # crosswalk the edge line is hidden by them. (The GraphML puts some lane centres up to 8 cm off
            # the drawn one, so the edge line may be from 0.10 m out; the item stands at least 5 cm beyond
            # it, as in the organiser's sign picture.)
            tries = []
            for along in (0.0, -0.1, -0.2, 0.1, 0.2):
                back = (item['x'] - n[0] * side * course_world.SIDE_OFFSET_M + math.cos(yaw) * along,
                        item['y'] - n[1] * side * course_world.SIDE_OFFSET_M + math.sin(yaw) * along)
                runs = paint_runs(coverage, back, (n[0] * side, n[1] * side), course_world.SIDE_OFFSET_M)
                tries.append(runs)
                if runs and runs[0][0] > 0.08 and runs[0][1] - runs[0][0] < 0.04:
                    break
            assert runs and runs[0][0] > 0.08 and runs[-1][1] < course_world.SIDE_OFFSET_M - 0.05, (item_id, tries)


def test_the_detector_datasets_extra_signs_stand_off_the_paint(snapshot, coverage, tmp_path):
    from uamc_sim import dataset_generator
    index = course_world.write_course_world(
        SIM / 'worlds/practice_base.sdf', tmp_path / 'w.sdf', snapshot, MANIFEST, SIM / 'textures')
    sign_types = ['stop', 'parking', 'priority', 'crosswalk', 'highway_entrance', 'highway_exit',
                  'roundabout', 'one_way', 'no_entry']
    extras = dataset_generator.extra_signs(index, sign_types)
    assert extras
    for item_id, item in extras.items():
        for dx in (-0.05, 0.0, 0.05):
            for dy in (-0.05, 0.0, 0.05):
                assert sample(coverage, item['x'] + dx, item['y'] + dy) < 0.5, item_id


def section_mask(grid):
    rows, cols = grid.shape
    mask = np.zeros((rows, cols), bool)
    for x0, y0, x1, y1 in MANIFEST['section']['boxes']:
        c0, r0 = grid.pixel(x0, y1)
        c1, r1 = grid.pixel(x1, y0)
        mask[max(0, int(r0)):int(r1), max(0, int(c0)):int(c1)] = True
    return mask


def generated_world(snapshot, directory):
    world = directory / 'intermediate.sdf'
    index = course_world.write_course_world(
        SIM / 'worlds/practice_base.sdf', world, snapshot, MANIFEST, SIM / 'textures')
    return world, index


def test_the_generated_worlds_paint_is_the_drawing(snapshot, asset, tmp_path):
    world, index = generated_world(snapshot, tmp_path)
    grid = topdown.Grid(*index['bounds'], 4.0)
    image = topdown.render(world, grid)
    mask = section_mask(grid)
    agreement = topdown.paint_agreement(topdown.paint_mask(image) & mask, topdown.drawn_mask(grid, asset) & mask)
    assert agreement.drawn > 50000
    assert agreement.precision > 0.99 and agreement.recall > 0.99, agreement


def test_paint_moved_by_three_centimetres_fails_the_comparison(snapshot, asset, tmp_path):
    # The negative control: the comparison sees a small misplacement (and so the old box paint).
    world, index = generated_world(snapshot, tmp_path)
    tree = ET.parse(world)
    ground = next(m for m in tree.getroot().find('world').findall('model') if m.attrib['name'] == 'ground')
    x, y, *rest = (float(v) for v in ground.find('pose').text.split())
    ground.find('pose').text = ' '.join(str(v) for v in (x + 0.03, y + 0.03, *rest))
    tree.write(world)
    grid = topdown.Grid(*index['bounds'], 4.0)
    mask = section_mask(grid)
    agreement = topdown.paint_agreement(topdown.paint_mask(topdown.render(world, grid)) & mask,
                                        topdown.drawn_mask(grid, asset) & mask)
    assert agreement.precision < 0.8 and agreement.recall < 0.8, agreement


def test_floor_blocks_are_full_resolution_near_the_section_and_join_without_seams(tmp_path, asset):
    # Blocks are GROUP x GROUP paint tiles (4.096 m): the section at x 15 to 16, y 2 to 3 sits in block (3, 0).
    plan = track_paint.plan_floor((14.0, 1.0, 18.0, 4.0), [[15.0, 2.0, 16.0, 3.0]])
    sizes = {(c, r): s for c, r, s in plan}
    assert sizes[(3, 0)] == track_paint.TILE_PX
    far = track_paint.plan_floor((0.0, 0.0, 12.0, 4.0), [[11.0, 2.0, 12.0, 3.0]])
    assert {(c, r): s for c, r, s in far}[(0, 0)] == track_paint.COARSE_PX
    # The renderer's cost grows with the number of textures (T8d/T8g merge): the Intermediate world's
    # floor is a few dozen at most, not hundreds.
    whole = track_paint.plan_floor((-1.0, -1.0, 22.0, 15.0), [[6.0, 0.0, 18.5, 13.2]])
    assert len(whole) <= 40, len(whole)
    # A block's gutter holds its neighbour's paint: the texture inside the gutter is the same pixels.
    box = [15.8, 2.1, 16.9, 2.9]   # across the block boundary at x = 16.384
    tiles = {(t.col, t.row): t for t in track_paint.write_floor(tuple(box), [box], tmp_path, asset=asset)}
    g = track_paint.GUTTER_PX
    left = cv2.imread(str(tiles[(3, 0)].texture))
    right = cv2.imread(str(tiles[(4, 0)].texture))
    assert np.array_equal(left[:, -2 * g:], right[:, :2 * g])
