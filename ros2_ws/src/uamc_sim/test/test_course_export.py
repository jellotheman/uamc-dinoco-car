"""The real graph and overlay through course_export into the writer (needs the built workspace)."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_path
import pytest
from uamc_sim import course_world

SIM = Path(__file__).resolve().parents[1]
MANIFEST = json.loads((SIM / 'config/course_intermediate.json').read_text())
# Nodes 242 and 245 are passed straight (T2 refuses only their turning movements; their side
# branches 262 and 270 are outside the section), so they are not in this list.
REFUSED = {'186', '187', '199', '200', '206', '207', '208', '210', '262', '270', '402', '482'}


@pytest.fixture(scope='module')
def snapshot():
    data = get_package_share_path('uamc_course') / 'data'
    exporter = Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export')
    return course_world.export_snapshot(
        data / MANIFEST['course']['graph'], data / MANIFEST['course']['overlay'], exporter)


def test_export_is_keep_left_with_overlay_ids(snapshot):
    assert snapshot['traffic_side'] == 'keep_left'
    assert len(snapshot['nodes']) == 505 and len(snapshot['edges']) == 556
    assert {s['id'] for s in snapshot['signals']} == set(MANIFEST['signals'])


def test_intermediate_scene_is_drawn_and_avoids_refused_nodes(snapshot, tmp_path):
    out = tmp_path / 'intermediate.sdf'
    index = course_world.write_course_world(
        SIM / 'worlds/practice_base.sdf', out, snapshot, MANIFEST, SIM / 'textures')
    world = ET.parse(out).getroot().find('world')
    names = {m.attrib['name'] for m in world.findall('model')}
    assert {'signal_tl_junction', 'sign_sign_roundabout_342',
            'sign_sign_roundabout_343'} <= names
    assert 'course_markings' not in names   # the floor tiles are the paint (T8g)
    # The painted floor ends a metre outside the drawing; a flat plane under it carries the ground to the
    # horizon, so the camera never sees the floor's edge (T8 dataset).
    ground = world.find("model[@name='ground']/link")
    far = ground.find("visual[@name='far_ground']")
    x0, y0, x1, y1 = index['bounds']
    assert float(far.find('geometry/plane/size').text.split()[0]) > 3 * (x1 - x0)
    assert float(far.find('pose').text.split()[2]) < 0.0
    assert len(far.find('material/diffuse').text.split()) == 4
    assert set(index['parking_bays']) == {'bay_s1', 'bay_s2', 'bay_s3'}
    assert set(index['stop_lines']) == {'sl_junction_south', 'sl_ring_342', 'sl_ring_318', 'sl_junction_north', 'sl_bottom_road'}
    edges = {e['id']: e for e in snapshot['edges']}
    used = {n for i in index['edges'] for n in (edges[i]['from'], edges[i]['to'])}
    assert not used & REFUSED
    # Roundabout 333-341 and the junction 57-60 are inside the drawn section.
    assert {'333', '341', '57', '60'} <= used
    assert index['spawn']['start'] == 'start_route'
