"""Validate the competition course's packaged dependencies and physical features."""
import importlib.util
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from uamc_sim.scenario import resolve_scenario

ROOT = Path(__file__).resolve().parents[1]
WORLDS = ROOT / 'worlds'
NS = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}


def generator():
    spec = importlib.util.spec_from_file_location('competition_generator', WORLDS / 'generate_competition.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_course_resolves_with_its_meshes_and_shared_dashboard():
    selected = resolve_scenario(ROOT, 'competition')
    data = json.loads((WORLDS / 'competition_geometry.json').read_text())
    assert selected.world_name == 'competition'
    assert selected.spawn == pytest.approx(data['spawn'])
    assert selected.rviz_config == resolve_scenario(ROOT, 'practice').rviz_config
    world = ET.parse(selected.world).getroot().find('world')
    assert {p.get('name').split('::')[-1] for p in world.findall('plugin')} == {
        'Physics', 'UserCommands', 'SceneBroadcaster', 'Sensors', 'Imu'}
    assert not world.findall('include')  # No remote Fuel model dependencies.
    uris = [node.text for node in world.findall('.//mesh/uri')]
    assert len(uris) == 1
    for uri in uris:
        path = (Path(selected.world).parent / uri).resolve()
        assert path.is_relative_to(WORLDS.resolve())
        assert path.is_file()


def test_paint_mesh_triangles_face_up_and_do_not_add_collisions():
    world = ET.parse(WORLDS / 'competition.sdf').getroot().find('world')
    for model in world.findall('model'):
        if not model.get('name').endswith('_paint'):
            continue
        assert not model.findall('.//collision')
        mesh = ET.parse(WORLDS / model.findtext('.//mesh/uri'))
        values = list(map(float, mesh.findtext('.//c:float_array', namespaces=NS).split()))
        assert all(math.isfinite(v) for v in values)
        vertices = [values[i:i+3] for i in range(0, len(values), 3)]
        indices = list(map(int, mesh.findtext('.//c:triangles/c:p', namespaces=NS).split()))
        assert len(indices) % 3 == 0
        for i in range(0, len(indices), 3):
            a,b,c = [vertices[j] for j in indices[i:i+3]]
            # Back-facing paint silently disappears from simulated camera images.
            assert (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]) > 0
        assert min(v[2] for v in vertices) >= .003
        assert max(v[2] for v in vertices) <= .08300001


def test_ramp_is_traversable_and_tunnel_clears_the_simulated_sensors():
    world = ET.parse(WORLDS / 'competition.sdf').getroot().find('world')
    ramps = [world.find(f"./model[@name='ramp_{i}']") for i in range(3)]
    for ramp in ramps:
        assert ramp.find('.//collision') is not None
        pose = list(map(float, ramp.findtext('pose').split()))
        assert abs(pose[4]) < math.radians(4)
    plateau = ramps[1]
    z = float(plateau.findtext('pose').split()[2])
    height = float(plateau.findtext('.//collision/geometry/box/size').split()[2])
    assert z + height / 2 == pytest.approx(.08)
    roofs = [m for m in world.findall('model') if m.get('name').startswith('tunnel_roof_')]
    assert roofs
    for roof in roofs:
        z = float(roof.findtext('pose').split()[2])
        height = float(roof.findtext('.//collision/geometry/box/size').split()[2])
        assert z - height / 2 > .5
    assert world.find("./model[@name='roundabout_island']//collision") is not None


def test_generated_course_assets_remain_reproducible():
    module = generator()
    assert (WORLDS / 'competition.sdf').read_text() == module.generate()
    data = json.loads((WORLDS / 'competition_geometry.json').read_text())
    assert data == json.loads(json.dumps(module.metadata()))
    assert (WORLDS / 'competition_assets' / 'white.dae').read_text() == module.mesh_xml(module.painting()[0])

def test_bus_lane_is_red_and_visual_only():
    world = ET.parse(WORLDS / 'competition.sdf').getroot().find('world')
    buses = [m for m in world.findall('model') if m.get('name').startswith('bus_lane_')]
    assert len(buses) == 2
    for bus in buses:
        assert not bus.findall('.//collision')
        diffuse = list(map(float, bus.findtext('.//material/diffuse').split()))
        assert diffuse[0] > .7 and diffuse[1] < .1 and diffuse[2] < .1
