"""Sky and ground variety for the dataset generator (T8d): asset cache, DDS skybox, ground mesh."""
import json
import random
import struct
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import cv2

from uamc_sim import backdrop, equirect2dds, sim_assets


# ---- asset cache and manifest -------------------------------------------------------------------

class FakeNet:
    def __init__(self):
        self.urls = []

    def __call__(self, url, destination):
        self.urls.append(url)
        destination.write_bytes(('data of ' + url).encode())


def test_hdri_and_texture_urls_follow_the_polyhaven_patterns():
    assert sim_assets.hdri_url('abandoned_parking') == \
        'https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/1k/abandoned_parking_1k.hdr'
    assert sim_assets.texture_url('asphalt_01', 'nor_gl') == \
        'https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k/asphalt_01/asphalt_01_nor_gl_1k.jpg'


def test_ensure_hdri_downloads_once_and_records_source_and_licence(tmp_path):
    net = FakeNet()
    cache = sim_assets.Cache(tmp_path, net)
    first = cache.ensure_hdri('abandoned_parking')
    second = cache.ensure_hdri('abandoned_parking')
    assert first == second and first.is_file()
    assert len(net.urls) == 1
    record = cache.manifest()['hdri/abandoned_parking']
    assert record['licence'] == 'CC0 1.0'
    assert record['source'].startswith('https://polyhaven.com/a/abandoned_parking')
    assert record['files'][0]['url'] == net.urls[0]
    assert len(record['files'][0]['sha256']) == 64


def test_ensure_ground_fetches_the_three_maps(tmp_path):
    net = FakeNet()
    cache = sim_assets.Cache(tmp_path, net)
    maps = cache.ensure_texture('asphalt_01')
    assert set(maps) == {'diff', 'nor_gl', 'rough'} and all(p.is_file() for p in maps.values())
    assert len(net.urls) == 3
    json.dumps(cache.manifest())


def test_unknown_asset_ids_are_refused_before_any_download(tmp_path):
    net = FakeNet()
    cache = sim_assets.Cache(tmp_path, net)
    with pytest.raises(ValueError):
        cache.ensure_hdri('../../etc/passwd')
    assert net.urls == []


def test_default_cache_is_outside_the_repo(monkeypatch, tmp_path):
    monkeypatch.setenv('UAMC_CACHE_DIR', str(tmp_path))
    assert sim_assets.cache_root() == tmp_path
    monkeypatch.delenv('UAMC_CACHE_DIR')
    assert sim_assets.cache_root().parts[-2:] == ('.cache', 'uamc')


def test_a_failed_download_leaves_no_partial_file(tmp_path):
    def broken(url, destination):
        destination.write_bytes(b'half')
        raise OSError('network down')
    cache = sim_assets.Cache(tmp_path, broken)
    with pytest.raises(OSError):
        cache.ensure_hdri('abandoned_parking')
    assert not list(tmp_path.rglob('*.hdr'))
    assert cache.manifest() == {}


# ---- equirect -> cube map DDS ---------------------------------------------------------------------

def coloured_equirect(width=128, height=64):
    image = np.zeros((height, width, 3), np.uint8)
    image[:] = (40, 40, 40)
    image[:4] = (255, 0, 0)               # top rows (BGR blue)
    image[-4:] = (0, 0, 255)              # bottom rows (BGR red)
    image[:, width // 2 - 4:width // 2 + 4] = (0, 255, 0)   # centre column = straight ahead (+X)
    return image


def face_pixels(dds_bytes, size):
    assert dds_bytes[:4] == b'DDS '
    body = dds_bytes[128:]
    return [np.frombuffer(body[i * size * size * 4:(i + 1) * size * size * 4], np.uint8).reshape(size, size, 4)
            for i in range(6)]


def test_dds_header_is_a_six_face_cubemap(tmp_path):
    source, out = tmp_path / 'sky.png', tmp_path / 'skybox.dds'
    cv2.imwrite(str(source), coloured_equirect())
    equirect2dds.convert(source, out, size=16)
    data = out.read_bytes()
    assert len(data) == 128 + 6 * 16 * 16 * 4
    height, width = struct.unpack('<2I', data[12:20])
    caps2 = struct.unpack('<I', data[112:116])[0]
    assert (height, width) == (16, 16) and caps2 == 0xFE00


def test_forward_is_on_the_plus_x_face_centre_and_up_and_down_on_the_z_faces(tmp_path):
    # Convention measured in gz-rendering 8 (see sim-backgrounds research): image centre is world
    # +X and the cube's Z axis points world-down, so the image's top rows land on the -Z face.
    source, out = tmp_path / 'sky.png', tmp_path / 'skybox.dds'
    cv2.imwrite(str(source), coloured_equirect())
    equirect2dds.convert(source, out, size=16)
    faces = face_pixels(out.read_bytes(), 16)
    assert faces[0][8, 8, 1] > 200 and faces[0][8, 8, 0] < 60   # +X centre: the ahead marker (green)
    assert faces[5][8, 8, 0] > 200 and faces[5][8, 8, 2] < 50   # -Z (world up): the top rows' blue
    assert faces[4][8, 8, 2] > 200 and faces[4][8, 8, 0] < 50   # +Z (world down): the bottom rows' red


def test_yaw_offset_turns_the_backdrop(tmp_path):
    source, a, b = tmp_path / 'sky.png', tmp_path / 'a.dds', tmp_path / 'b.dds'
    cv2.imwrite(str(source), coloured_equirect())
    equirect2dds.convert(source, a, size=16)
    equirect2dds.convert(source, b, size=16, yaw_rad=np.pi)
    assert face_pixels(b.read_bytes(), 16)[1][8, 8, 1] > 200   # the marker is behind now (-X)
    assert face_pixels(a.read_bytes(), 16)[1][8, 8, 1] < 100


def test_hdr_input_is_tone_mapped_into_range(tmp_path):
    hdr = np.full((16, 32, 3), 40.0, np.float32)
    source, out = tmp_path / 'sky.hdr', tmp_path / 'skybox.dds'
    cv2.imwrite(str(source), hdr)
    equirect2dds.convert(source, out, size=8)
    assert face_pixels(out.read_bytes(), 8)[0][4, 4, 0] > 200


# ---- sky media directory -----------------------------------------------------------------------

def fake_media(root):
    textures = root / 'ogre2/media/materials/textures'
    textures.mkdir(parents=True)
    (textures / 'skybox.dds').write_bytes(b'default sky')
    (textures / 'other.png').write_bytes(b'x')
    return root


def test_session_media_copy_replaces_only_the_skybox(tmp_path):
    install = fake_media(tmp_path / 'install')
    dds = tmp_path / 'new.dds'
    dds.write_bytes(b'new sky')
    resource_path = backdrop.make_sky_media(tmp_path / 'session', dds, install)
    textures = resource_path / 'ogre2/media/materials/textures'
    assert (textures / 'skybox.dds').read_bytes() == b'new sky'
    assert (textures / 'other.png').read_bytes() == b'x'
    assert (install / 'ogre2/media/materials/textures/skybox.dds').read_bytes() == b'default sky'


def test_find_rendering_install_uses_the_environment_first(monkeypatch, tmp_path):
    install = fake_media(tmp_path / 'custom')
    monkeypatch.setenv('GZ_RENDERING_RESOURCE_PATH', str(install))
    assert backdrop.find_rendering_install() == install


# ---- ground ------------------------------------------------------------------------------------

def test_ground_mesh_tiles_the_texture_over_the_area(tmp_path):
    obj = tmp_path / 'ground.obj'
    backdrop.write_ground_obj(obj, 4.0, 2.0, tile_m=0.5)
    lines = obj.read_text().splitlines()
    vertices = [l.split()[1:] for l in lines if l.startswith('v ')]
    uvs = [tuple(float(v) for v in l.split()[1:]) for l in lines if l.startswith('vt ')]
    assert len(vertices) == 4 and len(uvs) == 4
    assert max(u for u, _ in uvs) == pytest.approx(8.0) and max(v for _, v in uvs) == pytest.approx(4.0)
    assert sum(1 for l in lines if l.startswith('f ')) == 2
    xs = sorted(float(v[0]) for v in vertices)
    assert xs[0] == pytest.approx(-2.0) and xs[-1] == pytest.approx(2.0)


def ground_model():
    return ET.fromstring(
        '<model name="ground"><static>true</static><link name="g"><collision name="floor"><geometry>'
        '<plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></collision>'
        '<visual name="dark_surface"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane>'
        '</geometry><material><ambient>0.08 0.09 0.1 1</ambient></material></visual></link></model>')


def test_apply_ground_replaces_only_the_visual_with_a_textured_mesh(tmp_path):
    model = ground_model()
    spec = backdrop.PreparedGround(
        name='asphalt', tile_m=0.5, albedo=tmp_path / 'a.jpg', normal=tmp_path / 'n.jpg',
        roughness=tmp_path / 'r.jpg')
    backdrop.apply_ground(model, spec, 4.0, 2.0, tmp_path)
    visual = model.find('link/visual')
    assert visual.find('geometry/mesh/uri').text == f'file://{tmp_path}/ground.obj'
    metal = visual.find('material/pbr/metal')
    assert metal.find('albedo_map').text == str(tmp_path / 'a.jpg')
    assert metal.find('normal_map').text == str(tmp_path / 'n.jpg')
    assert metal.find('roughness_map').text == str(tmp_path / 'r.jpg')
    assert model.find('link/collision/geometry/plane/size').text == '20 20'      # physics untouched
    assert (tmp_path / 'ground.obj').is_file()


def test_unknown_ground_name_is_an_error():
    with pytest.raises(ValueError):
        backdrop.ground_spec('lava')


def test_default_ground_is_none_so_the_world_is_untouched():
    assert backdrop.ground_spec('default') is None


def test_darkening_scales_the_albedo_into_the_session_copy(tmp_path):
    source = tmp_path / 'diff.png'
    cv2.imwrite(str(source), np.full((4, 4, 3), 200, np.uint8))
    out = backdrop.darken(source, tmp_path / 'dark.png', 0.25)
    assert cv2.imread(str(out))[0, 0, 0] == 50


def test_enable_sky_adds_the_sky_element_once():
    world = ET.fromstring('<world><scene><background>0 0 0 1</background></scene></world>')
    backdrop.enable_sky(world)
    backdrop.enable_sky(world)
    assert len(world.findall('scene/sky')) == 1


def test_session_backdrops_are_reproducible_and_cycle_grounds():
    from uamc_sim import dataset_session
    a = dataset_session.draw_backdrops(random.Random(3), 5, ['asphalt', 'slate'], ['s1', 's2', 's3'])
    b = dataset_session.draw_backdrops(random.Random(3), 5, ['asphalt', 'slate'], ['s1', 's2', 's3'])
    assert a == b and [g for g, _ in a] == ['asphalt', 'slate', 'asphalt', 'slate', 'asphalt']
    assert {s for _, s in a} <= {'s1', 's2', 's3'}
    assert len({s for _, s in a[:3]}) == 3          # a sky is not reused before all have been used


def test_no_skies_means_no_sky_choice():
    from uamc_sim import dataset_session
    assert dataset_session.draw_backdrops(random.Random(1), 3, ['default'], []) == [('default', None)] * 3
