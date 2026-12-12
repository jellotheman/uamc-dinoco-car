"""Ground and sky variety for course scenes (T8d; sim only).

The default scene is unchanged: a flat dark plane, no sky element. Two opt-in looks exist so a detector
dataset does not see one background only:

* Ground: `asphalt` (dark road surface) or `slate` (the organiser's surface is dark Black Slate rolls: a
  dark, matte slate texture). The visual becomes a two-triangle mesh whose texture coordinates run past 1,
  so the CC0 PBR texture tiles at `tile_m` metres (a `<plane>` would stretch it once over the whole floor).
  Collision stays the plane, and the white lane paint (boxes at 1 mm) stays on top.
* Sky: Gazebo 8 draws `<sky/>` from a texture named `skybox.dds` on the ogre2 resource path, and ignores
  the SDF's cubemap URI. A per-session copy of the install's `ogre2/media` directory gets the converted
  panorama (`equirect2dds`) and the process starts with `GZ_RENDERING_RESOURCE_PATH` pointing at it. The
  sky is a background picture only: it does not light the scene.
"""
from dataclasses import dataclass
from pathlib import Path
import os
import shutil
import xml.etree.ElementTree as ET

import cv2

DEFAULT_GROUND = 'default'
RESOURCE_ENV = 'GZ_RENDERING_RESOURCE_PATH'
SKYBOX_RELATIVE = Path('ogre2/media/materials/textures/skybox.dds')


@dataclass(frozen=True)
class GroundSpec:
    texture_id: str       # Poly Haven id (CC0)
    tile_m: float         # one texture repeat covers this many metres
    albedo_gain: float    # 1 keeps the picture; less darkens the session's copy (a dark matte look)
    roughness: float      # unused when the texture has its own map; documented for the SDF fallback


GROUNDS = {
    'asphalt': GroundSpec('asphalt_01', 0.5, 1.0, 1.0),
    'slate': GroundSpec('slate_floor_03', 0.5, 0.6, 1.0),
}
GROUND_NAMES = (DEFAULT_GROUND, *GROUNDS)


@dataclass(frozen=True)
class PreparedGround:
    name: str
    tile_m: float
    albedo: Path
    normal: Path
    roughness: Path


def ground_spec(name):
    """The `GroundSpec` of a named ground, None for the default (untouched) one."""
    if name == DEFAULT_GROUND:
        return None
    if name not in GROUNDS:
        raise ValueError(f"Unknown ground '{name}'; choose one of {', '.join(GROUND_NAMES)}")
    return GROUNDS[name]


def darken(source, destination, gain):
    image = cv2.imread(str(source))
    if image is None:
        raise ValueError(f'Cannot read {source}')
    cv2.imwrite(str(destination), (image.astype(float) * gain).round().clip(0, 255).astype('uint8'))
    return Path(destination)


def prepare_ground(name, cache, work_dir):
    """Fetch (once, into the cache) and stage a named ground's textures under `work_dir`; None for the
    default ground. The albedo is darkened in the staged copy when the spec asks, never in the cache."""
    spec = ground_spec(name)
    if spec is None:
        return None
    maps = cache.ensure_texture(spec.texture_id)
    work_dir = Path(work_dir)
    work_dir.mkdir(parents=True, exist_ok=True)
    albedo = maps['diff']
    if spec.albedo_gain != 1.0:
        albedo = darken(albedo, work_dir / f'{name}_albedo.png', spec.albedo_gain)
    return PreparedGround(name, spec.tile_m, albedo, maps['nor_gl'], maps['rough'])


def write_ground_obj(path, width_m, height_m, tile_m):
    """A flat two-triangle mesh centred on the origin whose UVs span `size / tile_m` repeats."""
    hw, hh = width_m / 2, height_m / 2
    u, v = width_m / tile_m, height_m / tile_m
    Path(path).write_text(
        '# uamc ground: one quad, UVs tile the texture\n'
        f'v {-hw:.6g} {-hh:.6g} 0\nv {hw:.6g} {-hh:.6g} 0\nv {hw:.6g} {hh:.6g} 0\nv {-hw:.6g} {hh:.6g} 0\n'
        f'vt 0 0\nvt {u:.6g} 0\nvt {u:.6g} {v:.6g}\nvt 0 {v:.6g}\n'
        'vn 0 0 1\n'
        'f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')


def apply_ground(ground_model, prepared, width_m, height_m, mesh_dir):
    """Replace the ground model's visual with the textured, tiled mesh (the collision is untouched)."""
    visual = ground_model.find('link/visual')
    if visual is None:
        raise ValueError('The base world has no ground visual')
    mesh_dir = Path(mesh_dir)
    mesh_dir.mkdir(parents=True, exist_ok=True)
    write_ground_obj(mesh_dir / 'ground.obj', width_m, height_m, prepared.tile_m)
    for child in list(visual):
        if child.tag in ('geometry', 'material'):
            visual.remove(child)
    mesh = ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh')
    ET.SubElement(mesh, 'uri').text = f'file://{mesh_dir / "ground.obj"}'
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'diffuse').text = '1 1 1 1'
    metal = ET.SubElement(ET.SubElement(material, 'pbr'), 'metal')
    ET.SubElement(metal, 'albedo_map').text = str(prepared.albedo)
    ET.SubElement(metal, 'normal_map').text = str(prepared.normal)
    ET.SubElement(metal, 'roughness_map').text = str(prepared.roughness)
    ET.SubElement(metal, 'metalness').text = '0'


def enable_sky(world_el):
    scene = world_el.find('scene')
    if scene is None:
        scene = ET.SubElement(world_el, 'scene')
    if scene.find('sky') is None:
        ET.SubElement(scene, 'sky')


def find_rendering_install():
    """The directory holding `ogre2/media` that Gazebo's renderer loads by default."""
    candidates = []
    if os.environ.get(RESOURCE_ENV):
        candidates.append(Path(os.environ[RESOURCE_ENV]))
    for root in sorted(Path('/opt/ros').glob('*/opt/gz_rendering_vendor/share/gz/gz-rendering*')) + \
            sorted(Path('/usr/share/gz').glob('gz-rendering*')):
        candidates.append(root)
    for candidate in candidates:
        if (candidate / SKYBOX_RELATIVE).is_file():
            return candidate
    raise FileNotFoundError('Cannot find the gz-rendering ogre2 media directory (set GZ_RENDERING_RESOURCE_PATH)')


def make_sky_media(session_dir, dds, install=None):
    """Copy the renderer's media to `session_dir` with `dds` as its skybox; returns the directory to put
    in GZ_RENDERING_RESOURCE_PATH. The system's own files are never touched."""
    install = Path(install) if install is not None else find_rendering_install()
    session_dir = Path(session_dir)
    shutil.copytree(install / 'ogre2/media', session_dir / 'ogre2/media', dirs_exist_ok=True)
    shutil.copyfile(dds, session_dir / SKYBOX_RELATIVE)
    return session_dir
