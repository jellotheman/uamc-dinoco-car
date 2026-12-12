"""Ground and sky variety for course scenes (T8d; sim only).

The default scene is unchanged: a flat dark plane, no sky element. Two opt-in looks exist so a detector
dataset does not see one background only:

* Ground: `asphalt` (dark road surface) or `slate` (the organiser's surface is dark Black Slate rolls: a
  dark, matte slate texture). The CC0 albedo texture repeats every `tile_m` metres under the organiser's
  paint in the course floor's textures (`track_paint.write_floor`, T8g); the normal and roughness maps are
  fetched and recorded but not used, because a floor tile has one set of texture coordinates for its
  paint. Collision stays the plane.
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
