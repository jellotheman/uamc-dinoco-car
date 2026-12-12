"""The Intermediate scene's floor paint, from the organiser's track drawing (T8g; sim only).

One source of paint geometry: the organiser's full-arena drawing (`assets/organiser/Track.svg`). It is
rasterised offline by `track_raster` into RGBA tiles (`assets/track_paint/`, committed) and here those
tiles are composited over the scene's ground (the flat default, or a T8d asphalt/slate texture) into the
floor textures the world writer lays out. Nothing in the course scene draws paint any other way.

Frame (registered against the GraphML, pinned by `test_track_paint.py`): one drawing millimetre is one
course millimetre, course x runs along the drawing's x, course y runs up from the drawing's bottom edge
(SVG y runs down), and the origin is the drawing's lower-left corner. The SVG's user unit is 1/96 inch
(its viewBox is 78039.111 x 52149.738 units for 20647.85 x 13797.95 mm).

Tiles: `TILE_PX` x `TILE_PX` pixels at `MM_PER_PX`, so tile (col, row) covers course
x in [col, col + 1) * TILE_M and y in [row, row + 1) * TILE_M; a tile image's first row is its top (high y).
"""
from dataclasses import dataclass
from pathlib import Path
import hashlib
import json
import math

import cv2
import numpy as np

DRAWING_W_MM = 20647.85
DRAWING_H_MM = 13797.95
VIEWBOX_W = 78039.111
MM_PER_UNIT = DRAWING_W_MM / VIEWBOX_W
MM_PER_PX = 2.0
TILE_PX = 512
TILE_M = TILE_PX * MM_PER_PX / 1000.0
INDEX_NAME = 'index.json'
INDEX_SCHEMA = 'uamc.track_paint/1'
RASTERISER = 'CairoSVG==2.9.1'
FRAME_NOTE = ('course frame: x = drawing x, y = drawing height - drawing y (mm to m), origin at the '
              "drawing's lower-left corner")
ASSET_RELATIVE = Path('assets/track_paint')


def course_to_svg(x_m, y_m):
    """SVG user units (u right, v down) of a course point in metres."""
    return x_m * 1000.0 / MM_PER_UNIT, (DRAWING_H_MM - y_m * 1000.0) / MM_PER_UNIT


def svg_to_course(u, v):
    return u * MM_PER_UNIT / 1000.0, (DRAWING_H_MM - v * MM_PER_UNIT) / 1000.0


def grid_size():
    """(columns, rows) of tiles that cover the drawing."""
    return (math.ceil(DRAWING_W_MM / 1000.0 / TILE_M), math.ceil(DRAWING_H_MM / 1000.0 / TILE_M))


def tile_name(col, row):
    return f'tile_{col:02d}_{row:02d}.png'


def tile_bounds(col, row):
    """(x0, y0, x1, y1) in course metres."""
    return (col * TILE_M, row * TILE_M, (col + 1) * TILE_M, (row + 1) * TILE_M)


def asset_dir():
    """The committed tiles: the installed copy in the package share directory, or the source tree's."""
    try:
        from ament_index_python.packages import get_package_share_path
        installed = get_package_share_path('uamc_sim') / ASSET_RELATIVE
        if installed.is_dir():
            return installed
    except Exception:  # not installed (running from a checkout)
        pass
    return Path(__file__).resolve().parents[1] / ASSET_RELATIVE


class PaintAsset:
    """The committed paint tiles: RGBA, colour as drawn, alpha the paint's coverage of the pixel."""

    def __init__(self, directory=None):
        self.directory = Path(directory) if directory is not None else asset_dir()
        self.index = json.loads((self.directory / INDEX_NAME).read_text())
        if self.index.get('schema') != INDEX_SCHEMA:
            raise ValueError(f'Unsupported paint index in {self.directory}')
        if self.index['mm_per_px'] != MM_PER_PX or self.index['tile_px'] != TILE_PX:
            raise ValueError('Paint tiles were made at another resolution; regenerate them')
        self.tiles = {tuple(t) for t in self.index['tiles']}
        self._cache = {}

    def tile(self, col, row):
        """BGRA uint8 image of a tile (all transparent where the drawing has no paint)."""
        key = (col, row)
        if key not in self._cache:
            if key in self.tiles:
                image = cv2.imread(str(self.directory / tile_name(col, row)), cv2.IMREAD_UNCHANGED)
                if image is None or image.shape != (TILE_PX, TILE_PX, 4):
                    raise ValueError(f'Bad paint tile {tile_name(col, row)}')
            else:
                image = np.zeros((TILE_PX, TILE_PX, 4), np.uint8)
            self._cache[key] = image
        return self._cache[key]

    def tile_sha256(self, col, row):
        if (col, row) not in self.tiles:
            return 'empty'
        return hashlib.sha256((self.directory / tile_name(col, row)).read_bytes()).hexdigest()

    def window(self, c0, r0, c1, r1):
        """BGRA of the paint-pixel window [c0, c1) x [r0, r1) (pixel column c spans course x in
        [c, c + 1) * MM_PER_PX mm, row r likewise in y), top row (high y) first."""
        out = np.zeros((r1 - r0, c1 - c0, 4), np.uint8)
        for tc in range(c0 // TILE_PX, (c1 - 1) // TILE_PX + 1):
            for tr in range(r0 // TILE_PX, (r1 - 1) // TILE_PX + 1):
                if (tc, tr) not in self.tiles:
                    continue
                tile = self.tile(tc, tr)[::-1]   # bottom row first: row index grows with y
                gx0, gy0 = tc * TILE_PX, tr * TILE_PX
                ax0, ay0 = max(c0, gx0), max(r0, gy0)
                ax1, ay1 = min(c1, gx0 + TILE_PX), min(r1, gy0 + TILE_PX)
                if ax0 < ax1 and ay0 < ay1:
                    out[ay0 - r0:ay1 - r0, ax0 - c0:ax1 - c0] = tile[ay0 - gy0:ay1 - gy0, ax0 - gx0:ax1 - gx0]
        return out[::-1].copy()

    def coverage(self, x0, y0, x1, y1):
        """Paint coverage (float 0..1, top row = high y) over a course rectangle, at MM_PER_PX; the
        rectangle is snapped outward to whole pixels. Returns (image, (x0, y0) of its lower-left)."""
        px = MM_PER_PX / 1000.0
        c0, r0 = math.floor(x0 / px + 1e-9), math.floor(y0 / px + 1e-9)
        c1, r1 = math.ceil(x1 / px - 1e-9), math.ceil(y1 / px - 1e-9)
        return self.window(c0, r0, c1, r1)[:, :, 3].astype(np.float32) / 255.0, (c0 * px, r0 * px)


# --- the floor a course world lays out ----------------------------------------------------------

FINE_MARGIN_M = 1.0       # tiles this close to a section box get the full resolution
COARSE_PX = 128           # elsewhere a tile is 8 mm per pixel (seen only from far away)
# A floor block is GROUP x GROUP paint tiles in one texture and one quad. The renderer's cost grows with
# the number of distinct textures, not their size: 196 textures of one tile each ran the Intermediate world
# at a quarter of real time (a mission's wall-clock sensor timeouts then never held), the same floor as 16
# blocks does not (measured in the merge of T8d/T8g, see the decisions page).
GROUP = 4
BLOCK_PX = GROUP * TILE_PX
BLOCK_M = GROUP * TILE_M
# Each floor texture carries a border this wide copied from its neighbours, and the quad's texture
# coordinates skip it: a renderer samples a texture with wrap-around, so without it paint near one edge
# of a tile bleeds onto the opposite edge. 8 px keeps mip levels 0-3 clean.
GUTTER_PX = 8
# Floor texture colours (8-bit RGB), calibrated in Gazebo 8 under the base world's lights (T8g): a
# texture renders at about 0.855 x its value (the renderer reads textures as sRGB and plain material
# colours as linear, and ignores a material ambient term on a textured floor). The default ground is
# the value that renders like the old flat plane (rendered 82, 86, 89); paint is the drawing's colour at
# full strength, rendering at about 218 (the old paint boxes rendered at about 231, the most a texture
# can reach is 218).
DEFAULT_GROUND_RGB8 = (96, 101, 104)
PAINT_GAIN_RGB = (1.0, 1.0, 0.98)
FLOOR_Z_M = 0.0
FLOOR_MESH = 'floor_tile.obj'


@dataclass(frozen=True)
class FloorTile:
    col: int        # block column: the block covers paint tiles GROUP * col ... GROUP * col + GROUP - 1
    row: int
    size_px: int    # TILE_PX (full resolution) or COARSE_PX per paint tile; the texture adds a gutter all round
    texture: Path

    @property
    def centre(self):
        return ((self.col + 0.5) * BLOCK_M, (self.row + 0.5) * BLOCK_M)

    @property
    def visual_name(self):
        return f'floor_{self.col}_{self.row}'


def _near(bounds, boxes, margin):
    x0, y0, x1, y1 = bounds
    return any(x0 < b[2] + margin and x1 > b[0] - margin and y0 < b[3] + margin and y1 > b[1] - margin
               for b in boxes)


def plan_floor(bounds, boxes):
    """[(block col, block row, size_px)] of the floor blocks covering `bounds` (x0, y0, x1, y1 in course
    metres): a block is full resolution when any of its paint tiles is within FINE_MARGIN_M of a section
    box, COARSE_PX per tile elsewhere."""
    x0, y0, x1, y1 = bounds
    plan = []
    for brow in range(math.floor(y0 / BLOCK_M), math.ceil(y1 / BLOCK_M)):
        for bcol in range(math.floor(x0 / BLOCK_M), math.ceil(x1 / BLOCK_M)):
            fine = _near((bcol * BLOCK_M, brow * BLOCK_M, (bcol + 1) * BLOCK_M, (brow + 1) * BLOCK_M),
                         boxes, FINE_MARGIN_M)
            plan.append((bcol, brow, TILE_PX if fine else COARSE_PX))
    return plan


def _bgr(rgb8):
    return np.array(list(reversed(rgb8)), np.float32)


def read_ground(path):
    texture = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if texture is None:
        raise ValueError(f'Cannot read ground texture {path}')
    return texture


def background(c0, r0, size, texture=None, ground_tile_m=None):
    """BGR float32 of the paint-pixel window starting at (c0, r0), `size` pixels square: the flat
    default ground, or a ground texture (BGR image) repeating every `ground_tile_m` metres in the course
    frame, so neighbouring tiles join without a seam."""
    if texture is None:
        return np.broadcast_to(_bgr(DEFAULT_GROUND_RGB8), (size, size, 3)).astype(np.float32)
    h, w = texture.shape[:2]
    px = MM_PER_PX / 1000.0
    x = (c0 + np.arange(size) + 0.5) * px
    y = (r0 + size - np.arange(size) - 0.5) * px
    u = (np.mod(x, ground_tile_m) / ground_tile_m * w - 0.5).astype(np.float32)
    v = ((1.0 - np.mod(y, ground_tile_m) / ground_tile_m) * h - 0.5).astype(np.float32)
    map_x, map_y = np.meshgrid(u, v)
    if w * px / ground_tile_m > 1.5:   # the texture is finer than the floor: average it down first
        scale = ground_tile_m / px / w
        texture = cv2.resize(texture, (max(1, round(w * scale)), max(1, round(h * scale))),
                             interpolation=cv2.INTER_AREA)
        map_x, map_y = (map_x + 0.5) * scale - 0.5, (map_y + 0.5) * scale - 0.5
    return cv2.remap(texture, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP).astype(np.float32)


def compose(paint_bgra, ground_bgr):
    """The floor texture (BGR uint8): drawn paint, tinted to the sim's paint white, over the ground."""
    alpha = paint_bgra[:, :, 3:4].astype(np.float32) / 255.0
    paint = paint_bgra[:, :, :3].astype(np.float32) * np.array(list(reversed(PAINT_GAIN_RGB)), np.float32)
    return np.clip(ground_bgr * (1.0 - alpha) + paint * alpha + 0.5, 0, 255).astype(np.uint8)


def write_floor_mesh(path):
    """One BLOCK_M square quad centred on the origin; its texture coordinates run over the texture
    inside the gutter, (0, 0) towards the lower-left."""
    h = BLOCK_M / 2
    lo = GUTTER_PX / (BLOCK_PX + 2 * GUTTER_PX)
    hi = 1.0 - lo
    Path(path).write_text(
        '# uamc floor block: one quad, the texture once inside its gutter\n'
        f'v {-h:.6g} {-h:.6g} 0\nv {h:.6g} {-h:.6g} 0\nv {h:.6g} {h:.6g} 0\nv {-h:.6g} {h:.6g} 0\n'
        f'vt {lo:.9g} {lo:.9g}\nvt {hi:.9g} {lo:.9g}\nvt {hi:.9g} {hi:.9g}\nvt {lo:.9g} {hi:.9g}\n'
        'vn 0 0 1\n'
        'f 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')
    return Path(path)


def write_floor(bounds, boxes, out_dir, ground=None, asset=None):
    """Compose every floor tile of `bounds` into `out_dir` (PNG) and write the quad mesh there; returns
    the [FloorTile] list. `ground` is a `backdrop.PreparedGround` or None for the flat default."""
    asset = asset if asset is not None else PaintAsset()
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    write_floor_mesh(out_dir / FLOOR_MESH)
    ground_texture = read_ground(ground.albedo) if ground is not None else None
    tiles = []
    full = BLOCK_PX + 2 * GUTTER_PX
    for col, row, size in plan_floor(bounds, boxes):
        c0, r0 = col * BLOCK_PX - GUTTER_PX, row * BLOCK_PX - GUTTER_PX
        ground_bgr = background(c0, r0, full, ground_texture, ground.tile_m if ground is not None else None)
        image = compose(asset.window(c0, r0, c0 + full, r0 + full), ground_bgr)
        if size != TILE_PX:
            scaled = full * size // TILE_PX
            image = cv2.resize(image, (scaled, scaled), interpolation=cv2.INTER_AREA)
        texture = out_dir / f'floor_{col}_{row}.png'
        cv2.imwrite(str(texture), image)
        tiles.append(FloorTile(col, row, size, texture))
    return tiles
