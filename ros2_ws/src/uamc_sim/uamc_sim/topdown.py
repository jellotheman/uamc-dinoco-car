"""Draw a course world's floor from above, straight from its SDF, and compare its paint with the
organiser's drawing (T8g; sim only).

The permanent check that the paint Gazebo shows is the organiser's: `render` lays out what the world
file holds (every floor tile's texture at its pose, and every box visual on or near the floor, coloured by
its material; things standing above it, such as sign faces and lamps, are left out) on a
course-frame grid, and `paint_agreement` compares the bright paint in that picture with the drawing's
paint tiles (`track_paint.PaintAsset`). Nothing here reads the snapshot: a world that drew paint some
other way (boxes along graph edges, say) shows up as paint where the drawing has none.

    python3 -m uamc_sim.topdown WORLD.sdf OUT.png [x0 y0 x1 y1 [MM_PER_PX]]

The live renderer is checked separately by the course smoke (a camera looking straight down).
"""
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from uamc_sim import track_paint

GROUND_BGR = (89, 86, 82)     # outside every floor tile
PAINT_ABOVE = 120             # a pixel brighter than this (max channel) counts as paint
TOLERANCE_PX = 2              # paint within this many pixels of drawn paint agrees


FLOOR_BAND_M = 0.01   # a box whose bottom is this close to the floor is drawn as lying on it


def _pose(element):
    p = element.find('pose')
    values = [float(v) for v in p.text.split()] if p is not None and p.text else []
    values += [0.0] * (6 - len(values))
    return values


def _compose(a, b):
    c, s = math.cos(a[5]), math.sin(a[5])
    return [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2], 0.0, 0.0, a[5] + b[5]]


def _colour(visual):
    for tag in ('material/diffuse', 'material/ambient'):
        element = visual.find(tag)
        if element is not None and element.text:
            r, g, b = (float(v) for v in element.text.split()[:3])
            return (round(b * 255), round(g * 255), round(r * 255))
    return (255, 255, 255)


@dataclass
class Grid:
    x0: float
    y0: float
    x1: float
    y1: float
    mm_per_px: float

    @property
    def m_per_px(self):
        return self.mm_per_px / 1000.0

    @property
    def shape(self):
        return (round((self.y1 - self.y0) / self.m_per_px), round((self.x1 - self.x0) / self.m_per_px))

    def pixel(self, x, y):
        """Fractional (column, row) of a course point; row 0 is the top (high y)."""
        return ((x - self.x0) / self.m_per_px, (self.y1 - y) / self.m_per_px)


def _affine(c0, r0, sx, sy):
    """Source pixel (i, j) -> grid pixel, where the source's outer corner lands at grid (c0, r0) and one
    source pixel spans (sx, sy) grid pixels; OpenCV places pixel centres at integer coordinates."""
    return np.array([[sx, 0.0, c0 + 0.5 * sx - 0.5], [0.0, sy, r0 + 0.5 * sy - 0.5]], np.float32)


def _visuals(world):
    """(world pose, visual element) of every visual of every model, in file order."""
    for model in world.iter('model'):
        model_pose = _pose(model)
        for link in model.findall('link'):
            link_pose = _compose(model_pose, _pose(link))
            for visual in link.findall('visual'):
                yield _compose(link_pose, _pose(visual)), visual


def render(world_sdf, grid):
    """BGR image of the world's floor on `grid`, seen from above: the floor tiles and every box visual whose
    bottom is within FLOOR_BAND_M of the floor (paint boxes, or anything else lying on it). Sign faces and
    signal heads stand above the floor; from above a sign face is a 6 cm by 2 mm stroke, not paint."""
    world = ET.parse(world_sdf).getroot().find('world')
    rows, cols = grid.shape
    image = np.empty((rows, cols, 3), np.uint8)
    image[:] = GROUND_BGR
    floor, boxes = [], []
    for pose, visual in _visuals(world):
        albedo = visual.find('material/pbr/metal/albedo_map')
        mesh = visual.find('geometry/mesh/uri')
        if mesh is not None and albedo is not None and Path(mesh.text).name == track_paint.FLOOR_MESH:
            floor.append((pose, Path(albedo.text)))
        elif visual.find('geometry/box/size') is not None:
            boxes.append((pose, visual))
        elif visual.find('geometry/plane') is not None and visual.find('material') is not None:
            image[:] = _colour(visual)   # the plain ground plane of a world without floor tiles
    half = track_paint.BLOCK_M / 2
    for pose, texture in floor:
        if abs(pose[5]) > 1e-9:
            raise ValueError('Floor tiles are never rotated')
        tile = cv2.imread(str(texture), cv2.IMREAD_COLOR)
        if tile is None:
            raise ValueError(f'Cannot read floor texture {texture}')
        gutter = round(track_paint.GUTTER_PX * tile.shape[1] / (track_paint.BLOCK_PX + 2 * track_paint.GUTTER_PX))
        tile = tile[gutter:tile.shape[0] - gutter, gutter:tile.shape[1] - gutter]
        c0, r0 = grid.pixel(pose[0] - half, pose[1] + half)
        c1, r1 = grid.pixel(pose[0] + half, pose[1] - half)
        # Texture pixels to grid pixels (texture row 0 is the tile's top edge), centre to centre.
        h, w = tile.shape[:2]
        m = _affine(c0, r0, (c1 - c0) / w, (r1 - r0) / h)
        warped = cv2.warpAffine(tile, m, (cols, rows), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        mask = cv2.warpAffine(np.full((h, w), 255, np.uint8), m, (cols, rows), flags=cv2.INTER_NEAREST)
        image[mask > 0] = warped[mask > 0]
    for pose, visual in boxes:
        sx, sy, sz = (float(v) for v in visual.find('geometry/box/size').text.split())
        if sx > 30 or sy > 30 or pose[2] - sz / 2 > FLOOR_BAND_M:
            continue
        c, s = math.cos(pose[5]), math.sin(pose[5])
        corners = [grid.pixel(pose[0] + c * dx - s * dy, pose[1] + s * dx + c * dy)
                   for dx, dy in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
        cv2.fillPoly(image, [np.round(np.array(corners) * 16).astype(np.int32)], _colour(visual),
                     lineType=cv2.LINE_AA, shift=4)
    return image


def paint_mask(image):
    return image.max(axis=2) > PAINT_ABOVE


def drawn_mask(grid, asset=None):
    """The drawing's paint on `grid` (coverage over one half)."""
    asset = asset if asset is not None else track_paint.PaintAsset()
    coverage, (ox, oy) = asset.coverage(grid.x0, grid.y0, grid.x1, grid.y1)
    rows, cols = grid.shape
    height = coverage.shape[0] * track_paint.MM_PER_PX / 1000.0
    width = coverage.shape[1] * track_paint.MM_PER_PX / 1000.0
    c0, r0 = grid.pixel(ox, oy + height)
    scale = track_paint.MM_PER_PX / grid.mm_per_px
    if scale < 1:   # shrink by area first, so a thin line keeps its share of a coarse pixel
        coverage = cv2.resize(coverage, (max(1, round(coverage.shape[1] * scale)),
                                         max(1, round(coverage.shape[0] * scale))), interpolation=cv2.INTER_AREA)
    m = _affine(c0, r0, width / grid.m_per_px / coverage.shape[1], height / grid.m_per_px / coverage.shape[0])
    resampled = cv2.warpAffine(coverage, m, (cols, rows), flags=cv2.INTER_LINEAR)
    return resampled > 0.5


@dataclass(frozen=True)
class Agreement:
    precision: float   # share of painted pixels that are near drawn paint
    recall: float      # share of drawn paint pixels that are near painted pixels
    painted: int
    drawn: int


def paint_agreement(painted, drawn, tolerance_px=TOLERANCE_PX):
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * tolerance_px + 1, 2 * tolerance_px + 1))
    near_drawn = cv2.dilate(drawn.astype(np.uint8), kernel) > 0
    near_painted = cv2.dilate(painted.astype(np.uint8), kernel) > 0
    p, d = int(painted.sum()), int(drawn.sum())
    return Agreement(precision=float((painted & near_drawn).sum()) / p if p else 0.0,
                     recall=float((drawn & near_painted).sum()) / d if d else 0.0, painted=p, drawn=d)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) not in (2, 6, 7):
        print('usage: python3 -m uamc_sim.topdown WORLD.sdf OUT.png [x0 y0 x1 y1 [MM_PER_PX]]', file=sys.stderr)
        return 2
    region = [float(v) for v in argv[2:6]] if len(argv) >= 6 else [6.0, 0.0, 18.5, 13.2]
    grid = Grid(*region, float(argv[6]) if len(argv) == 7 else 10.0)
    image = render(argv[0], grid)
    cv2.imwrite(argv[1], image)
    a = paint_agreement(paint_mask(image), drawn_mask(grid))
    print(f'precision {a.precision:.4f} recall {a.recall:.4f} painted {a.painted} drawn {a.drawn}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
