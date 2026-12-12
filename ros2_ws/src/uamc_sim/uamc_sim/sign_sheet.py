"""The sim's sign textures cut from the organiser's printable sign sheet (T8d).

The organiser's sheet (`assets/organiser/TrafficSign.pdf`, MIT licence, see the README beside it) is one
page with the nine faces in a 3 x 3 grid. This module renders the page, finds each face as one block of
ink inside its grid cell, and writes it as a square PNG: the docs say each sign is "contained within a
6 x 6 cm square", so the face's longest side fills the square and its aspect ratio is kept (the two
highway faces are portrait; the white paper shows at their sides). Nothing is cut by hand: the grid
position gives the name, and the cut is the ink's own bounding box.

    python3 -m uamc_sim.sign_sheet textures/            # needs the `pypdfium2` package (BSD/Apache)

Rendering is the only step that needs pypdfium2; finding and cutting work on any image, and the committed
PNGs are what a launch uses. `stop` and `parking` stay the sim's own drawings (`sign_art`), which already
match the sheet; every other face comes from here.
"""
from pathlib import Path
import sys

import numpy as np
from PIL import Image

SHEET_RELATIVE = Path('assets/organiser/TrafficSign.pdf')


def sheet_pdf():
    """The organiser's sheet: the installed copy in the package share directory, or the source tree's."""
    try:
        from ament_index_python.packages import get_package_share_path
        installed = get_package_share_path('uamc_sim') / SHEET_RELATIVE
        if installed.is_file():
            return installed
    except Exception:  # not installed (running from a checkout)
        pass
    return Path(__file__).resolve().parents[1] / SHEET_RELATIVE
# Row-major order on the sheet, by the organiser's names as the detector's class list spells them.
GRID_ORDER = ('priority', 'crosswalk', 'stop',
              'parking', 'highway_entrance', 'highway_exit',
              'no_entry', 'roundabout', 'one_way')
# The faces the sim takes from the sheet; the rest are drawn by sign_art.
FROM_SHEET = ('priority', 'crosswalk', 'highway_entrance', 'highway_exit', 'no_entry', 'roundabout',
              'one_way')
SIZE = 256
MARGIN = 2           # white paper around the longest side, in texture pixels
INK_BELOW = 246      # a pixel with any channel below this counts as ink (paper is 255)
RENDER_SCALE = 4     # PDF points to pixels


def render_sheet(pdf=None, scale=RENDER_SCALE):
    import pypdfium2
    page = pypdfium2.PdfDocument(str(pdf or sheet_pdf()))[0]
    return page.render(scale=scale).to_pil().convert('RGB')


def _runs(mask):
    """(start, stop) of each run of True in a 1-D boolean array."""
    padded = np.concatenate(([False], mask, [False]))
    edges = np.flatnonzero(padded[1:] != padded[:-1])
    return list(zip(edges[::2], edges[1::2]))


def find_faces(image, columns=3, rows=3):
    """Bounding boxes (left, top, right, bottom), row-major, of the ink blocks in a grid of
    `rows` x `columns`. Raises if the page does not hold exactly that grid."""
    ink = (np.asarray(image.convert('RGB')) < INK_BELOW).any(axis=2)
    bands = _runs(ink.any(axis=1))
    if len(bands) != rows:
        raise ValueError(f'Expected {rows} rows of signs, found {len(bands)}')
    boxes = []
    for top, bottom in bands:
        cells = _runs(ink[top:bottom].any(axis=0))
        if len(cells) != columns:
            raise ValueError(f'Expected {columns} signs in a row, found {len(cells)}')
        for left, right in cells:
            rows_with_ink = np.flatnonzero(ink[top:bottom, left:right].any(axis=1))
            boxes.append((int(left), int(top + rows_with_ink[0]), int(right), int(top + rows_with_ink[-1] + 1)))
    return boxes


def cut_face(image, box, size=SIZE, margin=MARGIN):
    """One face as a `size` x `size` square on white paper, its longest side filling the square."""
    face = image.convert('RGB').crop(box)
    scale = (size - 2 * margin) / max(face.size)
    width, height = max(1, round(face.width * scale)), max(1, round(face.height * scale))
    face = face.resize((width, height), Image.LANCZOS)
    plate = Image.new('RGB', (size, size), (255, 255, 255))
    plate.paste(face, ((size - width) // 2, (size - height) // 2))
    return plate


def cut_sheet(image):
    """{name: square PNG image} for all nine faces of a rendered sheet."""
    boxes = find_faces(image)
    return {name: cut_face(image, box) for name, box in zip(GRID_ORDER, boxes)}


def main(argv=None):
    out = Path((argv or sys.argv[1:])[0])
    out.mkdir(parents=True, exist_ok=True)
    faces = cut_sheet(render_sheet())
    for name in FROM_SHEET:
        faces[name].save(out / f'{name}.png')


if __name__ == '__main__':
    main()
