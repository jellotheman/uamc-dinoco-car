"""Rasterise the organiser's track drawing into the sim's paint tiles (T8g; offline, sim only).

The organiser's full-arena drawing (`assets/organiser/Track.svg`, MIT licence, see the README beside it) is
the one source of the Intermediate scene's floor paint. This script renders it once into RGBA tiles in the
course frame (see `track_paint` for the frame and the tile grid) and writes them with an `index.json`
under `assets/track_paint/`. The PNGs are committed, so a launch needs no SVG renderer:

    ~/.local/share/uamc/svg-venv/bin/python -m uamc_sim.track_raster \\
        ros2_ws/src/uamc_sim/assets/organiser/Track.svg ros2_ws/src/uamc_sim/assets/track_paint

(run from `ros2_ws/src/uamc_sim`, or with it on PYTHONPATH). The renderer is CairoSVG (LGPL-3.0, used as a
tool, nothing of it is copied), pinned in `track_paint.RASTERISER`; the venv is made with
`python3 -m venv --without-pip --system-site-packages` plus `pip install CairoSVG==2.9.1` (numpy and cv2
come from the system). Each tile row is rendered as one strip with the SVG's viewBox cut to it, so the
whole drawing never sits in memory at once.
"""
from pathlib import Path
import hashlib
import json
import re
import sys

import cv2
import numpy as np

from uamc_sim import track_paint as tp


def _strip_svg(text, row, columns):
    """The drawing with its root viewBox, width and height cut to tile row `row` (course frame)."""
    x0_m, y1_m = 0.0, (row + 1) * tp.TILE_M
    u0, v0 = tp.course_to_svg(x0_m, y1_m)
    width_u = columns * tp.TILE_M * 1000.0 / tp.MM_PER_UNIT
    height_u = tp.TILE_M * 1000.0 / tp.MM_PER_UNIT
    head_end = text.index('>', text.index('<svg')) + 1
    head = text[:head_end]
    head = re.sub(r'viewBox="[^"]*"', f'viewBox="{u0:.6f} {v0:.6f} {width_u:.6f} {height_u:.6f}"', head)
    head = re.sub(r'\swidth="[^"]*"', f' width="{columns * tp.TILE_PX}"', head, count=1)
    head = re.sub(r'\sheight="[^"]*"', f' height="{tp.TILE_PX}"', head, count=1)
    return head + text[head_end:]


def render_strip(text, row, columns):
    """RGBA (top row first) of tile row `row`, `columns` tiles wide."""
    import cairosvg  # offline only; see the module docstring
    png = cairosvg.svg2png(bytestring=_strip_svg(text, row, columns).encode('utf-8'))
    bgra = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_UNCHANGED)
    if bgra is None or bgra.shape[:2] != (tp.TILE_PX, columns * tp.TILE_PX) or bgra.shape[2] != 4:
        raise RuntimeError(f'Unexpected render of row {row}: {None if bgra is None else bgra.shape}')
    return bgra


def rasterise(svg_path, out_dir):
    """Write every tile that holds paint and the index; return the index."""
    import cairosvg
    svg_path, out_dir = Path(svg_path), Path(out_dir)
    data = svg_path.read_bytes()
    text = data.decode('utf-8')
    out_dir.mkdir(parents=True, exist_ok=True)
    for old in out_dir.glob('tile_*.png'):
        old.unlink()
    columns, rows = tp.grid_size()
    tiles = []
    for row in range(rows):
        strip = render_strip(text, row, columns)
        for col in range(columns):
            tile = strip[:, col * tp.TILE_PX:(col + 1) * tp.TILE_PX]
            if not tile[:, :, 3].any():
                continue
            cv2.imwrite(str(out_dir / tp.tile_name(col, row)), tile, [cv2.IMWRITE_PNG_COMPRESSION, 9])
            tiles.append([col, row])
    index = {
        'schema': tp.INDEX_SCHEMA,
        'source': 'assets/organiser/Track.svg',
        'source_sha256': hashlib.sha256(data).hexdigest(),
        'rasteriser': f'CairoSVG {cairosvg.__version__}',
        'mm_per_px': tp.MM_PER_PX,
        'tile_px': tp.TILE_PX,
        'frame': tp.FRAME_NOTE,
        'tiles': tiles,
    }
    (out_dir / tp.INDEX_NAME).write_text(json.dumps(index, indent=1) + '\n')
    return index


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 2:
        print('usage: python -m uamc_sim.track_raster TRACK_SVG OUT_DIR', file=sys.stderr)
        return 2
    index = rasterise(argv[0], argv[1])
    print(f"{len(index['tiles'])} tiles written to {argv[1]}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
