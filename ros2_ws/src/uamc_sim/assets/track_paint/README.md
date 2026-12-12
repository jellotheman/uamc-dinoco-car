# Floor paint tiles (generated, T8g)

RGBA PNG tiles of the organiser's track drawing (`../organiser/Track.svg`, MIT, see the README there),
2 mm per pixel, 512 x 512 pixels (1.024 m) each, in the course frame: tile `tile_CC_RR.png` covers
course x in [CC, CC + 1) * 1.024 m and y in [RR, RR + 1) * 1.024 m, its first row at the top (high y).
Colour is the drawing's (white or red), alpha the paint's coverage of the pixel. Tiles with no paint are
left out. `index.json` records the drawing's SHA-256, the renderer and the frame.

Do not edit by hand. Regenerate from `ros2_ws/src/uamc_sim` with the pinned renderer (see
`uamc_sim/track_raster.py`):

    ~/.local/share/uamc/svg-venv/bin/python -m uamc_sim.track_raster assets/organiser/Track.svg assets/track_paint

`test/test_track_paint.py` checks the tiles against the drawing (and regenerates them when CairoSVG is
installed).
