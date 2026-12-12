# Organiser files

Copied unchanged from the TechFest organiser's documentation repository (commit 76308e8). That
repository's LICENSE is the MIT licence (copyright "Bosch Engineering Center Cluj and BFMC organizers"),
which allows copying and modifying the files as long as the notice is kept: this file is that record.

| File | Source in the organiser repository | SHA-256 | Used for |
| --- | --- | --- | --- |
| `TrafficSign.pdf` | `source/racetrack/TrafficSign.pdf` (the "Traffic signs" download: one page, a 3 x 3 grid of all nine faces) | `8ef42710…` | The seven sheet-derived sign textures in `../../textures/`, cut by `python3 -m uamc_sim.sign_sheet` (T8d). |
| `Track.svg` | `source/racetrack/Track.svg` (the full-arena drawing, 20647.85 x 13797.95 mm, made from `Track2023.DXF`) | `5ed9ba62…` | The Intermediate scene's floor paint: rasterised into `../track_paint/` by `python3 -m uamc_sim.track_raster` (T8g). |
| `SignPole.STL`, `SignPole_Base.STL` | `source/3DModels/TrackParts/` (the "Traffic sign pole" and "Traffic sign base" downloads; millimetres, y up) | `13d47622…`, `2eaab72a…` | The pole and base of every sim sign (`course_world._sign_model`, T8g). |

The full hashes are in `../track_paint/index.json` (for the drawing) and can be checked with `sha256sum`.
