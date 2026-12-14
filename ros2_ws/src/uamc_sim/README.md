# Qualification practice simulator

## Basic practice scene

The [Basic practice course](config/course_basic.json) (manifest, with the overlay
`uamc_course/data/practice_basic_overlay.yaml`) defines a provisional
straight lane with the same vehicle and white paired lane paint. Transverse
blue, green and magenta paint mark the stop line, pedestrian crossing and
finish reference. The simulation snapshot carries the variant geometry and
practice permissions. Distances are world metres along the lane. Since T8f-d the Gazebo world
of this scene (and of Qualification) is drawn by `course_world.py` from the practice courses'
GraphML and overlay in `uamc_course` (`config/course_basic.json`, `course_qualification.json`); the
session scene is derived from the same snapshot and manifest (`practice_scene.py`, T8f-d step 4):
the stop line, crossing, finish and conflict area are the overlay's, the Basic task numbers are the
manifest's `basic_task` block, and there is no second copy of any of them.

| Feature | Position or extent |
| --- | --- |
| Intersection | Stop line at x = 1.15 m and conflict region through x = 1.55 m |
| Crossing | Green edge at x = 2.30 m and conflict region through x = 2.57 m |
| Obstacle | Upright 30 × 14 × 310 mm post centered at x = 3.60 m and y = −0.112 m for `in_path` or y = −0.046 m for `blocked` |
| Bypass | Nominal departure axle x = 2.80 m, +0.10 m lateral offset, 2.55 m path and ±0.325 m corridor |
| Finish | Magenta edge at x = 6.00 m and declared standstill axle zone x = 5.38 to 5.56 m inside the normal lane |

The intersection and crossing regions are 0.35 m wide. Each color mark is
0.28 m wide and 0.06 m deep. The stop distance target from rear axle to
leading edge is 0.54 m. At that crossing target the footprint's rear is
0.11 m beyond the intersection exit.

### White-marked variant (T7, sim only)

`practice.launch.py task:=basic_heat marks:=white` (or
`./scripts/test-sim.sh basic --marks white`) draws the same Basic scene with white
marks (D6): the stop line is a white bar (the same 0.28 x 0.06 m at x = 1.15 m, in the
lane-paint colour) and the crosswalk is three white stripes (`basic.white_crosswalk`:
`count` 3, `stripe_depth_m` 0.05, `pitch_m` 0.11) from x = 2.30 m, so the first stripe's
near edge is where the colour mark began and the last ends at the crossing's exit
(x = 2.57 m). The finish stays magenta. `basic.marks` in
the derived scene is `colour` (the manifest's style `basic_colour`), the default, so
Qualification and Basic run as before; the launch argument overrides it for one run and
is recorded in `session.json`. The variant sets lane perception's
`course_mark_paint:=white` and `publish_landmarks:=true`
([perception](../uamc_perception/README.md#white-stop-lines-and-crosswalks-t7-d6)).
The writer (`uamc_sim/course_world.py`, `write_course_world`, T8f-d) draws one variant from the
Basic practice course's manifest and overlay, not a copy of the world. The occupied crossing hides the middle of the stripes behind it, as a
doll would on a crosswalk, and the detector copes with that.

The occupied crossing variant includes removable model
`basic_crossing_occupant` centered at x = 2.435 m. The occluded variant uses
the same model name for a 50 × 100 × 80 mm static panel centered at
(x, y, z) = (2.135, 0.190, 0.270) m. The panel sits beside the lane,
upstream of the crossing, through the LiDAR plane and above the camera's
ground rays. The clear variant renders the same paint and empty region.
Remove either prop during the corresponding practice hold to test
recovery using real scan updates. In the shell used for the `gz` command,
export `GZ_PARTITION` to the `gz_partition` value in the live session's
`session.json` before running:

```bash
gz service -s /world/practice/remove --reqtype gz.msgs.Entity \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "basic_crossing_occupant" type: MODEL'
```

The practice scene dimensions and permissions support rehearsal and
independent scoring.

`practice_sim.launch.py` is the simulator component of the qualification
practice session. It starts a running Gazebo Harmonic server, a single
Ackermann vehicle, robot state publication, a sensor bridge and a dedicated
command bridge. It has no autonomous drive controller or physical interface.

## Scene and profile

The [Qualification course](config/course_qualification.json) (manifest, with the overlay
`practice_qualification_overlay.yaml` and its graph in `uamc_course`) defines the lane (one graph edge
per straight or arc chord), the spawn (the overlay start) and the in-path and adjacent obstacle
placements in the `practice` world. The session scene (`practice_scene.py`) and Gazebo's markings
and obstacle both come from it. The lane uses
continuous 20 mm white stripes with 350 mm between inner edges, following
the [TechFest dimensions](../../../docs/reference/techfest-racetrack.md#road-surface-and-markings).
Its gentler 1.50 m radius and longer departure straight make a reproducible
qualification rehearsal. The obstacle is a high-contrast static box with
declared dimensions and placement. The scene values are rehearsal geometry.

[Vehicle profile](config/profile.yaml) defines provisional dimensions, mount
positions, conservative footprint and motion limits. The Xacro uses the
profile for the drive system and sensor geometry. `base_link` is at the
rear axle with x forward, y left and z up. The body and wheels follow the
v1 stock dimensions. The forward camera tilts down 0.30 rad and the level
LiDAR samples 360 degrees at about 0.38 degrees per beam to cover the
newly swept flanks on a turn. Flat-ground projection uses the camera mount plus the
rear-axle height. Physical dimensions, calibration, traction and actuation
need commissioning before any corresponding vehicle claims.

## ROS interfaces

| Topic | Source and use |
| --- | --- |
| `/clock` | Single Gazebo practice-world clock. |
| `/camera/image_raw`, `/camera/camera_info` | Sensor-data QoS with `camera_optical_frame`. |
| `/scan`, `/imu/data` | Sensor-data QoS with `laser_link` and `imu_link`. |
| `/joint_states`, `/tf`, `/tf_static` | Joint animation and the robot's local frame tree. No world-to-base transform from the simulator; in combined bringup `sim_odom_relay` adds `odom` to `base_link` (see below). |
| `/sim/odometry` | Gazebo OdometryPublisher reports body twist and pose from simulated model motion at the rear axle, with no noise or drift. Twist is used at runtime for simulation standstill. In combined bringup `sim_odom_relay` rebases the pose to start at the identity and publishes it as `odom` to `base_link` and `/odometry/filtered`; the raw pose is in `simulation_motion_reference`. It is not `/sim/truth`, but its quality is. |
| `/sim/truth` | Independent Gazebo PosePublisher at 50 Hz. Model origin in the `practice` world frame, for scoring and visual context only. |
| `/sim/cmd_vel` | ROS-to-Gazebo bridge to the stock Ackermann system. Full bringup uses the session's authorized adapter as the writer; standalone simulation does not start that adapter. |

No wheel encoder or tracking odometry is bridged. No pose data crosses into
the motion path. Combined bringup runs an advisory `sim_odom_relay` that turns
`/sim/odometry` into `odom` to `base_link` and `/odometry/filtered`, and a rolling local
costmap on `/scan`; nothing in the motion path reads either (see
[bringup](../uamc_bringup/README.md#simulation-costmap-and-odometry-relay)). The
standalone simulation does not start them. The simulated odometry is ground truth
rebased, so tracking on it is optimistic. Combined bringup can inject sim-only error
(`odom_error:=car_like`, off by default) in `sim_odom_relay`, which then dead-reckons a
drifting `odom` and `/odometry/filtered`; the simulator, `/sim/odometry` and `/sim/truth`
are unchanged. See [bringup](../uamc_bringup/README.md#simulation-costmap-and-odometry-relay).
The command bridge, Gazebo and spawn failure are supervised
by launch. Loss of the command bridge ends the simulation because the
stock Gazebo Ackermann system retains its last setpoint.

## Isolated component checks

Build and source the workspace, then run the component to inspect transport:

```bash
ros2 launch uamc_sim practice_sim.launch.py
```

Use `obstacle:=adjacent` or `obstacle:=absent` for the alternative
placements. The defaults `camera:=true` and `lidar:=true` can be changed to
withhold the corresponding ROS bridge. `headless_rendering:=false` uses the
display server for offscreen sensor rendering when EGL headless rendering is
unavailable. Use an unused ROS domain other than replay's 97. Both live
launches require canonical decimal domain IDs from 0 through 232 and reject
97 before starting children. The standalone default is 0; full bringup
defaults to 78. A second UAMC simulator for the same user and ROS domain is
rejected by the simulator lock.

For direct Gazebo diagnostics, use the same `GZ_PARTITION` as the launch.
If none was set when launching, use `uamc_practice_<domain>`, where `<domain>`
is the numeric ROS domain (0 by default). For example, from the launch shell
with an unset or canonical decimal `ROS_DOMAIN_ID`:

```bash
export GZ_PARTITION="${GZ_PARTITION:-uamc_practice_${ROS_DOMAIN_ID:-0}}"
gz topic -l
gz service -s /world/practice/remove --reqtype gz.msgs.Entity \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "practice_obstacle" type: MODEL'
```

Removing an obstacle is a simulation fault or lifecycle test. Reload the
session to restore the published layout.

## Intermediate course scene (sim only)

`ros2 launch uamc_sim practice_sim.launch.py course:=intermediate` starts the
same car, sensors and bridges in a world **drawn from the course snapshot**
(Increment 3, [D8](../../../docs/wiki/2026-12-10-increment-03-decisions.md)).
The default `course:=` (empty) is the Qualification scene, unchanged, and the
Basic scene is untouched. The combined session
(`ros2 launch uamc_bringup practice.launch.py course:=intermediate obstacle:=absent`)
runs the same scene with mission, authority, recorder and the truth observer; see
[Combined session](#combined-session-on-the-course) below.

Where each part comes from:

| Part | Source |
| --- | --- |
| Geometry, traffic side, signals, stop lines, crosswalks, signs, bays, ring | The `uamc_course` snapshot, exported as JSON by its `course_export` tool (only T1's code reads GraphML or the overlay). Real TechFest graph plus the team's practice overlay, keep-left. |
| Section, start, route, light timing | [`config/course_intermediate.json`](config/course_intermediate.json): a union of boxes in course metres (junction at nodes 57-60, roundabout 333-341, the roads between them, the bottom road with two bays), the declared start (`start_route`, D12), the connected route and the schedule per signal ID. The roundabout task (T10) takes its start (the task registry's `start_ring_318`, node 321, 1.25 m before the ring entry's yield line; a task's start is the registry's `start_id` unless its manifest block sets `start`, see `course_world.task_start`) and the route to each case's exit from the `roundabout` entry and `roundabout_scenarios.py`, which orders the ring's exits along the travel direction from the snapshot (from entry `rb1_entry_318`: exits 405, 397, 367). The ring zone `z_rb1_ring` is the patch of ring just ahead of that entry, small enough for the camera to see whole. The writer refuses a section that uses a node T2 could not round to the minimum radius (186, 187, 199, 200, 206-208, 210, 262, 270, 402, 482). Nodes 242 and 245 on the bottom road are in the section but are only passed straight (see the route below). |
| Floor paint | The organiser's own full-arena drawing, [`assets/organiser/Track.svg`](assets/organiser/README.md) (MIT, copied unchanged), rasterised once by [`track_raster.py`](uamc_sim/track_raster.py) into the committed RGBA tiles [`assets/track_paint/`](assets/track_paint/README.md) (2 mm per pixel, 1.024 m tiles, 1.8 MB for the whole drawing) and laid out by [`track_paint.py`](uamc_sim/track_paint.py) (T8g). Nothing else paints the floor: the snapshot's graph and overlay place no paint. |
| World writer | [`uamc_sim/course_world.py`](uamc_sim/course_world.py), `write_course_world(base, out, snapshot, manifest, textures)`. The **world frame is the course frame**: a position in the snapshot is the same position in Gazebo and in `/sim/truth`. It returns an index of every overlay ID with its pose; the launch also writes it to the session's temporary directory as `course_world_index.json`. The manifest's `style` is `course` (the organiser's floor paint, `ground: track`) or, for the Qualification and Basic practice courses (T8f-d, `config/course_qualification.json`, `course_basic.json`), `basic_colour` / `basic_white` on `ground: base`: the base 20 x 20 m plane stays, two lane lines are drawn along the graph's edges (`lane_paint`), Basic's marks are bars at the overlay's stop line, crosswalk and finish line (`marks`), and `props` hold the obstacle variants and the crossing's occupant and occluder. A `variant` argument picks obstacle, crossing and marks style for one run. `is_course_scene(manifest)` is false for these: they have no truth observer, light scheduler or course topics. Until the session scene derives from the snapshot (T8f-d step 4) the manifests repeat the scene JSON's lane, mark and prop numbers, and `test_practice_courses.py` pins them equal. |
| Sign art | [`textures/`](textures): 256 x 256 PNGs, all nine organiser sign faces, named as the detector's classes (`stop`, `parking`, `priority`, `crosswalk`, `highway_entrance`, `highway_exit`, `roundabout`, `one_way`, `no_entry`; see the [perception README](../uamc_perception/README.md#2-d-detector-t8a-d5-sim-and-replay-only-until-the-car)). `stop` and `parking` are the sim's own drawings ([`sign_art.py`](uamc_sim/sign_art.py)); the other seven are cut from the organiser's printable sheet ([`assets/organiser/TrafficSign.pdf`](assets/organiser/README.md), MIT licence, copied unchanged) by [`sign_sheet.py`](uamc_sim/sign_sheet.py): the grid position names each face, the cut is the ink's own bounding box, the longest side fills the square (the docs: each sign sits in a 6 x 6 cm square), no hand cropping. Regenerate with `python3 -m uamc_sim.sign_sheet textures/` (needs `pypdfium2`; the PNGs are committed so a launch needs nothing). A sign whose `type` has no PNG is an error. |

What is drawn (T8g): **the floor is the organiser's drawing**, so the lanes, curves, the roundabout, junction
marks, crosswalks, stop bars, bays, the red bus lane, the start box and the street names are exactly where
the drawing puts them, not reconstructed from graph edges. The writer replaces the ground's visual with one
textured quad per 4.096 m floor block (4 x 4 paint tiles) over the section's bounds (2 mm per pixel in a block
within 1 m of a section box, 8 mm elsewhere; about 35 blocks, not hundreds of tiles: the renderer's cost grows
with the number of distinct textures, and one 1.024 m texture per tile ran the Intermediate world at a quarter
of real time, so a mission's wall-clock sensor timeouts never held); each block's texture is the drawing's paint composited over the ground (the flat default, or the
T8d `asphalt`/`slate` texture repeating every 0.5 m in the course frame) and carries an 8 px border copied
from its neighbours, which the quad's texture coordinates skip, so the renderer's wrap-around sampling
cannot bleed one edge's paint onto the opposite edge. The frame is one to one: course x is drawing x, course
y runs up from the drawing's bottom edge, origin at its lower-left corner. Brightness was calibrated in
Gazebo: the default floor renders like the old flat plane (about 86 grey), paint at about 218 (the old paint
boxes rendered at 231; a texture cannot exceed 218 under these lights). A flat `far_ground` visual (a 200 x 200 m plane, 3 mm below the floor, in the
ground's average colour, `course_world._far_ground`) carries the ground to the horizon so the floor's edge never shows
in a camera frame (visual only; the ground's collision plane is unchanged). The textures are written next to
the world (the session's temporary directory) at each launch, about 3 s. The overlay's stop lines,
crosswalks and bays are logic objects only (index entries, no paint). Signs are the organiser's 3-D-printed
pole and base ([`SignPole.STL`, `SignPole_Base.STL`](assets/organiser/README.md)) with the 6 cm textured face
centred at 175 mm (the organiser's mounting drawing: face top 205 ± 5 mm), `sign_<overlay id>`; one model
per signal head (`signal_<overlay id>`). Signs and heads stand 0.30 m from the lane centre on the **left**
of travel (keep-left; the right in a keep-right course), about 10 cm outside the road's edge line, and face
oncoming traffic. There is one head per signal; its movements share its state.

Registration and checks (`test/test_track_paint.py`, measured 2026-12-12): GraphML lane-centre nodes sit
between the painted lines with a median offset of −1.5 mm, RMS 2.1 cm, 95 % within 4.7 cm and the worst
7.6 cm; the painted line spacing is 0.370 m (0.35 m clear plus 2 cm); a fitted similarity correction is a
1.6 cm shift, scale 3.5e-4 and rotation 1.2e-4 rad, so none is applied. Where the GraphML disagrees with the
drawing: the top road (nodes 385-391 at y 13.45) runs 6 cm from the drawn lane centre, a few curve nodes
(82, 295, 514, 482) are 6-8 cm off, and the roundabout's ring nodes are not concentric with the drawn island
(the snapshot's least-squares ring centre is 6.7 cm from the island's centre at 16.036, 10.566; nodes 333,
334 and 341 lie 0.72-0.79 m out, the others 0.64-0.67 m). The drawn roundabout has no outer circle (its edge
is the kerb corners). The test also renders the generated world from its SDF (`topdown.py`) and requires
over 99 % of painted pixels to be drawn paint and over 99 % of drawn paint to be painted, inside the section
(the old box paint scored 71 % and 21 % on the same measure; a 3 cm shift of the floor fails it), and checks
each overlay stop line, crosswalk and bay against the paint and every sign and head for standing off the
paint beyond a road edge. The course smoke checks the live renderer (below).

**Overlay against the drawing (overlay r2).** Moved onto the paint: `sl_junction_south` is the drawn bar
across the one-lane south approach (centre y 2.941); `cw_junction_south` is the crosswalk drawn just before
it (y 2.536 to 2.884, it was in the junction mouth, where nothing is painted); `bay_s1` and `bay_s2` are the
two westmost of the five drawn south-side bays (x 9.405 and 10.19; `bay_s1` used to overlap the bottom
road's crosswalk); `sign_parking_bays` stands before the bay block (x 13.37; it stood inside a drawn bay).
Added: crosswalks `cw_east_road` and `cw_bottom_road` (both drawn, both on the route) and, by the
organiser's placement rules ("Fixed positions" on the arena page: parking signs at the start and end of a
parking zone, roundabout signs at every entry, crosswalk signs at every crosswalk), `sign_parking_bays_end`,
`sign_roundabout_398` and one crosswalk sign per crosswalk. A crosswalk may now run past the end of its
edge (`uamc_course`: only its near edge must lie on the edge). Known mismatches, a consequence of reading
the drawing keep-left (D10): the drawing's bars belong to keep-right traffic. At the junction approach and on
the east and bottom roads the bar lies beyond the crosswalk in the keep-left direction of travel, so a car
stopping at `sl_junction_south` stands past the crosswalk; at the roundabout the drawn yield bars are on
each arm's other half, so `sl_ring_318` (4.3 cm beyond the drawn bar's line) and `sl_ring_342` (in the
ring's corner, its edge 1366 is under review in T8f) have no paint. The route ends at node 227, inside
`cw_bottom_road`.

Names the other tickets rely on: models `sign_<sign id>`, `signal_<signal id>`
with visuals `lamp_red`, `lamp_yellow`, `lamp_green`; the floor's visuals `floor_<col>_<row>` in the `ground`
model. Edge IDs, stop line IDs, crosswalk IDs and bay IDs are the overlay's; bays, stop lines and crosswalks
are not entities in the world (the paint is the drawing's).

### Light scheduler

`uamc_sim/light_scheduler` is a sim-only node started by the course launch. It
reads the lamp visual ids from the world's `scene/info` once Gazebo is up
(`gz.transport13` Python bindings from the ROS Gazebo vendor packages), then
switches lamps with the `visual_config` service on the manifest's schedule
(phases of `red`, `yellow`, `green` with a duration, repeating, in **sim time
since the lamps were found**). Looking a lamp up by name and parent switches the
wrong visual; it must be the entity id (S2 finding). A switch takes a few tenths
of a second, so it runs off the ROS executor.

| Topic | Type | Content |
| --- | --- | --- |
| `/sim/signal_truth` | `uamc_interfaces/SignalObservation` | One `SignalState` per overlay movement ID: `movement_id`, `signal_id`, `state` (`RED`/`YELLOW`/`GREEN`, `UNKNOWN` until the first change is applied), `state_since` in sim time. `meta.source` is `SOURCE_TRUTH`, `source_id` `sim_light_scheduler`. Published at 10 Hz. It is the state that was **applied** to the lamps (what the camera shows from its next frame), not the schedule's intent. No driving node reads it. |

`light_scheduler:=false` (default `true`) leaves the lamps to the dataset generator (T8c).

**Ground and sky looks (T8d, course scenes only, sim only).** `ground:=default|asphalt|slate` (default
`default`: the flat dark ground under the organiser's paint; Qualification and Basic are not course scenes and are untouched) and
`sky:=<Poly Haven HDRI id>` (default empty: the flat background). Neither changes physics, the lane paint, signs or
lamps. `asphalt` (Poly Haven `asphalt_01`) and `slate` (`slate_floor_03`, darkened to the organiser's dark matte
Black Slate) put the CC0 albedo texture, repeating every 0.5 m, under the paint in the floor tiles (T8g); their
normal and roughness maps are fetched and recorded but no longer used (a floor tile has one set of texture
coordinates, for its paint). For the
sky, gz-sim 8 ignores the SDF cubemap URI and the renderer loads `skybox.dds` from its resource path, so the launch
converts the HDRI ([`equirect2dds.py`](uamc_sim/equirect2dds.py), axes measured on gz-rendering 8.2.3), copies the
renderer's media directory into the session's temporary directory with that file replaced, and starts Gazebo with
`GZ_RENDERING_RESOURCE_PATH` pointing at the copy (the system files are never touched). The sky is a background
picture only: it does not light the scene. Assets are fetched on first use from Poly Haven (CC0) into
`~/.cache/uamc` (or `$UAMC_CACHE_DIR`, never the repository) by [`sim_assets.py`](uamc_sim/sim_assets.py), which keeps
a `manifest.json` of source page, file URLs, SHA-256 and licence. A scene needs the network once per new asset.
Not tried on the car's camera: whether real asphalt, slate or a room behind the track look like these is a C3 check.

`/sim/signal_truth` is in the combined launch's `RECORD_TOPICS` as an optional
topic (the Qualification and Basic scenes never publish it).

Run the smoke (headless, one Gazebo, ROS domain other than 97) with
`./scripts/test-sim.sh course --incremental`, or
`ROS_DOMAIN_ID=120 python3 ros2_ws/src/uamc_sim/test/course_smoke.py EVIDENCE_DIR`
after sourcing the workspace. It checks that the camera publishes, that the
truth topic names every movement, and that the lit lamp changes colour in the
rendered image (it moves the car in front of the signal with `set_pose`), then sets
the car along the connected route in 4 cm steps and checks the truth observer's
output (source truth on every message, the signs, signal head, bays, ring zone and
landmark crossings in route order with their along-route positions, and the
latency), and saves frames and `check.json`. First it checks the floor in the live renderer (T8g,
[`floor_camera.py`](uamc_sim/floor_camera.py)): a camera looking straight down from 2 m (1024 px, 2.1 mm
per pixel) is spawned over the roundabout, the junction, the east road's crosswalk and the bays; in each
frame over 97 % of bright pixels must be drawn paint and over 97 % of the drawn paint must be bright (measured
99.5-100 %); the frames are saved as `floor_*.png`. The lamp check counts saturated red or green pixels only in round, compact blobs: the drawn red bus lane behind the junction's head is a long stripe. Unit tests: `test/test_course_world.py` (writer),
`test/test_light_schedule.py` (timing), `test/test_course_export.py` (real graph
through the exporter into the writer), `test/test_track_paint.py` (the floor paint against the drawing, see
above), `test/test_truth_observer.cpp` (visibility
and range geometry, noise and dropout statistics under a fixed seed, landmark
crossings, the sim-only guard, the route on the real graph) and
`test/test_truth_config.py` (defaults); the bag-free launch check is in
[bringup](../uamc_bringup/README.md#launch-checks-and-simulation-smoke-tests).

Limits to know: signs and lamps are provisional 1:10 sizes (S2: signs are usable
to about 1.5 m, a lit lamp to about 2 m); the floor ends at the section's bounds
(1 m around its nodes), so roads leaving the section stop there; the drawn red bus
lane is painted but the practice overlay's bus-lane and fog zones are generic examples
elsewhere; the rendered shade of a sign depends on the sun direction; paint renders
about 6 % darker than the old paint boxes; real paint, surface sheen and wear are C3.

### Independent score-only route truth (B11b)

In the combined Intermediate launch with `truth_observer:=false`, the simulator
constructs no truth observation node. `route_truth` uses the same planned route,
projection window and reacquisition rule as the legacy truth observer. It accepts
advancing simulator pose samples on `/sim/truth` and publishes stamped `map`
`RouteProgress` only on `/sim/route_truth`, for recording and scoring (including
roundabout exit). It is guarded by the same Simulation session file as the lamp
scheduler, which still runs and publishes `/sim/signal_truth`. Neither score input
replaces the driving matcher. Standalone and hybrid observation launches are unchanged.

### The connected route (T6b)

The manifest's `route` is one drivable route through the section, planned with
the course library's `DijkstraRouteProvider` and turned into a reference path by
T2's `build_reference` (the truth observer does both at start-up, and a unit test
does it on the real graph). Keep-left, from the declared start:

| Leg | Nodes and edges |
| --- | --- |
| Start | Overlay start **`start_route`**: node 261, facing north (yaw 1.597 rad, derived from the one edge that leaves it), 1.4 m before the junction's stop line `sl_junction_south` (edge 1069; the drawn bar, with the drawn crosswalk `cw_junction_south` just before it). World pose x 15.29, y 1.54 |
| Junction, northbound | 51 to 60 to 56 (edges 1081, 1072; signal movement `tl_junction_to_56`), then north on edges 1359-1347 to node 318 |
| Roundabout | Enter at node 318 (edge 1374, yield line `sl_ring_318`, sign `sign_roundabout_318` on edge 1347), round the ring (nodes 341 to 333, ring zone `z_rb1_ring`), exit at node 333 (edge 1361, `rb1_exit_332`) |
| Back past the junction | Edges 1360-1334 (via 332, 331, 317) south to node 305, then 55 to 59 to 54 through the junction and down the east road (edges 1285-1274) |
| Bottom road | West along the bottom road through nodes 245 and 242 (straight), the parking sign `sign_parking_bays` (edge 1267), then alongside `bay_s2` (edge 1259) and `bay_s1` (edge 1257), past `sign_parking_bays_end`, ending at node 227 (x 8.54, y 0.90) inside the drawn crosswalk `cw_bottom_road` |

About 31 m of drawn route (77 edges). The bays are only reachable past nodes 242 and 245:
without them only 7 nodes lead to the bottom road. T2 refuses the **turning**
movements there (those with the side branches at nodes 262 and 270), not the
straight pass, and the section contains neither branch, so no refused movement
is in the section. `test_truth_observer` (`Route.EveryMovementInsideTheSectionBuilds`)
builds every movement of the section with T2's builder and expects none refused,
and builds the route itself. Overlay items added for the route (practice data):
the start `start_route`, yield line `sl_ring_318`, signs `sign_roundabout_318` and
`sign_parking_bays`, and the ring exit `rb1_exit_332`.

The parking task (T11, sim only) uses the manifest's `parking` block: the bay
`bay_s2` (the mission's `parking_bay`; the task starts at the registry's `start_bays`, which a `start` in the block would override) between `bay_s1` and the new overlay bay `bay_s3` (practice data, edge 1261, the third drawn bay),
and the route on to node 226. `parking_scenarios` turns a case (`free`, `occupied`, `uncertain`) into a
manifest with `parked_cars` (small static boxes in the neighbours, and in the bay when occupied; fewer and
smaller than the bay, standing in for the organiser's cars) and the truth observer's `occupied_bays` and
`unknown_bays`.

The Intermediate run (T12, sim only) keeps the manifest's own start and route. Its `intermediate` block also names the bay (`bay`, `bay_s2`, the mission's `parking_bay`) and the course matcher's `dead_reckoning_after_m` (13 m: the route's longest stretch with no landmark is 12.2 m, past the matcher's 10 m default).
`intermediate_scenarios` turns a case (`nominal`, `crosswalk`, `red_green`, `bypass_blocked`, `lane_dropout`, `kerb_pedestrian`) into the signal scenario's
light timing (green, or red then green) and the parking `free` case's parked cars and observer
parameters. In `crosswalk` it adds the manifest's `intermediate.crosswalk` zone to the observer's
`occupied_until_zones` until `crosswalk_clear_s`. `bypass_blocked`: as nominal, but a box stands on the
lane where the bypass returns (manifest `intermediate.return_blocker`); the bypass is refused with its
reason, and the probe stops the run (B7). `lane_dropout`: as nominal; the probe freezes the lane camera's node for 3 s on the road to the ring, so the course reference steers with its reason, and the lane steers again after (B8). `kerb_pedestrian` places a static doll at the kerb and uses the crosswalk occupancy schedule; the doll stays after the zone clears. Launch argument: `intermediate_case`.

## Truth observer (sim only)

`uamc_sim/truth_observer` (C++, `uamc_sim` package) is a sim-only node
([D11](../../../docs/wiki/2026-12-10-increment-03-decisions.md)). It computes, from
the car's **true** pose on `/sim/truth` and the course the simulator drew, the same
typed observations the real detectors will publish later, so the behaviour tickets
can be proven without waiting for them and a perception miss cannot look like a
behaviour bug. Every message carries `meta.source = SOURCE_TRUTH` and
`meta.source_id = "truth_observer"`; consumers must not branch on it (it is for the
recording and the evidence).

| Topic | Type | Content |
| --- | --- | --- |
| `/perception/signs` | `SignObservation` | Signs in the camera's field of view, in range and facing the lens. `landmark_id` is the overlay sign ID, `range_m` and `bearing_rad` are polar from the rear axle with the stated Gaussian error. Published every tick, empty when nothing is in view |
| `/perception/signals` | `SignalObservation` | For each signal head in view and in range, one `SignalState` per controlled movement with the lamp state and `state_since` taken from `/sim/signal_truth`. `UNKNOWN` before the scheduler has applied a state. Only the forward head is reported, and only while it is in view |
| `/perception/bays` | `BayObservation` | Each bay with any of its five sample points (corners, centre) in view and range: `FREE` (no placed objects exist yet; the `occupied_bays` parameter is the hook), `coverage` the fraction seen, pose of the bay centre in `base_link` |
| `/perception/zones` | `ZoneObservation` | Each polygon zone of the overlay with any sample point (vertices, centroid) in view: `CLEAR` (`occupied_zones` is the hook), `coverage` the fraction seen. Edge-only zones (bus lane) are not reported |
| `/perception/landmarks` | `LandmarkEvent` | `EVENT_OBSERVED` when a stop line, crosswalk, sign or bay first comes into view (range, aligned with the direction of travel; signs also facing the lens), `EVENT_CROSSED` when the rear axle reaches it with the footprint over it (stop lines and crosswalks: lane half width plus the footprint half width sideways; signs and bays: 0.6 m abeam). A crossing needs the car to have been before it; it re-arms once the landmark is 0.15 m ahead again. Crosswalks are crossed at their near edge. Landmarks of other movements that the car passes (the ring's other entry line and sign, the junction's crosswalk) are reported too, with `along_route_valid` false: a consumer keys by ID and route. `along_route_valid`, `edge_id` and `s_m` come from T2's `ArcLengthPath` for landmarks on the route (`s_of_edge_offset`; bays by projection onto their route edge), with `s_variance_m2` |

**One source per landmark topic (T8f-a).** `/perception/landmarks` can have two publishers: this
node and the lane node's camera detector (`publish_landmarks`). They never share the topic: with
camera landmarks on (`camera_landmarks` in the session, or the standalone launch's
`camera_landmarks:=true`), the truth observer's events move to `/sim/truth_landmarks` (parameter
`landmarks_topic`, recorded and replayed as a reference) and the matcher snaps to the camera's
alone. The launch picks the topic (`truth_config.truth_landmark_parameters`) and the node refuses
to start with `camera_landmarks` true and `landmarks_topic` still `/perception/landmarks`. The
node takes its route from the same parameters as every route node
(`graph_file`, `overlay_file`, `route_start_id`, `route_via`, `route_to`, `route_min_radius_m`,
[one route setup](../uamc_course/README.md#one-route-setup)); the launches build them with
`uamc_sim.course_route.route_parameters`. It no longer reads the scene manifest.

The camera is the simulator's own: `profile.yaml` (`camera_x`, `camera_z` above the
rear axle height, `camera_pitch` down, `camera_horizontal_fov`, and the vertical
field of view from the image aspect), so a changed profile changes what is seen.

**Defaults** (also `uamc_sim/truth_config.py` and `ObserverConfig`; pinned by a
test in each language). Launch arguments `truth_seed`, `truth_latency_s`,
`truth_dropout`, `truth_event_dropout`, `truth_range_sigma_m`,
`truth_bearing_sigma_rad`, `truth_along_sigma_m` and `truth_area_range_m` override them (blank keeps the
default); the other values are node parameters.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `seed` | 1 | Seed of the random source; the same seed gives the same run on one platform |
| `rate_hz` | 10 | Observation rate (the pose is the latest `/sim/truth`) |
| `latency_s` | 0.10 | Publication delay in sim time after the acquisition stamp (the stamp stays the acquisition time) |
| `dropout_probability` | 0.02 | Per sign, signal head, bay and zone, each tick, the item is left out |
| `event_dropout_probability` | 0.0 | Per landmark event: a lost crossing is a harsh failure, so it is off unless asked for |
| `range_sigma_m` | 0.02 | Gaussian error of a sign's range |
| `bearing_sigma_rad` | 0.01 | Gaussian error of a sign's bearing |
| `along_sigma_m` | 0.02 | Gaussian error along the track: one draw shifts a landmark's `ahead_m` and `s_m` together; `*_variance_m2` states it |
| `sign_range_m`, `signal_range_m` | 1.5, 2.3 | Range from the lens (S2: signs are usable to about 1.5 m, a lit lamp read correctly at 2 m, the furthest tested). 2.3 m is a sim assumption (T12 rules): the signal holds short of the crosswalk before its line, which puts the head 2.13 m from the lens. The real camera reading a lit lamp at about 2.2 m is a car check (C3) |
| `landmark_range_m`, `area_range_m` | 1.5, 1.5 | Range for floor paint, and for bays and zones |
| `max_view_angle_rad` | 1.309 (75 degrees) | How far off its normal a sign or head may be seen |
| `occupied_bays`, `occupied_zones` | empty | Overlay IDs reported as occupied (the hook for placed objects) |
| `unknown_bays` | empty | Bays reported seen but with unknown occupancy and no confidence (the parking `uncertain` case; sim only) |
| `occupied_until_zones`, `occupied_until_s` | empty, 0 | Zones occupied until that sim time, then clear (the roundabout `wait` case's ring car, the Intermediate `crosswalk` case's pedestrian; sim only) |
| `occupied_from_zones`, `occupied_from_s`, `occupied_from_until_s` | empty, 0, -1 | Zones clear until `occupied_from_s` of sim time, then occupied until `occupied_from_until_s` (negative: stays occupied). The mirror of `occupied_until_*`; no scenario sets them yet (a pedestrian who steps out late; sim only) |

**Pedestrian with a body (sim only, S-12).** `uamc_sim/pedestrian_scenarios.py`
places a static 0.05 x 0.05 x 0.25 m box (taller than the scan plane, `laser_z`
0.215 m, with collision) on the lane centre of a named crosswalk through the
manifest's `pedestrians` list, which the world writer draws like parked cars;
`observer_with_pedestrian` marks the crosswalk's zone occupied. The Intermediate
`kerb_pedestrian` case separately places a static doll at the kerb and schedules
the zone occupancy; its B9 scan check is recorded in the [closeout](../../../docs/development/plans/2026-12-13-post-t12-task-architecture.md#b9-g7-rules-crosswalk-stop-first-speed-zones-authority-bay-finish-done-2026-12-14). The doll never moves; for a zone that fills from a time use
`occupied_from_*` above.

**Hard guard.** The node reads `session_file` before it does anything else and
refuses to start (it logs why and exits non-zero) unless that file says
`"environment": "Simulation"`; a missing, unreadable or malformed file, a physical
session and any other value all refuse. It also needs `use_sim_time`. It is only
started from the simulator launch (`practice_sim.launch.py`, standalone or in the
combined session), the physical launch has no way to start it (`practice.launch.py
environment:=physical` refuses `course:=` altogether), and the simulator launch ends
the session if the node exits. **Recorded in every run's session file (D11):** the
combined session's `session.json` gets a `truth_observer` block (`enabled`,
`sim_only`, `source`, the parameters in force, the topics, and the note that nothing
recorded from it is perception evidence) and the course identity under
`scene.course`; the standalone simulator writes the same block to a small
`simulator_session.json` in its temporary directory.

The observer, like the scheduler, is the only publisher on these topics in a sim
session, unless the camera observation node runs (T8b, `observation:=true`, or
`practice_sim.launch.py camera_observations:=true`): it then publishes
`/perception/signs` and `/perception/signals`, and the observer's `signs_topic` and
`signals_topic` parameters move its copies to `/sim/truth_signs` and `/sim/truth_signals`
(recorded as the reference). One source per topic, never both.

**Route truth (T5).** The observer also publishes `/sim/route_truth` (`RouteProgress`, `status` LOCALISED, reason "simulator truth"): T2's projection of the true pose onto the route path (`route_s_m`, edge and offset, `d`, heading error), tracked in a window so a spot the route passes twice stays on the right pass. It is how a localizer is scored; no driving node reads it. The scene manifest's `scored_localization` holds the provisional bounds the `localization_error` evaluator applies. See [bringup](../uamc_bringup/README.md#course-matcher-sim-check-sim-only).

## Detector dataset generator (T8c, sim only)

`ros2 run uamc_sim generate_dataset OUT_DIR` (or `./scripts/dataset.sh generate OUT_DIR --incremental`)
renders labelled frames of the Intermediate scene for training and measuring the 2-D detector
([D5](../../../docs/wiki/2026-12-10-increment-03-decisions.md)). It starts one Gazebo
(`practice_sim.launch.py course:=intermediate light_scheduler:=false`; it needs a free ROS domain, never 97)
and puts the car at random poses with `set_pose`, as the T8b smoke does.

- **One source of labels.** Every box comes from `course_world.course_view_for(...)['index']`, the pose of each
  sign and signal head as the world writer drew it (the list the truth observer reads), the car's true pose
  from `/sim/truth` and the camera's own TF and intrinsics (`dataset_labels.py`, pure and unit-tested against
  hand-worked pinhole numbers). There is no second sign list. The one addition: every sign type the scene does not
  place (the Intermediate overlay places `roundabout`, `parking` and `crosswalk` signs and no `stop` sign; the other six of the
  nine classes are the extras) is spawned as an extra sign 0.5 m further from the road than a real one (off the paint:
  `test_track_paint.py`), spread along the road so none hides
  another (`course_world.sign_model_sdf`, the same geometry function as the world writer), and labelled from the
  poses the generator spawned them at. The list of types is the head of the detector's class list, not a copy.
- **Sign FACE only.** A sign's box is its 6 cm face, not the pole (the COCO model's boxes include the pole and
  that cost 0.54 m of range error in T8b); a signal head's box is the whole 24 cm housing. A thing is labelled
  when its face looks at the lens within the truth observer's 75 degree limit (measured from the lens and the limit accepted, the same numbers pinned in `test_truth_observer.cpp` and `test_dataset_labels.py`; `observation_smoke.py` uses these labels for its oracle boxes), it is ahead of the camera, at
  least 70 % of its box is in the image and the box is at least 8 px each way. Occlusion by other models is
  not modelled (the scene is sparse). Class indices are lines of
  [`uamc_classes.txt`](../uamc_perception/config/uamc_classes.txt).
- **Randomised.** Per session (one lighting draw): sun direction, strength and tint and a fill light that
  stands in for ambient light (`light_config`), exposure, bloom and sensor noise (`camera_effects.py`, applied
  to the saved frame, because Gazebo's camera has none). The scene's own ambient colour is fixed in the world
  file and Gazebo Harmonic has no run-time service for it. Per frame: a distance of 0.5 to 2 m (one frame in ten
  from 2 to 3.5 m, mostly too small to label, which makes them negatives), a bearing within 20 degrees
  and an approach angle within 29 degrees of a random sign type or, one frame in four, the head. Per batch of 12 frames: one lamp state,
  red, yellow and green equally often (the generator sets the lamps itself through the scheduler's `GzLamps`,
  so the scheduler is off and the label is the state it applied).
- **Split by session.** Whole sessions go to train, val or hold-out (`dataset_session.assign_splits`: about
  15 % and 20 %, the last sessions are the hold-out), so the hold-out never shares a lighting draw with the
  training data.
- **Output** (`dataset_writer.py`; not committed, the repository ignores `/datasets/`, the default place for
  samples is `~/.local/share/uamc/datasets/`): `images/<split>/*.jpg`, YOLO `labels/<split>/*.txt`, COCO
  `annotations/instances_<split>.json` (category id = class index; what YOLOX trains from), `objects.tsv`
  (one row per labelled object with true range, bearing and lamp state: what the evaluation reads),
  `camera.json`, `classes.txt` and `sessions.json` (each session's lighting draw and seed).
- **Backdrops (T8d).** `--grounds default,asphalt,slate` (used in turn, one per session) and `--skies none|all|id,...`
  (Poly Haven HDRIs, drawn without repeats; default `none`, so the default dataset is as before). Gazebo reads the
  sky once at start-up and the ground is part of the world file, so the generator restarts the simulator whenever a
  session's ground or sky differs from the running one (about a minute each). `sessions.json` records each session's
  ground and sky and the source, licence and hash of every asset used. Ground and sky vary the background and the
  surface the sign sits against; they are not lighting.
- **What it cannot give.** Static parked-car props in the bay neighbours (T11) but no pedestrian or moving car; no occlusion labels; renderer-only lighting;
  sky and ground pictures are not the venue (a C3 check).

Tests: `test_dataset_labels.py`, `test_dataset_tools.py` (sessions, splits, effects, writer), `test_dataset_extras.py`, `test_backdrop.py` (asset cache, DDS, sky media), `test_sign_sheet.py`,
`test_accuracy_table.py`, `test_eval_args.py`, `test_training_tools.py`, `test_kaggle_train.py`. The Colab notebook, the unattended Kaggle route (`scripts/train.sh`) and their
steps are in [`training/`](training/README.md); the offline evaluation is in the
[perception README](../uamc_perception/README.md#offline-evaluation-t8c-d5-sim-and-replay-only-until-the-car).

## Combined session on the course

```bash
ros2 launch uamc_bringup practice.launch.py course:=intermediate obstacle:=absent headless:=true
```

`course:=intermediate` (Qualification task only, `obstacle:=absent`; the Basic task
and the car's physical launch refuse it) puts the car at the declared start in the
course world, starts the light scheduler and the truth observer, and records
`/sim/signal_truth` and the five observation topics next to the usual topics. The
other scenes are unchanged, and a Qualification or Basic session file gets no
`truth_observer` block. The session's `scene` has no lane segments or obstacle
placements (`segments: []`, `obstacles: {absent: null}`) and carries `course` (name,
course ID and revision, traffic side, graph and overlay SHA-256, the start pose, the
route's `via` and `to`). The scorers (`score_practice`, `score_basic`) read those
older scene fields and do not score a course session; `score_course`, a configuration of the
[scorer core](../uamc_bringup/README.md#scorer-core) (T6c), does, per overlay event. The manifest's
`scored_landmarks` lists the overlay landmarks it expects the car to cross, in route order
(the course smoke records its route drive and checks that every one passes). Replay replays the new topics when the recording has them
(`replay.launch.py`; `test-replay.sh --record DIR --expect N`).

For the next tickets: the route in the manifest is what T5's sim check and T9-T12
drive (T9 and T10 run it as `task:=signal_junction signal_case:=...` and `task:=roundabout roundabout_case:=empty|wait|exit1|exit2|exit3`, sim only; see the [bringup README](../uamc_bringup/README.md#sim-only-route-tasks-increment-3)); the observer plans it from `route.via` and `route.to` with the start node of
`start`, so a change there changes both. Start with `ros2 launch ... course:=intermediate`
and read the five topics; the lamp truth is `/sim/signal_truth` (per movement ID
`tl_junction_to_50`, `_to_54`, `_to_56`).

## Bag-free launch coverage

The [bringup Ament checks](../uamc_bringup/README.md#launch-checks-and-simulation-smoke-tests)
inspect generated SDF, robot description, spawn arguments and bridge YAML
without starting the simulator or ROS nodes. They exercise the standalone
obstacle and sensor options and the combined launch for both Qualification
and Basic with conflicting include arguments and saved selections.
They do not prove that Gazebo loads the generated files, publishes the
sensors, or tears down its bridges and releases ownership at runtime.

### Combined session precedence

Combined bringup passes its validated session snapshot to the simulator;
the snapshot selects the scene, profile, obstacle and sensor bridges even if
include arguments disagree. Standalone simulation uses its launch arguments.
The bag-free checks exercise conflicting selections for Qualification and
Basic, compare the generated world and bridge topics with the unchanged saved
settings, and separately check standalone arguments.
