# Route, localization and parking research

Researched 2026-12-10 for Increment 3 (Intermediate Heat: route, signal,
roundabout, parking) and its extension to the Semifinal and Grand Finale.
Read-only research: nothing was built, run on the car, or committed. Legend:
[SRC] read in primary source code or docs, [DOC] vendor or project docs,
[CALC] computed here (method stated), [REPO] from this repository,
[INF] inference, [UNVERIFIED] recalled, not re-fetched. Numbered
references are in [Sources](#sources).

Plain-language terms used below:

- **Graph**: a list of points (nodes) joined by one-way arrows (edges). The
  track graph holds lane-centre points; a route is a chain of arrows.
- **Frame**: a coordinate system. `odom` is "where the wheels say we are",
  smooth but drifting. `map` is "where we are on the track", correct but
  allowed to jump when corrected. `base_link` is the car.
- **Dead reckoning**: adding up wheel and gyro motion from a known start.
- **Snap**: a one-off correction when the car sees something whose
  position on the track is known (a stop line).
- **Reeds-Shepp curve**: the shortest path for a car that can steer and
  reverse, built from straight lines and full-lock arcs.
- **Clothoid**: a curve whose curvature changes steadily, so the steering
  wheel turns smoothly instead of jumping.

## 1. Summary and recommendation

| Question | Answer |
| --- | --- |
| Route graph in C++ | Parse the GraphML with Boost.Graph `read_graphml` or tinyxml2 (both already installed and licence-clean), search with Dijkstra/A* over directed edges, keep semantic IDs in a separate YAML overlay keyed by node and edge ID. About 300 lines. |
| Nav2 Route Server | **Exists in Jazzy**: `ros-jazzy-nav2-route` 1.3.14 is in the ROS apt index [S1][S2]. It is a fit for search plus edge metadata plus speed-limit triggers, but its straight-segment geometry, `map`-frame default and tracking action overlap what Mission already owns. Spike it; do not make it a hard dependency for Increment 3. |
| Path for RPP | Raw nodes are not drivable: 13 of 604 node triples imply a radius under 0.411 m [CALC]. Fit a spline per movement, check curvature against 1/0.411, and re-sample. Roundabout lane centre is about 0.65 to 0.70 m radius, so it is drivable at about 18 to 20 degrees of steering [CALC]. |
| Localization | There is no absolute sensor. Use **route-relative localization**: along-route distance from odometry, snapped at known landmarks (stop line, crosswalk, sign); across-route offset and heading error from the lane tracker. Publish this as a `map -> odom` transform so `map` is a real REP-105 frame. LiDAR AMCL is not viable (see 3.3). |
| Parking | Bays are **parallel** (along the road), five each side of the bottom road [REPO][S7]. One reverse move of two full-lock arcs fits: the body needs 0.584 m of the 0.765 m bay, with a best-case 70 mm margin if the car ends 11 cm rear-biased [CALC]. Plan one move, execute closed loop with up to two correction moves. |
| Reversing | RPP supports `allow_reversing` and cusp handling in 1.3.14 sources [S5]; but with no cusp splitting, so give it one-direction paths. Bay entry needs a mission-owned direction switch. |
| Roundabout | Treat as a movement with an entry yield gate, a circle arc, and an exit; needs the entry node IDs, circulating-traffic observation in a fixed zone, and a route-assigned exit. |

**Recommended minimal set** (details in section 7): `route_graph` library
(graph + overlay), `route_planner` (movement list from start to goal),
`reference_builder` (spline and curvature check per movement), a
`course_matcher` node (publishes `map -> odom` and route progress),
and a `maneuver` library with a parking primitive. Everything hangs off
stable edge IDs, so speed zones, lane changes and moving obstacles become new
overlay fields and new reference types, not new architecture.

## 2. Route graph

### 2.1 Loading GraphML in C++

Facts about the file [REPO][S8]: 505 nodes, 556 directed edges, one data
key per `x`, `y` (double) and `dotted` (boolean); edge default `directed`
[CALC from the downloaded file, SHA-256 matches the repo reference].
Node spacing is a median 0.38 m (350 of 556 edges), with 0.77 to 0.80 m edges
(102 edges, mostly junction centre links) and a shortest edge 0.18 m [CALC].

| Option | Facts | Verdict |
| --- | --- | --- |
| Boost.Graph `read_graphml` | `void read_graphml(std::istream&, MutableGraph&, dynamic_properties&, size_t)` in `<boost/graph/graphml.hpp>`; needs a library link to `boost_graph`; attribute names become property names with the C++ type taken from the GraphML type; a directed file needs a directed graph type, else `directed_graph_error`; parallel edges throw `bad_parallel_edge` on `setS` containers; hyperedges and ports unsupported [S9]. In Boost 1.83 the reader uses Boost.PropertyTree's XML parser, not Expat [S10]; the Ubuntu 24.04 `libboost_graph.so.1.83.0` lists only libstdc++, libgcc and libc as needed libraries and the package depends only on those [CALC: `readelf -d`, `dpkg -s` on this machine]. `libboost-graph-dev` 1.83.0 is available on the machine [CALC: `apt-cache policy`]. Licence: Boost Software License 1.0 [S11]. | Good: no new system dependency beyond Boost, which ROS already pulls. The `dotted` attribute maps directly. Use `adjacency_list<vecS, vecS, directedS, NodeProps, EdgeProps>` with `listS` or `vecS` out-edges (parallel edges are not present in this file, but the `setS` restriction is a trap if the overlay adds any). |
| tinyxml2 | `libtinyxml2-dev` 10.0.0 installed [CALC: `apt-cache policy`]; DOM parser, zlib licence [S12]. About 60 lines to read `<key>`, `<node>`, `<edge>`. | Equal choice, fewer template headaches, and it controls the error messages. Pick this if the team does not already use Boost.Graph algorithms. |
| nav2_route GeoJSON loader | See 2.3. | Optional. |

**Do not de-duplicate co-located nodes.** The BFMC documentation says each
intersection holds one node per road at identical coordinates so paths such as
"18 -> A -> 17" (a U-turn through the junction) are impossible [S13]. 480 distinct
coordinates cover 505 IDs [REPO]. Key everything on node ID, and use
coordinates only for geometry.

### 2.2 Search on the directed graph

- Dijkstra or A* (Euclidean heuristic, admissible because edge cost is chord
  length) over out-edges. 505 nodes is trivial for either; Boost's
  `dijkstra_shortest_paths` or a 40-line own implementation both work.
- Co-located junction nodes need no special handling: they are separate
  vertices, and the graph already encodes allowed turns. The only rule is
  that the route request is by node ID, never by nearest coordinate.
- "Assigned path" (REQ-ROUTE-01 [REPO]): model a task as an ordered list
  of **via nodes** (or edge IDs) and search leg by leg. For "take the
  assigned exit" at a roundabout, the via node is the exit's first lane node.
  Conflicting or unreachable legs fail with the leg identified, which feeds the
  hold-or-end-run rule in IF-COURSE [REPO].
- The graph is one weakly connected component with a 493-node strongly
  connected component and 12 singleton components [REPO]: always check that
  the goal is reachable and report a reason if not.
- The roundabout in this file is **not a closed directed cycle** [CALC]: nodes
  333 to 341 form a chain at about (16.09, 10.52) m, entered and left through
  branches (333 to 334 and 368, 335 to 336 and 342, 338 to 339 and 398, 341
  to 331 and 318). A "go round again" route is therefore not representable
  and is not needed.

### 2.3 Semantic overlay (stop lines, signals, bays, entries, zones)

The graph has no stop line, signal, bay or speed data [REPO]. Add a
hand-edited YAML overlay, validated at load against the GraphML (unknown IDs
are errors, SHA-256 of the GraphML is recorded):

```yaml
course_revision: techfest-2026-r1
graph_sha256: 4e946838...
nodes:
  333: {roundabout_entry: rb1, yield_zone: rb1_circ}
edges:
  [57, 58]: {stop_line: sl_12, signal: tl2_ns, crosswalk: cw_3}
  [224, 225]: {bay_row: south, speed_limit_mps: 0.5}
bays:
  bay_s3: {row: south, index: 3, edge_span: [228, 230], pose_map: [x, y, yaw]}
zones:
  highway: {speed_limit_mps: 0.9, edges: [[...]]}
```

This matches the shape of Nav2 Route graph metadata (arbitrary key-value
under `metadata`, `speed_limit` percent or `abs_speed_limit` m/s) [S2], so
the overlay converts to GeoJSON later with a script. Place for tuning
(`dotted`, speed zones, signal bindings) is data, not code.

### 2.4 Nav2 Route Server

- **Availability.** `ros-jazzy-nav2-route` 1.3.14 is in the ROS apt index
  (checked locally; Candidate 1.3.14, 584 kB, depends on nlohmann-json,
  nanoflann, tinyxml2, nav2_core, nav2_costmap_2d and others) [CALC] and
  `nav2_route` exists on the `jazzy` branch with package version 1.3.14,
  Apache-2.0 [S2][S3]. Not "Kilted only": it has been released for Jazzy.
- **Graph representation.** GeoJSON (a parser plugin interface allows other
  formats). Nodes need `id` and `coordinates`; edges need `id`, `startid`,
  `endid`; optional `frame`, edge `cost`, `overridable`, free `metadata`,
  node or edge `operations` with `trigger` ON_ENTER/ON_EXIT/achieved. All edges
  are directional. Sample file: nodes are `Point`, edges are
  `MultiLineString` with one straight segment [S2][S14].
- **Features.** Dijkstra modelled on Smac's A*; KD-tree nearest-node lookup
  for pose requests; `compute_route` and `compute_and_track_route` actions
  returning sparse route plus a dense `nav_msgs/Path`; runtime graph change
  and edge blocking services; plugins for edge scoring (distance, time,
  semantic, orientation), and operations (speed limit, rerouting,
  collision monitor, trigger event) [S2]. Default `route_frame` is `map`; graph
  data in other frames are transformed through TF [S2].
- **Fit for us.**
  - Good: directional edges and ID-based requests handle co-located nodes;
    `abs_speed_limit` metadata plus `AdjustSpeedLimit` suits speed zones;
    the blocked-edge service suits the Grand Finale "closed exit" rule
    (REQ-FINAL-03 [REPO]); `ros-jazzy` binary exists, so no back-port.
  - Awkward: geometry is straight segments with corner rounding
    (`smooth_corners`, `smoothing_radius` default 1.0 m [S2]); that is wider than the roundabout radius, so
    only its sparse route output is useful. Pose requests use nearest node,
    which can choose the wrong co-located node: use node IDs only.
    The tracker action overlaps Mission's route progress and authority
    ownership. It also expects a TF tree with the route frame, which this
    stack only gets from section 3.
  - Not verified: behaviour with co-located nodes, startup cost on the Pi 5,
    whether `smooth_corners` can be disabled for sparse-only use.
- **Recommendation.** Keep the graph search behind a small
  `RouteProvider` interface. Implement it first with the ~300-line own
  library (all semantics are ours anyway). Run a one-day spike converting
  the GraphML plus overlay to GeoJSON and calling `compute_route` by node
  IDs; adopt it only if it removes code without adding a TF or lifecycle
  burden. Pre-Increment-3 notes already host RPP in-process for similar
  reasons [REPO nav2-jazzy-controller-research].

## 3. Localization without a positioning device

### 3.1 What the situation is

- The BFMC official system was an anchor and tag indoor positioning
  service: 15 cm maximum error, 10 Hz, about 1 s delay, via a WebSocket
  server [S13]. TechFest's source history records removal of the localization
  device [REPO techfest-racetrack]; the site mentions no localization device [S7].
  Even the official system was too coarse and late for lane-level control, so
  teams already needed lane-relative control for the last 15 cm. A BFMC team
  post reports correlating detected signs with graph nodes [S15, a team
  social post, weak evidence].
- Our state: `odom -> base_link` from AS5600 encoder plus BNO055 yaw rate in
  `robot_localization`, no absolute position [REPO IF-STATE]. Drift:
  32 mm over a 4 m-class Qualification run (0.8 %) and 255 mm over the
  5.5 m Basic run (4.6 %) in simulation with injected error; the encoder reads
  about 13 % short in tight hand-pushed turns [REPO wiki a6-sim decisions, a4
  EKF]. At 0.8 to 4.6 % a lap of tens of metres drifts by 0.5 m to a few
  metres, more than a 0.35 m lane. Pure dead reckoning cannot hold a circuit
  [INF]. But a ~0.2 m error over one junction is harmless if the lane or bay
  lines are used near the event.
- Lane width is 0.35 m, stop-line and crosswalk dimensions are on the site
  drawings [REPO]. The precision each decision needs:

  | Decision | Needed accuracy (along / across) | Source of truth |
  | --- | --- | --- |
  | Lane following | none in `map`; lane tracker gives offset | camera [REPO] |
  | Stop at stop line | few cm along | camera sees the line |
  | Which exit / junction branch | which edge, not metres | route plan + odometry since last snap |
  | Yield at roundabout | entry zone ~0.3 m | route position + LiDAR zone |
  | Park in bay | about 5 cm laterally, 9 cm along (3.2 below) | bay lines in camera, bay occupancy in LiDAR |

### 3.2 Options compared

| Option | What it gives | Limits | Verdict |
| --- | --- | --- | --- |
| (a) Odometry from a known start, lane-relative correction | Across-lane error and heading from the lane tracker already exist | Along-lane has no correction; drift above | Necessary, not sufficient |
| (b) Landmark snaps along the route | Along-route position reset at stop lines, crosswalks, signs, junction entries, bay boundaries; the overlay stores their route positions | Needs reliable detection and the identity of the landmark (which stop line?). Identity comes cheaply from the route: only the next landmark of that type on the assigned route is eligible | Core of the design |
| (c) AMCL or slam_toolbox on a LiDAR map | A true `map` frame | See 3.3 | Reject |
| (d) Visual lane-marking map matching (match the bird's-eye view of paint to a raster of the SVG, like LaneLoc [S16, UNVERIFIED]) | Fixes both axes at corners and junctions | Straights alias along the lane; needs a track raster and image-to-metre calibration; research effort | Possible Semifinal upgrade behind the same interface |
| (e) BFMC teams | Official localization at 15 cm, then graph and sign-based matching [S13][S15] | Not available | Learn the sign-to-node idea only |

### 3.3 Why a LiDAR map does not work here

- RPLIDAR C1: 360 degrees, 12 m range, about 5,000 samples per second,
  about 0.05 m blind zone [S17]. Measured on our car at about 10 scans per
  second [REPO dinoco-vehicle-inspection].
- The scan plane is about 210 mm above the surface [REPO]. The track is paint
  on a flat roll [S7]; there are no listed walls. Static fixtures are signs
  (face top 205 mm, so at the very edge of the plane), traffic lights (24 cm),
  highway separators (about 70 mm in STL units, likely below the plane),
  the ramp (about 86 mm), and a tunnel [REPO; STL units undeclared]. Movable
  obstacle cars and dolls are not map features. The few pole-shaped returns
  would be sparse and repetitive. Venue walls (the arena is 20.65 x 13.80 m,
  larger than C1's 12 m radius from most places) are not part of the
  published course [REPO] and cannot be relied on.
- AMCL needs a map, a likelihood-field laser model, and a motion model:
  Nav2 ships Differential and Omni motion models, with a plugin hook for a custom one [S18];
  an Ackermann model would be our work. Its initial pose must be given. With
  a nearly featureless scan the particle cloud cannot converge.
  slam_toolbox 2.8.5 is in Jazzy apt [CALC] but needs the same features.
  [INF for the featureless-scan conclusion; the map content is unmeasured and
  can be tested in one drive with a scan recording.]

### 3.4 Recommended approach and frames (Increment 3 and Semifinal)

**Route-relative localization with event snaps, published as a real
`map` frame.**

1. State: current edge ID, arc length `s` along the route, offset `d`
   across the lane, heading error `psi`. `s` advances by encoder distance
   projected on the route; `d`, `psi` are overwritten by the lane tracker when
   it reports a valid lane, and carried by the EKF through junctions.
2. At an event (stop line seen, crosswalk seen, bay line seen, sign detected
   with a unique eligible landmark on the next route stretch), set `s` to the
   landmark's overlay position minus the measured offset, and reduce `s`
   uncertainty. Reject a snap whose implied jump exceeds a gate (for example
   0.5 m); count rejected snaps as a fault evidence.
3. Convert (edge, `s`, `d`, `psi`) to a pose in the course-fixed frame using
   the route geometry, and publish `map -> odom` = `T_map_base * inverse(T_odom_base)`.
   REP-105 says `map` may jump, `odom` is continuous, the localization
   component publishes `map -> odom` from the received `odom -> base_link`, and
   `map` is not mandatory [S19]. So the existing EKF stays the owner of
   `odom -> base_link` untouched. `map` is the TechFest graph frame
   (origin lower-left, X right, Y up [REPO]); the 20.65 x 13.80 m arena
   needs no UTM.
4. Smooth the correction: apply a snap as a bounded rate-limited change
   of `map -> odom` (for example spread over 0.3 to 0.5 m of travel) so the
   path in `odom` does not kink. Never apply a snap while a maneuver
   (parking) is executing; maneuvers run in `odom` or a bay-relative frame.
5. Alternative for later: feed snaps as absolute pose measurements to a
   second `robot_localization` EKF with `world_frame: map`. The upstream docs
   describe exactly this two-instance setup (map instance publishes
   `map -> odom`; the odom instance must not fuse the global data) and warn
   `_differential` must be false for absolute sources [S20]. It needs a pose
   source with covariance, which this design produces anyway. Not needed first.

Frames:

```text
map  --(course_matcher, jumps allowed)-->  odom  --(EKF, continuous)-->  base_link
                                                           \--> lidar_link, camera_link (static)
bay-relative frame: transient, created at parking start from the bay pose in map
```

Per-consumer rule: Tracker and costmap use `odom` (as today); Mission,
route progress, rules and zones use `map` or edge ID plus `s`; parking uses
the bay frame; recording logs both. This stays valid for the Semifinal
because it is a route (graph) construct: a continuous circuit just adds
more landmarks. The shape that must not appear: `s` growing without snaps for
more than about one stretch between landmarks. Rule of thumb from the drift
numbers: with 4.6 % worst-case error, require a landmark at least every
5 m, or lane-detected curvature events, and tell Mission the snap age so it
can slow down when it is stale [INF].

**Open measurement** for the car: the encoder under motor drive, and
along-route error between consecutive stop lines. Add `snap_age_m` and
`snap_residual_m` to the run record (REQ-COMB-03 [REPO]).

## 4. Smooth paths from sparse nodes (for RPP)

Facts: the node spacing is 0.38 m, and RPP has no minimum radius; it outputs
`omega = v * curvature` and our adapter must clamp steering [REPO nav2
research]. The Nav2 smoother package names Simple and Savitzky-Golay
smoothers [S21]; the Smac planner's own smoother is gradient descent and the
docs warn never to set a turning radius below the vehicle's limit [S22].
None is a spline fitter with a curvature bound for a prescribed route, so
the reference builder is team code.

- Raw graph violates the limit: three-point circumradius below 0.411 m in 13
  of 604 consecutive node triples, below 0.5 m in 39 [CALC], for example at
  junction entries and the roundabout entry (332, 333, 334: 0.37 m). These
  are corner-cutting artefacts of sparse sampling at road joins; the real lane
  curves (tight curve centreline offsets 66.5 and 103.5 cm, in the site
  drawing [REPO]) are wider than 0.411 m.
- Method per movement (junction, roundabout, straight): take the route's
  nodes for that movement, fit a **centripetal Catmull-Rom** or cubic
  B-spline through them (does not overshoot on uneven spacing), resample
  every 5 cm, compute curvature, and reject or re-fit if any |kappa| exceeds
  1/0.411 with a margin (say 1/0.5). Where lane geometry is known (junction
  arcs, roundabout), prefer **primitive geometry** over splines: line,
  circular arc, line. A turn is an arc of known radius joined by lines; a
  clothoid transition removes the curvature step of 0 to 1/R [S23].
  Smoothing minimises curvature jump for the steering actuator, not RPP.
- Steering needed (rear-axle bicycle, wheelbase 0.232 m): delta = atan(0.232 / R).
  At R = 0.411 delta = 29.4 degrees (the profile limit [REPO]), at R = 0.65 it is
  19.6 degrees and at 0.70 it is 18.3 degrees [CALC].
- Roundabout: a least-squares circle fit through the nine ring nodes gives centre
  (16.09, 10.52) m and radius 0.70 m (node scatter 0.66 to 0.73 m) [CALC].
  Geometry from the drawing: centre island 90 cm inner diameter, lane 35 cm clear,
  paint 2 cm [REPO]: lane centreline radius = 0.45 + 0.01 + 0.175 = about 0.64 m
  [CALC]. Use 0.64 to 0.70 m; the task brief's 0.8 m is above both.
  Either is drivable (ratio R/Rmin about 1.6 to 1.7) and RPP regulation
  `regulated_linear_scaling_min_radius` (0.90 m default) will slow the car
  to roughly 0.7 to 0.8 of speed on it [REPO nav2 research; INF].
- Lookahead: pure pursuit cuts the inside of a curve. The chord sag at
  lookahead L on radius R is about L^2/(8R): 0.6^2/(8*0.64) = 70 mm
  [CALC]. The lane is 350 mm wide and the car 205 mm, leaving 72 mm each
  side, so a 0.6 m lookahead uses the whole margin. Use 0.3 to 0.4 m on the
  roundabout (sag 0.35^2/(8*0.64) = 24 mm) [CALC]; verify in simulation.

## 5. Parking

### 5.1 What the track has

- Parking is **parallel**: the full-track graph image and the site drawing
  show bays whose long side (76.5 cm) lies along the road and whose depth
  is 35 cm; the dashed edge faces the lane; there are five bays on each
  side of the bottom road [REPO images: `Parking_spots.PNG`,
  `Competition_track_graph.png`; S7]. Drawing label: 39 cm across the two
  2 cm paint lines. The test track also marks two bays on each side of one
  section [REPO]. No perpendicular bays are drawn, so perpendicular parking is
  not needed. The practice-bay geometry for scoring is set by the organiser [REPO].
- Car: footprint from the rear axle front 0.281 m, rear 0.049 m, half-width
  0.1025 m (length 0.330 m, width 0.205 m); wheelbase 0.232 m; min rear-axle
  radius 0.411 m (steering limit 29.4 degrees) [REPO].

### 5.2 Feasibility maths

Bay frame: x along the road, y into the bay, bay interior
x in [0, 0.765], y in [0, 0.35]. Lane centre is at y = -0.175. The car
centre line must move laterally h = 0.35 m (0.37 m including the paint
lines).

Two equal full-lock arcs (reverse, steer, then counter-steer) shift the rear
axle sideways by h and end parallel to the road. For swept angle theta on
each arc and radius R:

- h = 2 R (1 - cos theta), so cos theta = 1 - h / (2R) = 1 - 0.35/0.822 = 0.574,
  theta = 55.0 degrees.
- Longitudinal travel of the rear axle d = 2 R sin theta = 0.822 * 0.819 = 0.673 m.
- Arc length driven = 2 R theta = 0.789 m. Outer front corner turning radius
  = sqrt((R + w/2)^2 + front^2) = sqrt(0.5135^2 + 0.281^2) = 0.585 m;
  inner rear radius = R - w/2 = 0.309 m [CALC].
- Longer R (gentler steering) needs more length for the same h, so full lock is
  the shortest solution.

Clearance check [CALC, kinematic simulation in pure Python: a rear-axle
bicycle model, the physical footprint above, the car body sampled along its
outline against the bay paint, rule: any point with y > 0 must stay inside
0 < x < 0.765 and y < 0.35; paint lines are treated as forbidden]:

| Case | Result |
| --- | --- |
| Extent of the body inside the bay band over the whole move | **0.584 m** of 0.765 m (R 0.411); 0.604 m at R 0.45; 0.628 m at R 0.50 |
| Car ends centred in the bay | Front corner crosses the entry line by up to 36 mm during the move (fails) |
| Car ends 11 cm rear-biased (rear 0.108 m from the rear line, front 0.327 m from the front line) | Minimum clearance to any bay line **70 mm** (about 63 mm at 10 cm) |
| Lateral h from 0.30 to 0.45 m | same 70 mm; h below about 0.3 m leaves the body over the dashed line, so start with the car at least 0.125 m from the bay centre line away from the lane |
| Final pose 10 cm further forward than the optimum | clearance falls to about -50 mm: wrong end, so the start position along the bay matters |

Conclusions:

- The bay is **geometrically feasible in one reverse move** (two arcs) with
  an ideal 70 mm best-case margin. That is smaller than steering, odometry
  and start-pose errors (the encoder 13 % short in tight turns [REPO] on a
  0.79 m arc is 100 mm). Therefore plan one move but **execute closed loop**
  with one to two correction moves (forward-reverse) as a normal case, not a
  failure.
- The start: rear axle about 0.67 m (travel d) ahead of the final position
  along the road and about 0.35 m lateral offset; roughly alongside the
  bay's front half. A start 5 to 10 cm too far along the lane will hit the
  front paint line.
- Space in the lane is not the limit (35 cm lane, open); the limit is the
  bay's two side lines. If an obstacle car occupies a neighbouring bay, the
  same maths applies to the car's physical outline rather than paint.
- Not modelled: tyre scrub, steering lag, actual overhang geometry (measured
  1.5 cm error [REPO]), and the scoring tolerance, which the organiser has
  not published for this edition [REPO].

### 5.3 Planner options

| Option | Facts | Verdict |
| --- | --- | --- |
| Classical two-arc (geometric) | Closed form above, tiny code, deterministic, exactly the shape the scripted BFMC maneuvers use. Reference stack AD's `parking_maneuver_hardcode` runs three steering phases (full lock, opposite lock, reverse) gated on yaw targets, with a lateral-error correction term [REPO /home/sreer/projects/AD/src/control/src/Controller.cpp:310-330, read only] | Best first implementation: a **primitive** with parameters (start pose in bay frame). |
| Clothoid (continuous-curvature) | Reeds-Shepp paths have curvature discontinuities that are hard to track; continuous-curvature steering with bounded sharpness fixes that at slightly longer length [S23] | A refinement for the steering actuator once its rate limit is measured. |
| Reeds-Shepp | Shortest paths with cusps for a bounded-curvature car (Reeds and Shepp 1990 [S24]). Gives the same two-arc answer for this geometry plus multi-move variants | Use the formula in a library when the multi-move correction is needed. |
| Smac Hybrid-A* + Reeds-Shepp | `SmacPlannerHybrid` supports `REEDS_SHEPP` for reversing, `minimum_turning_radius` (default 0.40 m), `reverse_penalty`, `change_penalty`, footprint collision check; documented timings 2 to 20 ms on 147k-cell maps in their setup [S22]. `ros-jazzy-nav2-smac-planner` 1.3.14 in apt [CALC]. The original Hybrid A* [S25] | Over-powered for a known bay. The search resolution (5 degree heading bins [S22]) cannot give the 1 to 2 cm final precision without a final analytic connect; it needs a planner server or in-process host plus costmap; CPU on the Pi 5 not measured. Do not use for Increment 3; keep as an option for Grand Finale free-space manoeuvres. |

Open vs closed loop: pure open loop (AD style scripted phases) works on one
surface but is blind to the 13 % encoder error. Closed loop in the bay
frame: re-estimate the car pose relative to bay lines (camera) after each
arc, and either continue or plan the correction move with the same primitive
from the new pose. Stop criteria: pose inside the bay with margin and
confirmed standstill (the EKF cannot supply the standstill check
[REPO IF-STATE]).

### 5.4 Does the controller stack reverse?

- RPP 1.3.14 has `allow_reversing` (default false). When true, the sign of
  forward speed is taken from the carrot's x in the robot frame (behind the
  car means reverse), the speed magnitude is regulated then the sign applied,
  and lookahead distances are clipped to the distance to the first cusp (a
  point where consecutive segments reverse, detected by a negative dot
  product) [S5]. Docs say it cannot be combined with rotate-to-heading, which
  Ackermann must have off anyway [REPO nav2 research]. The code
  does not split the path at cusps; the path should hold one direction. Upstream
  issue 4757 records an Ackermann reverse failure from the closest-pose search
  matching later segments, fixed after 1.3.14 [REPO nav2 research]; do not
  rely on RPP for multi-cusp parking in Jazzy.
- Our stack: tracker and authority see Twist (v, omega) and convert to
  steering with `delta = atan(L omega / v)`; the sign of v and the reverse
  gear are not qualified (IF-REFERENCE says to "evaluate geometry and coverage
  for the actual direction and footprint, including reverse if the profile and
  task qualify it" [REPO]). Reversing in a hobby ESC may require a brake-then-reverse
  sequence [REPO camera-driver-and-esc-research]; this must be measured.
- Recommendation: the parking primitive commands steering and signed speed
  directly through the same authority path, not through RPP, and tracks
  yaw and distance from `odom` plus bay lines. Use RPP only for the approach
  to the start pose.

### 5.5 Bay occupancy

Bay lines are paint and invisible to LiDAR. An obstacle car in a bay is
visible only if its body reaches the scan plane (about 210 mm above the
surface [REPO]); model cars may be lower, so confirm on the real obstacle
vehicles. The check: LiDAR points whose odom position falls inside the bay
rectangle (from the overlay bay pose, with a 2 cm inset) within a time
window, with an unknown state when coverage is missing (the car's own
position and the near-bay beam angles must cover the bay). Beam geometry
from the lane gives about 0.5 m standoff, well above the 0.05 m blind zone [S17].
Camera can corroborate. Status `unavailable` or `uncertain` prevents parking
completion with a visible reason (REQ-ROUTE-04 [REPO]).

## 6. Roundabout

Geometry [REPO drawing, CALC from graph]: centre island 90 cm, 35 cm lane,
four entries with roundabout signs at each [S7]; graph ring is nodes 333
to 341 with exits at 331/318 (south), 342 (north), 398 (west) and entry
from 368 (east) [CALC].

Sequence as route movements, all identified by edge IDs:

1. **Approach**: lane following to the entry stop point (overlay `yield_zone`
   position), speed reduced by the roundabout sign or entry edge speed.
2. **Yield gate**: hold if circulating traffic can reach the entry within a
   time window. Inputs: LiDAR tracks inside a **circulating-lane sector**
   (the ring segment before the entry, from the circle centre and radius in
   the overlay) and ahead of the entry, with object age and coverage; unknown
   coverage holds. In Increment 3 this is a static check (no car in the sector for
   N consecutive scans); moving-traffic estimation (velocity, time to arrive) is
   Grand Finale and uses the same sector definition.
3. **Entry and circulate**: a movement whose reference is the fitted arc
   (centre, radius, start and end angle) with lane-centre radius 0.64 to 0.70 m
   and speed from the edge limit. No lane paint continues on the ring to
   track; the island boundary and outer arc may be visible, so use odometry
   plus map snap from the entry stop line [INF].
4. **Exit**: the route names the exit edge, so the movement ends on the
   exit node; verify with the lane tracker on the exit lane.

Perception inputs: roundabout sign detection (to arm the movement, not as sole
trigger), circulating sector occupancy (LiDAR), entry position snap
(stop line or edge start), exit lane detection. Geometry inputs: centre,
radius, entry and exit angles per entry ID, from the overlay.

## 7. Recommended components and interfaces

Principle: **everything is keyed by stable graph IDs** (node, edge, plus
overlay IDs for stop lines, signals, bays, zones). New increments add fields
and new reference types, not new components.

| Component | Responsibility | Interface (concept) | Increment growth |
| --- | --- | --- | --- |
| `route_graph` (library, C++17) | Load GraphML + overlay; validate; Dijkstra/A*; edge lookup; landmark and zone lookup | `Graph::load(graphml, overlay)`, `plan(legs) -> Route{edges, nodes, reasons}` | Semifinal: zone speeds and circuit loop; Finale: `block(edge)` for closed exits; swap to nav2_route behind `RouteProvider` |
| `reference_builder` | Turn a route stretch into trackable geometry: lines, arcs, splines, curvature check, speed hint, direction | Produces the IF-REFERENCE local path in `odom` with extent, direction, speed limit and revision | Finale: lane-change reference on `dotted` edges, offset path with return |
| `course_matcher` | Route-relative localization: `s`, `d`, `psi`, snap events, ambiguity; publishes `map -> odom` and progress | `/route_progress` (edge ID, `s`, `snap_age`, uncertainty), `map -> odom` TF | Semifinal: more landmarks; optional EKF-map fusion or lane-paint matching |
| `maneuver` library | Parking primitive (two-arc plus corrections), roundabout gate, stop at line, with explicit success/failure reasons | Run by Mission, same run, request and authority path | Finale: gap-based overtake as another maneuver |
| `rule_overlay` data | Stop lines, signals by movement, speed zones, bay assignment, revision and source | Part of IF-COURSE; each rule carries source, scope, revision (matches IF-COURSE text) | Semifinal speed zones by edge; Finale: surprise rule invalidates movement |
| Mission (existing) | Owns route selection, progress, holds | consumes the above; no geometry | unchanged |

Speed zones attach to edges via the overlay and ride on the reference's speed
hint (RPP `setSpeedLimit` also exists; both work [REPO nav2 research]). A
continuous circuit is a route with the last edge leading to the first, and
`s` wraps. Overtaking on `dotted` edges uses the `dotted` flag already in
the graph (it is only a marking fact, not permission [REPO]): the rule
overlay says where passing is allowed. No frame changes are required: all
use `map` for decisions and `odom` for tracking.

## 8. Open items

1. Measure scan returns at car height on the real track to close the
   LiDAR-map question (3.3 is an inference from published geometry).
2. Measure reverse gear behaviour: brake-reverse sequence, speed floor, steering
   lag, odometry sign in reverse (affects parking closed loop).
3. Confirm the physical rear overhang and steering limit (the footprint
   has 1.5 cm error; the 70 mm margin in 5.2 is of the same order as the
   cumulative error).
4. Spike nav2_route (2.4) and decide; check handling of co-located nodes.
5. Choose and test the landmark detector set and eligibility rule; define the
   gate for rejected snaps.
6. Verify roundabout lane radius on the physical build (0.64 vs the graph
   fit 0.70 vs the brief's 0.8 m).
7. Organizer inputs still missing: parking pass criteria, start pose, whether
   neighbouring bays are occupied, signal feed [REPO acceptance inputs].

## Sources

- [S1] ROS apt index, `ros-jazzy-nav2-route` 1.3.14 candidate (checked with `apt-cache policy/show` on this machine, 2026-12-10).
- [S2] Nav2 Route Server README, `jazzy` branch: https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_route/README.md (fetched via raw.githubusercontent.com).
- [S3] `nav2_route/package.xml` on `jazzy`: https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_route/package.xml (version 1.3.14, Apache-2.0).
- [S4] Nav2 documentation (Route Server configuration, rolling): https://docs.nav2.org/configuration/packages/configuring-route-server.html (page URL returned 404 when fetched; parameters taken from the docs.nav2.org source via Context7 and may be newer than Jazzy: https://github.com/ros-navigation/docs.nav2.org).
- [S5] Nav2 `regulated_pure_pursuit_controller.cpp`, `jazzy` branch: https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp (summary of a fetch; line numbers approximate).
- [S7] TechFest racetrack docs: https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/arena.html and https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/roadmarkings.html (the dimensions are in drawings; local copies in `docs/reference/techfest-racetrack-images/`).
- [S8] Track graph: https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/279ac0027eee0e67d8ff53882ee80601/Competition_track_graph.graphml (SHA-256 4e946838...4dc4117 matches the repo reference).
- [S9] Boost.Graph `read_graphml`: https://www.boost.org/doc/libs/1_83_0/libs/graph/doc/read_graphml.html
- [S10] Boost.Graph `src/graphml.cpp` 1.83.0: https://github.com/boostorg/graph/blob/boost-1.83.0/src/graphml.cpp (uses `boost/property_tree/xml_parser.hpp`).
- [S11] Boost Software License 1.0: https://www.boost.org/users/license.html
- [S12] tinyxml2 (zlib licence): https://github.com/leethomason/tinyxml2
- [S13] BFMC documentation, traffic communication, localization and track map: https://documentation.boschfuturemobility.com/data/vehicletoeverything/TrafficCommunication.html
- [S14] Nav2 Route sample graph: https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_route/graphs/sample_graph.geojson
- [S15] BFMC team (Autodrive) social post on sign-to-graph-node localization, via search result only: https://ro.linkedin.com/in/paul-l-012325107 (weak evidence, not read in full).
- [S16] Schreiber, Knoeppel, Franke, "LaneLoc: Lane marking based localization using highly accurate maps", IEEE Intelligent Vehicles Symposium 2013 [UNVERIFIED, recalled; not fetched].
- [S17] Slamtec RPLIDAR C1: http://www.slamtec.com/en/c1
- [S18] Nav2 AMCL parameters (rolling docs; Differential and Omni motion models, custom plugin allowed; `likelihood_field` default): https://github.com/ros-navigation/docs.nav2.org (via Context7; Jazzy page URL gave 404).
- [S19] REP-105 Coordinate Frames for Mobile Platforms: https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst
- [S20] robot_localization state estimation nodes (map-frame EKF, two-instance setup): https://github.com/cra-ros-pkg/robot_localization/blob/ros2/doc/state_estimation_nodes.rst
- [S21] Nav2 smoother README: https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_smoother/README.md
- [S22] Nav2 Smac Planner README: https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_smac_planner/README.md
- [S23] Fraichard and Scheuer, "From Reeds and Shepp's to continuous-curvature paths", IEEE Trans. Robotics 20(6):1025-1035, 2004, DOI 10.1109/TRO.2004.833789.
- [S24] Reeds and Shepp, "Optimal paths for a car that goes both forwards and backwards", Pacific J. Math 145(2):367-393, 1990, DOI 10.2140/pjm.1990.145.367 [UNVERIFIED, recalled].
- [S25] Dolgov, Thrun, Montemerlo, Diebel, "Path planning for autonomous vehicles in unknown semi-structured environments", Int. J. Robotics Research 29(5):485-501, 2010, DOI 10.1177/0278364909359210 (author list recalled from the 2008 precursor).
- Repository: `docs/reference/techfest-racetrack.md`, `docs/reference/nav2-jazzy-controller-research.md`, `docs/design/interface-control.md` (IF-COURSE, IF-STATE, IF-REFERENCE), `docs/design/system-requirements.md` (REQ-ROUTE, REQ-COMB, REQ-FINAL), `docs/reference/dinoco-vehicle-inspection.md`, `docs/wiki/2026-12-09-a4-ekf-on-car.md`, `docs/wiki/2026-12-09-a6-sim-rpp-decisions.md`, `ros2_ws/src/uamc_bringup/config/trackers.yaml`.
- Read-only reference stack: `/home/sreer/projects/AD/src/control/src/Controller.cpp` (`parking_maneuver_hardcode`) and `/home/sreer/projects/AD/src/localization/launch/ekf.launch` (EKF over BFMC GPS, IMU, odometry).
- Scratch calculations (graph statistics, circle fit, parking sweep) were Python scripts in the session scratchpad; the method for each is stated where used.
