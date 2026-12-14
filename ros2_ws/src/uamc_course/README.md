# Course model (`uamc_course`)

A ROS-free C++17 library (no `rclcpp`, no nodes, no topics) that turns the
TechFest route graph plus a team-written YAML overlay into one immutable
`CourseSnapshot`. Only this package parses GraphML or overlay YAML; every other
consumer (reference builder, behaviour, course matcher, sim world writer,
scorer) takes the snapshot. It runs the same in sim and on the car: it is data
and planning only. Decision: [Increment 3 D2 and D10](../../../docs/wiki/2026-12-10-increment-03-decisions.md).
Contract: [IF-COURSE](../../../docs/design/interface-control.md#if-course).

## What it does

| Header | Purpose |
| --- | --- |
| `graph.hpp`, `parse_graphml`, `load_graphml_file` | GraphML via tinyxml2. Nodes keep the file's string IDs, `x`, `y` in metres (y up). Co-located nodes stay separate; nothing merges by position. Records the input's SHA-256 (OpenSSL libcrypto, already on every Jazzy machine; no local hash implementation). |
| `overlay.hpp`, `parse_overlay`, `load_overlay_file` | YAML via yaml-cpp: `course` header (id, revision, source, `traffic_side`, optional `graph_sha256` pin), `starts`, `stop_lines` (each with an optional `zone`, the conflict area a route task checks clear after its full stop at a `stop` line; T12 rules, refused if undefined), `signals` (per movement), `crosswalks` (each with an optional `zone`, the overlay zone its crossing is observed in, like a roundabout's `ring_zone`; T12, refused if undefined), `finish_lines` (T8f-d: where a task ends; a line across the lane at an edge offset), `signs`, `parking_bays`, `roundabouts` (a roundabout entry may name its own `zone`. When any entry of a roundabout does, each entry yields only to its own zone, and an entry without one cannot be driven by a route task. Otherwise `ring_zone` serves every entry; B6, S-20), typed `zones` with rules (type plus string parameters, for lane-use, bus-lane, fog and `speed_limit` rules), `closures`. One ID namespace across the file. One stop rule per approach (T8f-b): a stop line's `kind` (stop, yield, signal; `StopRule`) is the one encoding, and `CourseSnapshot::build` refuses (`overlay.rule_conflict`) a signal on a non-signal line, a signal line with no signal, a stop or yield sign (which names its `stop_line`) whose type differs from the line's kind, a sign of another type naming a line, and a line on a roundabout entry edge that is not `yield`. |
| `snapshot.hpp`, `CourseSnapshot::build` | Applies the traffic side, validates every reference, resolves start poses, returns `shared_ptr<const CourseSnapshot>`. |
| `snapshot.hpp`, `landmarks()`, `junctions()`, `roundabout_geometry()` | What the other packages need from the course, computed once here: each overlay stop line, crosswalk, sign, bay and finish line as a `Landmark` (kind `finish_line` last) (lane-centre pose and edge offset; a bay uses its own pose), each junction (three or more co-located nodes, rounded to 1 mm) and each roundabout's circle (least-squares fit of its ring nodes). The sim world writer, the truth observer, the matcher and the operator read these and do not recompute them. |
| `route.hpp` | `RouteProvider` interface (the seam for `nav2_route` later) and `DijkstraRouteProvider`: shortest path over directed edge IDs, cost in metres, `via` nodes, `blocked_edges` input. `route_is_legal` checks any edge list. |
| `reference.hpp`, `build_reference` | The reference builder (T2): a planned route (edge IDs) becomes one `ArcLengthPath` (`s_of_edge_offset` gives the route position of an edge offset on **every** pass of the edge, and `nearest_pass` picks the one nearest a given `s`, so a loop route is unambiguous). Drawn nodes are joined by straight edges and every corner becomes a circular fillet (line-arc-line, the construction behind Dubins paths): at least the minimum radius (`ReferenceConfig::min_radius_m`; 0.411 m, from `config/reference.yaml`), as gentle as the neighbouring corners allow. Output is tangent-continuous with exact piecewise-constant curvature, resampled every 5 cm. A corner the edge lengths cannot round to the minimum radius gives a `ReferenceRefusal` (`reference.radius_below_minimum`) naming the movement (two edge IDs and the node), the metres along the route and the radius it would achieve; no path is returned. `ArcLengthPath::s_of_edge_offset` gives the route position of an edge offset on every pass of the edge (empty if the route does not use it) and `nearest_pass` picks the pass nearest an `s`, so a loop route is unambiguous; the matcher and the truth observer both use it. |
| `snapshot_json.hpp`, `course_export` | `snapshot_to_json` writes the whole snapshot as one JSON document (`uamc.course_snapshot/1`: nodes, edges in final travel direction, starts, and every overlay list). The `course_export --graph G --overlay O [--out F]` tool prints it, so the Python sim world writer never parses GraphML or YAML. `--route-start S --route-via A,B --route-to N` adds a top-level `planned_route` (the edges and the drawn reference path as `[x, y, yaw, s]` points about every 5 cm, from `plan_route_reference`) for the operator view, with `landmarks: [{id, s: [every pass]}]` for the landmarks on it; the snapshot also lists `landmarks`, `junctions` and each roundabout's `centre_x`, `centre_y` and `radius_m`; schema stays `/1`. Data files are installed under `share/uamc_course/data` for the sim launch. |
| `error.hpp` | `CourseError` carries every `Issue` (stable `code` plus message), not only the first. |

## Rules to know

- **Edge IDs.** The TechFest file gives edges no ID, so edge *i* (zero-based,
  file order) gets `1000 + i`; a file may instead give integer `id` attributes.
  IDs must be unique and within 0..65535 (Nav2 Route Server stores `uint16` and
  wraps silently). Pin the file by SHA-256 so file-order IDs stay valid.
- **Traffic side.** The published graph drives on the right. `traffic_side:
  keep_left` reverses every edge once in `CourseSnapshot::build`: `from` and
  `to` swap and `Edge::reversed` is set, but the **ID is unchanged**, so an ID
  names the same drawn segment. Write overlay edge IDs and offsets for the final
  travel direction (offsets run from the edge's start after reversal). Node IDs
  do not change. Each side needs its own overlay (stop lines and bays sit on the
  other side of the approach). Traffic side is read from the snapshot, never a
  separate parameter.
- **Illegal moves.** Planning follows only edges leaving the current node, so
  the junction U-turn 57 to 58 (same position, no edge) has no route.
- **Crosswalks.** `offset_m` is the crosswalk's near edge in the direction of travel and must lie on its
  edge; `length_m` (positive) may run on past the edge's end, because painted crosswalks straddle graph
  nodes (T8g).
- **Closures.** Planner input `blocked_edges`; overlay `closures` with
  `active: true` are returned by `active_closed_edges()` for the caller to merge.
- **Bus lane (T12).** Every edge of a zone with a `lane_use` rule `allowed: bus_only` is returned by
  `bus_only_edges()`, and `plan_route_reference` blocks them in the one place it blocks closures. A task
  whose only route needs such an edge is refused at setup (the planner finds no route). The practice
  overlay's `z_bus_lane` is the red band of the organiser's drawing (see the overlay paragraph below).
- **Start pose (D12).** `starts` store a node plus an offset and heading as
  course data. The task definition picks which start to use later. Heading is
  explicit `yaw_rad`, or the direction of the node's single outgoing edge.
- **One arc-length parameterisation.** `ArcLengthPath` is the only definition of
  route `s`. Each `ReferencePoint` carries `s`, pose, signed curvature, the
  source edge ID, `dotted`, a speed hint (the lowest zone `speed_limit` rule
  that covers the edge: see [speed limits and closures](#speed-limits-and-closures)) and a motion (`Forward`; `Reverse` is unused by route tasks; only the sim-only parking maneuver reverses, planned in the bay frame). `project(x, y)`
  gives `(s, d, psi)` with `d` positive left, and an `s` window for routes that
  pass the same spot twice (T5's route cursor). `spans()`, `s_of_edge_offset`
  and `edge_offset_of_s` map between an (edge, offset) cursor and `s`.
- **Reference output.** The ROS-free builder lives here, not in a new package,
  because it needs only the snapshot and T5 needs the same type. The tracker
  seam is `ReferenceAdapter::adapt_course` in
  [uamc_mission](../uamc_mission/README.md), which slices a window of the path
  into the frame a tracker declares. Nothing in a launch file calls it yet.
- **Smoothing limits.** A fillet cannot use more than the edge length that its
  neighbours leave, so the check is stricter than a three-point circumradius:
  on the real graph 14 movements (keep right) and 13 (keep left) cannot be
  rounded to the configured minimum radius (0.411 m). See the T2 entry on the
  [decisions page](../../../docs/wiki/2026-12-10-increment-03-decisions.md).
- **Planning the declared route.** `plan_route_reference(course, start_id, via, to, config)` plans (Dijkstra, active closures blocked) and builds the reference in one call. `config` (the `ReferenceConfig`: minimum radius and spacing) is required: only `build_reference`'s geometry tests keep a default radius.

### One route setup

`course_route.hpp` (T8f-a): `RouteSetup` is what a node is told about its course (`graph_file`, `overlay_file`, `route_start_id`, `route_via`, `route_to`, `route_min_radius_m`, `route_spacing_m`). `declare_route_setup(node)` declares those parameters (a template, so this library has no ROS dependency) and `build_course_route(setup)` loads the files, builds the snapshot and plans the route. The course matcher, the truth observer, `RouteBinding` (lane and observation nodes) and the sim route driver all use the two, so every `route_s` shares one arc-length parameterisation, and a launch that forgets `route_min_radius_m` fails at startup instead of planning with a built-in radius. The value comes from `config/reference.yaml` (`min_radius_m` 0.411, `spacing_m` 0.05), which the launches read through `uamc_sim.course_route.route_parameters`. A `uamc_bringup` test (`test_route_reference_config.py`) checks that `min_radius_m` stays at 0.411 (so all course routes plan) and that the physical profile's `vehicle.min_turn_radius_m` (0.486 m as of 2026-12-14) is at least that value; the user accepted full-lock saturation on the four tighter Intermediate turns (0.428–0.437 m). `course_export --route-start ... --min-radius M [--spacing S]` plans with the same values (it refuses a route without a radius).

### Speed limits and closures

Each has one encoding. A **speed limit** is a zone rule `{type: speed_limit, params: {speed_mps: "0.5"}}`; the zone covers its `edges` plus, for a `polygon`, every edge whose midpoint lies inside it (resolved once in `CourseSnapshot::build`, `zone_edges`), and `speed_limits()` holds the lowest limit per edge. The old `speed_hints` list is gone (an overlay that still has one is refused). A malformed or missing `speed_mps`, or a speed zone that covers no edge, is a build error, never a missing limit. A **closure** is an entry of `closures` (what the planner reads); a zone rule with `penalty: closed` is refused so it cannot be silently ignored.
- **Lane spans (B8).** `lane_following` zones list edges painted on both sides, where the lane camera may steer (B8); `lane_spans(course, path)` resolves them to route runs.
- **Not here.** Localization (the [course matcher](../uamc_localization/README.md), T5), world writing (T6; it lives in [uamc_sim](../uamc_sim/README.md#intermediate-course-scene-sim-only) and reads the JSON export).

## Test data and practice data

`test/data/Competition_track_graph.graphml` is the unmodified TechFest / BFMC
graph (SHA-256 `4e946838…`), MIT licensed, copyright Bosch Engineering Center
Cluj and BFMC organizers; the licence text is `test/data/LICENSE-techfest-graph.txt`
and the attribution is in [test/data/README.md](test/data/README.md).
`practice_intermediate_section_overlay.yaml` is **team practice data** for a
keep-left section (junction, roundabout, two bays, the drawing's red bus lane, a bypass stretch
and an example fog zone). It is not organiser data and not measured on a real arena. Since r2
(T8g) its stop line, crosswalks, bays and signs sit on the organiser's painted
drawing, which the sim floor is painted from; `uamc_sim`'s `test_track_paint.py`
checks them against it (see the [sim README](../uamc_sim/README.md#intermediate-course-scene-sim-only)).
The drawing's solid approach bars at junctions without a light are for keep-right traffic. For
keep-left (T12 rules, 2026-12-13) the overlay mirrors them, as D10 does the crosswalk bars: where the
Intermediate route ENTERS such a junction it has a `kind: stop` line on its own approach edge, at the
painted bar's distance before the junction, with a `zone` for the junction's conflict area
(`sl_junction_north` on the Cuza Voda lane, `sl_bottom_road` at the bottom road's T). The loop road and
the ring arm get none: the route only leaves the junction on the loop road, and enters the ring on the
other arm, whose line is the yield line `sl_ring_318`. The mirrored bars are not in the drawing, so
the sim floor does not paint them. The `z_bus_lane` zone is the drawing's red band (x 6.807 to 15.085,
y 3.451 to 3.799, a lane south of the top road that the graph has no edge in except the dead-end
movement 1068); `z_bypass_bottom_road` is the straight stretch where the route's bypass may pass an
obstruction.

## Run the checks

```bash
./scripts/test-ros.sh --incremental --packages-select uamc_course
```

## Zone-rule validation (B10)

Snapshot build refuses `overlay.unknown_rule` for any unknown zone rule, even
outside the route. Accepted types are `conflict_area`, `require_clear`,
`yield_to_circulating`, `yield_to_pedestrians`, `yield_to_cross_traffic`,
`lane_use`, `pass_static_obstruction`, `painted_lane`, `speed_limit`, and
`visibility`. The last is retained only as practice metadata: no fog behavior or
speed cap is implemented. Closed roads use `closures`; `penalty: closed` is
refused. Organiser fog and bus-lane rules remain unconfirmed.
