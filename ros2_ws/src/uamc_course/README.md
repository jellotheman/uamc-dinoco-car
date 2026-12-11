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
| `overlay.hpp`, `parse_overlay`, `load_overlay_file` | YAML via yaml-cpp: `course` header (id, revision, source, `traffic_side`, optional `graph_sha256` pin), `starts`, `stop_lines`, `signals` (per movement), `crosswalks`, `signs`, `parking_bays`, `roundabouts`, typed `zones` with rules (type plus string parameters, for lane-use, bus-lane and fog rules), `speed_hints`, `closures`. One ID namespace across the file. |
| `snapshot.hpp`, `CourseSnapshot::build` | Applies the traffic side, validates every reference, resolves start poses, returns `shared_ptr<const CourseSnapshot>`. |
| `route.hpp` | `RouteProvider` interface (the seam for `nav2_route` later) and `DijkstraRouteProvider`: shortest path over directed edge IDs, cost in metres, `via` nodes, `blocked_edges` input. `route_is_legal` checks any edge list. |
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
- **Closures.** Planner input `blocked_edges`; overlay `closures` with
  `active: true` are returned by `active_closed_edges()` for the caller to merge.
- **Start pose (D12).** `starts` store a node plus an offset and heading as
  course data. The task definition picks which start to use later. Heading is
  explicit `yaw_rad`, or the direction of the node's single outgoing edge.
- **Not here.** Reference-path smoothing (T2), localization (T5), world writing
  (T6).

## Test data and practice data

`test/data/Competition_track_graph.graphml` is the unmodified TechFest / BFMC
graph (SHA-256 `4e946838…`), MIT licensed, copyright Bosch Engineering Center
Cluj and BFMC organizers; the licence text is `test/data/LICENSE-techfest-graph.txt`
and the attribution is in [test/data/README.md](test/data/README.md).
`practice_intermediate_section_overlay.yaml` is **team practice data** for a
keep-left section (junction, roundabout, two bays, examples of a bus-lane and a
fog zone). It is not organiser data and not measured on a real arena.

## Run the checks

```bash
./scripts/test-ros.sh --incremental --packages-select uamc_course
```
