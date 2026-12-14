# B8a the lane source on route tasks plan

2026-12-14. Task plan for the first half of step **B8** (group **GL**) of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md),
based on `increment-3` at `7be529e` (B7b merged). Branch `b8-lane-source`,
worktree `/home/sreer/projects/uamc-b8`. The second half (S-8, S-21, S-22,
S-23) is [B8b](2026-12-14-b8b-route-estimate-and-latches.md). It starts after
this half is merged.

Sources:
- review [D-4 and §6 to §8](../reviews/2026-12-13-increment-03-task-architecture.md):
  route tasks steer only by the course reference, and the lane camera is never
  used on a route;
- the post-T12 plan's B8 row and its AR7 done-check: lane camera on painted
  edges, course reference in junctions, the ring and bays, a recorded handoff,
  and a stale lane falling back to the course reference with a reason;
- [interface control](../../design/interface-control.md) IF-REFERENCE,
  IF-STATE, IF-LANE and the decision record (T4);
- decision [D4](../../wiki/2026-12-10-increment-03-decisions.md) (authority
  and stopping generalised over the task's declared reference sources) and the
  [sim-speed wiki](../../wiki/2026-12-13-sim-feedback-speed.md) §2 and §5 (the
  check ladder).

This work is sim only: nothing here is car evidence. Gazebo is not run here.
The coordinator runs the sim cases named under
[After merge](#after-merge-coordinator).

**Why B8 is split.** B8 is size M, but it has two halves that can be judged on
their own. B8a (this plan) is the source choice: overlay data, authority,
mission and one new sim case. B8b changes the route estimate (the matcher's
sideways position, S-8), one handler latch (S-21), a gated camera input
(S-22) and a setup check (S-23). Each half is reviewable on its own sims, and
B8b's matcher change should be judged against a lane source that is already
known to work.

**For the implementer.** Every choice is settled here. Do the tickets in
order and copy the names, values, code and commands as written. Where the plan
says "stop and report", do exactly that: do not work around it.

## What already exists (do not rebuild)

- **Authority checks each named source's freshness.** `request_current`
  (`motion_authority_checks.cpp:395-403`) checks the request's
  `lane_source.stamp` against the sensor timeout, whichever source the request
  names. `request_for` checks the stamp is in that source's own history. The
  lane input (`ReferenceInput`, label "Lane") is declared for any task whose
  definition lists `LaneTracker` (`motion_authority.cpp:101-104`).
- **The stopping assessment answers any declared source**
  (`stopping_assessment.cpp:134`): it needs no change.
- **The mission already has the lane.** `practice_mission` subscribes to
  `/perception/lane` in every session (`lane_`, a `Sample`), and
  `track_lane(lane, stamp, now)` tracks it through the one tracker seam
  (Qualification and Basic use it).
- **`lane_perception` runs in every sim session**, route tasks included
  (`practice.launch.py` drive nodes), and `/perception/lane` is recorded.
- **The decision record already names the source**: `DecisionRecord` has
  `reference_source`, and `make_decision_record` takes it.

## Problem

- **D-4, AR7.** On a route, `drive_route` steers only by the course reference
  (`adapt_course` then `track_path`). `publish_request` names
  `course_reference` whenever `route_` is set. The lane camera, which sees the
  painted lines the car must stay between, is unused. The car follows the
  course reference through `map -> odom`, so any sideways error in the matcher
  is a sideways error on the road.
- **No data says where the lane is usable.** The overlay has no encoding of
  painted lane runs. Measured on the B7b `intermediate nominal` recording
  (`20261213T191101Z-64567786`, analysis logs `*-B8-plan-lane-analysis3.log`
  and `*-B8-plan-lane-routes.log` in `~/.local/state/uamc/runs/`):

  | Route `s` (m) | Edges | Lane valid | Where |
  | --- | --- | --- | --- |
  | 0.00 to 1.13 | 1288, 1287, 1286 | 93 to 100 % | south approach to the junction |
  | 1.15 to 3.10 | 1069, 1081, 1072 | 0 to 97 % | the junction and its exit |
  | 3.11 to 7.33 | 1359 to 1349 | 100 % | road to the ring |
  | 7.35 to 12.68 | 1348 to 1346 (ring 1374 to 1360) | 0 to 80 % | ring approach, ring, exit |
  | 12.70 to 16.83 | 1345 to 1335 | 98 to 100 % | road from the ring to the north junction |
  | 16.85 to 20.29 | 1334, 1071, 1077, 1070, 1285 to 1282 | 0 to 49 % | north junction and turn |
  | 20.31 to 21.05 | 1281, 1280 | 100 % | east road (0.74 m) |
  | 21.06 to 30.5 | 1279 to 1255 | patchy | bottom T, bypass stretch, bays |

  The lane is published at 20 Hz, about 16 ms old on receipt, with gaps of
  up to 0.20 s (`*-B8-plan-lane-age.log`).
- **Authority would let a current lane hide a stale course reference.** Once a
  route task declares `LaneTracker`:
  - `blocker()` passes when `references_.any_current(...)`, so a current lane
    would hide a stale or unlocalised course reference;
  - Start (`register_service`) checks `route_ && !references_.any_current(...)`
    for "Course reference is not localised", with the same gap.

  The task-state join still needs the course reference (`state_sources`), but
  only with another reason, later. On a route task the course reference must be
  required, not merely one of the sources.

## Decision

These choices are settled, from `docs/design`, the review and the measurements
above.

**Data (T1).** A new overlay zone kind, `lane_following`, lists edges with
painted lines on both sides where the lane camera may steer. No rules. Three
zones, on runs measured at 98 to 100 % valid, away from junctions, the ring,
the bypass stretch and the bays:

| Zone | Edges | Route `s` on the Intermediate route |
| --- | --- | --- |
| `z_lane_junction_south_approach` | 1288, 1287, 1286 | 0.00 to 1.13 |
| `z_lane_ring_318_approach` | 1359, 1358, 1357, 1356, 1355, 1354, 1353, 1352, 1351, 1350, 1349 | 3.11 to 7.33 |
| `z_lane_north_road` | 1345, 1344, 1343, 1342, 1341, 1340, 1339, 1338, 1337, 1336, 1335 | 12.70 to 16.83 |

The east road (1281, 1280) is left out: at 0.74 m it is shorter than the two
margins below plus a useful run. One owner resolves the zones to route runs:
`uamc_course::lane_spans(course, path)`. It returns each contiguous run of
`lane_following` edges on the route, in route order (a route that drives a
zone twice gets two runs). It throws `std::invalid_argument` naming the zone
when a run overlaps a `bypass_stretch` zone's run: the bypass owns that
stretch. A paint check (`test_track_paint.py`) proves each zone edge's nodes
have painted lines on both sides at the 0.37 m spacing.

**Authority (T2).** `ReferenceSources` gets `require(source)`. A required
source must be current itself; at least one source must still be current.
Authority requires `CourseReference` on every task that declares it (every
route task). `blocker()` and Start use the new check. Today every route task
declares only the course reference, so the change is neutral (identity).

**Source choice (T3).** One ROS-free function, `choose_route_source`, in
`uamc_mission/route_lane_source.hpp`, decides each tick. The lane is chosen
only when all of these hold:
- the route position is known;
- it lies inside a lane span, at least `route_lane_entry_margin_m` (0.20 m)
  after its start and at least `route_lane_exit_margin_m` (0.50 m) before its
  end, so the lane camera's view does not reach into the junction or ring;
- the newest lane observation is valid and at most `route_lane_max_age_s`
  (0.25 s) old. That is below authority's 0.35 s sensor timeout by more than
  one 50 ms control period, so the mission drops a stale lane before
  authority would refuse its request.

Otherwise the course reference steers, with a reason. The exact reasons:

| Case | Source | Reason |
| --- | --- | --- |
| Lane chosen | `lane_tracker` | `Painted lane: steering by the lane camera` |
| No route position | `course_reference` | `Route position unavailable: steering by the course reference` |
| Outside every span, or inside a margin | `course_reference` | `Outside the painted lane: steering by the course reference` |
| No lane observation yet | `course_reference` | `Lane observation missing: steering by the course reference` |
| Newest lane invalid | `course_reference` | `Lane observation invalid: steering by the course reference` |
| Newest lane too old | `course_reference` | `Lane observation stale: steering by the course reference` |
| Lane chosen but the tracker could not track it (T5) | `course_reference` | `Lane not tracked (<tracker reason>): steering by the course reference` |

The three numbers go in `route_rules.yaml` (the one source for route mission
numbers, B3b) as `route_lane_max_age_s: 0.25`, `route_lane_entry_margin_m:
0.20` and `route_lane_exit_margin_m: 0.50`. They are recorded in
`session.json` with the other route rules. The mission refuses to start if
`route_lane_max_age_s` is not below `sensor_timeout_s`.

**Declaration (T4).** The task registry declares `LaneTracker` as a second
reference source of `signal_junction`, `roundabout` and `intermediate`. Their
`state_sources` stay `{CourseReference}`. `parking` stays course reference
only (its route is the bay row and the bays; no span lies on it). This is the
data gate (rule 6): a task that does not declare the lane, or a route with no
lane span on it, runs today's path. Qualification and Basic are untouched.

**Mission (T5).** In `drive_route`, when the task has lane spans:
- the choice is made each tick, before tracking;
- `lane_tracker`: `track_lane(**lane_.value, stamp_ns(lane_.stamp), now_ns)`
  gives the steering; if it fails, the course reference is tracked in the same
  tick with the "Lane not tracked" reason;
- `course_reference`: today's `adapt_course` and `track_path`;
- the parking maneuver (Reversing, Correcting) keeps its own tracker, and the
  route bypass keeps owning the path (B7a's `route_steering`). Neither stretch
  has a span, so the lane is never chosen there;
- `publish_request` names the chosen source and that source's stamp;
- `TaskState.sources` keeps `course_reference` first (authority's
  `state_sources`) and adds `lane_tracker` with the lane stamp while the lane
  steers;
- the decision record's `reference_source` is the chosen source, and its
  `reason` is the task-state reason followed by the source reason in
  parentheses: `Following the route (Lane observation stale: steering by the
  course reference)`. The `TaskState.reason` itself is unchanged, so the
  scorers and the operator task panel read what they read today. No message
  changes: a new field would break replay of the B1 recordings.

The handoff is therefore recorded on every tick in `/mission/decision_record`
(source and reason), and in `/drive/request.source`.

**Speed.** No speed changes anywhere. Lane steering uses the same cruise cap.

**Sim case (T6).** A new `intermediate --cases lane_dropout`. It is the
nominal run, but the probe freezes `lane_perception` (SIGSTOP, the
Qualification `input_loss` pattern) when the route position passes 4.5 m (in
`z_lane_ring_318_approach`), for 3.0 s of sim time, then resumes it
(SIGCONT). The probe records `/mission/decision_record` and passes only if:
- a record with `reference_source == "lane_tracker"` appears before the
  dropout;
- during the dropout a record has `reference_source == "course_reference"` and
  a reason containing `Lane observation stale`;
- a record with `lane_tracker` appears again after the resume;
- the run ends with outcome 1 (completed), as nominal.

The scorer needs no change: `score_intermediate` judges every case other than
`red_green` and `bypass_blocked` as nominal.

## Rules

- **Kind per ticket:**

  | Ticket | Kind | Identity or expected change |
  | --- | --- | --- |
  | T1 lane spans data | New data, unread | Rescore 22 same. |
  | T2 authority requires the course reference | Neutral | Rescore 22 same; existing authority tests unchanged. |
  | T3 source choice and route rules | Neutral (nothing calls it) | Rescore 22 same; a route session records three more route rules. |
  | T4 tasks declare the lane | Neutral for driving (the mission still names the course reference) | Rescore 22 same. Authority subscribes to the lane on route tasks. |
  | T5 mission steers by the lane in spans | Behaviour (`signal_junction`, `roundabout`, `intermediate`) | Same verdicts expected; steering on spans comes from the lane camera. |
  | T6 lane-dropout case | New data (new sim case) | Rescore 22 same. One new `course_task_setup.json` row. |
  | T7 docs | Docs | None. |

- **Stop and report** on any of these:
  - any rescore `DIFF`;
  - any change to a Qualification or Basic code path or behaviour;
  - any speed change;
  - a change to `basic_events.py`, `practice_events.py`, `score_basic`,
    `score_practice`, `score_intermediate` or any `.msg`;
  - a change to an existing row of `uamc_bringup/test/data/course_task_setup.json`
    (T6 adds one new row only);
  - a change to `scene_revision` of `course_intermediate.json` or the overlay's
    `revision`;
  - a measured span bound in T1 that is more than 0.15 m from the table above;
  - any step below that says so.
- **One commit per ticket**, T1 to T7 in order, with exactly the files
  listed. Fallback: `git revert <commit>`. The step's fallback is to revert
  T7 to T1, in that order; route tasks then steer by the course reference
  only, as today. The cheaper fallback is to revert T4 alone: with no task
  declaring the lane, T5's code path is never taken.
- **Red first.** Write the ticket's tests, run them, and see the new ones
  fail. A missing header or function is a compile or import error, and that
  counts as red.
- **Runs.**
  - Every run goes through `./scripts/run-logged.sh` into
    `~/.local/state/uamc/runs/HHMM-B8a-<what>.log`.
  - Run commands in the foreground, one at a time, with no watcher or polling
    loops.
  - Never run Gazebo.
  - Builds use `UAMC_BUILD_JOBS=2`, and gates use `--ctest-jobs 2`.
- **Known red:** `route_reference_config_test` (radius 0.592 m against
  0.411 m).
- **Known flakes:** record these; do not chase them. Run a failing test alone
  once before calling it real.
  - `ekf_synthetic_test` under load;
  - `test_terminal_continuity` and `mission_authority_contract_test` in the
    parallel pass;
  - Basic `stale` and `prohibited` receipt timing, the authority join blip,
    and the recorder missing the perception topics. These three are sim-only.
- Skills: `tdd`, `codebase-design`.
- Context7: nothing here uses a new library API. Use Context7
  (`/ros2/rclcpp`) only if a subscription or parameter call does not compile
  as written.
- `EVID=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B8a`.

## T0. Install, helper scripts and the identity baseline (no commit)

Status: `[x]` No commit. Install `/home/sreer/.cache/uamc-ros-ws/45a5658d5031` (log `0103-B8a-T0-build.log`); baseline rescore total 22, no DIFF (`0110-B8a-rescore-before.log`).

1. Build the worktree's incremental install before any edit:

   ```bash
   cd /home/sreer/projects/uamc-b8
   git log --oneline -1   # must be 7be529e or a later increment-3 with B7b
   UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T0-build.log \
     ./scripts/test-ros.sh --incremental --build-only
   ```

   Set `WS` to the path on the log's `Incremental output:` line, and
   `INSTALL=$WS/install`.

2. Copy the B7b helper scripts and point them at this worktree:

   ```bash
   mkdir -p $EVID
   B7B=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B7b
   for f in rescore.sh compare.sh mission-test.sh scorer-pytest.sh sim-pytest.sh; do
     sed 's#uamc-b7#uamc-b8#g' $B7B/$f > $EVID/$f; done
   grep -n 'uamc-b' $EVID/*.sh   # every path must name uamc-b8
   ```

   The scripts:
   - `rescore.sh INSTALL OUT` scores every B1 recording with the worktree's
     scorer source;
   - `compare.sh EVID INSTALL T` rescores into `EVID/after-T` and compares
     with `EVID/before`;
   - `mission-test.sh WS PKG TEST FILTER...` builds incrementally, then runs
     gtest binaries from `$WS/build/<PKG>/<TEST>` with a filter;
   - `scorer-pytest.sh` and `sim-pytest.sh` run `uamc_bringup` and `uamc_sim`
     pytest files from source.

3. Score the baseline:

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-rescore-before.log \
     bash $EVID/rescore.sh "$INSTALL" $EVID/before
   for f in ~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B7b/after-merged/*.json; do
     cmp "$f" $EVID/before/$(basename "$f") || echo "DIFF $(basename "$f")"; done
   ```

   Pass: `total 22`, and no `DIFF`.

The **compare step** (`<T>` is the ticket):

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-<T>-rescore.log \
  bash $EVID/compare.sh $EVID "$INSTALL" <T>
```

Pass: `total 22 same 22`. For a C++-only ticket the scorers do not change, so
the rescore is a guard against a stray Python edit; it must still pass.

## T1. Lane-following spans: overlay data, one resolver and a paint check

Status: `[x]` Commit `d6abcc6`. Red `0111-B8a-T1-red.log`, `0111-B8a-T1-red-paint.log`; green `0112-B8a-T1-green.log`, `0114-B8a-T1-green-paint2.log`; rescore `0114-B8a-T1-rescore.log` total 22 same 22. Deviations (accepted by the coordinator): (1) each lane zone carries the marker rule `{type: painted_lane}`, because the overlay refuses a zone with no rules (`snapshot.cpp`); (2) `uamc_course/test/test_course.cpp` zone count 11U to 14U, included in this commit; (3) the paint test skips nodes `lane_centre_offsets` cannot measure (curves, ports) and nodes inside a crosswalk polygon, and requires at least min(4, half the nodes) measurable nodes per zone, since the plan's `len(nodes) - 2` count failed on the curved zones (ring 6 of 12, north road 7 of 12 measured) and a crosswalk node measured spacing 0.081 m.

Kind: **new data, unread**. Nothing reads the spans until T5.

Files:
- `ros2_ws/src/uamc_course/test/data/practice_intermediate_section_overlay.yaml`
- `ros2_ws/src/uamc_course/include/uamc_course/lane_spans.hpp` (new)
- `ros2_ws/src/uamc_course/src/lane_spans.cpp` (new)
- `ros2_ws/src/uamc_course/CMakeLists.txt`
- `ros2_ws/src/uamc_course/test/test_course_route.cpp`
- `ros2_ws/src/uamc_sim/test/test_track_paint.py`
- `ros2_ws/src/uamc_course/README.md`

### Interface

```cpp
// uamc_course/lane_spans.hpp
#pragma once
#include <string>
#include <vector>
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"

namespace uamc_course
{
/// One run of the route on `lane_following` edges: painted lines on both sides, where the lane
/// camera may steer (B8). Route arc length, metres.
struct LaneSpan
{
  std::string zone_id;
  double begin_s_m = 0.0;
  double end_s_m = 0.0;
};

/// Every contiguous run of a `lane_following` zone's edges on the route, in route order. A route
/// that drives a zone twice gets two runs. Throws std::invalid_argument naming the zone when a
/// zone lists no edge, or when a run overlaps a `bypass_stretch` zone's run (the bypass owns it).
std::vector<LaneSpan> lane_spans(const CourseSnapshot & course, const ArcLengthPath & path);
}  // namespace uamc_course
```

Implementation: walk `path.spans()` in order. A span is "lane" when its edge
is in `course.zone_edges(zone.id)` of a `lane_following` zone. Merge
consecutive lane spans of the same zone whose `s_begin` is within 1e-6 of the
previous `s_end` into one run. Do the same for `bypass_stretch` zones, then
throw if any lane run and bypass run overlap by more than 1e-6.

### Tests first

Overlay: add after `z_bypass_bottom_road`:

```yaml
  # Painted lines on both sides (B8): the lane camera may steer here. Measured on the B7b
  # Intermediate nominal recording at 98 to 100 % valid lane observations; junctions, the ring,
  # the bypass stretch and the bays are left out.
  - id: z_lane_junction_south_approach
    kind: lane_following
    edges: [1288, 1287, 1286]
  - id: z_lane_ring_318_approach
    kind: lane_following
    edges: [1359, 1358, 1357, 1356, 1355, 1354, 1353, 1352, 1351, 1350, 1349]
  - id: z_lane_north_road
    kind: lane_following
    edges: [1345, 1344, 1343, 1342, 1341, 1340, 1339, 1338, 1337, 1336, 1335]
```

Do not change the overlay's `revision`.

`test_course_route.cpp` (add, with `#include "uamc_course/lane_spans.hpp"`,
`<filesystem>`, `<fstream>` and `<sstream>`; `data_path` is the file's own
helper, and the new code goes inside its anonymous namespace or after it as
the other tests are):

```cpp
namespace
{
uamc_course::CourseRoute intermediate_route()
{
  uamc_course::RouteSetup setup;
  setup.graph_file = data_path("Competition_track_graph.graphml");
  setup.overlay_file = data_path("practice_intermediate_section_overlay.yaml");
  setup.start_id = "start_route";
  setup.via = {"318", "333"};
  setup.to = "227";
  setup.reference.min_radius_m = 0.411;
  setup.reference.spacing_m = 0.05;
  return uamc_course::build_course_route(setup);
}
}  // namespace

TEST(LaneSpans, TheIntermediateRouteHasThreePaintedRunsOutsideJunctionsRingAndBays)
{
  const auto route = intermediate_route();
  const auto spans = uamc_course::lane_spans(*route.course, *route.path);
  ASSERT_EQ(spans.size(), 3U);
  EXPECT_EQ(spans[0].zone_id, "z_lane_junction_south_approach");
  EXPECT_NEAR(spans[0].begin_s_m, 0.00, 0.05);
  EXPECT_NEAR(spans[0].end_s_m, 1.13, 0.05);
  EXPECT_EQ(spans[1].zone_id, "z_lane_ring_318_approach");
  EXPECT_NEAR(spans[1].begin_s_m, 3.11, 0.05);
  EXPECT_NEAR(spans[1].end_s_m, 7.33, 0.05);
  EXPECT_EQ(spans[2].zone_id, "z_lane_north_road");
  EXPECT_NEAR(spans[2].begin_s_m, 12.70, 0.05);
  EXPECT_NEAR(spans[2].end_s_m, 16.83, 0.05);
}

TEST(LaneSpans, TheParkingRouteHasNone)
{
  uamc_course::RouteSetup setup;
  setup.graph_file = data_path("Competition_track_graph.graphml");
  setup.overlay_file = data_path("practice_intermediate_section_overlay.yaml");
  setup.start_id = "start_bays";
  setup.to = "226";
  setup.reference.min_radius_m = 0.411;
  setup.reference.spacing_m = 0.05;
  const auto route = uamc_course::build_course_route(setup);
  EXPECT_TRUE(uamc_course::lane_spans(*route.course, *route.path).empty());
}

TEST(LaneSpans, ALaneZoneOverlappingTheBypassStretchIsRefusedByName)
{
  // A copy of the overlay with one more lane zone on the bypass stretch's edges.
  const auto source = data_path("practice_intermediate_section_overlay.yaml");
  std::ifstream in(source);
  std::stringstream text;
  text << in.rdbuf();
  auto yaml = text.str();
  const std::string anchor = "  - id: z_lane_north_road\n";
  ASSERT_NE(yaml.find(anchor), std::string::npos);
  yaml.insert(yaml.find(anchor),
    "  - id: z_lane_bad\n    kind: lane_following\n    edges: [1270, 1269]\n");
  const auto path = std::filesystem::temp_directory_path() / "b8a_lane_overlap_overlay.yaml";
  std::ofstream(path) << yaml;
  uamc_course::RouteSetup setup;
  setup.graph_file = data_path("Competition_track_graph.graphml");
  setup.overlay_file = path.string();
  setup.start_id = "start_route";
  setup.via = {"318", "333"};
  setup.to = "227";
  setup.reference.min_radius_m = 0.411;
  setup.reference.spacing_m = 0.05;
  const auto route = uamc_course::build_course_route(setup);
  try {
    uamc_course::lane_spans(*route.course, *route.path);
    FAIL() << "an overlap with the bypass stretch was accepted";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("z_lane_bad"), std::string::npos) << error.what();
  }
}
```

If building the overlay
copy hits an overlay check unrelated to lanes, stop and report.

`test_track_paint.py` (add after `test_graph_lane_centres_lie_between_the_painted_lines`):

```python
def test_lane_following_zones_have_painted_lines_on_both_sides(snapshot, coverage):
    """Every node of a lane_following zone's edges that lies on a straight-through run has painted
    lines on both sides at the lane spacing, centred on the graph within the measured bound."""
    zones = [z for z in snapshot['zones'] if z['kind'] == 'lane_following']
    assert {z['id'] for z in zones} == {
        'z_lane_junction_south_approach', 'z_lane_ring_318_approach', 'z_lane_north_road'}
    edges = {e['id']: e for e in snapshot['edges']}
    rows = {node: (offset, spacing) for node, _, _, offset, spacing in lane_centre_offsets(snapshot, coverage)}
    for zone in zones:
        nodes = {n for edge in zone['edges'] for n in (edges[edge]['from'], edges[edge]['to'])}
        measured = [rows[n] for n in nodes if n in rows]
        # Most of a zone's nodes are on straight-through runs; the ends may be junction ports.
        assert len(measured) >= len(nodes) - 2, zone['id']
        for offset, spacing in measured:
            assert abs(offset) < 0.08, zone['id']
            assert spacing == pytest.approx(0.37, abs=0.03), zone['id']
```

Edge IDs are integers in both the zone and the edge list of the snapshot JSON.
If a zone has fewer measured nodes than the
assert asks, stop and report the zone and the missing nodes.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T1-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_course course_route_test 'LaneSpans.*'
```

The build fails (no `lane_spans.hpp`): that is red. The paint test fails on the
zone set until the overlay edit is in; run it after the build:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T1-red-paint.log \
  bash $EVID/sim-pytest.sh "$INSTALL" test_track_paint.py -k lane_following
```

### Edit

1. Add the three zones to the overlay (above).
2. Add `lane_spans.hpp` and `lane_spans.cpp`; add `src/lane_spans.cpp` to the
   `uamc_course` library in `CMakeLists.txt`.
3. `uamc_course/README.md`: one line under the overlay zones: "`lane_following`
   zones list edges painted on both sides, where the lane camera may steer
   (B8); `lane_spans(course, path)` resolves them to route runs."

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T1-green.log \
  bash $EVID/mission-test.sh "$WS" uamc_course course_route_test '*' uamc_course course_test '*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T1-green-paint.log \
  bash $EVID/sim-pytest.sh "$INSTALL" test_track_paint.py
```

Then the compare step with `T1`. Pass: all pass, and `total 22 same 22`.
The `uamc_sim` tests read the overlay from the install, so the incremental
build in `mission-test.sh` must run first.

Commit:

```
course: lane-following spans where the lane camera may steer (B8a T1)

Three lane_following zones on the Intermediate overlay mark the runs
painted on both sides, away from junctions, the ring, the bypass stretch
and the bays. lane_spans(course, path) resolves them to route runs and
refuses one that overlaps a bypass stretch. A paint check ties every zone
to the drawing. Nothing reads the spans yet (22 B1 rescores identical).

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T2. Authority requires the course reference on route tasks

Status: `[x]` Commit `446e548`. Red `0115-B8a-T2-red.log`; green `0120`-ish gate `*-B8a-T2-green.log` (only the known red `route_reference_config_test`); rescore `0120-B8a-T2-rescore.log` 22 same.

Kind: **neutral**. Today every route task declares only the course
reference, so "required and current" equals "any current".

Files:
- `ros2_ws/src/uamc_authority/src/authority_rules.hpp`
- `ros2_ws/src/uamc_authority/src/motion_authority.cpp`
- `ros2_ws/src/uamc_authority/src/motion_authority_checks.cpp`
- `ros2_ws/src/uamc_authority/test/test_authority_rules.cpp`

### Interface

Add to `ReferenceSources`:

```cpp
  // A source the run needs current on its own (the course reference of a route task), whatever
  // else is current. Must be declared first.
  void require(uamc::task::Source source) {required_.push_back(source);}
  // Every required source current, and at least one source current.
  bool usable(int64_t ros_now, double limit) const;
  // Why the run is not usable: the first required source that is not current, by its label;
  // otherwise `missing_reason()`.
  std::string blocking_reason(int64_t ros_now, double limit) const;
private:
  std::vector<uamc::task::Source> required_;
```

### Tests first

`test_authority_rules.cpp`:

```cpp
TEST(ReferenceGate, ARequiredSourceMustBeCurrentEvenWhenAnotherIs)
{
  ReferenceSources sources;
  sources.declare(Source::CourseReference, "Course reference");
  sources.declare(Source::LaneTracker, "Lane");
  sources.require(Source::CourseReference);
  const int64_t now = 1'000'000'000;
  sources.find(Source::LaneTracker)->sample.update(true, at(now - 100'000'000));
  EXPECT_TRUE(sources.any_current(now, 0.35));
  EXPECT_FALSE(sources.usable(now, 0.35));
  EXPECT_EQ(sources.blocking_reason(now, 0.35),
    "Course reference observation missing, invalid or stale");

  sources.find(Source::CourseReference)->sample.update(true, at(now - 50'000'000));
  EXPECT_TRUE(sources.usable(now, 0.35));
  // The lane may drop out: the course reference carries the run.
  sources.find(Source::LaneTracker)->sample.update(false, at(now - 10'000'000));
  EXPECT_TRUE(sources.usable(now, 0.35));
  // A stale course reference blocks, however fresh the lane.
  sources.find(Source::LaneTracker)->sample.update(true, at(now));
  EXPECT_FALSE(sources.usable(now + 400'000'000, 0.35));
}

TEST(ReferenceGate, WithNothingRequiredUsableIsAnyCurrent)
{
  ReferenceSources sources;
  sources.declare(Source::LaneTracker, "Lane");
  const int64_t now = 1'000'000'000;
  EXPECT_FALSE(sources.usable(now, 0.35));
  EXPECT_EQ(sources.blocking_reason(now, 0.35), sources.missing_reason());
  sources.find(Source::LaneTracker)->sample.update(true, at(now - 100'000'000));
  EXPECT_TRUE(sources.usable(now, 0.35));
}
```

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T2-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_authority test_authority_rules 'ReferenceGate.*'
```

Compile error: red.

### Edit

1. `authority_rules.hpp`: add `require`, `usable` and `blocking_reason` as
   above (inline, next to `any_current`).
2. `motion_authority.cpp`, in the `CourseReference` branch of the
   reference-source loop, after `references_.declare(source, "Course reference");`:
   `references_.require(source);`
3. `motion_authority_checks.cpp`, `blocker()`:

   ```cpp
   if (!references_.usable(ros_now, sensor_timeout_) && !route_bootstrap) {
     return references_.blocking_reason(ros_now, sensor_timeout_);
   }
   ```

4. `motion_authority.cpp`, `register_service`:

   ```cpp
   } else if (route_ && !references_.find(uamc::task::Source::CourseReference)->current(
       ros_now, sensor_timeout_)) {
     reply.reason = "Course reference is not localised";
   ```

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T2-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_authority --ctest-jobs 2
```

Then the compare step with `T2`. Pass: all pass apart from the known red and
known flakes, and `total 22 same 22`.

Commit:

```
authority: a route task needs its course reference current itself (B8a T2)

ReferenceSources can require a source. Authority requires the course
reference on every task that declares it, in the readiness blocker and at
Start, so a current lane can never hide a stale or unlocalised course
reference once route tasks also declare the lane. Neutral today: route
tasks declare only the course reference.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T3. One source choice, and its three route rules

Status: `[x]` Commit `59577a5`. Red `0121-B8a-T3-red.log`, `0121-B8a-T3-red-py.log`; green `0122-B8a-T3-green.log`, `*-B8a-T3-green-py.log` (231 passed); rescore `0126-B8a-T3-rescore.log` 22 same. Deviation: the test `ASpanShorterThanBothMarginsIsNeverUsed` uses a 0.64 m span, not 0.74 m: a 0.74 m span leaves a 0.04 m window after the 0.20 m and 0.50 m margins, so the plan's test could not pass.

Kind: **neutral**. Nothing calls the function yet. A route session records
three more route rules, which the mission does not yet declare.

Files:
- `ros2_ws/src/uamc_mission/include/uamc_mission/route_lane_source.hpp` (new)
- `ros2_ws/src/uamc_mission/src/route_lane_source.cpp` (new)
- `ros2_ws/src/uamc_mission/CMakeLists.txt`
- `ros2_ws/src/uamc_mission/test/test_route_lane_source.cpp` (new)
- `ros2_ws/src/uamc_bringup/config/route_rules.yaml`
- `ros2_ws/src/uamc_bringup/uamc_bringup/effective_session.py`
- `ros2_ws/src/uamc_bringup/test/test_effective_session.py`

### Interface

```cpp
// uamc_mission/route_lane_source.hpp
#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#include "uamc_course/lane_spans.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
// The route rules of the lane source (route_rules.yaml, no code default).
struct LaneSourceLimits
{
  double max_age_s{0.0};
  double entry_margin_m{0.0};
  double exit_margin_m{0.0};
};

// The newest lane observation, as the mission holds it. `stamp_ns` 0: none yet.
struct LaneFacts
{
  std::int64_t stamp_ns{0};
  bool valid{false};
};

// Which reference steers this tick, and why (recorded in the decision record).
struct SourceChoice
{
  uamc::task::Source source{uamc::task::Source::CourseReference};
  std::string reason;
};

// The one choice of a route task's steering source (B8, AR7): the lane camera inside a lane span
// (margins kept) with a valid lane no older than `max_age_s`; otherwise the course reference,
// with the reason.
SourceChoice choose_route_source(
  const std::vector<uamc_course::LaneSpan> & spans, const LaneSourceLimits & limits,
  std::optional<double> route_s_m, const LaneFacts & lane, std::int64_t now_ns);
}  // namespace uamc
```

Check order (first match wins): no route position; outside every span or
inside a margin; no lane (`stamp_ns == 0`); invalid; too old
(`now_ns - stamp_ns > max_age_s * 1e9`); otherwise the lane. A stamp in the
future counts as current. The reasons are the Decision table's strings,
exactly.

### Tests first

`test_route_lane_source.cpp` (new; add `route_lane_source_test` to
`CMakeLists.txt`, linked to `practice_driving`, and add
`src/route_lane_source.cpp` to `practice_driving`):

```cpp
#include <gtest/gtest.h>

#include "uamc_mission/route_lane_source.hpp"

namespace
{
using uamc::LaneFacts;
using uamc::LaneSourceLimits;
using uamc::choose_route_source;
using uamc::task::Source;

constexpr std::int64_t kNow = 10'000'000'000;
const std::vector<uamc_course::LaneSpan> kSpans{{"z_a", 0.0, 1.13}, {"z_b", 3.11, 7.33}};
const LaneSourceLimits kLimits{0.25, 0.20, 0.50};
const LaneFacts kFresh{kNow - 20'000'000, true};

TEST(RouteLaneSource, InsideASpanWithAFreshValidLaneTheLaneSteers)
{
  const auto choice = choose_route_source(kSpans, kLimits, 4.0, kFresh, kNow);
  EXPECT_EQ(choice.source, Source::LaneTracker);
  EXPECT_EQ(choice.reason, "Painted lane: steering by the lane camera");
}

TEST(RouteLaneSource, TheMarginsKeepTheLaneAwayFromBothEndsOfASpan)
{
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 3.30, kFresh, kNow).source, Source::CourseReference);
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 3.32, kFresh, kNow).source, Source::LaneTracker);
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 6.82, kFresh, kNow).source, Source::LaneTracker);
  const auto late = choose_route_source(kSpans, kLimits, 6.84, kFresh, kNow);
  EXPECT_EQ(late.source, Source::CourseReference);
  EXPECT_EQ(late.reason, "Outside the painted lane: steering by the course reference");
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 2.0, kFresh, kNow).source, Source::CourseReference);
}

TEST(RouteLaneSource, AMissingInvalidOrStaleLaneFallsBackWithItsReason)
{
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 4.0, LaneFacts{}, kNow).reason,
    "Lane observation missing: steering by the course reference");
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 4.0, LaneFacts{kNow, false}, kNow).reason,
    "Lane observation invalid: steering by the course reference");
  const auto stale = choose_route_source(kSpans, kLimits, 4.0, LaneFacts{kNow - 260'000'000, true}, kNow);
  EXPECT_EQ(stale.source, Source::CourseReference);
  EXPECT_EQ(stale.reason, "Lane observation stale: steering by the course reference");
  EXPECT_EQ(choose_route_source(kSpans, kLimits, 4.0, LaneFacts{kNow - 240'000'000, true}, kNow).source,
    Source::LaneTracker);
}

TEST(RouteLaneSource, WithoutARoutePositionOrSpansTheCourseReferenceSteers)
{
  EXPECT_EQ(choose_route_source(kSpans, kLimits, std::nullopt, kFresh, kNow).reason,
    "Route position unavailable: steering by the course reference");
  EXPECT_EQ(choose_route_source({}, kLimits, 4.0, kFresh, kNow).source, Source::CourseReference);
}

TEST(RouteLaneSource, ASpanShorterThanBothMarginsIsNeverUsed)
{
  const std::vector<uamc_course::LaneSpan> short_span{{"z_east", 20.31, 21.05}};
  for (double s = 20.31; s <= 21.05; s += 0.01) {
    EXPECT_EQ(choose_route_source(short_span, kLimits, s, kFresh, kNow).source,
      Source::CourseReference) << s;
  }
}
}  // namespace
```

`test_effective_session.py`: in the test that loads `route_rules.yaml`, add
the assertion that the three new keys validate, and one new test:

```python
def test_the_lane_source_route_rules_are_positive_numbers():
    rules = yaml.safe_load((CONFIG / 'route_rules.yaml').read_text())
    assert rules['route_lane_max_age_s'] == 0.25
    assert rules['route_lane_entry_margin_m'] == 0.20
    assert rules['route_lane_exit_margin_m'] == 0.50
    for name in ('route_lane_max_age_s', 'route_lane_entry_margin_m', 'route_lane_exit_margin_m'):
        broken = dict(rules, **{name: 0.0})
        with pytest.raises(ValueError, match=name):
            validate_route_rules(broken)
```

Use the file's own name for the config directory if it is not `CONFIG`.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T3-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission route_lane_source_test '*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T3-red-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_effective_session.py
```

### Edit

1. Add the header and source as above.
2. `route_rules.yaml`, at the end:

   ```yaml
   # The lane source on route tasks (B8, sim, provisional). The lane camera steers inside a
   # lane_following span, this far after its start and before its end, while its newest valid
   # observation is no older than the age (below sensor_timeout_s by more than a control period).
   route_lane_max_age_s: 0.25
   route_lane_entry_margin_m: 0.20
   route_lane_exit_margin_m: 0.50
   ```

3. `effective_session.py`: add the three names to `_ROUTE_RULE_DOUBLES`.

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T3-green.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission route_lane_source_test '*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T3-green-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_effective_session.py test_course_task_setup.py test_route_events.py
```

Then the compare step with `T3`. Pass: all pass, and `total 22 same 22`.
`test_course_task_setup.py` compares the recorded `route_rules` with the
installed file, so it follows the new keys; an existing row of
`course_task_setup.json` must not change (stop and report if one does).

Commit:

```
mission: one choice of a route task's steering source (B8a T3)

choose_route_source picks the lane camera inside a lane span, margins
kept, while the newest lane is valid and no older than the route rule;
otherwise the course reference, with the reason. Three route rules
(route_lane_max_age_s 0.25, entry 0.20 m, exit 0.50 m) join
route_rules.yaml. Not called yet (22 B1 rescores identical).

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T4. Signal, roundabout and Intermediate declare the lane

Status: `[x]` Commit `5fe385e`. Red `0127-B8a-T4-red.log`; green `0134-B8a-T4-green2.log` (task and terminal-continuity tests) after the gate `*-B8a-T4-green.log` (first gate: known red plus the new authority test); rescore `0135-B8a-T4-rescore.log` 22 same. Deviation: the authority test, once the lane is gone, switches the request to `course_reference` (as the mission does when the lane is stale) and asserts the run stays armed and moves. Keeping a lane request with a fresh stamp that is not in the lane history is refused by authority ("Assessment cannot be associated with current request, scan and lane") and disarms, so the plan's "a lane request moves nothing" step is not tested. Test renamed `TheLaneIsUsedWhileCurrentAndTheCourseReferenceCarriesTheRunWithout`.

Kind: **neutral for driving**. Authority and the stopping assessment accept
lane requests on these tasks, but the mission still names the course
reference.

Files:
- `ros2_ws/src/uamc_task/src/task_definition.cpp`
- `ros2_ws/src/uamc_task/test/test_task_definition.cpp`
- `ros2_ws/src/uamc_task/README.md`
- `ros2_ws/src/uamc_authority/test/test_terminal_continuity.cpp`

### Tests first

`test_task_definition.cpp`: in the roundabout and Intermediate tests, change
the `reference_sources` expectation to

```cpp
  EXPECT_EQ(task->reference_sources,
    (std::vector<Source>{Source::CourseReference, Source::LaneTracker}));
```

and add the same line to `JunctionTaskIsSimulationOnlyAndNamesItsRouteStart`.
Keep the parking expectation `{CourseReference}` and every `state_sources`
expectation `{CourseReference}`.

`test_terminal_continuity.cpp`:
1. Add a member `bool publish_lane_ = true;`, and in `refresh()` publish the
   `Lane` message only when `publish_lane_` is true.
2. Add, after the `ParkingAuthority` tests:

```cpp
// B8a: a route task that declares the lane. A lane request is used while the lane is current; with
// the lane gone the course reference keeps the run armed and a lane request moves nothing.
class LaneSignalAuthority : public ParkingAuthority
{
protected:
  bool signal_task() const override {return true;}
  bool parking_task() const override {return false;}
};

TEST_F(LaneSignalAuthority, ALaneRequestIsUsedOnlyWhileTheLaneIsCurrent)
{
  start_run();
  request_source_ = "lane_tracker";
  authorized_log_.clear();
  drive_for(150ms, 0.05);
  EXPECT_TRUE(std::any_of(authorized_log_.begin(), authorized_log_.end(),
    [](const Authorized & drive) {return drive.command.drive.speed > 0.0;}));

  publish_lane_ = false;
  drive_for(250ms, 0.0);  // longer than the fixture's 0.15 s sensor timeout
  authorized_log_.clear();
  drive_for(150ms, 0.0);
  EXPECT_TRUE(status_.armed) << status_.reason;
  EXPECT_FALSE(std::any_of(authorized_log_.begin(), authorized_log_.end(),
    [](const Authorized & drive) {return drive.command.drive.speed > 0.0;}));

  request_source_ = "course_reference";
  authorized_log_.clear();
  drive_for(150ms, 0.05);
  EXPECT_TRUE(std::any_of(authorized_log_.begin(), authorized_log_.end(),
    [](const Authorized & drive) {return drive.command.drive.speed > 0.0;}));
}
```

If `start_run`, `drive_for` or `request_source_` are not reachable from the
subclass, move them to `protected`. If the status field is not `armed`, use
the one the other tests read. If the first block authorizes no motion with
the lane named, stop and report the authority status reason.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T4-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_task task_definition_test '*' \
  uamc_authority test_terminal_continuity 'LaneSignalAuthority.*'
```

(Use the gtest target names from each package's `CMakeLists.txt` if they
differ.) The definition tests fail; the authority test fails because a
`lane_tracker` request is not a declared source.

### Edit

1. `task_definition.cpp`: for `signal_junction`, `roundabout` and
   `intermediate`, set
   `reference_sources = {Source::CourseReference, Source::LaneTracker}`.
2. `uamc_task/README.md`: the `reference_sources` row reads "The `Source`s a
   `DriveRequestV2.source` may name for this task: `LaneTracker` for
   Qualification and Basic; `CourseReference` and `LaneTracker` for the signal,
   roundabout and Intermediate tasks (B8); `CourseReference` for parking.
   Authority requires the course reference itself on a route task."

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T4-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_task --ctest-jobs 2
```

Then the compare step with `T4`. Pass: all pass apart from the known red and
known flakes, and `total 22 same 22`.

Commit:

```
task: the signal, roundabout and Intermediate tasks declare the lane (B8a T4)

Their reference sources become the course reference and the lane; the
task state still names the course reference, and parking stays course
only. Authority accepts a lane request on these tasks only while the
lane is current, and the course reference keeps the run when it is not.
The mission still names the course reference, so driving is unchanged.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T5. The mission steers by the lane inside a span and records the handoff

Status: `[x]` Commit `3a6342b`. Red `0135-B8a-T5-red.log`; green gate `*-B8a-T5-green.log` and `0141-B8a-T5-green2.log`; rescore `0142-B8a-T5-rescore.log` 22 same. Deviation: `test_practice_mission_run.cpp` (not in the file list) declares the three new required route-rule parameters (max age 0.10 s there, since its sensor timeout is 0.15 s); the first gate failed two `SignalMissionRun` tests on the missing parameter.

Kind: **behaviour** on `signal_junction`, `roundabout` and `intermediate`.
Inside a span, with a fresh lane, the lane camera steers. Everywhere else it
is today's course reference.

Files:
- `ros2_ws/src/uamc_mission/src/practice_mission.cpp`
- `ros2_ws/src/uamc_mission/src/task_state_publisher.hpp`
- `ros2_ws/src/uamc_mission/src/task_state_publisher.cpp`
- `ros2_ws/src/uamc_mission/test/test_task_state_publisher.cpp`
- `ros2_ws/src/uamc_mission/README.md`

### Interface

`TaskStatePublisher::publish` gains a defaulted last argument:

```cpp
  // `reference_reason`: why this source steers (a route task with lane spans, B8); appended to the
  // decision record's reason in parentheses. Empty: the record's reason is the state's, as before.
  void publish(const rclcpp::Time & time, State state, const ArbiterResult & arbiter,
    uamc::task::Source reference_source, const std::string & reference_reason = "");
```

### Tests first

`test_task_state_publisher.cpp` (add, in the style of the file's one test):

```cpp
TEST(TaskStatePublisher, TheSourceReasonFollowsTheStateReasonInTheRecordOnly)
{
  // B8: a route task with lane spans records why its source steers; the task state is unchanged.
  Ros ros;
  auto node = std::make_shared<rclcpp::Node>("task_state_publisher_source_test");
  const CourseContext course;
  TaskStatePublisher publisher(*node, "intermediate", course);
  std::vector<uamc_interfaces::msg::TaskState> states;
  std::vector<uamc_interfaces::msg::DecisionRecord> records;
  auto state_sub = node->create_subscription<uamc_interfaces::msg::TaskState>(
    "/mission/task_state", 10, [&](const uamc_interfaces::msg::TaskState & m) {states.push_back(m);});
  auto record_sub = node->create_subscription<uamc_interfaces::msg::DecisionRecord>(
    "/mission/decision_record", 10,
    [&](const uamc_interfaces::msg::DecisionRecord & m) {records.push_back(m);});
  publisher.start();
  const ArbiterResult arbiter = arbitrate({}, 0.0, 0.0);
  TaskStatePublisher::State state;
  state.handler = "route_finish";
  state.reason = "Following the route";
  publisher.publish(rclcpp::Time(30'000'000LL), state, arbiter, uamc::task::Source::CourseReference,
    "Lane observation stale: steering by the course reference");
  publisher.publish(rclcpp::Time(60'000'000LL), state, arbiter, uamc::task::Source::LaneTracker);
  for (int spin = 0; spin < 300 && (records.size() < 2 || states.size() < 2); ++spin) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(records.size(), 2U);
  ASSERT_EQ(states.size(), 2U);
  EXPECT_EQ(records[0].reference_source, "course_reference");
  EXPECT_EQ(records[0].reason,
    "Following the route (Lane observation stale: steering by the course reference)");
  EXPECT_EQ(states[0].reason, "Following the route");
  EXPECT_EQ(records[1].reference_source, "lane_tracker");
  EXPECT_EQ(records[1].reason, "Following the route");
}
```

Add `#include "uamc_interfaces/msg/decision_record.hpp"` if the header does
not already bring it in.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T5-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission task_state_publisher_test '*'
```

### Edit

1. `task_state_publisher.cpp`: pass
   `reference_reason.empty() ? state.reason : state.reason + " (" + reference_reason + ")"`
   as the record reason (the `state.reason` published on `/mission/task_state`
   is unchanged).
2. `practice_mission.cpp`, constructor, inside `if (route_rules)` (next to
   `route_margin_m`):

   ```cpp
   lane_limits_.max_age_s = declare_parameter<double>("route_lane_max_age_s");
   lane_limits_.entry_margin_m = declare_parameter<double>("route_lane_entry_margin_m");
   lane_limits_.exit_margin_m = declare_parameter<double>("route_lane_exit_margin_m");
   if (!(lane_limits_.max_age_s > 0.0 && lane_limits_.max_age_s < timeout_)) {
     throw std::invalid_argument("route_lane_max_age_s must be above 0 and below sensor_timeout_s");
   }
   ```

   and, after `bypass_stretches_` is built:

   ```cpp
   // B8: the lane camera steers inside the route's lane spans, for a task that declares it.
   if (task_->has_reference_source(uamc::task::Source::LaneTracker)) {
     lane_spans_ = uamc_course::lane_spans(*route_->course, *route_->path);
   }
   ```

   Members: `std::vector<uamc_course::LaneSpan> lane_spans_;`,
   `LaneSourceLimits lane_limits_;`,
   `uamc::task::Source route_source_{uamc::task::Source::CourseReference};`,
   `std::string route_source_reason_;`.
3. `drive_route`, replace the `else if (cursor && cursor->localised()) { ... }`
   course-reference block with:

   ```cpp
   } else if (cursor && cursor->localised()) {
     route_source_ = uamc::task::Source::CourseReference;
     route_source_reason_.clear();
     if (!lane_spans_.empty()) {
       const LaneFacts lane{lane_.value ? stamp_ns(lane_.stamp) : 0,
         lane_.value && (*lane_.value)->valid};
       auto choice = choose_route_source(lane_spans_, lane_limits_, cursor->route_s_m, lane, now_ns);
       if (choice.source == uamc::task::Source::LaneTracker) {
         const auto tracked = track_lane(**lane_.value, stamp_ns(lane_.stamp), now_ns);
         if (tracked.steering) {
           steering = tracked.steering->steering_rad;
         } else {
           choice = {uamc::task::Source::CourseReference, "Lane not tracked (" +
             std::string(tracked.failure ? tracked.failure->reason : "no steering") +
             "): steering by the course reference"};
         }
       }
       route_source_ = choice.source;
       route_source_reason_ = choice.reason;
     }
     if (route_source_ == uamc::task::Source::CourseReference) {
       // today's course-reference tracking, unchanged (lookupTransform, adapt_course, track_path)
     }
   }
   ```

   When the cursor is not localised, or the parking maneuver steers, set
   `route_source_ = CourseReference` and, when `lane_spans_` is not empty,
   `route_source_reason_ = "Route position unavailable: steering by the
   course reference"` (maneuver: leave the reason empty). Keep the existing
   `track_reason` handling: a lane that was chosen and tracked leaves
   `track_reason` unused.
4. `drive_route`, task state: after `task.sources[0]` is set,

   ```cpp
   if (route_source_ == uamc::task::Source::LaneTracker) {
     task.sources.resize(2);
     task.sources[1].name = uamc::task::to_string(uamc::task::Source::LaneTracker);
     task.sources[1].source.stamp = lane_.stamp;
   }
   task_states_->publish(time, std::move(task), tick.arbiter, route_source_, route_source_reason_);
   ```

5. `publish_request`:

   ```cpp
   const auto source = route_ ? route_source_ : kLaneSource;
   request.source = uamc::task::to_string(source);
   ...
   request.lane_source.stamp = source == uamc::task::Source::CourseReference ?
     route_progress_.stamp : lane_.stamp;
   ```

   (`kLaneSource` is `LaneTracker`; Qualification and Basic are unchanged.)
6. `uamc_mission/README.md`, route tasks: one paragraph. "Steering source
   (B8): a task that declares the lane steers by the lane camera inside the
   route's `lane_following` spans (route rules `route_lane_entry_margin_m`,
   `route_lane_exit_margin_m`) while its newest valid lane is no older than
   `route_lane_max_age_s`, and by the course reference elsewhere. The choice
   and its reason are in each decision record; `/drive/request.source` names
   it."

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T5-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
```

Then the compare step with `T5`. Pass: all pass apart from the known red and
known flakes, and `total 22 same 22`. `test_practice_mission_run` and
`mission_authority_contract_test` run the mission node; a failure there that
names the lane or the new parameters is real, not a flake: stop and report.

Commit:

```
mission: route tasks steer by the lane camera on painted spans (B8a T5)

A task that declares the lane steers by it inside the route's lane spans
while its newest valid lane is fresh, and by the course reference in
junctions, the ring, the bypass stretch and the bays. A stale, missing or
untracked lane falls back to the course reference with its reason. The
request names the source that steers; each decision record carries the
source and the reason. No speed change; Qualification, Basic and parking
unchanged.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T6. A sim case where the lane observation drops out on a span

Status: `[x]` Commit `7f599e9`. Red `0142-B8a-T6-red-sim.log`, `0142-B8a-T6-red-py.log`; green `0146-B8a-T6-green-sim.log`, `0149`/`*-B8a-T6-green-py2.log` (92 passed; the first run needed an incremental build to install the new case); rescore `0152-B8a-T6-rescore.log` 22 same.

Kind: **new data** (a new sim case; the scorer is unchanged).

Files:
- `ros2_ws/src/uamc_sim/uamc_sim/intermediate_scenarios.py`
- `ros2_ws/src/uamc_sim/test/test_intermediate_scenarios.py`
- `ros2_ws/src/uamc_bringup/test/intermediate_smoke.py`
- `ros2_ws/src/uamc_bringup/test/data/course_task_setup.json`
- `scripts/test-sim.sh`
- `ros2_ws/src/uamc_sim/README.md`

### Tests first

`test_intermediate_scenarios.py`:

```python
def test_the_lane_dropout_case_is_the_nominal_scene(snapshot):
    manifest = load_manifest('intermediate')
    assert 'lane_dropout' in intermediate_scenarios.CASES
    assert (intermediate_scenarios.manifest_for_case(manifest, snapshot, 'lane_dropout')
            == intermediate_scenarios.manifest_for_case(manifest, snapshot, 'nominal'))
    parameters = {'seed': 1}
    assert (intermediate_scenarios.observer_for_case(parameters, manifest, snapshot, 'lane_dropout')
            == intermediate_scenarios.observer_for_case(parameters, manifest, snapshot, 'nominal'))
```

Use the file's own fixtures and helpers (`load_manifest`, `snapshot`) and the
observer parameters its other tests pass.

`course_task_setup.json`: add the row `intermediate/lane_dropout`, a copy of
`intermediate/nominal` with `"cases": {"intermediate_case": "lane_dropout"}`.
`test_course_task_setup.py` then checks it against the launch.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T6-red-sim.log \
  bash $EVID/sim-pytest.sh "$INSTALL" test_intermediate_scenarios.py
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T6-red-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_course_task_setup.py
```

### Edit

1. `intermediate_scenarios.py`: `CASES` gains `'lane_dropout'`; the module
   docstring gains "- `lane_dropout`: as nominal; the probe freezes the lane
   camera's node for 3 s on the road to the ring, so the course reference
   steers with its reason, and the lane steers again after (B8)." Neither
   function needs another change (they treat any other case as nominal).
   Check that, and stop and report if one does not.
2. `intermediate_smoke.py`:
   - `CASES` gains `'lane_dropout'`.
   - `IntermediateProbe.__init__` subscribes to `/mission/decision_record`
     (`DecisionRecord`, depth 50) and appends `(sim seconds, reference_source,
     reason)` to `self.records`.
   - In `trial`, after Start, for `lane_dropout`:

     ```python
     if case == 'lane_dropout':
         # B8: freeze the lane camera's node on the road to the ring, then resume it.
         log = destination / 'launch.log'
         probe.await_condition(lambda: probe.progress.route_s_m >= 4.5, 120, 'route position 4.5 m')
         before = [r for r in probe.records if r[1] == 'lane_tracker']
         pid = child_pid(log, 'lane_perception')
         os.kill(pid, signal.SIGSTOP)
         stopped = probe.now_s()
         try:
             probe.wait_sim(3.0)
         finally:
             os.kill(pid, signal.SIGCONT)
         resumed = probe.now_s()
         probe.await_condition(
             lambda: any(r[0] > resumed and r[1] == 'lane_tracker' for r in probe.records),
             60, 'lane steering after the resume')
         during = [r for r in probe.records if stopped < r[0] < resumed]
         trace.update(lane_dropout_s=[stopped, resumed],
                      lane_before=bool(before),
                      fallback_reason=next((r[2] for r in during if r[1] == 'course_reference'), ''))
         if not before:
             raise RuntimeError('No lane steering before the dropout')
         if 'Lane observation stale' not in trace['fallback_reason']:
             raise RuntimeError(f"No stale-lane fallback during the dropout: {trace['fallback_reason']!r}")
     ```

     Import `os`, `signal`, `child_pid` (from `practice_smoke`) and
     `DecisionRecord`. The run then continues to its normal result
     (outcome 1). The car may still be on the span when the lane resumes
     (3 s at about 0.12 m/s is 0.36 m; the span's usable part ends at
     6.83 m); if not, the lane steers again on the north road.
3. `scripts/test-sim.sh`: add `lane_dropout` to the intermediate known cases
   (line with `known=' nominal crosswalk red_green bypass_blocked '`), to the
   intermediate case list, and to the help text: "lane_dropout: the lane
   camera's node frozen for 3 s on the road to the ring; the course reference
   steers with its reason (B8)".
4. `uamc_sim/README.md`: the same case in the Intermediate cases list.

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T6-green-sim.log \
  bash $EVID/sim-pytest.sh "$INSTALL" test_intermediate_scenarios.py
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-T6-green-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_course_task_setup.py test_route_events.py
bash -n scripts/test-sim.sh && python3 -m py_compile ros2_ws/src/uamc_bringup/test/intermediate_smoke.py
```

Run an incremental build first if the `uamc_sim` test does not see the new
case (it reads the installed module). Then the compare step with `T6`.
Pass: all pass, and `total 22 same 22`.

Commit:

```
sim: an Intermediate case where the lane observation drops out (B8a T6)

lane_dropout is the nominal run with the lane camera's node frozen for
3 s on the road to the ring. The probe passes only if the lane steered
before, the course reference steered during the gap with "Lane
observation stale", and the lane steered again after. The scorer judges
it as nominal (22 B1 rescores identical).

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T7. Interface and decisions

Status: `[x]` Commit `95b4eab`. `git diff --check` clean.

Kind: **docs**.

Files:
- `docs/design/interface-control.md`
- `ros2_ws/src/uamc_authority/README.md`

Edit:
1. `interface-control.md`, IF-REFERENCE: route tasks that declare the lane
   steer by it inside `lane_following` spans and by the course reference
   elsewhere; `DriveRequestV2.source` names the source that steers and
   `lane_source.stamp` is that source's stamp; authority requires the course
   reference itself on a route task (a current lane never stands in for it).
2. Decision record (T4) section: `reference_source` is the source that
   steered this tick; on a route task with lane spans the record's `reason`
   is the task-state reason followed by the source reason in parentheses.
3. `uamc_authority/README.md`: one line on the required course reference.

Check: `git diff --check`. Commit:

```
docs: the lane source on route tasks in the interface (B8a T7)

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## Limits (record, do not fix)

- **Short lane runs on the signal and roundabout routes.** The signal route
  uses the lane only from 0.20 to 0.63 m (span A with its margins). The
  roundabout route starts at `start_ring_318`, about 0.4 m before span B ends,
  so it may never use the lane. Their sims mostly check that nothing
  regressed; `intermediate` is the real check.
- **Lane and course lines differ on curves.** The crude lateral metric (graph
  edge, not the fillet) showed up to 0.10 to 0.16 m on edges 1351, 1352, 1339
  and 1341. A handoff on or near a curve may step the steering. B8b's matcher
  correction (S-8) narrows the gap at the handoff; nothing here smooths it.
- **One tracker, two references.** `tracker_` tracks the lane path and the
  course path in turn. Pure pursuit keeps no state between calls; the RPP
  host does keep a plan. A switch between the two is a new path to it. The
  coordinator's `--tracker rpp` run checks this.
- **The east road (1281, 1280)** is painted but left without a span.
- **Replay** keeps the 75 s limit, too short for a full Intermediate run.
- **The decision-record reason** now carries the source reason for these
  three tasks. Nothing parses it; the operator panel shows it.

## After merge (coordinator)

On one incremental install `$I` of the merged `increment-3`, one at a time,
on domain 50:

1. **Rescore** the 22 B1 recordings (a copy of `$EVID/rescore.sh` with `src`
   on the merged checkout) against `$EVID/before`. Pass: 22 same.
2. **Sim cases:**

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-sim-signal.log \
     ./scripts/test-sim.sh signal --cases green,red_green --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-sim-roundabout.log \
     ./scripts/test-sim.sh roundabout --cases empty,wait,exit1 --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-sim-intermediate.log \
     ./scripts/test-sim.sh intermediate --cases nominal,lane_dropout --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-sim-intermediate-rpp.log \
     ./scripts/test-sim.sh intermediate --cases nominal --tracker rpp --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-sim-qual.log \
     ./scripts/test-sim.sh qual --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8a-sim-basic.log \
     ./scripts/test-sim.sh basic --install-base "$I" --domain 50
   ```

   | Case | Exercises | Expected verdict |
   | --- | --- | --- |
   | `signal green`, `red_green` | T5 on span A (0.20 to 0.63 m), the handoff before the crosswalk | Pass, as B7b. |
   | `roundabout empty`, `wait`, `exit1` | T4 and T5 with almost no lane run; T2 at Start | Pass, as B7b. |
   | `intermediate nominal` | T5 on spans A, B and C; six handoffs | Pass, as B7b. The decision records show `lane_tracker` on the spans and `course_reference` elsewhere. |
   | `intermediate lane_dropout` | T5's stale fallback and T2 with a lane gone mid-run | New: pass, with the trace's `fallback_reason` containing "Lane observation stale", outcome 1. |
   | `intermediate nominal --tracker rpp` | One tracker serving two references | Pass. A hold with "Cannot track course" at a handoff is a finding: report it with the log, do not tune. |
   | `qual`, `basic` | No change for lane tasks | Pass, unchanged. |

   Expected verdict changes: only the new `lane_dropout` case. A case that
   fails: run it alone once, then report.
3. **Handoff record.** From the `intermediate nominal` bag, list the
   decision records' `reference_source` changes with their `route_s`
   (`/mission/task_state.route_s_m` at the same stamp). Expect three lane
   runs, inside the three spans less their margins. Record the list in the
   post-T12 plan's B8 entry.
4. If `intermediate nominal` leaves the lane (the truth lateral error grows
   past 0.10 m on a span), compare the lane path with the course path at that
   `s`, then report. The fallback is to revert T4.

## Close

The implementer ticks each ticket and records here:
- its commit ID;
- its red and green log names;
- its rescore result.

Then it reports to the coordinator. The coordinator runs the after-merge
checks, appends the B8a record to the post-T12 plan, and starts
[B8b](2026-12-14-b8b-route-estimate-and-latches.md).
