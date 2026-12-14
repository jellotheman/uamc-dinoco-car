# B9a crosswalks stop first, zones to the kerb, Basic on the shared zone reader plan

2026-12-14. Task plan for item **(a)** of step **B9** (group **G7**, rules) of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md),
planned at `fcbef62` on `increment-3` (B8a merged). Item (b) is
[B9b](2026-12-14-b9b-speed-zones.md), item (c) is
[B9c](2026-12-14-b9c-authority-bay-finish.md). Each is its own reviewable unit
with its own revert.

**Sequencing.** [B8b](2026-12-14-b8b-route-estimate-and-latches.md) is
implemented and merged into `increment-3` **before** this plan starts. B8b
edits the same functions as T4 here: `YieldHandler::propose` (T1: the `held_`
entry latch; T5: `route_camera_line` in place of `std::nullopt`) and
`practice_mission.cpp` inside `if (route_rules)` (T5: `route_camera_stop_lines`).
Start from the merged `increment-3` with B8b, not from `fcbef62`. Where a code
excerpt below shows pre-B8b lines, keep B8b's lines and apply only the change
described. Suggested worktree `/home/sreer/projects/uamc-b9a`, branch
`b9a-crosswalk-rule` (the coordinator decides).

Sources:
- the post-T12 plan's B9 row (a), Q-1 ("stop at every crosswalk, then go on a
  fresh clear view"), the second answer set ("crosswalk zones are widened to
  cover a pedestrian waiting at the kerb") and the B4 record ("(c) stopped and
  moved to B9 (a)");
- review [D-5 and §7.3 item 5](../reviews/2026-12-13-increment-03-task-architecture.md);
- [scenario trace](../reviews/2026-12-13-scenario-trace.md) Scenario 1, S-10,
  S-11 and §5.3 ("widening the zones to the kerb needs coverage 1 from a
  camera that cannot see it whole ... decide this with S-10");
- [decisions log](../../wiki/2026-12-10-increment-03-decisions.md#implementation-log),
  2026-12-13 entries (Q-1 reading);
- REQ-BASIC-02 in [system requirements](../../design/system-requirements.md#basic-heat).

This work is sim only: nothing here is car evidence. Gazebo is not run here.
The coordinator runs the sim cases named under [After merge](#after-merge-coordinator).

**For the implementer.** Every choice is settled here. Do the tickets in
order and copy the names, values, code and commands as written. Where the plan
says "stop and report", do exactly that: do not work around it.

## What already exists (do not rebuild)

- **The full stop.** `YieldHandler` has `full_stop` (route stop lines use it):
  it holds at the hold point until the hold engine's hold is in force, and the
  engine releases after its measured standstill dwell. The crosswalk binding
  passes `full_stop = false` (`practice_mission.cpp`, the `kinds::Crosswalk`
  branch of the factory in `admit`).
- **The release window.** A crosswalk's `YieldHandler` keeps `released_`: set
  by a whole (coverage 1), fresh, clear view taken up to
  `crosswalk_release_window_m` (1.5 m) before the hold point; cleared by a
  fresh occupied view; expired after the evidence timeout plus the time to
  drive the window and the stop distance at cruise (about 13 s).
- **The B5 pedestrian.** `uamc_sim.pedestrian_scenarios.manifest_with_pedestrian`
  places a doll-sized box with collision on a crosswalk's lane centre; the
  world writer draws `manifest['pedestrians']`. No case uses it yet.
- **The shared zone reader.** `zone_observation` (`signal_observations.hpp`).
  Basic still uses its own `find_zone` and casts `occupancy` to `Coverage`
  (`basic_course.cpp`, `observe_zones`).
- **Route rules.** `uamc_bringup/config/route_rules.yaml` is the one source
  of route mission numbers; the launch validates it (`validate_route_rules`),
  passes it to `practice_mission` with no code default and records it in
  `session.json`; scorers read it through `scorer_core.route_rules`, with
  `LEGACY_ROUTE_RULES` for older recordings (B3b).

## Problem

- **S-11, Q-1.** Route crosswalks go without stopping on a fresh clear view.
  The Brief scores a stop at the crossing.
- **The strict reading deadlocks the Intermediate route.** Q-1's reading in
  the decisions log is "goes on a fresh clear view stamped after the stop".
  Measured on the B8a `intermediate nominal` recording
  (`B8a/sim-intermediate/intermediate/nominal/20261214T020156Z-a6cba367`,
  logs `~/.local/state/uamc/runs/0210-B9-plan-crosswalk-view.log`,
  `0211-B9-plan-crosswalk-obs.log`, `0211-B9-plan-crosswalk-window2.log`, with
  the truth observer's own view model and the session's `area_range_m` 2.5):
  at `cw_east_road`'s hold pose the car comes out of the north-junction turn
  about 34 degrees off the crosswalk's heading and 0.10 m off the route, and
  sees its zone at coverage **0.40**. The only whole views are from route
  `s` 17.65 to 18.50 (while the car stands at `sl_junction_north`), which is
  inside the release window (it starts at `s` 18.28). A clear view stamped
  after the stop never comes, so the car would wait there for ever.
  `cw_junction_south` is seen whole from its hold pose.
- **S-10.** The crosswalk zones cover the painted crossing only (0.35 m, kerb
  line to kerb line: each crosswalk crosses one 0.37 m lane, measured from
  `Track.svg`, log `0204-B9-plan-crosswalk-width.log`). A pedestrian waiting
  at the kerb is outside, so the zone reads clear.
- **B4 (c).** Basic does not read zones through `zone_observation`. For
  Basic's only producer (the LiDAR region check: confidence 1, coverage 0
  exactly when Unknown, `stopping_assessment.cpp:214-217`) the two readers
  agree; they differ for a partly covered, zero-confidence or duplicated zone,
  where `zone_observation` says Unknown.

## Decision

**T1, Basic on the shared reader.** One helper beside `zone_observation`:

```cpp
// Basic's reading of one zone (B9, D-5): nothing when the region check did not report it (Basic
// then leaves its evidence as it is), otherwise the shared reader's coverage. Basic keeps its own
// stamp (the observation's, also for Unknown), which its task-state join reads.
inline std::optional<uamc_assessment::Coverage> basic_zone_coverage(
  const uamc_interfaces::msg::ZoneObservation & zones, const std::string & zone_id);
```

Basic's adapter keeps its presence gate and its stamp, and takes the coverage
from it. Expected effect in sim: none (the LiDAR producer gives the same
result). Basic becomes stricter only for malformed rows.

**T2, zones to the kerb (S-10).** Each crosswalk zone keeps its along-travel
extent (near edge to far edge) and widens to **0.30 m** either side of the
lane centre: the 0.175 m half lane plus a **0.125 m** kerb strip, enough for a
doll centred 0.26 m from the lane centre. Visibility, from the same
recording and the planned path poses (log `*-B9-plan-crosswalk-path.log`):

| Crosswalk | Whole at the hold pose? | Whole in the release window? |
| --- | --- | --- |
| `cw_junction_south` | Yes, 0.30 m and 0.175 m alike (truth and path poses) | Yes |
| `cw_east_road` | Path pose: yes. Truth pose: no (0.40), same as today | Yes, `s` 17.75 to 18.50 (today 17.65 to 18.50) |

So widening loses no view the release depends on. New polygons (corners in
the same order as today):

| Zone | Polygon |
| --- | --- |
| `z_cw_junction_south` | `[[15.6, 2.54], [15.6, 2.89], [15.0, 2.89], [15.0, 2.54]]` |
| `z_cw_east_road` | `[[16.78, 2.76], [16.78, 2.41], [17.38, 2.41], [17.38, 2.76]]` |
| `z_cw_bottom_road` | `[[8.6, 1.2], [8.25, 1.2], [8.25, 0.6], [8.6, 0.6]]` |

**T3 and T4, stop first (S-11, Q-1).** A new route rule
`crosswalk_full_stop: true` in `route_rules.yaml` (recorded in `session.json`;
`LEGACY_ROUTE_RULES` says `false`, so older recordings score as before). The
mission builds every route crosswalk's `YieldHandler` with
`full_stop = crosswalk_full_stop`. The release after the stop, for a handler
**with a release window** (crosswalks), is the window's release: a whole,
fresh, clear view taken in the window or during the stop, with no occupied
view since, and not expired. A handler **without a window** (stop lines) is
unchanged: a fresh clear view stamped after the stop began. This is the safe
default that does not deadlock; the strict reading is a user decision (see
[Decisions needed](#decisions-needed)). Basic's rule is unchanged (it already
stops and needs a clear view after the stop; its one crosswalk is straight and
seen whole).

The scorer (T3) judges a full-stop crosswalk like a stop line: a measured
standstill of at least the dwell with the footprint short of the near edge and
not far from it, before the car crosses. `no_standstill_before_entry` is no
longer checked when the rule is on.

**T5, a waiting pedestrian (S-10 with B5).** A new sim case
`intermediate kerb_pedestrian`: the B5 doll stands on the own-side pavement
beside `cw_junction_south` (0.26 m left of the lane centre, mid-crossing), and
the truth observer reports the widened zone occupied until
`crosswalk_clear_s` (45 s), as the `crosswalk` case does. The car stops at the
crosswalk, holds while the zone is occupied, goes after it clears and passes
the doll without touching it. The body stays after 45 s (the observer's timed
occupancy stands for "they waited, then walked off"; the doll is static).

## Decisions needed

| Item | Default built here | Needs |
| --- | --- | --- |
| Q-1 release after the stop | Go on the window's release (whole clear view in the window or during the stop, none occupied since). | The user: the strict "clear view stamped after the stop" deadlocks `cw_east_road` (coverage 0.40 at the truth hold pose). Choosing it needs a change of geometry or coverage semantics first. |
| Kerb strip width | 0.125 m each side (zone half-width 0.30 m). | The officials' answer (16 December) on whether a pedestrian waiting beside a crossing must be yielded to. |
| Car producer for crosswalk zones | None (sim truth observer only). | B11 (S-4): its adapter must define coverage on the observable part of a widened zone. |

## Amendment 1 (coordinator, 2026-12-14, before implementation)

The user accepted the defaults and asked for small margins not to fail
scores or tests. The strict "clear view stamped after the stop" reading
stays ruled out (it deadlocks `cw_east_road`); the window's release stays.
Two relaxations:

- **Red-first is loosened for the verdict tests only (T3):** a new scorer
  test may land green on the first run if the pre-change code already
  satisfies the fixture chosen; the ticket still needs at least one
  test that fails before the edit (choose a fixture that distinguishes,
  or add a wrong-stop-position case).
- **Near-miss stops:** `front_short_of_crosswalk_at_stop` keeps `>= 0.0`
  (that is the rule the officials score), but the coordinator records a
  measured near-miss (front a hair past the line) instead of treating a
  small negative as a bug; `hold_clearance_limit_m` defaults are unchanged.
  For the mission (T4), a crosswalk stop that lands within 0.03 m past the
  hold point in a sim is a record-and-report, not a stop-and-report.

Nothing else changes; every other rule in this plan stands.

## Rules

- **Kind per ticket:**

  | Ticket | Kind | Identity or expected change |
  | --- | --- | --- |
  | T1 Basic on `zone_observation` | Behaviour for malformed rows only | Rescore 22 same; Basic sims unchanged. |
  | T2 zones to the kerb | Data (Intermediate route) | Rescore 22 same (each recording scores against its own recorded scene). |
  | T3 crosswalk full-stop verdict | Neutral for old recordings | Rescore 22 same (`crosswalk_full_stop` absent means false). |
  | T4 crosswalks stop first | Behaviour (`intermediate` only: the only task that yields to crosswalks) | Rescore 22 same. |
  | T5 `kerb_pedestrian` case | New sim case | Rescore 22 same; one new `course_task_setup.json` row. |
  | T6 docs | Docs | None. |

- **Stop and report** on any of these:
  - any rescore `DIFF`;
  - any change to Qualification code or behaviour, or to Basic beyond T1's
    coverage line (`basic_handlers.*`, `basic_policy.*`, `score_basic`,
    `basic_events.py` must not change);
  - any speed change;
  - a change to `practice_events.py`, `score_practice`, any `.msg`, or the
    stop-line path of `YieldHandler` (`release_window_m == 0`);
  - a change to an existing row of `uamc_bringup/test/data/course_task_setup.json`;
  - T2's visibility test failing at the hold pose of `cw_junction_south`;
  - any step below that says so.
- **One commit per ticket**, T1 to T6 in order, with exactly the files
  listed. Fallback: `git revert <commit>`. The item's fallback is reverting
  T6 to T1 in that order. The cheaper behaviour fallback is reverting T4 alone
  (crosswalks go without stopping again; the scorer follows the recorded
  rule). T1 and T2 each revert alone.
- **Red first.** Write the ticket's tests, run them, see the new ones fail. A
  missing header, function or key error counts as red.
- **Runs.**
  - Every run goes through `./scripts/run-logged.sh` into
    `~/.local/state/uamc/runs/HHMM-B9a-<what>.log`.
  - Foreground, one at a time, no watcher or polling loops. Never run Gazebo.
  - Builds use `UAMC_BUILD_JOBS=2`, gates `--ctest-jobs 2`. Only one build on
    the machine at a time: ask the coordinator before building if another
    worker may be building.
- **Known red:** `route_reference_config_test` (radius 0.592 m against 0.411 m).
- **Known flakes** (record, do not chase; run a failing test alone once before
  calling it real): `ekf_synthetic_test` under load; `test_terminal_continuity`
  and `mission_authority_contract_test` in the parallel pass.
- Skills: `tdd`, `codebase-design`; `diagnosing-bugs` if a node test misbehaves.
- Context7: nothing here uses a new library API. Use it (`/ros2/rclcpp`) only
  if a parameter call does not compile as written.
- `EVID=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B9a`.

## T0. Install, helper scripts and the identity baseline (no commit)

Status: `[x]` — build `0716-B9a-T0-build.log`; baseline `0720-B9a-rescore-before.log`, 22 identical to B8a.

1. Check the base and build the worktree's incremental install:

   ```bash
   cd /home/sreer/projects/uamc-b9a
   git log --oneline -3   # must be the merged increment-3 with B8b
   UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T0-build.log \
     ./scripts/test-ros.sh --incremental --build-only
   ```

   Set `WS` to the path on the log's `Incremental output:` line, `INSTALL=$WS/install`.

2. Copy the B8a helper scripts and point them at this worktree:

   ```bash
   mkdir -p $EVID
   B8A=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B8a
   for f in rescore.sh compare.sh mission-test.sh scorer-pytest.sh sim-pytest.sh; do
     sed 's#uamc-b8#uamc-b9a#g' $B8A/$f > $EVID/$f; done
   grep -n 'uamc-b' $EVID/*.sh   # every path must name uamc-b9a
   ```

   (`rescore.sh INSTALL OUT`, `compare.sh EVID INSTALL T`,
   `mission-test.sh WS PKG TEST FILTER...`, `scorer-pytest.sh INSTALL FILE...`,
   `sim-pytest.sh INSTALL FILE...`, as described in the B8a plan's T0.)

3. Score the baseline:

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-rescore-before.log \
     bash $EVID/rescore.sh "$INSTALL" $EVID/before
   for f in $B8A/before/*.json; do cmp "$f" $EVID/before/$(basename "$f") || echo "DIFF $(basename "$f")"; done
   ```

   Pass: `total 22`, no `DIFF` (B8b changes no scorer).

The **compare step** (`<T>` is the ticket):

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-<T>-rescore.log \
  bash $EVID/compare.sh $EVID "$INSTALL" <T>
```

Pass: `total 22 same 22`.

## T1. Basic reads zones through the shared reader (B4 item c)

Status: `[x]` — commit `d9d2022`; red `0721-B9a-T1-red.log`, green `0722-B9a-T1-green.log` (known route-reference failure only); rescore `0728-B9a-T1-rescore.log`, 22 same.

Kind: **behaviour for malformed rows only**; none expected in sim.

Files:
- `ros2_ws/src/uamc_mission/include/uamc_mission/signal_observations.hpp`
- `ros2_ws/src/uamc_mission/src/basic_course.cpp`
- `ros2_ws/src/uamc_mission/test/test_signal_observations.cpp`

### Tests first

`test_signal_observations.cpp` (build rows as the file's other zone tests do;
`Coverage` is `uamc_assessment::Coverage`):

```cpp
TEST(BasicZoneCoverage, AnAbsentZoneLeavesBasicsEvidenceAlone)
{
  EXPECT_FALSE(basic_zone_coverage(zones_with({}), "z_cw"));
}

TEST(BasicZoneCoverage, TheRegionChecksRowsReadAsTheyAlwaysDid)
{
  // The LiDAR region check: confidence 1, coverage 1 when it decides, 0 when Unknown.
  EXPECT_EQ(basic_zone_coverage(zones_with({row("z_cw", ZoneState::CLEAR, 1.0F, 1.0F)}), "z_cw"),
    Coverage::Clear);
  EXPECT_EQ(basic_zone_coverage(zones_with({row("z_cw", ZoneState::OCCUPIED, 1.0F, 1.0F)}), "z_cw"),
    Coverage::Occupied);
  EXPECT_EQ(basic_zone_coverage(zones_with({row("z_cw", ZoneState::UNKNOWN, 1.0F, 0.0F)}), "z_cw"),
    Coverage::Unknown);
}

TEST(BasicZoneCoverage, APartlySeenZeroConfidenceOrDuplicatedZoneIsUnknown)
{
  EXPECT_EQ(basic_zone_coverage(zones_with({row("z_cw", ZoneState::CLEAR, 1.0F, 0.5F)}), "z_cw"),
    Coverage::Unknown);
  EXPECT_EQ(basic_zone_coverage(zones_with({row("z_cw", ZoneState::CLEAR, 0.0F, 1.0F)}), "z_cw"),
    Coverage::Unknown);
  EXPECT_EQ(basic_zone_coverage(zones_with({row("z_cw", ZoneState::CLEAR, 1.0F, 1.0F),
    row("z_cw", ZoneState::CLEAR, 1.0F, 1.0F)}), "z_cw"), Coverage::Unknown);
}
```

`row(id, occupancy, confidence, coverage)` and `zones_with(rows)` are small
helpers: add them in the test file if it has none (a valid `meta`, frame
`base_link`, a non-zero stamp).

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T1-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission signal_observations_test 'BasicZoneCoverage.*'
```

(Use the real test target name from `uamc_mission/CMakeLists.txt` if it differs.)

### Edit

1. `signal_observations.hpp`: `basic_zone_coverage` as declared under
   [Decision](#decision): return `std::nullopt` when no row has `zone_id`,
   else `zone_observation(zones, zone_id).coverage`.
2. `basic_course.cpp`, `observe_zones`: keep `find_zone` as the presence gate
   and keep both stamp lines; replace only the two casts:

   ```cpp
   evidence.intersection = *basic_zone_coverage(observed, intersection_zone_);
   ...
   evidence.crosswalk = *basic_zone_coverage(observed, crosswalk_zone_);
   ```

   (Inside the existing `if (... && intersection)` and `if (... && crosswalk)`,
   so the optional is always set there.) The stamp stays
   `stamp_ns(zones_.stamp)` for every coverage, Unknown included: Basic's
   task-state join reads it (`near_crosswalk`, `near_intersection`).

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T1-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
```

Then the compare step with `T1`. Pass: all pass apart from the known red and
flakes (`basic_handlers_test`, `basic_mission_bypass_test` and the Basic
policy tests unchanged), and `total 22 same 22`.

Commit:

```
mission: Basic reads zone coverage through the shared reader (B9a T1, D-5)

basic_zone_coverage gives Basic the route tasks' zone_observation
reading: a partly seen, zero-confidence or duplicated zone is Unknown.
Basic keeps its presence gate and its stamp. For the LiDAR region check,
Basic's only producer, the result is unchanged.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T2. Crosswalk zones widened to the kerb, and seen whole where the car decides

Status: `[x]` — commit `08bc271`; red `0730-B9a-T2-red.log`, `0730-B9a-T2-red-py.log`; green `0737-B9a-T2-green-retry.log` (known route-reference failure only), `0743-B9a-T2-green-py.log`; rescore `0743-B9a-T2-rescore.log`, 22 same. The initial green `0731-B9a-T2-green.log` found east 1.9 m back at 0.8 coverage (whole before widening); coordinator approved dropping that assertion, while the 1.6–1.8 m and hold views remain whole.

Kind: **data** (the Intermediate route's crosswalk zones).

Files:
- `ros2_ws/src/uamc_course/test/data/practice_intermediate_section_overlay.yaml`
- `ros2_ws/src/uamc_sim/test/test_track_paint.py`
- `ros2_ws/src/uamc_sim/test/test_truth_observer.cpp`

### Tests first

1. `test_track_paint.py`, `test_crosswalk_zones_are_derived_from_their_crosswalks`:
   the expected half-width becomes `course_world.CLEAR_LANE_M / 2 + KERB_STRIP_M`,
   with a module constant

   ```python
   # B9 (S-10): a crosswalk zone reaches this far past each kerb line, so a pedestrian waiting at
   # the kerb is in it (provisional: the officials are asked on 16 December).
   KERB_STRIP_M = 0.125
   ```

   and the docstring says "the crossing kerb to kerb plus a kerb strip either
   side".

2. `test_truth_observer.cpp`, a new test beside `Route.*` (reuse
   `real_course()`, `manifest()` and the world-index helper the
   `LandmarksOnTheRouteGetAlongRoutePositionsInOrder` test builds; the
   camera from the sim profile as `Camera.ReadsTheProfileLikeTheSimModel` does;
   `quiet()` config with `area_range_m = 2.5`, the session value):

   ```cpp
   TEST(Route, TheCrosswalkZonesAreSeenWholeWhereTheCarDecides)
   {
     // B9 (S-10, Q-1): the widened zones stay whole in view where the car takes its release. The
     // hold pose: rear axle 0.67 m before the near edge (route margin 0.15, stop target 0.22,
     // front 0.30). cw_junction_south: at the hold pose and 0.1 m either side of it.
     // cw_east_road (out of a turn): at the hold pose and 1.6 to 1.9 m before it, in the window.
     ...
     const auto coverage_at = [&](const std::string & zone, double axle_s) {
         const auto p = path->at(axle_s);
         for (const auto & z : observer.observe({p.x, p.y, p.yaw}).zones) {
           if (z.id == zone) {return z.coverage;}
         }
         return 0.0;
       };
     const double junction = near_s("cw_junction_south") - 0.67;
     for (const double ds : {-0.1, 0.0, 0.1}) {
       EXPECT_DOUBLE_EQ(coverage_at("z_cw_junction_south", junction + ds), 1.0) << ds;
     }
     const double east = near_s("cw_east_road") - 0.67;
     EXPECT_DOUBLE_EQ(coverage_at("z_cw_east_road", east), 1.0);
     for (const double back : {1.6, 1.7, 1.8, 1.9}) {
       EXPECT_DOUBLE_EQ(coverage_at("z_cw_east_road", east - back), 1.0) << back;
     }
   }
   ```

   `near_s(id)` is the crosswalk's first `path->s_of_edge_offset(edge,
   offset_m)`. Adapt field names (`z.id`, `z.coverage`) to the observer's
   `Observations` type.

   Also add, in the same test, that the B5/T5 doll point lies in the widened
   zone: the point 0.175 m along and 0.26 m left of `cw_junction_south`'s
   landmark pose (`x 15.04, y 2.715`) is inside `z_cw_junction_south`'s
   polygon (a point-in-polygon check against the overlay zone).

Red (the paint test fails on today's 0.175 m zones; the C++ test fails for the
doll point, which is outside today's zone):

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T2-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_sim test_truth_observer 'Route.TheCrosswalkZones*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T2-red-py.log \
  bash $EVID/sim-pytest.sh "$INSTALL" test_track_paint.py -k crosswalk_zones
```

(Use the real gtest target and binary path from `uamc_sim/CMakeLists.txt`.)

### Edit

The three polygons in the table under [Decision](#decision). Rewrite the
overlay comment above them: "the crossing kerb to kerb (the lane, 0.35 m)
plus a 0.125 m kerb strip either side, where a pedestrian waits (B9, S-10;
provisional until the officials answer). The camera sees `z_cw_junction_south`
whole from its hold point; `z_cw_east_road` only in its release window, out of
the turn (uamc_sim `test_truth_observer` `Route.TheCrosswalkZonesAreSeenWhole...`)."
Rebuild `uamc_course` (the overlay is installed) before the green run.

If the C++ test fails for `cw_east_road` only at the path hold pose while the
window poses pass, record the measured coverage and drop that one line (the
truth hold pose does not see it whole today either; the release does not
depend on it). If it fails anywhere for `cw_junction_south`, or for every
window pose of `cw_east_road`: stop and report.

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T2-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_course --ctest-jobs 2
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T2-green-py.log \
  bash $EVID/sim-pytest.sh "$INSTALL" test_track_paint.py test_pedestrian_scenarios.py
```

Then the compare step with `T2`. Pass: all pass apart from the known red and
flakes, `total 22 same 22`.

Commit:

```
course: crosswalk zones reach the kerb (B9a T2, S-10)

Each crosswalk zone keeps the crossing's length and now spans 0.30 m
either side of the lane centre: the 0.35 m lane plus a 0.125 m strip
past each kerb line, where a pedestrian waits. A truth observer test
shows the zones stay whole in view where the car takes its release.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T3. The crosswalk verdict follows the recorded full-stop rule

Status: `[x]` — commit `cd66e21`; red `0744-B9a-T3-red.log`; initial green `0800-B9a-T3-green.log` failed an outdated exact legacy-rules assertion, fixed; green `0808-B9a-T3-green-retry.log`; rescore `0808-B9a-T3-rescore.log`, 22 same.

Kind: **neutral for old recordings** (the rule is absent, so false).

Files:
- `ros2_ws/src/uamc_bringup/uamc_bringup/scorer_core.py`
- `ros2_ws/src/uamc_bringup/uamc_bringup/route_events.py`
- `ros2_ws/src/uamc_bringup/uamc_bringup/crosswalk_events.py`
- `ros2_ws/src/uamc_bringup/scripts/score_intermediate`
- `ros2_ws/src/uamc_bringup/test/test_crosswalk_events.py`
- `ros2_ws/src/uamc_bringup/test/test_scorer_core.py`

### Tests first

`test_crosswalk_events.py` (use the file's synthetic-recording helpers, at
the real 50 Hz truth rate):

- `test_a_full_stop_crosswalk_needs_a_stop_short_of_the_near_edge`: settings
  with `route_rules: {'crosswalk_full_stop': True}`; truth that stands still
  for 0.6 s with the front 0.35 m short of the near edge, then crosses: the
  event has `stood_still_before_entry`, `front_short_of_crosswalk_at_stop`
  and `stopped_at_crosswalk` true, a `stop_duration_s` metric, and no
  `no_standstill_before_entry` check.
- `test_a_full_stop_crosswalk_crossed_without_stopping_fails`: the same rule,
  truth that never stops: `stood_still_before_entry` false.
- `test_without_the_rule_the_crosswalk_is_judged_as_before`: no `route_rules`
  in the settings: the check set equals today's (`no_standstill_before_entry`
  present, no stop checks).

`test_scorer_core.py`: `LEGACY_ROUTE_RULES['crosswalk_full_stop'] is False`,
and `standstill_runs` and `front_margin` are importable from `scorer_core`
(and still from `route_events`).

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T3-red.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_crosswalk_events.py test_scorer_core.py
```

### Edit

1. `scorer_core.py`: add `'crosswalk_full_stop': False` to
   `LEGACY_ROUTE_RULES` (comment: "B9: crosswalks stop first; older
   recordings did not"). Move `standstill_runs` and `front_margin` here from
   `route_events.py`, unchanged (crosswalk_events cannot import route_events:
   route_events imports it). `route_events` imports both back from
   `scorer_core`, so `route_events.standstill_runs` still works.
2. `crosswalk_events.py`:

   ```python
   def full_stop_checks(event, recording, ledger, line, crossed):
       """Q-1 (B9): the car stood still for the dwell with its whole footprint short of the
       crosswalk's near edge, and not far from it, before it crossed (judged like a stop line's
       stop, from `stop_from_s`: an earlier hold that stood at the same place counts)."""
       event_id = event['id']
       truth = truth_samples(recording, event.get('stop_from_s', event['start_s']), crossed)
       dwell = recording.settings['limits']['standstill_dwell_s']
       stands = [(truth[first][0], truth[last][0],
                  [front_margin(recording, truth[i], line) for i in range(first, last + 1)])
                 for first, last in standstill_runs(truth, event['standstill_speed_mps'])
                 if truth[last][0] - truth[first][0] + 1e-9 >= dwell]
       ledger.check(event_id, 'stood_still_before_entry', bool(stands))
       if not stands:
           return
       begin, end, margins = stands[-1]
       ledger.metric(event_id, 'stop_duration_s', end - begin)
       ledger.metric(event_id, 'stop_front_clearance_m', min(margins))
       ledger.check(event_id, 'front_short_of_crosswalk_at_stop', min(margins) >= 0.0)
       limit = event.get('hold_clearance_limit_m', signal_events.hold_clearance_limit(recording.settings))
       ledger.check(event_id, 'stopped_at_crosswalk', max(margins) <= limit)
   ```

   In `route_crosswalk`, after the existing `hold_start_s` block, the tail
   becomes:

   ```python
   if route_rules(recording.settings)['crosswalk_full_stop']:
       if crossed is not None:
           full_stop_checks(event, recording, ledger, line, crossed)
   elif 'hold_start_s' not in event and crossed is not None:
       ledger.check(event_id, 'no_standstill_before_entry', roundabout_events.moving_until(
           truth, event['start_s'], crossed, event['standstill_speed_mps']))
   ```

   (keep the `hold_start_s` checks where they are). Update the module
   docstring: "With the recorded rule `crosswalk_full_stop` (B9, Q-1) every
   crossing is judged as a stop first; older recordings as before."
3. `score_intermediate`: in the crosswalk loop, set
   `event['stop_from_s'] = event.get('start_s', begin)` immediately before
   the `if case == 'crosswalk' ...` line (so the red light's hold short of the
   junction crosswalk counts as its stop in `red_green`).

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T3-green.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_crosswalk_events.py test_scorer_core.py \
  test_route_events.py test_signal_events.py
```

Then the compare step with `T3`. Pass: all pass, `total 22 same 22`.

Commit:

```
scorers: a crosswalk is judged as a stop first under the recorded rule (B9a T3, Q-1)

With the session's crosswalk_full_stop rule the route crosswalk verdict
asks for a measured standstill of at least the dwell, short of the near
edge and not far from it, before entry, in place of "no standstill".
Older recordings have no rule and are judged as before.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T4. Route crosswalks stop first, then go on the release (S-11, Q-1)

Status: `[x]` — commit `4d502a0`; red `0809-B9a-T4-red.log`, `0810-B9a-T4-red-py.log`; green `0810-B9a-T4-green.log` (known route-reference failure only after flaky EKF and authority tests passed serial retry), `0816-B9a-T4-green-py.log`; rescore `0820-B9a-T4-rescore.log`, 22 same.

Kind: **behaviour** on `intermediate` (the only route task that yields to
crosswalks). **B8b touches `yield_handler.cpp` and `practice_mission.cpp`:
rebase onto the merged `increment-3` first and keep B8b's `held_` latch and
`route_camera_line` call.**

Files:
- `ros2_ws/src/uamc_mission/include/uamc_mission/yield_handler.hpp`
- `ros2_ws/src/uamc_mission/src/yield_handler.cpp`
- `ros2_ws/src/uamc_mission/include/uamc_mission/crosswalk_route.hpp`
- `ros2_ws/src/uamc_mission/src/practice_mission.cpp`
- `ros2_ws/src/uamc_mission/test/test_yield_handler.cpp`
- `ros2_ws/src/uamc_mission/test/test_practice_mission_run.cpp`
- `ros2_ws/src/uamc_bringup/config/route_rules.yaml`
- `ros2_ws/src/uamc_bringup/uamc_bringup/effective_session.py`
- `ros2_ws/src/uamc_bringup/test/test_effective_session.py`
- `ros2_ws/src/uamc_mission/README.md`

### Tests first

`test_yield_handler.cpp` (the line 1.0 m along, stop distance 0.52, front
0.30, route margin 0.15, so `at(0.35)` is at the hold point; a release window
of 1.5 m):

```cpp
namespace
{
YieldHandler stopping_crosswalk()
{
  return YieldHandler(kCrosswalkYield, {uamc_course::StopRule::Yield, 1.0}, "z_cw", 0.52, 0.16,
    0.30, 350'000'000, 1.5, true);
}
}  // namespace

TEST(YieldHandler, AStoppingCrosswalkStopsAtAClearCrossingThenGoes)
{
  // Q-1: clear all along, it still holds at the hold point until the hold engine's hold is in force.
  auto handler = stopping_crosswalk();
  EXPECT_EQ(handler.propose(at(0.35), zone(Coverage::Clear)).hold, HoldDirective::Wait);
  auto held = at(0.35, kNow + 50'000'000);
  held.hold_started_ns = kNow + 20'000'000;
  EXPECT_EQ(handler.propose(held, zone(Coverage::Clear, kNow + 50'000'000)).hold,
    HoldDirective::ReleaseWhenStopped);
  // The engine released after its dwell: travel, then entry.
  EXPECT_EQ(handler.propose(at(0.36, kNow + 600'000'000), zone(Coverage::Clear, kNow + 600'000'000)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(0.71, kNow + 900'000'000), zone(Coverage::Unknown, kNow + 900'000'000)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(handler.done());
}

TEST(YieldHandler, AStoppingCrosswalkGoesOnAWholeClearViewFromItsWindow)
{
  // cw_east_road: seen whole only in the window; at the stop it is seen in part (Unknown).
  auto handler = stopping_crosswalk();
  EXPECT_NE(handler.propose(at(-0.5), zone(Coverage::Clear)).hold, HoldDirective::Wait);
  const auto t = kNow + 5'000'000'000;
  EXPECT_EQ(handler.propose(at(0.35, t), zone(Coverage::Unknown, t)).hold, HoldDirective::Wait);
  auto held = at(0.35, t + 100'000'000);
  held.hold_started_ns = t + 50'000'000;
  EXPECT_EQ(handler.propose(held, zone(Coverage::Unknown, t + 100'000'000)).hold,
    HoldDirective::ReleaseWhenStopped);
}

TEST(YieldHandler, AStoppingCrosswalkSeenOccupiedDuringItsStopWaitsForAClearView)
{
  auto handler = stopping_crosswalk();
  EXPECT_NE(handler.propose(at(-0.5), zone(Coverage::Clear)).hold, HoldDirective::Wait);
  auto held = at(0.35, kNow + 1'000'000'000);
  held.hold_started_ns = kNow + 900'000'000;
  EXPECT_EQ(handler.propose(held, zone(Coverage::Occupied, kNow + 1'000'000'000)).hold,
    HoldDirective::Wait);
  held.now_ns = kNow + 2'000'000'000;
  EXPECT_EQ(handler.propose(held, zone(Coverage::Unknown, kNow + 2'000'000'000)).hold,
    HoldDirective::Wait);
  held.now_ns = kNow + 3'000'000'000;
  EXPECT_EQ(handler.propose(held, zone(Coverage::Clear, kNow + 3'000'000'000)).hold,
    HoldDirective::ReleaseWhenStopped);
}
```

Every existing `YieldHandler` test (stop lines, the roundabout, crosswalks
without a stop, B8b's) must keep passing unchanged. If the `at()` and
`zone()` helpers take other arguments, adapt the calls, not the intent.

`test_effective_session.py`: `validate_route_rules` accepts the shipped
file, refuses a missing `crosswalk_full_stop` and refuses a non-bool value
(`1`, `"true"`).

`test_practice_mission_run.cpp`: wherever a route task's parameters list
`crosswalk_release_window_m`, add `crosswalk_full_stop` (true). One new case:
a route task launched without `crosswalk_full_stop` fails to construct (as
the file's existing missing-route-rule case does, if there is one; otherwise
`EXPECT_THROW` around the node).

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T4-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission yield_handler_test 'YieldHandler.AStoppingCrosswalk*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T4-red-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_effective_session.py -k route_rules
```

Expected red: `AStoppingCrosswalkGoesOnAWholeClearViewFromItsWindow` waits
for ever today (the full stop needs a clear view stamped after the hold); the
others may already pass, which is fine (they pin the rule).

### Edit

1. `yield_handler.cpp`, the full-stop block: the clear view that ends the stop
   depends on the window:

   ```cpp
   // Q-1 (B9): with a release window (a crosswalk) the stop ends on the window's release: a whole
   // clear view taken in the window or during the stop, none occupied since. Without one (a stop
   // line) it needs a fresh clear view taken during the stop.
   const bool clear_for_stop = stop_hold_ns_ && (release_window_m_ > 0.0 ? released_ :
     fresh && zone.coverage == uamc_assessment::Coverage::Clear && zone.stamp_ns >= *stop_hold_ns_);
   stopping = !stopped_ && !clear_for_stop;
   ```

   Nothing else in `propose` changes.
2. `yield_handler.hpp`: the class comment's `full_stop` paragraph adds: "A
   crosswalk with `full_stop` (Q-1, B9) ends its stop on the window's release
   instead: a whole clear view taken in the window or during the stop, with
   none occupied since (`cw_east_road` is seen whole only in its window)."
3. `crosswalk_route.hpp`, the `kCrosswalkYield` comment: "Route crosswalks
   stop first when the session's `crosswalk_full_stop` rule is on (Q-1, B9)."
4. `practice_mission.cpp`: inside `if (route_rules)`, beside
   `crosswalk_release_window_m_`:

   ```cpp
   // Q-1 (B9): every route crosswalk is a stop first. From the session's route rules, no default.
   crosswalk_full_stop_ = declare_parameter<bool>("crosswalk_full_stop");
   ```

   member `bool crosswalk_full_stop_{false};`, and in the factory's
   `kinds::Crosswalk` branch pass `crosswalk_full_stop_` in place of `false`.
5. `route_rules.yaml`:

   ```yaml
   # Q-1 (B9): every route crosswalk is a stop first; the car then goes on the release window's
   # whole clear view (taken in the window or during the stop, none occupied since).
   crosswalk_full_stop: true
   ```

6. `effective_session.py`: `_ROUTE_RULE_BOOLS = {'crosswalk_full_stop'}`;
   `validate_route_rules` checks the key set against
   `_ROUTE_RULE_DOUBLES | _ROUTE_RULE_BOOLS` and requires
   `type(rules[name]) is bool` for each bool (error text
   `route_rules.yaml.crosswalk_full_stop: must be true or false`).
7. `uamc_mission/README.md`, route tasks: "Crosswalks stop first (Q-1, B9):
   a full stop at the hold point, then the car goes on the release window's
   whole clear view (taken in the window or during the stop, none occupied
   since). Route rule `crosswalk_full_stop`."

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T4-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T4-green-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_effective_session.py test_course_task_setup.py
```

Then the compare step with `T4`. Pass: all pass apart from the known red and
flakes, `total 22 same 22`. If `test_course_task_setup.py` fails because a
recorded row lists the route rules, stop and report (no existing row may
change).

Commit:

```
mission: route crosswalks stop first, then go on the release (B9a T4, Q-1, S-11)

A new route rule, crosswalk_full_stop (true), builds every route
crosswalk's yield handler with the full stop. With a release window the
stop ends on the window's release: a whole clear view taken in the
window or during the stop, with none occupied since, because
cw_east_road is seen whole only in its window. Stop lines keep a clear
view taken during the stop. Basic is unchanged.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T5. A pedestrian waiting at the kerb (sim case `kerb_pedestrian`)

Status: `[x]` — commit `ef4e916`; red `0821-B9a-T5-red.log`; initial Python green `0822-B9a-T5-green-py.log` used the pre-build installed manifest and failed; green `0822-B9a-T5-green.log` (known route-reference failure only), `0828-B9a-T5-green-py-retry.log`; rescore `0828-B9a-T5-rescore.log`, 22 same.

Kind: **new sim case**.

Files:
- `ros2_ws/src/uamc_sim/uamc_sim/pedestrian_scenarios.py`
- `ros2_ws/src/uamc_sim/uamc_sim/intermediate_scenarios.py`
- `ros2_ws/src/uamc_sim/test/test_pedestrian_scenarios.py`
- `ros2_ws/src/uamc_sim/test/test_intermediate_scenarios.py`
- `ros2_ws/src/uamc_sim/config/course_intermediate.json`
- `ros2_ws/src/uamc_bringup/test/intermediate_smoke.py`
- `ros2_ws/src/uamc_bringup/scripts/score_intermediate`
- `ros2_ws/src/uamc_bringup/test/data/course_task_setup.json`
- `scripts/test-sim.sh`
- `ros2_ws/src/uamc_sim/README.md`

### Tests first

`test_pedestrian_scenarios.py`:

- `test_a_pedestrian_can_stand_beside_the_lane_centre`:
  `manifest_with_pedestrian(manifest, snapshot, 'cw_junction_south', left_m=0.26)`
  puts the doll at about `(15.04, 2.715)` (within 0.002 m), and
  `left_m=0.40` (outside the 0.30 m zone) raises `ValueError`.

`test_intermediate_scenarios.py`:

- `kerb_pedestrian` is in `CASES`; its manifest has exactly one pedestrian,
  0.26 m left of `cw_junction_south`'s lane centre, plus the nominal
  obstruction and parked cars; its observer parameters equal the `crosswalk`
  case's (zone `z_cw_junction_south` occupied until `crosswalk_clear_s`);
  every other case has no `pedestrians` key.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T5-red.log \
  bash $EVID/sim-pytest.sh "$INSTALL" test_pedestrian_scenarios.py test_intermediate_scenarios.py
```

### Edit

1. `pedestrian_scenarios.py`: `manifest_with_pedestrian(..., along_m=None,
   left_m=0.0, size_m=DOLL_SIZE_M)`; the pose adds `left_m` along the left
   normal (`-sin(yaw), cos(yaw)`); refuse `abs(left_m)` above
   `KERB_ZONE_HALF_WIDTH_M = 0.30` ("outside the crosswalk's zone").
2. `course_intermediate.json`, `intermediate` block:
   `"kerb_pedestrian": {"comment": "B9 (S-10): the kerb_pedestrian case's doll, on the own-side pavement beside the manifest's crosswalk, inside its widened zone; the observer keeps the zone occupied until crosswalk_clear_s.", "left_m": 0.26}`.
3. `intermediate_scenarios.py`: `CASES` gains `'kerb_pedestrian'`; for it,
   `manifest_for_case` adds the doll with
   `pedestrian_scenarios.manifest_with_pedestrian(result, snapshot,
   manifest['intermediate']['crosswalk'], left_m=manifest['intermediate']['kerb_pedestrian']['left_m'])`,
   and `observer_for_case` sets the `crosswalk` case's occupied-until zone.
   Docstring line for the case.
4. `intermediate_smoke.py`: `CASES` gains it; `HOLD_PHASE['kerb_pedestrian'] =
   'waiting_crosswalk'`; the "hold began too late" check applies to both
   `crosswalk` and `kerb_pedestrian`.
5. `score_intermediate`: the held-crosswalk branch reads
   `case in ('crosswalk', 'kerb_pedestrian')`. For `kerb_pedestrian` add,
   after `evaluate_events`:

   ```python
   if case == 'kerb_pedestrian':
       doll = scene['scene_manifest']['pedestrians'][0]
       box = rectangle(*doll['pose'], doll['size_m'][0], doll['size_m'][1])
       clearance = min(min_separation(car_corners(recording, sample), box)
                       for sample in truth_samples(recording, begin, end))
       ledger.metric(manifest['intermediate']['crosswalk'], 'min_pedestrian_separation_m', clearance)
       ledger.check(manifest['intermediate']['crosswalk'], 'never_touched_pedestrian', clearance > 0.0)
   ```

   (imports from `scorer_core`). If the recorded `scene_manifest` has no
   `pedestrians` for the case (check how `bypass_blocked` reads its blocker),
   stop and report.
6. `course_task_setup.json`: one new row `intermediate/kerb_pedestrian`,
   generated the way B8a T6 added `lane_dropout`'s. No other row changes.
7. `test-sim.sh`: the case in the `intermediate` known list, the `cases=(...)`
   array and the usage text ("Six sim-only Intermediate runs ...;
   kerb_pedestrian: a pedestrian waits at the first crosswalk's kerb until
   they leave (B9)").
8. `uamc_sim/README.md`: the case, and that the doll stays after the zone
   clears.

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T5-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_sim --ctest-jobs 2
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-T5-green-py.log \
  bash $EVID/sim-pytest.sh "$INSTALL" test_pedestrian_scenarios.py test_intermediate_scenarios.py
```

Then the compare step with `T5`. Pass: all pass apart from the known red and
flakes, `total 22 same 22`.

Commit:

```
sim: an Intermediate case with a pedestrian waiting at the kerb (B9a T5, S-10)

kerb_pedestrian stands the B5 doll on the own-side pavement beside the
first crosswalk, inside its widened zone, and keeps the zone occupied
until crosswalk_clear_s. The car stops, holds, goes once it clears and
must pass the doll without touching it (never_touched_pedestrian).

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T6. Interface and decisions

Status: `[x]` — commit `bc5230b`; `git diff --check` passed; no rescore (docs).

Kind: **docs**.

Files:
- `docs/design/interface-control.md`
- `docs/wiki/2026-12-10-increment-03-decisions.md`

Edit:
1. `interface-control.md`, IF-OBSERVATIONS (zones): a crosswalk zone is the
   crossing kerb to kerb plus a 0.125 m kerb strip each side (provisional);
   Basic and the route tasks read zones through `zone_observation`
   (Basic keeps its own stamp).
2. The route crosswalk rule wherever IF-STATE or the route-task rules list it:
   a full stop first (route rule `crosswalk_full_stop`), then the release
   window's whole clear view.
3. Decisions log, implementation log, one dated entry (2026-12-14, B9a, with
   the commit IDs): D-5 has one rule (stop at every crosswalk); the release
   after the stop is the window's, because `cw_east_road` is seen at 0.40
   coverage from its hold pose (cite the logs); the strict "clear view after
   the stop" and the kerb width are open user and officials' questions.

Check: `git diff --check`. Commit:

```
docs: crosswalks stop first and zones reach the kerb (B9a T6)

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## Limits (record, do not fix)

- **The release after the stop may rest on a view taken before the stop**
  (up to about 13 s old at `cw_east_road`). A pedestrian stepping into the
  part of the zone the stopped car cannot see is not caught by the zone; only
  authority's scan veto remains (if the doll is in the scan plane).
- **The kerb strip is a guess** (0.125 m) until the officials answer.
- **No producer on the car.** The truth observer is the only crosswalk zone
  producer (S-4, B11).
- **The `kerb_pedestrian` doll is static.** After the zone clears it still
  stands at the kerb; the case proves the stop, the hold, the release and that
  the car passes it, not a pedestrian walking away.
- **Basic and route crosswalks still have two handlers and two scorers**
  (D-5's handler and scorer halves; not in this row).

## After merge (coordinator)

On one incremental install `$I` of the merged `increment-3`, one at a time,
on domain 50:

1. **Rescore** the 22 B1 recordings (a copy of `$EVID/rescore.sh` with `src`
   on the merged checkout) against `$EVID/before`. Pass: 22 same.
2. **Sim cases:**

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-sim-intermediate.log \
     ./scripts/test-sim.sh intermediate --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9a-sim-basic.log \
     ./scripts/test-sim.sh basic --install-base "$I" --domain 50
   ```

   | Case | Exercises | Expected verdict |
   | --- | --- | --- |
   | `intermediate nominal` | T4 at `cw_junction_south` (seen whole at the stop) and `cw_east_road` (released from the window) | Pass. **Changed:** both crosswalk events have `stood_still_before_entry`, `front_short_of_crosswalk_at_stop`, `stopped_at_crosswalk` and a `stop_duration_s`, and no `no_standstill_before_entry`. The run is about 2 s longer (two stops). |
   | `intermediate crosswalk` | T4 with the zone occupied | Pass; `cw_junction_south` adds the stop checks beside the held checks. |
   | `intermediate red_green` | The red hold short of `cw_junction_south` is its stop | Pass; no second stop after green (`stop_duration_s` covers the red hold). |
   | `intermediate bypass_blocked`, `lane_dropout` | T4 on the way | Pass, with the changed crosswalk checks. |
   | `intermediate kerb_pedestrian` (new) | T2, T4, T5; S-12 in Gazebo | Pass, with `never_touched_pedestrian` true. |
   | `basic` all six cases | T1 | Pass, unchanged (Basic `stale` and `prohibited` receipt timing are known flakes). |

   A case that fails: run it alone once, then report. A hold that never ends
   at `cw_east_road` means the release did not survive to the stop: report the
   zone coverage the probe log or the bag shows there.
3. **S-12 (B5's unverified item).** From the `kerb_pedestrian` bag, check
   that `/scan` has returns within 0.05 m of the doll's pose
   (`scene_manifest.pedestrians[0].pose`) while the car stands at the
   crosswalk. Record yes or no in the B9 entry.
4. Record the B9 (a) entry in the post-T12 plan, with the two open decisions
   above.

## Close

The implementer ticks each ticket and records here: its commit ID, its red
and green log names, its rescore result. Then it reports to the coordinator.
