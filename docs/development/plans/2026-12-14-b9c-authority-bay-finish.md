# B9c authority checks the bay finish itself plan

2026-12-14. Task plan for item **(c)** of step **B9** (group **G7**, rules) of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md),
planned at `fcbef62` on `increment-3`. Siblings: [B9a](2026-12-14-b9a-crosswalk-rule.md)
and [B9b](2026-12-14-b9b-speed-zones.md). Each is its own reviewable unit with
its own revert.

**Sequencing.** Depends only on B3′ (done), so it may run before, between or
after B9a and B9b. Its one shared file is `uamc_bringup/launch/practice.launch.py`:
[B8b](2026-12-14-b8b-route-estimate-and-latches.md) T4 adds `'task': task` to
the `course_matcher` parameters, and T2 here edits the `drive` node list a few
lines further down. If B8b is merged first, rebase onto `increment-3` before T2
and keep its line. Suggested worktree `/home/sreer/projects/uamc-b9c`, branch
`b9c-authority-bay-finish`.

Sources:
- the post-T12 plan's B9 row (c), Q-7 ("build the authority bay check now in
  sim") and AR6;
- review D-8 (authority accepts a bay finish on the mission's word) and
  [scenario trace](../reviews/2026-12-13-scenario-trace.md) S-34 (the
  authority part);
- `uamc_authority/src/motion_authority_finish.cpp`, `finish_assessment`
  comment: "the bay pose is the mission's own check, no bay evidence reaches
  authority yet".

This work is sim only. Gazebo is not run here. The coordinator runs the sim
cases under [After merge](#after-merge-coordinator).

**For the implementer.** Every choice is settled here. Do the tickets in
order and copy the names, values, code and commands as written. Where the plan
says "stop and report", do exactly that.

## What already exists (do not rebuild)

- **The mission's check.** `check_bay_pose(axle, BayFrame, ParkingFootprint)`
  (`uamc_mission/src/parking_plan.cpp:297`): the footprint corners in the bay
  frame, `clearance = min(length/2 − |u|, width/2 − |v|)` over the corners, and
  `heading_error = |wrap(yaw − bay yaw)|`. Tolerances from the task definition
  (`FinishRule::bay_min_clearance_m` 0.01, `bay_max_heading_rad` 8 degrees).
  The scorer (`parking_events.py`) judges the same from truth.
- **Authority's finish frame.** `check_finish_evidence` requires the kind's
  own independent check (`finish_marker` for MarkerBand, `finish_route` for
  RouteEnd), then the scan, the request and the task-state joins, then the
  measured-standstill dwell. BayPose has no check of its own.
- **Authority has the course.** For a `CourseReference` task it builds
  `route_` (`uamc_course::build_course_route`) from the same graph, overlay
  and route parameters as the mission, so `route_->course->overlay().parking_bays`
  is available.
- **The pose.** The course matcher publishes `map → odom` on every odometry
  sample with that sample's stamp; the sim relay publishes `odom → base_link`
  (the rear axle). The mission reads them with a `tf2_ros::Buffer` and
  `lookupTransform(..., tf2::TimePointZero)` (`practice_mission.cpp`,
  `car_in_odom`, `bay_in_odom`).

## Problem

D-8, S-34: on `parking` and `intermediate` authority completes the run when
the mission says it is parked and the car has stood still; nothing it measures
says the car is in the right bay. A mission bug that holds in the wrong place
and reports a finish would be accepted.

## Decision

For `FinishKind::BayPose` only, authority proves the bay pose itself:

- **The bay.** The launch passes `parking_bay` to `motion_authority` (as it
  does to the mission). Authority resolves it from
  `route_->course->overlay().parking_bays` at construction and refuses to start
  (throws) when the task is BayPose and the bay is missing or unknown.
- **The pose.** Authority's own `tf2_ros::Buffer` and `TransformListener`
  (on the node's executor, as the mission does for route tasks); one lookup
  `map → base_link` at `tf2::TimePointZero`. The pose counts only when its
  stamp is current within `sensor_timeout_s` and not older than the task
  state's `epoch_since`.
- **The rule.** A pure `bay_pose_proven(...)` in `authority_rules.hpp`,
  written independently of the mission's code: every footprint corner at
  least `bay_min_clearance_m` inside the bay's lines and the heading within
  `bay_max_heading_rad` of the bay's yaw. Footprint from the session
  parameters `footprint_front`, `footprint_rear`, `footprint_half_width`.
- **Where it sits.** `finish_bay(active, ros_now)`, like `finish_route`:
  `finish_awaited` and a current proven pose. `check_finish_evidence` requires
  it for BayPose. A failure invalidates the dwell, as for the other kinds.
- **The reason.** "Finish requires the bay pose measured in the bay and
  continuous measured standstill".
- The mission is unchanged. It keeps its own check; authority's is the
  independent gate.

## Decisions needed

| Item | Default built here | Needs |
| --- | --- | --- |
| Pose source | The localisation's TF (`map → base_link`), the same estimate the mission uses; the computation and the currency check are authority's own. | A pose independent of the matcher (for example a bay-line observation from the camera) for the car (B11 or later). |

## Rules

- **Kind per ticket:**

  | Ticket | Kind | Identity or expected change |
  | --- | --- | --- |
  | T1 `bay_pose_proven` | Neutral (unused) | Rescore 22 same. |
  | T2 authority checks the bay | Behaviour (authority, BayPose tasks: `parking`, `intermediate`) | Rescore 22 same (scorers unchanged); sims expected unchanged when the mission parks correctly. |
  | T3 docs | Docs | None. |

- **Stop and report** on any of these:
  - any rescore `DIFF`;
  - any change to authority behaviour for a task whose finish is not BayPose
    (Basic, Qualification, signal, roundabout): every existing
    `test_terminal_continuity` and `test_authority_rules` test must pass
    unchanged;
  - a change to the mission, any scorer or any `.msg`;
  - `finish_awaited` false at a correct parked hold in the node test;
  - a change to an existing row of `uamc_bringup/test/data/course_task_setup.json`;
  - any step below that says so.
- **One commit per ticket**, exactly the files listed. Fallback:
  `git revert <commit>`; the behaviour fallback is reverting T2 alone.
- **Red first.** Write the ticket's tests, run them, see the new ones fail.
- **Runs.** Every run through `./scripts/run-logged.sh` into
  `~/.local/state/uamc/runs/HHMM-B9c-<what>.log`; foreground, one at a time;
  never Gazebo. `UAMC_BUILD_JOBS=2`, `--ctest-jobs 2`; one build on the
  machine at a time (ask the coordinator).
- **Known red:** `route_reference_config_test`. **Known flakes:**
  `ekf_synthetic_test` under load; `test_terminal_continuity` and
  `mission_authority_contract_test` in the parallel pass (run a failing shard
  alone once before calling it real).
- Skills: `tdd`; `diagnosing-bugs` if a node test misbehaves.
- Context7: `/ros2/ros2_documentation` for `tf2_ros::Buffer`,
  `TransformListener` and `lookupTransform(target, source, tf2::TimePointZero)`
  (checked while planning: time zero is "the latest available"; catch
  `tf2::TransformException`). The mission's use is the model.
- `EVID=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B9c`.

## T0. Install, helper scripts and the identity baseline (no commit)

Status: `[x]` — targeted build `0827-B9c-T0-build.log`; baseline `0830-B9c-rescore-before.log`, total 22, no DIFF.

As [B9a T0](2026-12-14-b9a-crosswalk-rule.md#t0-install-helper-scripts-and-the-identity-baseline-no-commit),
with `uamc-b9c` in the `sed` and `B9c` in the log names. Baseline against B8a's
`before`. Pass: `total 22`, no `DIFF`.

## T1. The bay-pose rule

Status: `[x]` — `fd252d0`; red `0832-B9c-T1-red.log`, green `0833-B9c-T1-green.log`, rescore `0834-B9c-T1-rescore.log`: total 22 same 22.

Kind: **neutral** (nothing calls it yet).

Files:
- `ros2_ws/src/uamc_authority/src/authority_rules.hpp`
- `ros2_ws/src/uamc_authority/test/test_authority_rules.cpp`

### Tests first

`test_authority_rules.cpp`, with bay `bay_s2` from the overlay written out
(`{10.19, 0.546, 3.1416, 0.765, 0.35}`; parked heading π), footprint
`{0.30, 0.10, 0.125}`, clearance 0.01, heading 0.1396. The centred axle is
0.10 m behind the bay centre along the parked heading: `(10.29, 0.546, π)`.

| Test | Pose | Expect |
| --- | --- | --- |
| `ACentredCarInTheBayIsProven` | `(10.29, 0.546, π)` | true |
| `ACarTooCloseToASideLineIsNot` | `(10.29, 0.546 + 0.045, π)` (0.005 m from the line) | false |
| `ACarPastTheBackLineIsNot` | `(10.29 + 0.20, 0.546, π)` | false |
| `ACarTurnedPastTheHeadingLimitIsNot` | `(10.29, 0.546, π + 0.15)` | false |
| `TheHeadingWrapsAroundPi` | `(10.29, 0.546, −π + 0.05)` | true |
| `ACarInAnotherBayIsNot` | the centred pose shifted 0.77 m along the row | false |
| `NonFiniteInputsAreNot` | a NaN in the pose, a zero-sized bay | false |

Red:

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9c-T1-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_authority test_authority_rules 'BayPose*'
```

### Edit

```cpp
// D-8 (B9): the bay finish, judged by authority from its own pose: every corner of the footprint
// at least `min_clearance_m` inside the bay's lines, and the heading within `max_heading_rad` of the
// bay's parked heading. The bay pose is its centre; the car pose is the rear axle.
struct BayArea {double x; double y; double yaw; double length_m; double width_m;};
struct CarFootprint {double front_m; double rear_m; double half_width_m;};

inline bool bay_pose_proven(
  double x, double y, double yaw, const BayArea & bay, const CarFootprint & car,
  double min_clearance_m, double max_heading_rad)
```

Compute in the bay frame (`u` along the parked heading, `v` to its left):
`u0 = c·dx + s·dy`, `v0 = −s·dx + c·dy`, `h = wrap(yaw − bay.yaw)`; the four
corners `(u0, v0) + R(h)·(f, ±w)` and `R(h)·(−r, ±w)`; proven when every input
is finite, the bay's sides are positive, `|h| ≤ max_heading_rad` and every
corner has `length/2 − |u| ≥ min_clearance_m` and `width/2 − |v| ≥ min_clearance_m`.
Do not include or copy the mission's code.

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9c-T1-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_authority --ctest-jobs 2
```

Then the compare step (`compare.sh $EVID "$INSTALL" T1`). Pass: all pass apart
from the known red and flakes, `total 22 same 22`.

Commit:

```
authority: a bay-pose rule of its own (B9c T1, D-8)

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T2. Authority proves the bay pose before a bay finish

Status: `[x]` — `7a8dad9`; red `0840-B9c-T2-red.log` and `0844-B9c-T2-red-py-clean.log`, green `0846-B9c-T2-green.log` and `0848-B9c-T2-green-py.log`, rescore `0855-B9c-T2-rescore.log`: total 22 same 22. The first Python red (`0841-B9c-T2-red-py.log`) used a B9a-modified install and failed at setup; the clean red used an install matching this checkout's route rules.

Kind: **behaviour** (authority, BayPose tasks only).

Files:
- `ros2_ws/src/uamc_authority/package.xml`
- `ros2_ws/src/uamc_authority/CMakeLists.txt`
- `ros2_ws/src/uamc_authority/src/motion_authority_node.hpp`
- `ros2_ws/src/uamc_authority/src/motion_authority.cpp`
- `ros2_ws/src/uamc_authority/src/motion_authority_finish.cpp`
- `ros2_ws/src/uamc_authority/test/test_terminal_continuity.cpp`
- `ros2_ws/src/uamc_bringup/launch/practice.launch.py`
- `ros2_ws/src/uamc_bringup/test/test_course_task_setup.py`
- `ros2_ws/src/uamc_authority/README.md`

### Tests first

1. `test_terminal_continuity.cpp`, `ParkingAuthority`: add `parking_bay`
   (`bay_s2`) and the footprint parameters to the parking fixture's
   parameters; a helper `publish_pose(x, y, yaw, stamp)` that publishes
   `map → odom` (identity) and `odom → base_link` on `/tf` from the test node
   (a `tf2_msgs::msg::TFMessage` publisher; add `tf2_msgs` to the test's
   `ament_target_dependencies`). New tests, each driving the run to a held
   finish as `SignalAuthority.CurrentRouteRenewalsPreserveFinishDwell` does
   (task state with the finish reached, hold, zero speed), publishing the
   pose with the other sources on every refresh:

   | Test | Pose | Expect |
   | --- | --- | --- |
   | `ABayFinishInTheRightBayCompletes` | centred in `bay_s2` (T1's pose) | COMPLETE accepted |
   | `ABayFinishInAnotherBayIsRefused` | centred in `bay_s3` (from the overlay) | refused, reason names the bay pose |
   | `ABayFinishOutOfTheLinesIsRefused` | `bay_s2` shifted 0.05 m sideways | refused |
   | `ABayFinishTurnedTooFarIsRefused` | `bay_s2` turned 0.15 rad | refused |
   | `ABayFinishOnAStalePoseIsRefused` | centred, but the TF stops 2 × `sensor_timeout_s` before COMPLETE | refused |
   | `ABayFinishWithABrokenDwellIsRefused` | centred; one motion sample above standstill during the dwell, then COMPLETE inside the dwell | refused |
   | `AParkingTaskWithoutItsBayDoesNotStart` | fixture with `parking_bay` empty, and with `bay_xx` | the node throws on construction (`EXPECT_THROW` around it, as other construction refusals in the file) |

2. `test_course_task_setup.py`: for every task and case that sets
   `mission_parking_bay`, the `motion_authority` node gets the same
   `parking_bay`; for the others it gets none. (A new test function; no row
   of `course_task_setup.json` changes.)

Red:

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9c-T2-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_authority test_terminal_continuity 'ParkingAuthority.*Bay*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9c-T2-red-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_course_task_setup.py -k authority
```

(The sharded gtest's binary may sit under a shard name: use the path
`uamc_authority/CMakeLists.txt` gives; run all shards if the filter cannot
pick one.) Expected red: the wrong-bay, out-of-lines, turned and stale tests
complete today, and the construction test does not throw.

### Edit

1. `package.xml`: `<depend>tf2</depend>`, `<depend>tf2_ros</depend>`;
   `<test_depend>tf2_msgs</test_depend>`. `CMakeLists.txt`:
   `find_package(tf2_ros REQUIRED)` and add `tf2_ros` to `authority_runtime`'s
   dependencies.
2. `motion_authority_node.hpp`: members
   `std::unique_ptr<tf2_ros::Buffer> transforms_;`,
   `std::unique_ptr<tf2_ros::TransformListener> listener_;`,
   `std::optional<BayArea> bay_;`, `CarFootprint car_{};`, and
   `bool finish_bay(const Active & active, int64_t ros_now) const;`.
3. `motion_authority.cpp`, after `route_` is built and `finish_rule_` set, when
   `finish_rule_.kind == FinishKind::BayPose`:

   ```cpp
   // D-8 (B9): a bay finish is proven here, from the bay the session names and the car's own pose.
   const auto bay_id = declare_parameter<std::string>("parking_bay", "");
   const auto & bays = route_->course->overlay().parking_bays;
   const auto found = std::find_if(bays.begin(), bays.end(),
     [&](const auto & bay) {return bay.id == bay_id;});
   if (!route_ || found == bays.end()) {
     throw std::invalid_argument("A bay finish needs the session's parking bay on the course");
   }
   bay_ = BayArea{found->x, found->y, found->yaw_rad, found->length_m, found->width_m};
   car_ = {declare_parameter<double>("footprint_front"), declare_parameter<double>("footprint_rear"),
     declare_parameter<double>("footprint_half_width")};
   transforms_ = std::make_unique<tf2_ros::Buffer>(get_clock());
   listener_ = std::make_unique<tf2_ros::TransformListener>(*transforms_, this, false);
   ```

   (Check `route_` before dereferencing it. If `footprint_front` is already
   declared for MarkerBand, keep one declaration: BayPose and MarkerBand never
   both apply.)
4. `motion_authority_finish.cpp`:

   ```cpp
   bool MotionAuthority::finish_bay(const Active & active, int64_t ros_now) const
   {
     if (!bay_ || !transforms_ || !finish_awaited(active, ros_now)) {return false;}
     try {
       const auto tf = transforms_->lookupTransform("map", "base_link", tf2::TimePointZero);
       const auto & q = tf.transform.rotation;
       const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
       return current_stamp(tf.header.stamp, ros_now, sensor_timeout_) &&
         stamp_ns(tf.header.stamp) >= stamp_ns(active.task_state.value->epoch_since) &&
         bay_pose_proven(tf.transform.translation.x, tf.transform.translation.y, yaw, *bay_, car_,
           finish_rule_.bay_min_clearance_m, finish_rule_.bay_max_heading_rad);
     } catch (const tf2::TransformException &) {
       return false;
     }
   }
   ```

   In `check_finish_evidence`, after the RouteEnd line:
   `(finish_rule_.kind != uamc::task::FinishKind::BayPose || finish_bay(*active, ros_now)) &&`.
   In `finish_assessment`, the comment becomes "The marker, route end or bay
   pose is judged independently (`finish_marker`, `finish_route`,
   `finish_bay`); the scan must leave room to stop." The BayPose reason in
   `terminal_service`: "Finish requires the bay pose measured in the bay and
   continuous measured standstill".
5. `practice.launch.py`, the `drive` node list: pass the bay to authority too:

   ```python
   ([{'parking_bay': parking_bay}] if executable in ('practice_mission', 'motion_authority')
    and parking_bay else []) +
   ```

   `practice.launch.py` is the only launch that starts `motion_authority`
   (checked while planning). If another launch starts it for a BayPose task by
   the time you start, stop and report.
6. `uamc_authority/README.md`: "A bay finish (`parking`, `intermediate`) is
   proven by authority: the session's `parking_bay`, the car's `map →
   base_link` pose (current and after the task epoch) and the task's bay
   tolerances (B9, D-8). The pose is the localisation's; the check is
   authority's own."

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9c-T2-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_authority --ctest-jobs 2
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9c-T2-green-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_course_task_setup.py
```

Then the compare step with `T2`. Pass: all pass apart from the known red and
flakes, `total 22 same 22`.

Commit:

```
authority: a bay finish needs the car measured in the bay (B9c T2, D-8, Q-7)

For a BayPose task authority resolves the session's parking bay from the
course and, before it accepts a finish, reads the car's map -> base_link
pose itself (current, after the task epoch) and checks every footprint
corner inside the bay's lines and the heading within the task's
tolerance. Wrong bay, out of the lines, turned, a stale pose or a broken
dwell refuse. The launch passes parking_bay to authority. The mission is
unchanged.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T3. Interface and decisions

Status: `[x]` — `cb87d4c`; `git diff --check` passed; no rescore (docs only).

Kind: **docs**.

Files:
- `docs/design/interface-control.md`
- `docs/wiki/2026-12-10-increment-03-decisions.md`

Edit:
1. IF-RUN (finish, around the terminal reasons): the bay finish is proven by
   authority from `parking_bay`, the `map → base_link` pose and the task's
   tolerances; the new refusal reason.
2. Decisions log, implementation log: a dated entry (2026-12-14, B9c, commit
   IDs): D-8 closed in sim; the pose source is still the localisation (open
   for the car).

Check: `git diff --check`. Commit:

```
docs: authority proves the bay finish (B9c T3)

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## Limits (record, do not fix)

- **Same pose source.** Authority reads the localisation's TF, which the
  mission also reads. A localisation error that puts the car in the right bay
  on the map while it is elsewhere is not caught (a camera bay-line check is
  later work).
- **On the car** this needs `map → odom` from the matcher and `odom →
  base_link` from the EKF, both current; neither is proven on the car yet.

## After merge (coordinator)

On one incremental install `$I` of the merged `increment-3`, one at a time,
domain 50:

1. Rescore the 22 B1 recordings. Pass: 22 same.
2. Sims:

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9c-sim-parking.log \
     ./scripts/test-sim.sh parking --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9c-sim-intermediate.log \
     ./scripts/test-sim.sh intermediate --install-base "$I" --domain 50 --cases nominal
   ```

   | Case | Expected |
   | --- | --- |
   | `parking free` | Pass; authority accepts the finish (the right bay). |
   | `parking occupied`, `uncertain` | Pass, unchanged (they refuse the bay and never finish). |
   | `intermediate nominal` | Pass; authority accepts the bay finish. |

   The refusal cases (wrong bay, out of band, stale pose, broken dwell) are
   proven by T2's node tests, not in Gazebo. A sim run whose finish is refused
   with the new reason means the parked pose authority measures differs from
   the mission's: report the pose from the bag's `/tf` at the finish.

## Close

The implementer ticks each ticket and records its commit ID, red and green log
names and rescore result, then reports to the coordinator.

**Execution note.** With coordinator approval, builds and tests were restricted to
`uamc_authority` and its dependencies: `test-ros.sh` always builds all packages.
T1 red was the expected missing-rule compile failure. The authority-only green
runs covered 67 tests for T1 and 74 for T2; they did not run the planned
packages-above inventory. Rescores used an existing install and this worktree's
scorer source. No Gazebo or physical-car check was run.
