# B10 run limits and readiness plan

2026-12-14. Task plan for step **B10** (group **GR**) of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md),
planned at `8757f88` (`increment-3`, B9 closed). Sources: [scenario trace
§5](../reviews/2026-12-13-scenario-trace.md#5-placeholder-seams-for-the-semifinal-and-finale),
its gap register (S-15, S-24, S-27, S-33, S-38), B7b's S-29 record, and
[IF-COURSE, IF-OBSERVATIONS and IF-RUN](../../design/interface-control.md)
with [REQ-RUN-08 and REQ-SAFE-04](../../design/system-requirements.md).

**Sequencing.** After B9 and before B11. Use one implementation branch
(`b10-run-limits-and-readiness`, suggested worktree
`/home/sreer/projects/uamc-b10`), with two review slices: admission (T1–T2)
and run termination (T3–T5). The slices share `motion_authority`, the route
launch assembly and its fixture; separate branches would duplicate the build,
launch verification and smoke setup, and require a merge through the same
files. Each runtime item has its own commit and fallback. B13 can still build
course data independently; its overlays must pass T1's validator. B11 replaces
providers; B12 changes the physical task selection. Neither starts here.

This work is **simulation only**. The live authority checks are reusable on
the car; the physical launch still admits only its existing task(s), no car
profile or actuation changes, and no physical evidence is claimed. The worker
never runs Gazebo. The coordinator runs the named cases after merge.

**For the implementer.** Do not start implementation until the coordinator
records the answers below. Thereafter follow the defaults as confirmed; stop
and report any mismatch, do not design around it in the worker branch.

## What already exists (do not rebuild)

- `uamc::task::TaskDefinition` is the C++ registry, and `registry_json()`
  generates installed `tasks.json`.
  Python `uamc_task.tasks` reads it. The four route tasks have `start_id`
  and `state_sources = {Source::CourseReference}`. `signal_junction`,
  `roundabout` and `intermediate` can steer by lane or course; `parking` is
  course-only. Basic `course_marks` requires `/perception/course_features`;
  its `Source::Camera` in `TaskState.sources` means that derived evidence,
  **not** a raw image. Keep Basic's join and B8's lane fallback unchanged.
- `MotionAuthority::blocker()` (`motion_authority_checks.cpp`) gates Ready,
  Arm and Start and faults an armed graph on loss of required inputs. A fresh
  route feed in UNINITIALISED/ACQUIRING can satisfy the Ready bootstrap;
  `register_service()` independently needs a LOCALISED course reference.
  `uamc::Sample<T>` (`uamc_perception/sample.hpp`) bounds ROS acquisition age
  and steady receipt age and never renews on an equal/older stamp. Its
  `current_stamp` allows 25 ms clock skew; the wall control tick also checks
  for ROS clock loss/rollback. None checks route camera frames today.
- `practice.launch.py::assemble` records the enabled graph in `session.json`.
  Route sessions run `truth_observer`, which can publish signals, zones,
  bays and landmarks; `observation:=true` moves **truth signals** to
  `/sim/truth_signals` and the driving `/perception/signals` writer is then
  `observation_node`. The latter is not a zones/bays/landmarks producer.
  Truth publishes zone/bay envelopes even when their lists are empty;
  signal publication can be suppressed by a case or lack of visibility;
  `LandmarkEvent` is an event, not a heartbeat. Do not demand a green light,
  clear zone, free bay or already observed landmark before Arm. The session
  monitor's recorder readiness checks topic presence, not sensor freshness.
- `CourseSnapshot::build` in `uamc_course/src/snapshot.cpp` checks zone
  references and empty rule types, rejects `penalty: closed` (use `closures`)
  and parses positive `speed_limit.speed_mps`. It is reached by
  `course_export` before practice claims a domain or creates a session.
  `z_fog_example` has `visibility.max_range_m: 0.8`, with no driving consumer.
- Authority's `Reserved::deadline` is the **steady reservation expiry**, not
  a run deadline. Matching fresh intent promotes `Reserved` to `Active`.
  `revoke` publishes the reason/outcome via `AuthorityStatusV2.revoked_*`;
  mission `finish_authoritative()` mirrors that into `/mission/result`
  (`MissionStatusV2`) and `DrivePractice::Result` (including `progress_m`).
  These use outcome codes COMPLETED=1, CANCELLED=2, FAULTED=3 today. Direct
  Stop and B9c finish evidence/dwell already use this path.
- Route mission uses `TaskRunner::tick`, `ArbiterResult.hold` and
  `hold_owner`, route steering freeze, and a single `request_terminal` path.
  `ParkingHandler` can wait indefinitely on `refused_bay`; yield handlers
  and `RouteBypassHandler` can likewise wait. S-16 supplies `lane_obstacle`.
  The Intermediate **probe** has a 90 s unchanged-reason stall alarm;
  that is not runtime policy. `route_bypass_refuse_cars` defaults false in
  `practice_mission.cpp`; no launch sets it and no current claimed car-class
  provider qualifies it.

## Problem

**Admission:** a route can appear Ready with an absent/raw frozen camera or a
producer that is only a placeholder; course rules can be mistyped and ignored.
The trace predates B8/B9: lane steering, B9 speed limits and the authority bay
finish are already present and are not work items. **Termination:** a task
cannot enforce an announced time limit, and permanent route waits are normally
ended by operator Stop. Neither should ever be counted as successful finish.

## Decision

**T1, overlay rules (S-38).** Deny unknown zone-rule types at snapshot build,
including off-route zones. Keep `visibility` as the one explicit practice
exception: retained and exported as informational, never a fog speed cap or
proof of fog support. Do not change current overlay bytes. Do not encode
closures, start search, start lights or moving traffic as accepted-but-unused
rules. Use the existing `closures` field if a course already has closures.

**T2, capabilities and camera (trace §5, S-24).** Put *requirements* in the
registry, *actual provider selection* in bringup, and the admission check in
authority. `CameraFrames`, `RouteLandmarks`, `SignalState`,
`ConflictOccupancy` (one zones stream for crosswalk, stop/junction, exit and
ring) and `BayOccupancy` are the initial closed set. Basic's existing inputs
are not migrated. There is no speculative enum for future start search,
overtake or Wi-Fi: add a capability only when a task declares and consumes it.
B9's speed spans are course data, not a new camera provider. Typed observation
stream liveness is checked at admission where there is a heartbeat; handlers
retain runtime freshness, coverage and hold decisions. Raw camera liveness
is independent and required from Ready through active motion, including on
course-only stretches and in parking. It is not a `TaskState` join source.

**T3, deadline (S-27).** One authority-owned deadline per accepted Start
registration, elapsed on `SteadyClock` (same elapsed time in sim and hardware,
not the simulator clock; counts all holds). It expires to neutral and a
latched fault, with exact reason `Run deadline expired`; last known progress
and current run ID still come from the existing mission result path. No
second timer, finish handler, or `TaskState` deadline field. The mission sees
the effective setting in its session record and the authoritative expiry,
not a competing deadline calculation. No result-schema change: timeout is
identified by code 3 plus this reason, not completion or operator cancellation.

**T4, hold give-up (S-15).** A route policy in mission times one continuous
selected course-rule wait in ROS time. Default 75 s (the B9 kerb case held
42.62 s; 75 s also fits under the existing 90 s probe alarm). End with a latched
fault via the same run/authority path, `Hold give-up: <last hold reason>`.
Give-up never permits motion, chooses a different bay, or invents a finish.
The independent authority deadline still applies to all phases even when
hold give-up is disabled. Basic and Qualification retain today's waits.

**T5, effective settings and bagged proof.** Use explicit sim launch settings,
record their resolved values and clock bases once, and test the terminal path
with a short route probe, not a new scorer. Existing score verdicts do not
change. **S-33:** no start-light capability, overlay rule, flag, handler or
sim lamp now. Current Start remains explicit operator Start after localisation.
After officials confirm the start procedure on 16 December, record the answer;
if a lamp is required, plan a data-gated pre-entry/start binding in a separate
reviewed ticket, refused unless both a configured binding and provider exist.
No confirmed requirement means no behaviour change and does not block B10.
**S-29:** explicitly supersede B7b's “off until B10”: B10 leaves the guard off.
B11 owns a qualified car-class writer, provenance and a route integration test
before enabling `route_bypass_refuse_cars`; B12 must not ship routed bypass
on the car without that evidence. Following/overtake remains B15.

## Decisions needed

Defaults below are the complete proposed implementation, not choices for the
worker. Coordinator to confirm and record the user's answers before T1–T5.

| Item | Default built here | Needs |
| --- | --- | --- |
| B10-C (T2) camera | Every route task, `/camera/image_raw` sensor QoS, 0.50 s acquisition **and** advancing receipt limit; Ready/Arm/Start refusal, latched neutral fault on active loss; B8 lane-observation fallback still works with a healthy raw stream. | Confirm age and scope; physical latency margin to be measured in C3/C5, not assumed. |
| B10-P (T2) providers | Allow truth only for simulated rehearsal. Missing, placeholder, oracle-driven and wrong providers refuse Ready; real camera signal adapter can be declared in non-oracle sim. Check a publisher for event feeds, valid current envelopes for zones/bay; no positive detection/clearance required at startup. No new physical launch capability. | Confirm this is admission/provenance (not proof of perception coverage), B11 substitutes providers and B12 keeps the physical gate. |
| B10-F (T1) overlay | Reject all unknown rule types, even off route; retain `visibility` as informational only for compatibility, no fog behaviour. Retain the known model/binder/metadata types listed below. | Confirm the practice exception and no fog or new bus-lane behaviour until officials explain those rules. |
| B10-D (T3/T5) deadline | `run_deadline_s=0` off; opt-in simulation route duration, from accepted registration on steady elapsed time (holds count), cap configuration at 3600 s; existing FAULTED outcome plus explicit timeout reason, reset then fresh Arm/Start. | Confirm time basis, start point, range, terminal/reset policy and default-off; actual time, timer owner and intervention interpretation await officials. |
| B10-H (T4/T5) waits | `route_hold_give_up_s=75` ROS seconds, `0` off, same 3600 s configuration ceiling. Only named signal, ring, crosswalk, stop-line conflict, bypass refusal, outside-stretch obstacle and bay refusal waits qualify; release wins at the boundary; no retry/reassignment. | Confirm duration, eligible/excluded waits, release rule and latched fault versus manual/indefinite wait. |
| B10-S (carry) officials/dependency | Start lamp stays out until 16 Dec answer; S-29 guard stays off until B11 has qualified car classes (required before B12 routed bypass). | Confirm both carries; neither delays B10. |

## Rules

| Ticket | Kind | Identity or expected change |
| --- | --- | --- |
| T0 | Evidence | Pin baseline, build-only, no commit. |
| T1 | Behaviour on invalid overlay data | Current overlays and 22 B1 rescores unchanged. |
| T2 | Behaviour at admission / on camera loss; launch settings | Route-only; 22 B1 rescores unchanged. |
| T3 | Behaviour with opt-in deadline (unwired from launch) | Focused tests, no rescore. |
| T4 | Behaviour with opt-in hold limit (unwired from launch) | Focused tests, no rescore. |
| T5 | Launch settings, smoke probe, integrated check | 22 B1 rescores unchanged; one `--packages-above` gate. |
| T6 | Docs | `git diff --check`, no red build or rescore. |

- **Red first.** Run and save only the new focused tests before the edit
  (missing new C++ declarations may fail to compile). Check that the
  expected assertion, not a stale install or invalid fixture, is red.
- **Stop and report:** any unexplained rescore difference or missing report;
  any new failure on the named base checks; any change to a valid overlay's
  revision, course/route/setup fixture, scorer, replay/schema, nominal speeds,
  B9 bay dwell, Basic/Qualification or physical launch availability; any
  need to accept truth/placeholder in physical, demand a visible landmark at
  Ready, retune sensor limits to make a test pass, or add interfaces/packages
  beyond the ticket file lists. Also stop for an expired/newly restored input
  regaining motion on the old arm, a timeout marked success, a refreshed
  deadline on travel/hold transition, or a wrong/multiple terminal results.
- **Sizing.** Targeted CTest/gtest/pytest on intermediate tickets. One
  incremental `--packages-above` gate at T5 before docs; clean/broad gate at
  B14. The ~22 s B1 identity check runs for T1, T2 and T5 because overlay or
  session schema changes; no repeated neutral-ticket or merged rescoring if
  merge didn't change those inputs. No archive scorer change or compatibility
  gate. No physical tests or launch on hardware.
- **Relaxation.** Use injected times for exact inequalities and generous
  early/late windows in node and sim tests, a measured stop check rather than
  equating neutral command with a stopped car, and existing scorer tolerances.
  Small sim timing/distance near-misses are record-and-report (include the
  margin), not hard bugs. Wrong authority outcome, invalid permission or
  wrong/missing no-motion evidence is not a tolerance issue.
- **Runs.** All runs through `./scripts/run-logged.sh`, logs in
  `~/.local/state/uamc/runs/HHMM-B10-<what>.log`. `UAMC_BUILD_JOBS=2`,
  `--ctest-jobs 2`; only one build or Gazebo at once; no watchers. On a new
  failure, rerun the case/shard alone once before diagnosing or reverting.
  B9's merged record still reports `route_reference_config_test` red despite
  the earlier resolved note: verify at the actual base, accept only the
  identical baseline diagnostic. Likewise the B9b physical launch fixture's
  known 0.374 vs 0.446 Track A mismatch if reproduced. Known flakes: EKF under
  load, terminal-continuity and mission-authority join in parallel, recorder
  perception discovery, Basic stale/prohibited receipt timing and SIGINT
  shutdown. Do not fix unrelated test/profile mismatches in B10.
- **One commit per ticket**, explicit paths, no push. Every commit below uses
  the trailer `Co-Authored-By: GPT 6.1 Terra <noreply@openai.com>`. Use `git
  revert <commit>` or disable the named option for the item-specific fallback;
  keep code and tests together. If T2 or T3/T4 is reverted after T5, also
  remove its corresponding wiring and probe assertions in that revert (do
  not leave a setting that claims enforcement with no consumer).
- Skills: `tdd`, `codebase-design`, `diagnosing-bugs` on reproduction, and
  `writing-for-agents` for docs. Verify Jazzy `SensorDataQoS` and graph endpoint
  introspection in ROS documentation/Context7 before coding; follow the scan
  subscription and ROS-isolated fixture already in this checkout.

## T0. Install, helpers and identity baseline (no commit)

Status: `[x]`. Baseline build `1036-B10-T0-build.log`; rescore `1044-B10-before-rescore.log` 22/22 identical; named baseline checks `1044-B10-T0-radius.log` both passed. No commit. Verify the dedicated branch contains `8757f88` and the approved
plan; record `git rev-parse --show-toplevel`, `git status --short --branch`
and `git log -3 --oneline`. From repo root (the following helpers are shell
functions for this worktree, not tracked files):

```bash
export UAMC_BUILD_JOBS=2
EVID="$HOME/.local/state/uamc/rewrite-delivery/increment-03-evidence/B10"
RUNS="$HOME/.local/state/uamc/runs"
mkdir -p "$EVID" "$RUNS"
log() { local tag=$1; shift; ./scripts/run-logged.sh "$RUNS/$(date +%H%M)-B10-$tag.log" "$@"; }
log T0-build ./scripts/test-ros.sh --incremental --build-only --ctest-jobs 2
```

Set `WS` from that log's `Incremental output:` line, then `INSTALL=$WS/install`.
Use the same install throughout. With the coordinator's machine slot, set up:

```bash
build() { log "$1"-build ./scripts/test-ros.sh --incremental "$WS" --build-only --ctest-jobs 2; }
check() { # tag, package, CTest regex (sourced overlay for registered tests)
  log "$1" bash -ec 'source /opt/ros/jazzy/setup.bash; source "$1/local_setup.bash";
    ctest --test-dir "$2/build/$3" -R "$4" --no-tests=error --output-on-failure -j2' \
    _ "$INSTALL" "$WS" "$2" "$3"
}
B9B="${EVID%/*}/B9b"
sed "s|^src=.*|src=$PWD/ros2_ws/src/uamc_bringup|" "$B9B/rescore.sh" > "$EVID/rescore.sh"
rescore() {
  log "$1-rescore" bash -ec '
    bash "$1/rescore.sh" "$2" "$1/$3"
    n=0; for f in "$4"/*.json; do
      test -s "$f" && test -s "$1/$3/${f##*/}" && cmp "$f" "$1/$3/${f##*/}"
      n=$((n+1)); done
    test "$n" = 22 && test "$(find "$1/$3" -name "*.json" | wc -l)" = 22
    echo "22/22 same"' _ "$EVID" "$INSTALL" "$1" "$2"
}
rescore before "$B9B/after-merged"
check T0-radius uamc_bringup '^(route_reference_config_test|physical_practice_launch_test)$'
```

The rescore uses the 22 closed B1 recordings, not the old B1 output bytes
(B3/B9 added legitimate verdicts); `B9b/after-merged` is the B9 closeout's
reference. If that evidence or the helper is missing, stop and obtain it,
not a new sim baseline. For T1/T2/T5 use `rescore Tn "$EVID/before"`.
A rescore log needs all 22 nonempty comparable outputs and no scorer errors.
For a fast filter inside the authority gtest use this isolated command (verify
112 is free first; replace with another free domain if needed, not 50 or 97):

```bash
auth() {
  log "$1" env ROS_DOMAIN_ID=112 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    bash -ec 'source /opt/ros/jazzy/setup.bash; source "$1/local_setup.bash";
      "$2/build/uamc_authority/test_terminal_continuity" --gtest_filter="$3"' \
    _ "$INSTALL" "$WS" "$2"
}
```

## T1. Refuse unknown overlay rules (S-38)

Status: `[x]`. Commit `499c819`; red build/check `1044-B10-T1-red-build.log`, `1045-B10-T1-red.log`; green `1045-B10-T1-green-build.log`, `1045-B10-T1-green.log`; `1045-B10-T1-rescore.log` 22/22 identical. Files (`ros2_ws/src/`):
- `uamc_course/src/snapshot.cpp`
- `uamc_course/test/test_course.cpp`

### Tests first

Extend `OverlayValidation` with a `square_course` zone referencing an existing
edge and `type: speed_limt`; expect `overlay.unknown_rule`, zone ID and literal
type. Test a mixed valid + unknown rule list and an off-route/unused zone;
unknown is never ignored. The installed Intermediate and Basic fixtures load
unchanged (fog exported, speed limits preserved; `conflict_area` in Basic).
Keep the existing closed-penalty and bad-speed issues. In the existing
multi-issue fixture with `type: t` add the additional diagnostic assertion,
not a relaxation of the existing assertions.

### Edit

In `CourseSnapshot::build` beside existing zone rule validation, accept exactly
`conflict_area`, `require_clear`, `yield_to_circulating`,
`yield_to_pedestrians`, `yield_to_cross_traffic`, `lane_use`,
`pass_static_obstruction`, `painted_lane`, `speed_limit` and `visibility`.
The first nine are the current practice rule vocabulary (including tags whose
effect is via zone kind/binding or a scored infraction, not a generic rule
engine). Put `visibility` in its own explicit exception, with its reason
(organiser rule unconfirmed, retained as practice metadata/no runtime effect).
Do not accept arbitrary `ignored` metadata or create a second YAML reader.
Reuse `problem` and its accumulated issues; keep empty, closure and speed
validation, leave `overlay.yaml` files and JSON shape untouched. The exporter
failure carries the diagnostic to the launch before side effects.

### Check

```bash
build T1-red;  check T1-red uamc_course '^course_test$'
build T1-green && check T1-green uamc_course '^(course_test|course_route_test|snapshot_json_test)$'
rescore T1 "$EVID/before"
git diff --check
```

Fallback: revert T1 (old validator, unknown rules again require manual review;
do not attest a course with an unknown rule). Commit:

```
course: refuse unknown overlay zone rules (B10 T1)

Co-Authored-By: GPT 6.1 Terra <noreply@openai.com>
```

## T2. Declare providers and require a live camera on route tasks (§5, S-24)

Status: `[x]`. Commit `e45af38`; red `1048-B10-T2-red-build.log`, `1051-B10-T2-red-launch-focused.log`, `1052-B10-T2-red-auth.log`; green `1055-B10-T2-green-build-retry.log`, `1059-B10-T2-green-task.log`, `1059-B10-T2-green-launch.log`, `1107-B10-T2-auth-cases.log`; `1107-B10-T2-rescore.log` 22/22 identical. The first full launch attempt timed out at 180 s; the rerun passed in 302 s. Additional focused cases in `55ad05b`, `1139-B10-followup-auth-final.log`. Files (`ros2_ws/src/`):
- `uamc_task/include/uamc_task/task_definition.hpp`, `uamc_task/src/task_definition.cpp`,
  `uamc_task/test/test_task_definition.cpp`, `uamc_task/uamc_task/tasks.py`
- `uamc_authority/src/motion_authority_node.hpp`, `uamc_authority/src/motion_authority.cpp`,
  `uamc_authority/src/motion_authority_checks.cpp`, `uamc_authority/test/test_terminal_continuity.cpp`
- `uamc_bringup/launch/practice.launch.py`, `uamc_bringup/test/test_course_task_setup.py`,
  `uamc_bringup/test/test_task_registry.py`

### Tests first

1. Registry and emitted JSON: pin the matrix below, aliases, and unchanged
   Basic/Qualification `course_marks`, `state_sources`, references and physical
   flags. Use the normal Basic scene for Basic assembly (`course=''`, not
   the `course:=intermediate` default of the route fixture). Assembly:
   assert actual selected producer, route-only session keys,
   and equality with the parameters handed to authority. Exercise parking,
   signal, roundabout, Intermediate, both non-route tasks, route with
   `camera:=false`, and Intermediate with observation off, real-detector
   selection and oracle selection. Extend `assemble` in `test_course_task_setup.py`
   to take optional overrides applied after its defaults (do not supply two
   `camera` keywords in `launched`). Use a temporary detector YAML like
   `test_observation_session_runs_the_camera_node_and_moves_the_truth_signs_aside`
   (assembly only). Route with no qualifying provider does not arm; the
   assembly still opens for read-only observation/diagnostic purposes.
2. Extend `test_terminal_continuity.cpp` with new suites `RouteReadiness` and
   `RouteCameraContinuity`, using `SignalAuthority`/`ParkingAuthority` feed
   fixtures as applicable. Supply fake node/topic endpoints with the exact
   qualified names and proper message types; use current empty zone/bay
   envelopes, an UNINITIALISED route and **no landmark or signal event** to
   pin Ready, then LOCALISED to pin registration. Cover missing descriptor,
   placeholder, oracle, truth in Physical, wrong producer/duplicate endpoint,
   missing or mismatched periodic envelope (`meta.source`, `.source_id`,
   `.valid`), including a non-oracle `observation_node` endpoint that is silent
   because its detector is idle; pin the positive simulated truth path. Prove a later qualified
   envelope can restore Ready without arming. Keep existing happy-path route
   tests by supplying real fixture inputs, not by opting out of readiness.
3. Image tests: missing and malformed input refuses Ready/Arm; fresh raw
   image makes camera check pass with the lane silent and route feed healthy.
   After active nonzero command, keep all other feeds fresh and freeze image
   delivery (and separately repeat one stamp at normal cadence). Withhold any
   last clean image long enough (e.g. 0.9 s vs 0.5 s, not a single-tick
   assertion). Expect neutral, run-scoped FAULTED reason naming the camera,
   no automatic resume after new frames, and reset/new arm required. Invalid
   and substantially future-stamped images don't qualify; stall/rollback
   remain covered by the existing clock tests.

### Edit

- Add a `Capability` enum and `TaskDefinition::capabilities`, with snake-case
  conversion in `task_definition.cpp`; export string list `capabilities` in
  every `tasks.json` row. Add `tasks.capabilities(name)` (returns a tuple).

  | Task | Required capabilities, in check order |
  | --- | --- |
  | `signal_junction` | `camera_frames`, `route_landmarks`, `signal_state`, `conflict_occupancy` |
  | `roundabout` | `camera_frames`, `route_landmarks`, `conflict_occupancy` |
  | `parking` | `camera_frames`, `route_landmarks`, `bay_occupancy` |
  | `intermediate` | `camera_frames`, `route_landmarks`, `signal_state`, `conflict_occupancy`, `bay_occupancy` |
  | `obstacle_stop`, `basic_heat` | empty (today's readiness stays as-is) |

- In `assemble`, resolve one provider token per required capability from the
  effective graph (never a user override). Save `capability_providers` as
  `{<capability>: <token>}` in route `session.json`, and flatten the same map
  as `capability_providers.<id>` string parameters to `motion_authority` only,
  alongside `session_environment=Simulation`. Do not advertise claims for
  non-route tasks or modify the physical factory. The token is the closed
  adapter ID: its contract identifies node, fixed topic, and expected
  provenance; it is not a free-form node/topic injection interface.

  | Capability | Fixed interface and sim provider selection |
  | --- | --- |
  | `camera_frames` | `camera` when `effective.camera`, else `missing`; raw `/camera/image_raw`, `sensor_msgs/msg/Image`, no `ObservationMeta`. |
  | `route_landmarks` | `truth_observer` on `/perception/landmarks` when it owns that output; otherwise `missing`. Do not count `/sim/truth_landmarks` or Basic's camera landmark feed. |
  | `signal_state` | `truth_observer` on `/perception/signals` when `observation` is off; otherwise `observation_node` (non-oracle) or `oracle` (diagnostic only), never the `/sim/truth_signals` topic. |
  | `conflict_occupancy` | `truth_observer` on `/perception/zones` in the course graph; otherwise `missing`. |
  | `bay_occupancy` | `truth_observer` on `/perception/bays` in the course graph; otherwise `missing`. |

- Authority: consume capability IDs, not task names. In the constructor
  declare only the required tokens (default `missing`), with route
  `session_environment` default `Physical` so an absent environment never
  qualifies truth. Add `capability_blocker(ros_now, check_starting)` behind
  `blocker`, after the clock checks and before reference/scan/recorder checks.
  Refuse `missing`, `placeholder`, `oracle`, unknown or inapplicable tokens
  with `Required capability <id>: <cause>`, and `truth_observer` unless the
  environment is explicitly `Simulation`. B11 adds real adapter entries to
  this fixed mapping, not a new Ready mechanism. No new heartbeat topic.
- On admission (`check_starting`, including a reservation), check each
  typed topic's single DDS publisher via `get_publishers_info_by_topic`
  (expected root node name `truth_observer` or `observation_node` and correct
  ROS type). For `ZoneObservation`/`BayObservation`, also require the latest
  current `Sample` envelope within 0.50 s, `meta.valid`,
  `meta.source == SOURCE_TRUTH` and `meta.source_id == "truth_observer"` for
  that adapter. Require the same envelope check for a non-oracle
  `observation_node` signal provider (`SOURCE_CAMERA`, source ID
  `observation_node`): it publishes a signal envelope for each processed
  detector frame even if no light is seen. A YAML model path with a silent
  detector does not qualify. Keep timestamps and validation results; do not
  copy item arrays. Unknown or empty *items* do not make a healthy envelope
  invalid. For truth `SignalObservation` and `LandmarkEvent`, use the
  endpoint check only at admission: no visible signal/landmark is required
  then. Do not add graph polling to the active control path; runtime typed-item
  holds/route freshness remain with their existing owners. This is a
  launch-owned assembly check, not source authentication or S-9 fusing.
- For `camera_frames`, subscribe once with `rclcpp::SensorDataQoS()` and keep
  `Sample<bool>` of the latest advancing acquisition stamp and frame well-
  formedness (nonempty frame and encoding, positive dimensions and step,
  `data.size()` matching `height * step` in a widened integer). Reject stamps
  failing `current_stamp` on receipt; don't let a future stamp poison later
  healthy frames. No pixel processing, camera frame history, or calibration
  reinterpretation. In *every* blocker call require `current(ros_now, 0.50)`
  and the sample's valid flag, with `Route camera image missing, invalid or
  stale`. Let existing armed fault/neutral logic withdraw permission; leave
  `course_marks`, source joins, raw scan gate, geometry and `TaskState`
  untouched. No change to camera subscriptions for Basic/Qualification.

### Check

```bash
build T2-red
check T2-red-task uamc_task '^task_definition_test$'
check T2-red-launch uamc_bringup '^(course_task_setup_test|task_registry_test)$'
auth T2-red-auth 'RouteReadiness.*:RouteCameraContinuity.*'
build T2-green && check T2-green-task uamc_task '^task_definition_test$'
check T2-green-launch uamc_bringup '^(course_task_setup_test|task_registry_test)$'
auth T2-green-auth 'RouteReadiness.*:RouteCameraContinuity.*:SignalAuthority.*:ParkingAuthority.*:LaneSignalAuthority.*'
rescore T2 "$EVID/before"
git diff --check
```

Fallback: revert T2 as one readiness item, restoring current route sim only;
B11/B12 may not claim readiness without an equivalent gate. Commit:

```
run: qualify route providers and require fresh camera frames (B10 T2)

Co-Authored-By: GPT 6.1 Terra <noreply@openai.com>
```
EOF
## T3. Authority enforces the run deadline (S-27, REQ-RUN-08)

Status: `[x]`. Commit `4740314`; red `1108-B10-T3-red-build.log`, `1109-B10-T3-red-auth.log`; green `1109-B10-T3-green-build.log`, `1110-B10-T3-green-rule.log`, `1112-B10-T3-auth-final.log`. The armed-wait test initially failed from stale fixture motion (`1111-B10-T3-auth-extra.log`, retry `1111-B10-T3-armed-retry.log`); fixture now renews feedback. Extra tests `55ad05b`, `1139-B10-followup-auth-final.log`. No rescore by plan. Files (`ros2_ws/src/`):
- `uamc_authority/src/authority_rules.hpp`, `uamc_authority/src/motion_authority_node.hpp`,
  `uamc_authority/src/motion_authority.cpp`, `uamc_authority/src/motion_authority_checks.cpp`,
  `uamc_authority/src/motion_authority_finish.cpp`
- `uamc_authority/test/test_authority_rules.cpp`, `uamc_authority/test/test_terminal_continuity.cpp`

### Tests first

Add `RunDeadline` cases to `test_authority_rules.cpp` with injected steady
points: zero returns no expiry, positive uses registration time and expires
at equality, later calls cannot renew the absolute expiry. Add a
`RouteRunDeadline` fixture to `test_terminal_continuity.cpp`, based on the
T2 route fixture. Test invalid negative/NaN/infinite/over-3600 parameter;
Arm held longer than the configured duration still allows a fresh Start;
zero leaves a healthy route alive; positive expiry holds neutral while
requests, route/camera, scan, clock and motion remain live. Repeat while
held and across Reserved → Active; keep the same absolute deadline. Test
an accepted Stop before expiry remains CANCELLED, completion before expiry
retains the existing finish gate, a late `/authority/complete_run` cannot
beat a due timeout, and a reset then fresh registration gets a full new
budget. Use injected time for comparisons at equality and ~1 s windows in
the ROS cases, not 20 ms deadlines. Inspect `revoked_run_id`,
`revoked_outcome`, `revoked_reason` and neutral command; the T5 probe covers
mission/action agreement and progress using the real graph.

### Edit

- New authority parameter `run_deadline_s` (double, default `0.0`, finite
  `[0, 3600]`). In `authority_rules.hpp` add pure `run_deadline_at(started_at,
  duration_s)` returning optional steady time point; negative/nonfinite
  settings rejected by construction, with a positive sub-tick duration
  rounded up to at least one steady clock tick. Start at acceptance in
  `register_service()`; use one wall `now` for reservation and run expiry.
  Name the added member of `Reserved` and `Active` `run_deadline`, separate
  from reservation `deadline` and `activated_at`. Copy, never recompute, in
  the matching `receive_intent` transition. If that intent arrives at/after
  deadline, expire rather than activating.
- Private `expire_run_deadline(wall)` examines only the current Reserved or
  Active phase. If due, `revoke(Outcome::FAULTED, "Run deadline expired")`
  and immediately `output(0.0, 0.0, revoked_reason_)`; return true. Call in
  `tick()` after clock/readiness and armed safety-fault evaluation, before
  reservation expiry or `authorize_run()`, and from `receive_intent` before
  promotion. Last existing safety fault can win if it already revoked the
  run; a tick with a due healthy deadline never authorizes travel. The
  existing reserved-with-no-intent timeout still applies if earlier.
- In `terminal_service`, for a matching active Complete check due expiry
  before any finish evidence/dwell work or completion; report the expiry
  reason in the refused reply. Preserve direct operator Stop and scoped
  cancellation/fault semantics (the first serialized revocation is final,
  with late requests for ended identities unable to overwrite it). No
  special finish criteria, no extra terminal publisher, no wire changes.

### Check

```bash
build T3-red
check T3-red-rule uamc_authority '^test_authority_rules$'
auth T3-red-auth 'RouteRunDeadline.*'
build T3-green && check T3-green-rule uamc_authority '^test_authority_rules$'
auth T3-green-auth 'RouteRunDeadline.*:SignalAuthority.*:ParkingAuthority.*'
git diff --check
```

Fallback: leave `run_deadline_s=0` and keep named manual timekeeper/Stop in
rehearsal, or revert T3 before enabling T5. Do not run a declared timed event
with that fallback. Commit:

```
run: enforce the deadline in motion authority (B10 T3)

Co-Authored-By: GPT 6.1 Terra <noreply@openai.com>
```

## T4. Give up a continuous route-rule wait (S-15)

Status: `[x]`. Commit `9a73570`; red `1115-B10-T4-red-build.log` (missing new header); green `1116-B10-T4-green-build.log`, `1117-B10-T4-green.log`. Losing-proposal test `55ad05b`, `1138-B10-followup-mission.log`. No rescore by plan. Files (`ros2_ws/src/`):
- `uamc_mission/include/uamc_mission/route_hold_give_up.hpp` (new)
- `uamc_mission/src/practice_mission.cpp`
- `uamc_mission/test/test_route_hold_give_up.cpp` (new), `uamc_mission/CMakeLists.txt`

### Tests first

In `route_hold_give_up_test`, drive `RouteHoldGiveUp::update(now_ns,
 decision, arbiter)` with explicit ROS nanoseconds and real `TaskDecision` /
`ArbiterResult` shapes. Test each eligible owner/activity below, unchanging
bay wait with occupied→unknown reason change, no expiry at 74 s and expiry
at 75 s, a losing proposal unable to start a timer, owner swap giving a fresh
budget, release at the boundary winning over give-up, travel/no eligible wait
resetting continuity, 0 disabling expiry, backwards time resetting an unexpired
interval, and latch retaining its first reason after clearance. Exclusions:
finish, fault, manoeuvre positioning/direction-change dwell, released Wait
narrative, unavailable route or steering, and a standstill with no selected
course-rule hold. Fresh policy per run must not inherit a fault. Pin the
classification against the currently emitted proposal IDs/narratives, not
English reason substrings.

### Edit

- `uamc_mission/route_hold_give_up.hpp`: small ROS-free `RouteHoldGiveUp`
  (duration in ns, current owner and begin stamp, latched reason). Time only
  when `decision.state == TaskState::Hold` and the arbiter's *winning*
  directive is `HoldDirective::Wait` and its owner/activity is in the table.
  Time from the first selected neutral hold, not from measured standstill;
  keep existing measured-motion dwell semantics. A changed reason for the
  same owner does not restart a still-eligible hold. Reset on a different
  winning owner, ineligible tick, release or time regression before expiry.
  A different activity for the same owner counts as continuous only while
  still eligible. Expiry is final for this run; return the latched reason
  until a new instance is created.

  | `ArbiterResult.hold_owner` | `narrative.activity` |
  | --- | --- |
  | `signal` | `waiting_signal` |
  | `crosswalk` | `waiting_crosswalk` |
  | `stop_line` | `waiting_stop_line` |
  | `roundabout` | `waiting_ring` |
  | `bypass` | `wait_bypass` (only a selected Wait, not a released proposal awaiting standstill) |
  | `lane_obstacle` | `waiting_obstacle` |
  | `parking` | `refused_bay` |

- In `practice_mission.cpp`, declare `route_hold_give_up_s` for route tasks
  only (unwired node default `0.0`, finite `[0, 3600]`). Make a fresh policy
  at real run admit. In the route drive path, feed the final Tick/outcome
  after the no-steering travel fallback (which does not have a winning
  eligible Wait). Preserve existing handler decisions until expiry. If the
  policy expires, set `decision.state=TaskState::Fault` and `decision.speed_mps=0`
  before `publish_command`, and publish `TaskState.STATE_FAULT`, `phase=faulting`,
  `reason=Hold give-up: <reason at expiry>`, `FINISH_NOT_REACHED` and
  `reverse_allowed=false`; call existing `request_terminal(Terminal::Fault,
  reason)`. Reuse the already-issued route progress and fault result path;
  never send Complete. Preserve the original arbiter proposals/hold reason
  in the decision trace on the expiry tick. On subsequent ticks pass the
  latched reason to `TaskRunner::tick`'s existing `evidence_fault` seam so
  no handler can release motion while awaiting authority confirmation.
  Authority already revokes on received `STATE_FAULT`; its other sensor
  faults and the independent deadline remain authoritative. Do not change
  the shared runner, the per-rule handlers or qualification/basic paths.

### Check

```bash
build T4-red
check T4-red uamc_mission '^route_hold_give_up_test$'
build T4-green && check T4-green uamc_mission '^(route_hold_give_up_test|task_runner_test|yield_handler_test|route_bypass_test|parking_handler_test|signal_handler_test)$'
git diff --check
```

Fallback: set `route_hold_give_up_s=0` and keep timely operator Stop (or
positive overall deadline); revert T4 if its active path fails. Commit:

```
mission: end a persistent route-rule hold with its reason (B10 T4)

Co-Authored-By: GPT 6.1 Terra <noreply@openai.com>
```

## T5. Record both practice limits and add focused smoke assertions

Status: `[x]`. Commit `0e5ac49`; red `1118-B10-T5-red.log`; green `1119-B10-T5-green-focused.log`, `1133-B10-T5-final-syntax.log`; integrated gate `1120-B10-T5-gate.log` passed 2544 tests, 0 failures, 5 skipped; `1131-B10-T5-rescore.log` 22/22 identical. Probes are unrun pending coordinator after-merge sims. Files (`ros2_ws/src/`):
- `uamc_bringup/launch/practice.launch.py`, `uamc_bringup/test/test_course_task_setup.py`
- `uamc_bringup/test/parking_smoke.py`, `uamc_bringup/test/signal_smoke.py`

### Tests first

Bag-free launch assembly using `test_course_task_setup.py` first: absent
arguments resolve `run_deadline_s=0.0`, `route_hold_give_up_s=75.0` on every
route task (not named per task); numbers round-trip to parameters and the
record; zero disables either limit; malformed, `nan`, `inf`, negative and
above 3600 rejected before lock/record creation. For Basic and Qualification
no `run_limits` field or parameters, and explicitly supplied overrides refused
(on physical too, before drivers/calibration). Existing fixture stays
byte-for-byte. Add live assertions below before wiring the settings; their
execution belongs to the coordinator, not the red-first bag-free run.

### Edit

1. Add `DeclareLaunchArgument` entries for `run_deadline_s` and
   `route_hold_give_up_s`, blank means no override. In `assemble` reject
   either nonblank argument on physical (before `assemble_physical`) or
   non-route, including an explicit zero there. On simulation routes parse
   and bound once as decimal seconds, finite `[0,3600]`; invalid values
   identify the parameter and precede side effects. Save in route
   `session.json`:

   ```json
   {"run_limits": {"run_deadline_s": 0.0, "run_deadline_clock": "steady",
                   "route_hold_give_up_s": 75.0, "route_hold_give_up_clock": "ros"}}
   ```

   Feed the resolved first duration only to `motion_authority`, the second
   only to `practice_mission`. Do not rewrite `route_rules` (scorer-owned
   context), add topics or change replay. Legacy sessions without
   `run_limits` remain readable and imply only that no settings were recorded.
2. Reuse `parking_smoke.py::trial` and `signal_smoke.py::run_smoke`'s existing
   `--launch-arg NAME=VALUE`. For parking's normal free/occupied/uncertain
   scenarios with defaults, keep existing outcomes and scorer trace. Only
   with explicit short test limits, add two branches: `free` with deadline
   waits for a permitted nonzero drive, then authoritative timeout;
   `occupied` with short hold give-up waits for `refused_bay`, verifies
   stopped hold, then give-up instead of `stop_from_other_client`. Assert
   expected reason, matching session/arm/run identity (arm/run on the
   result, revoked run on authority), result progress available and equal
   between the action and bag result, immediate neutral authorization at
   revocation and later measured standstill. Follow with one late rejected
   Start on the same arm and observe no new result/no permission. Use an
   action result subscription/future and the existing probe fields, not a
   new CLI. Capture hold times, reason, settled speed and IDs in `check.json`;
   bound waits with generous windows, not exact sim-vs-wall equality.
3. Add two pre-Arm smoke branches to the existing probes: `parking` with
   recorded `capability_providers.camera_frames=missing` (`camera:=false`),
   and `signal_junction` with `capability_providers.signal_state=oracle`
   (the existing oracle flags). Wait for the named refusal, try Arm once,
   prove rejection, no run/no permission and neutral. Do not depend on
   recorder waiting for a missing camera topic to settle. Write the observed
   blocker to `check.json`. The oracle launch's existing cleanup deletes its
   bag: preserve that rule. These probes prove refusal only, not camera
   accuracy. T2 node cases cover the mid-run freeze and matching provider
   variations without extra Gazebo runs. Expected early results/refusals
   are **probe-only**; do not send them to the unchanged finish scorers or
   add them to a suite default.

### Check

```bash
check T5-red uamc_bringup '^course_task_setup_test$'
log T5-green-syntax python3 -m py_compile ros2_ws/src/uamc_bringup/test/{parking,signal}_smoke.py
log T5-gate ./scripts/test-ros.sh --incremental "$WS" --ctest-jobs 2 \
  --packages-above uamc_course uamc_task uamc_authority uamc_mission uamc_bringup
rescore T5 "$EVID/before"
git diff --check
```

That is the branch's **one** `--packages-above` gate. If a shard fails, rerun
just that shard alone via `check`, not the whole gate; report the original and
retry. Fallback: revert just T5 to leave both duration options unwired/off,
with readiness and overlay validation intact. Commit:

```
bringup: bind and record route run limits (B10 T5)

Co-Authored-By: GPT 6.1 Terra <noreply@openai.com>
```

## T6. Interface and decisions

Status: `[x]`. Commit `05e2554`; `git diff --check` passed. Kind: **docs**. Files:
- `docs/design/interface-control.md`
- `docs/wiki/2026-12-10-increment-03-decisions.md`
- `ros2_ws/src/uamc_task/README.md`
- `ros2_ws/src/uamc_authority/README.md`
- `ros2_ws/src/uamc_course/README.md`
- `ros2_ws/src/uamc_mission/README.md`
- `ros2_ws/src/uamc_bringup/README.md`

Describe IF-COURSE unknown-rule refusal/visibility exception, required
capabilities, provider qualification vs item visibility, raw camera vs B8
lane evidence, and IF-RUN clock, registration, measured stop distinction,
terminal codes/reasons and settings. Replace the stale IF-COURSE interface
review bullet about no deadline field with the authority/session convention;
do not claim an official time limit or a new wire field. Add a dated decision
record with confirmed choices, S-33 and S-29 carry, exact activation/revert
rules, and unresolved fitness on the car. Update the package contract at each
owner and include the launch arguments in bringup's sim-only run commands.
Check `git diff --check`; commit:

```
docs: record route readiness and run-limit contracts (B10 T6)

Co-Authored-By: GPT 6.1 Terra <noreply@openai.com>
```

## Limits (record, do not fix)

- No fog implementation or organiser timing/start-lamp rules, no start
  search, no object-class or occupancy adapters. S-38's unknown-type refusal
  is implemented; compatibility fog metadata remains an open organiser rule.
- No assurance of detector accuracy or physical latency. DDS provenance is
  about a known, single launch-owned provider; no trust of truth on the car
  and no inference of visibility from a healthy process. The next acceptance
  test is B11's detector-in-loop Intermediate with truth off; B12 owns live
  physical configuration and commissioning. Keep B8's camera stop bars off.
- Hold give-up does not cover authority-only vetoes or general simulator
  stalls. It purposely does not diagnose dead reckoning, route geometry or
  recorder discovery. The overall deadline is the catch-all when enabled.

## After merge (coordinator)

Reuse one install of the merged checkpoint (`I` is its install path; if
needed build once with `log merged-build ./scripts/test-ros.sh --incremental
--build-only --ctest-jobs 2`). Run sequentially in domain 50. Use the T0
`log` helper with `EVID` pointing to B10 evidence. Scored cases use the
existing harness; deliberately non-completing probes bypass the scorer.

```bash
log sim-quick ./scripts/test-sim.sh quick --install-base "$I" --domain 50 --evidence-dir "$EVID/sim-quick"
log sim-route-healthy ./scripts/test-sim.sh parking --cases free --install-base "$I" --domain 50 \
  --evidence-dir "$EVID/sim-parking-free"
probe() { # label, smoke script prefix, scenario, evidence parent, launch args
  local label=$1 suite=$2; shift 2
  log "$label" env ROS_DOMAIN_ID=50 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    bash -ec 'source /opt/ros/jazzy/setup.bash; source "$1/local_setup.bash";
      script=$2; shift 2; python3 "ros2_ws/src/uamc_bringup/test/${script}_smoke.py" "$@"' \
    _ "$I" "$suite" "$@"
}
probe sim-no-camera parking free "$EVID/sim-no-camera" --launch-arg camera=false
probe sim-placeholder signal green "$EVID/sim-placeholder" \
  --launch-arg detector=true --launch-arg observation=true --launch-arg oracle_detections=true
probe sim-deadline parking free "$EVID/sim-deadline" --launch-arg run_deadline_s=6
probe sim-give-up parking occupied "$EVID/sim-give-up" \
  --launch-arg route_hold_give_up_s=6 --launch-arg run_deadline_s=0
log sim-daemon-stop env ROS_DOMAIN_ID=50 bash -ec 'source /opt/ros/jazzy/setup.bash; ros2 daemon stop'
```

| Check | Pass |
| --- | --- |
| `quick` | Qualification and Basic nominal unchanged. |
| `parking free` | Healthy camera + sim truth providers qualify, normal B9c bay finish and score. |
| No camera | Route reports missing camera and refuses Ready/Arm without motion. |
| Oracle provider | Named signal capability refusal, no Arm/no run; no oracle bag kept. |
| Deadline | One result `Run deadline expired`, nonzero last progress, neutral authorization, no resume. |
| Give-up | No bay entry requested; hold expires with original bay reason, no operator Stop, never represented as parked. |

Unknown-rule refusal happens before Gazebo and is proved in T1; no extra world
run for it. Do not rerun all Intermediate or existing signal/roundabout suites
here. On a failure reproduce the case alone once in a fresh evidence path;
record marginal sim values and use the package/unit evidence to distinguish
an actual policy failure. Wider integrated coverage remains B14.

## Close

Tick tickets with commits, exact red/green and rescore logs, the one integrated
gate and items reverted. Coordinator reviews before merge, appends the B10
record and coverage dispositions to the current post-T12 plan, and records
S-33 as awaiting the 16 Dec officials and S-29's explicit B11 activation
condition. Do not tick unknown scope as proven: include which capabilities
used truth, the narrow hold policy, runtime expiry traces, known reds/flakes,
remaining organiser decisions, B11/B12 handoff and B14 checks. No car tag
moves on this evidence.

## Implementation evidence and remaining review (2026-12-14)

Coordinator approved the extra test-only commit `55ad05b` after T6, a deviation
from one commit per ticket, to add T2–T4 edge cases. Its focused authority and
mission builds/tests are `1137-B10-followup-auth-build.log`,
`1139-B10-followup-auth-final-build.log`, `1139-B10-followup-auth-final.log`,
`1138-B10-followup-mission-build.log`, `1138-B10-followup-mission.log`. The
integrated gate predates this test-only commit and the oracle smoke cleanup;
the latter was syntax-checked, not exercised live. No Gazebo ran on the branch.

The late Complete case checks an already observed expiry, not an injected exact
service-vs-timer serialization boundary; the coordinator's probes still must
check mission/action result agreement and actual measured stop. The camera
checks use simulated inputs; truth supplies route landmarks, zones, bays and
(default) signals. B11 must replace and qualify providers; B12 owns physical
commissioning, and B14 the broader gate. S-33 awaits the 16 December officials;
S-29 remains off until B11's qualified car-class writer and integration test.
No physical readiness or official deadline is established.
