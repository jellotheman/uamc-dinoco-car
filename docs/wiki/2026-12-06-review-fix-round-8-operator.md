# Review fix round 8 on 2026-12-06

On 2026-12-06, the Chief of Staff worker, read-only reviewer, and supervisor
verified the
[Operator round](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md#round-8--operator--finding-9-medium-after-run-control),
covering
[Qt operator request state and unified display types (finding 9)](../development/reviews/2026-12-05-v2-thermo-nuclear-review.md#9-medium--the-qt-view-stores-one-operator-request-in-many-fields).
The base was `5b60d64` on `v2`. At acceptance, Round 8 was unstaged.

## Decisions

- **Single explicit operator request state
  (`ros2_ws/src/uamc_operator/src/operator_state.{hpp,cpp}`):**
  Replaced the scattered request fields in `PracticeView`
  (`pending_operation_`, `retire_service_`, `operation_id_`,
  `attempted_arm_`, `start_unresolved_`) with a Qt-free `OperatorState`
  state machine owning
  `std::variant<Idle, PendingService, PendingStart, AwaitingStartConfirmation>`
  and explicit `blocked_start_arm_id_` tracking.
  - `PendingService` owns the monotonic request ID, label, start timestamp,
    `direct_stop` flag, and retire callback; timing out after 2 s retires
    the service request and transitions to `Idle`, ignoring late or
    wrong-session replies.
  - `PendingStart` transitions to `AwaitingStartConfirmation{arm_id}` on
    2 s timeout (unblocking `Arm`/`Reset` while keeping repeat `Start`
    for the same `arm_id` blocked) and ignores late rejections. Explicit
    goal rejection while still `PendingStart` clears
    `blocked_start_arm_id_` so the operator can retry `Start` for that arm.
  - Both `PendingStart` and `AwaitingStartConfirmation` confirm via
    matching live authority (`arm_id` match + non-empty `run_id`) or a
    confirmed mission result (`COMPLETED`, `CANCELLED`, or `FAULTED`,
    aligned with Rounds 3 and 6).
  - Direct `Stop` stays always enabled, contacts `/authority/stop` using
    the effective setup `session_id` even when authority status is
    missing, stale, or faulted, and supersedes any earlier pending
    service, pending Start, or awaiting-confirmation Start (invoking the
    retired service callback).
- **Unified display data types
  (`ros2_ws/src/uamc_operator/src/display_data.{hpp,cpp}`):**
  Added `AuthorityDisplay`, `MissionDisplay`, `StoppingDisplay`,
  `DriveRequestDisplay`, and `AuthorizedDriveDisplay` containing only the
  fields displayed/checked by `PracticeView`, with `to_display(...)`
  overloads converting both Legacy (V1) and Current (V2) ROS messages
  into the exact same types so V2 messages never leave partial V1-only
  fields populated with defaults. Preserved all ROS topics, QoS profiles,
  parameters (`settings_path`, `replay`, `legacy_replay_topics`,
  `capture_end_reason`), and `PracticeView` UI behavior.
- **Headless gtest suite (`ros2_ws/src/uamc_operator/test/test_operator_state.cpp`):**
  Extracted `operator_core` as a non-Qt static library in `CMakeLists.txt`
  and added 11 deterministic headless gtests (zero Qt linkage) covering
  late replies, late Start rejections, repeat Start attempts for the same
  arm, Start confirmation from authority and mission results across all
  three outcomes, unavailable services/action server, direct Stop when
  stale or faulted, Stop replacing earlier requests, mission result
  retention, and V1/V2 display conversion parity.

## Evidence

- **Clean ROS Jazzy check (`./scripts/test-ros.sh`):** All 9 ROS packages
  built cleanly; **273 tests passed** (0 errors, 0 failures, 0 skipped),
  including all **11 tests** in `uamc_operator` (`test_operator_state`).
- **Isolated replay check (`./scripts/test-replay.sh`):** **PASS** —
  isolated replay verification succeeded on domain 97 alongside live
  isolation on domain 108 (`historical_commands=1024`,
  `valid_recomputed_lanes=289`, `history` confirmed).
- **Live Gazebo simulation quick smoke (`./scripts/test-sim.sh quick`):**
  **PASS (2/2)** — `qual nominal` (`geometry_pass=true`, clearance
  `0.212m`) and `basic nominal` (`pass=true`, `progress=5.48m`).
- **Independent read-only review (`reviewer`,
  `google-flex/gemini-4-hydrogen-flex:medium`):** Verdict **PASS** —
  verified single-variant state ownership, callback/timeout safety,
  V1/V2 display conversion parity, run-control alignment, and zero Qt
  linkage in `operator_core` / `test_operator_state`.

## Remaining gaps

- Live Qt window rendering/interaction was not exercised interactively in
  this headless environment (compile-verified; state and conversions
  tested headlessly). Physical vehicle commissioning remains out of scope.
- Only **Round 7 (Scoring, finding 6)** remains open before the final
  full verification sweep.
