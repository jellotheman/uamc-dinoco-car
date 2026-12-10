# Thermo-nuclear review fix plan

2026-12-05. Clear all nine findings from the
[whole-codebase review](../reviews/2026-12-05-v2-thermo-nuclear-review.md)
at `af72359`. The review's **Fix groups and starting points** section groups
the findings and gives each one an effort size and a starting pointer. This
plan turns those groups into an ordered run of Chief of Staff delegation
rounds.

## How this runs

Chief of Staff delegates each group to one fresh background subagent with a
narrow brief and context pointers, then records what it taught us in the
[wiki](../../wiki/index.md). The groups run **strictly one at a time** —
never a fan-out over all nine findings. **Large** findings run alone as
their own round. A group is finished only when its verification passes,
its row is ticked in the review table, and its wiki entry exists.

- **Workspace.** Worktree `/home/sreer/projects/uamc-v2`, branch `v2`,
  ROS 2 Jazzy and Gazebo Harmonic from `ros2_ws`. Preserve the unstaged
  review and wiki files. No commits, pushes, or physical actuation without
  separate authorization.
- **Briefs.** Each brief points at the review finding, its *Possible fix*
  list, and its *Start here* pointers. A subagent implements that list and
  its tests; it does not redesign outside the finding.
- **Verification baseline.** Follow the
  [testing guide](../../guides/testing.md): `./scripts/test-ros.sh` for every
  ROS change; `./scripts/test-sim.sh quick` (and `basic`/`qual`/`all` where
  noted) for live runtime rounds (Rounds 1–4, 6, 8); `./scripts/test-replay.sh`
  for Round 4 replay isolation; `./scripts/test-firmware.sh` (host C++17 +
  Python suite and both ESP32 `arduino-cli` variants against core 3.3.7) for
  Round 5; and `./scripts/test-scorer-compat.sh` **only** for Round 7 (Scoring)
  when modifying `score_basic`/`score_practice` or archived `.msg` schemas.
  Archived scorer comparison checks frozen S6/S7 bags only; it does not test
  live driving code.
- **Bookkeeping after each group.** Tick the matching row(s) in the review
  table's new **Done** column, add a dated wiki page for the result, and
  link it from the wiki index. Pause and check in with the user before
  briefing the next group.

## Order and rounds

The review's sequencing note puts the geometry fixes and the terminal
result fix first, allows the replay lock after those, and leaves the three
large refactors (bypass reference, authority phase ownership, scoring) as
the bigger changes. The Operator round (Round 8) comes after Rounds 3 and 6
because its final tests must include the result and Stop behavior that the
Run control rounds establish. **Round 7 (Scoring) is deferred until last**
(after Rounds 6 and 8), so all live runtime fixes land and are verified with
`./scripts/test-sim.sh` before refactoring the offline scorers.

| Round | Group | Findings | Size | Runs |
| --- | --- | --- | --- | --- |
| 1 | Geometry A | 1 | Small | alone |
| 2 | Geometry B | 2 | Large | alone |
| 3 | Run control A | 3 | Small + Medium | alone |
| 4 | Launch | 4 + 8 | Medium pair | together |
| 5 | Firmware | 5 | Small + Medium | together |
| 6 | Run control B | 7 | Large | alone |
| 8 | Operator | 9 | Medium | alone, after rounds 3 and 6 |
| 7 | Scoring | 6 | Large | alone, deferred until last (after rounds 6 and 8) |

### Round 1 · Geometry A — finding 1 (Small)

The stopping assessment accepts an invalid transform and returns `Clear`.
Reuse the shared transform and footprint checks that the path and region
assessments already run, and check that the curvature value is finite before
calculating stopping distance. Keep the three calculations separate.
Test invalid rotations, non-finite inputs, invalid footprints, and valid yaw
angles, and re-check contact distance, scan coverage, and clearance against
the existing assessment test results.

Brief pointers: [assessment.cpp stopping entry](../../../ros2_ws/src/uamc_assessment/src/assessment.cpp),
[shared geometry checks](../../../ros2_ws/src/uamc_assessment/src/assessment.cpp),
[test_assessment.cpp](../../../ros2_ws/src/uamc_assessment/test/test_assessment.cpp).

### Round 2 · Geometry B — finding 2 (Large, alone)

The bypass can steer with a newer lane alignment than the one its stored
path was cleared against. Store the path, checked alignment, source times,
and departure position together; use the checked alignment at departure or
re-check clearance when the alignment changes; set limits for alignment
changes during the bypass; and calculate bypass distance from one
departure position. Test an alignment change at standstill, missing or stale
sensor data, and all Basic Heat cases. Motion authority's per-request
stopping check stays independent. Use the assessment tests from Round 1 as
the base.

Brief pointers: [basic_course.cpp](../../../ros2_ws/src/uamc_mission/src/basic_course.cpp),
[basic_policy.cpp](../../../ros2_ws/src/uamc_mission/src/basic_policy.cpp),
the mission package tests, and the [Basic Heat evidence](../../wiki/2026-12-04-basic-heat-rehearsal.md).

### Round 3 · Run control A — finding 3 (Small + Medium)

The ROS action status can read `CANCELED` while the mission payload and
topic say `FAULTED`. First select the ROS action status from the result that
motion authority confirms, accounting for the ROS goal state when a direct
Stop ends a run. Then replace the three request slots with one pending
operation holding identity, request handle, and deadline, keeping the
separate Start-registration timeout. Test fault before cancellation,
cancellation before fault, late replies, direct Stop, and a later run in the
same session; confirm the result is published once.

Brief pointers: [practice_mission.cpp](../../../ros2_ws/src/uamc_mission/src/practice_mission.cpp),
[terminal_driver.cpp](../../../ros2_ws/src/uamc_mission/src/terminal_driver.cpp),
[motion_authority.cpp old-run check](../../../ros2_ws/src/uamc_authority/src/motion_authority.cpp),
the mission and authority tests, and the isolated Jazzy test from the review.

### Round 4 · Launch — findings 4 + 8 (Medium pair)

Two replays can share ROS domain 97 and mix observations, and the combined
launch can feed Gazebo settings that differ from the session file. Give one
replay process a lock on the reserved domain; use the same domain format
and reservation checks in both live launch files. Use the validated session
file for all selections in the combined launch and keep launch arguments
only for the standalone simulator. Test a second replay attempt, lock
release after failure, isolation from a separate live run, and differing
values in launch arguments versus the session file, checking the world,
sensor bridges, and recorded settings for the selected case.

Brief pointers: [replay.launch.py](../../../ros2_ws/src/uamc_bringup/launch/replay.launch.py),
[practice.launch.py](../../../ros2_ws/src/uamc_bringup/launch/practice.launch.py),
[practice_sim.launch.py](../../../ros2_ws/src/uamc_sim/launch/practice_sim.launch.py),
[replay contract](../../design/interface-control.md#if-replay), and the bringup and sim tests.

### Round 5 · Firmware — finding 5 (Small + Medium)

The firmware never retries `Wire.begin` after a startup failure, and the Pi
decoder can save a rejected wheel reading as the next baseline. First fix
the decoder: clear its own baseline on error and save a new one only after
validation. Then use one state to manage bus setup and retries, bounding
each attempt so the PWM watchdog stays on schedule, and let the main loop
own the serial writes. Add the repeatable host test harness the firmware
plan calls for (simulated I2C, UART, PWM) and test startup failure and
recovery, invalid input, clock resets, missed samples, encoder wrap, and
watchdog expiry. Keep the two clocks, checksums, actuator output disabled
by default, and the optional bench build. Vehicle tests stay out of scope.

Brief pointers: [dinoco_esp32.ino](../../../ros2_ws/src/uamc_firmware/dinoco_esp32/dinoco_esp32.ino),
[capture.py](../../../ros2_ws/src/uamc_firmware/capture.py),
[firmware README](../../../ros2_ws/src/uamc_firmware/README.md),
[firmware plan](2026-12-05-dinoco-esp32-sensor-streams.md).

### Round 6 · Run control B — finding 7 (Large, alone)

Motion authority spreads one run phase across `armed`, `faulted`, message
identities, and a pending ID, with the reservation deadline and active run
evidence in separate fields. Give each phase its own data: store the
deadline in the reserved phase, the candidate and finish evidence in the
active phase, and discard both when the phase ends. Keep the existing ROS
status messages and the retained terminal result. Record the current
callback order and revision changes before the refactor, then test Stop
during registration, reservation expiry, readiness, reset, the retained
result, and the timing of neutral. Keep the separate source-age, receipt-age,
and clock-advancement checks.

Brief pointers: [motion_authority_node.hpp](../../../ros2_ws/src/uamc_authority/src/motion_authority_node.hpp),
[motion_authority.cpp](../../../ros2_ws/src/uamc_authority/src/motion_authority.cpp),
[motion_authority_checks.cpp](../../../ros2_ws/src/uamc_authority/src/motion_authority_checks.cpp),
and the authority continuity test.

### Round 7 · Scoring — finding 6 (Large, alone, deferred until last after Rounds 6 & 8)

Run this round **last**, after Rounds 6 and 8 are verified on live simulation,
since this refactor touches only offline scoring (`score_basic`,
`score_practice`) and shared archive helpers.

Basic scoring shares data through implicit dictionary steps and joins
receipt times to messages by list position. Move the bag reader and scoring
geometry into Python modules that both commands import; store each message
with its receipt time and keep production and acquisition times in their
message fields; read probe inputs separately from bag evidence; define each
scenario's expected results in one place; return explicit results from the
course, hold, terminal, and geometry checks; and write the same report
format at the end. Split the 959-line `score_basic` before the next
scenario is added. Verify with `./scripts/test-ros.sh`,
`./scripts/test-sim.sh basic` (or `all`), and `./scripts/test-scorer-compat.sh`
against the retained S6/S7 baseline; test stale evidence, missing fields, and
changed receipt order. Scoring stays independent of live motion decisions.

Brief pointers: [score_basic](../../../ros2_ws/src/uamc_bringup/scripts/score_basic),
[score_practice](../../../ros2_ws/src/uamc_bringup/scripts/score_practice),
[basic_smoke.py](../../../ros2_ws/src/uamc_bringup/test/basic_smoke.py),
the bringup tests, and the archived S6/S7 bags.

### Round 8 · Operator — finding 9 (Medium, after Run control)

The Qt view tracks one operator request across a deadline, callback,
request number, arm ID, and flag, so a timeout can still confirm Start, and
V2 data lands in old ROS message types with only some fields set. Give the
live view one state for pending services and for Start awaiting
confirmation; keep direct Stop available when status is stale; and convert
old and new ROS messages to the same display data types. Test late replies,
repeat attempts for the same arm, confirmation from authority or result,
unavailable services, and Stop replacing an earlier request, running the
state tests without the Qt window. Include the result and Stop behavior
established in Rounds 3 and 6.

Brief pointers: [practice_view.cpp](../../../ros2_ws/src/uamc_operator/src/practice_view.cpp),
the operator package tests, and the run-control results from Rounds 3 and 6.

## Finishing

After Round 7 (the final round), run the full verification sweep once more
(`./scripts/test-ros.sh`, `./scripts/test-sim.sh all`,
`./scripts/test-replay.sh`, `./scripts/test-firmware.sh`, and
`./scripts/test-scorer-compat.sh`), tick every review row, close the review's
sequencing note with a dated wiki entry, and ask the user about committing the
whole run.