# UAMC v2 whole-codebase thermo-nuclear review

**2026-12-05 | Reviewed commit `af72359628d404870eb2beb482758174bc6e2753`**

The two geometry findings have the highest priority before physical trials
or Intermediate Heat work. The stopping assessment reported clear space
with an invalid transform. Basic Heat can steer with a different lane
alignment from the one used to check the bypass. Both problems already
existed at `6525bf63`. The new firmware needs better recovery and repeatable
tests before ROS uses its wheel data for odometry.

## Scope

Three reviewers examined all tracked implementation files in the
`v2` repository. This included nine ROS packages, the Arduino firmware,
the Pi reader, configuration, launch files, message definitions, and tests.
The lead reviewer checked interfaces between packages and ran the workspace
tests again. The comparison point was `origin/v2` at
`6525bf63e840797a5e1eb1d346e62d8a0852c3e6`. The review scope covered
tracked source files and excluded build output and local Pi sessions.

| Area | Files and functions |
| --- | --- |
| Motion | Motion authority, run results, mission, bypass, geometry assessment, lane tracker, and ROS messages |
| Workflow | Bringup, recorder readiness, replay, scoring, simulation adapter, Qt operator view, and tests |
| Sensing and simulation | Camera and LiDAR processing, Gazebo worlds and bridges, vehicle Xacro and profiles, ESP32 firmware, and Pi reader |

All implementation files have fewer than 1,000 lines. The largest files are
`score_basic` at 959 lines, the authority continuity test at 677 lines, and
the Qt view at 656 lines. These files had the same lengths at `6525bf63`.
The recent cleanup kept the same run identity checks, request order, and
replay topics. The firmware findings apply to the code added in `a5c94d8`.

## Findings

### 1. High · The stopping assessment can accept an invalid transform

The stopping assessment checks the scan format and two tilt conditions.
The path and region assessments also check that the rotation matrix is
valid and that the coordinate frame is right-handed. A standalone C++ test
sent the same full scan to the stopping and path assessments. Both returned
`Clear` with a valid transform. With an invalid rotation matrix, stopping
returned `Clear` and path returned `Unknown`.

The stopping calculation can treat an infinite ray distance as part of
the initial footprint. The live nodes get the transform from tf2 in normal operation.
The test reproduced the problem at the assessment library interface.
[Shared geometry checks](../../../ros2_ws/src/uamc_assessment/src/assessment.cpp#L142) ·
[Stopping assessment](../../../ros2_ws/src/uamc_assessment/src/assessment.cpp#L364) ·
[Path assessment](../../../ros2_ws/src/uamc_assessment/src/assessment.cpp#L479)

**Possible fix**

- Use the existing transform and footprint checks in each assessment.
- Check that the curvature value is finite before calculating stopping distance.
- Keep the separate calculations for stopping distance, path coverage, and region coverage.
- Test invalid rotations, non-finite inputs, invalid footprints, and valid yaw angles.
- Check the contact distance, scan coverage, and clearance against the existing test results.

### 2. High · The bypass can use clearance for a different path

`BasicCourse` stores the path that it checks for clearance. It makes a new
path when the car moves far enough or enters a new standstill. Steering
uses the latest lane alignment. Thus, a change in the lane alignment can
change steering while the stored path stays the same.

The published state gives the scan time from the clearance check and
the time of the latest course image. The time of the lane observation
that defined the checked path is missing. A component test kept the
progress value constant and changed the lane alignment. The stored path gave `Clear`. The new path
gave `Occupied` with the same obstacle. Motion authority still checks
stopping distance for each actual steering request.
[Candidate path and clearance](../../../ros2_ws/src/uamc_mission/src/basic_course.cpp#L255) ·
[Tracking and published state](../../../ros2_ws/src/uamc_mission/src/basic_course.cpp#L343) ·
[Bypass policy](../../../ros2_ws/src/uamc_mission/src/basic_policy.cpp#L221)

**Possible fix**

- Store the path, checked alignment, source times, and departure position together.
- Use the checked alignment at departure, or check clearance again before departure if the alignment changes.
- Set limits for changes in alignment during the bypass.
- Calculate the distance into the bypass from one departure position.
- Test a change in lane alignment at standstill, missing or stale sensor data, and all Basic Heat cases.
- Keep the independent stopping check for each steering request.

### 3. Medium · The ROS action status can disagree with the run result

The mission can accept a cancellation before it receives a fault that
motion authority already recorded. Motion authority rejects the cancellation
because the run has ended. The mission sets the result to `FAULTED`.
However, it checks the ROS cancellation state first to select the action
status. An isolated Jazzy test used a simulated authority service and no
command sink. The test returned ROS status `CANCELED` with both the
action payload and the mission topic set to `FAULTED`.
[Cancel admission](../../../ros2_ws/src/uamc_mission/src/practice_mission.cpp#L133) ·
[Authority check for old runs](../../../ros2_ws/src/uamc_authority/src/motion_authority.cpp#L265) ·
[Result publication](../../../ros2_ws/src/uamc_mission/src/practice_mission.cpp#L444)

**Possible fix**

- Select the ROS action status from the result that motion authority confirms.
- Account for the ROS goal state when a direct Stop ends a run without an action cancellation.
- Store the identity, request handle, and deadline in one pending operation.
- Keep the separate timeout for Start registration.
- Test fault before cancellation, cancellation before fault, late replies, direct Stop, and a later run in the same session.
- Confirm that the mission publishes the result once after it receives the required authority status.

[Request and reply handling](../../../ros2_ws/src/uamc_mission/src/practice_mission.cpp#L173) ·
[Terminal confirmation](../../../ros2_ws/src/uamc_mission/src/terminal_driver.cpp#L35)

### 4. Medium · Two replays can share a ROS domain and mix observations

Each replay starts a clock in ROS domain 97. The replay launch has no lock
to give one process control of that domain. The viewer checks the session ID
for result and status messages. The viewer receives camera, LiDAR, lane, and
simulation ground-truth data on shared topics. Two replays can then mix
observations. The design specifies one clock per replay graph.

The live launch and the standalone simulator read the domain ID in
different places. This finding comes from a source review.
[Replay launch](../../../ros2_ws/src/uamc_bringup/launch/replay.launch.py#L70) ·
[Viewer inputs](../../../ros2_ws/src/uamc_operator/src/practice_view.cpp#L306) ·
[Replay contract](../../design/interface-control.md#if-replay) ·
[Live domain selection](../../../ros2_ws/src/uamc_bringup/launch/practice.launch.py#L92) ·
[Simulator domain lock](../../../ros2_ws/src/uamc_sim/launch/practice_sim.launch.py#L48)

**Possible fix**

- Give one replay process a lock on the reserved domain.
- Use the same domain format and reservation checks in both live simulation launches.
- Test a second replay attempt, lock release after failure, and isolation from a separate live run.
- Keep native playback for old and new bags.
- Keep type and hash checks, read-only playback, and the separate topics for recorded drive commands.

### 5. Medium · The firmware cannot retry bus setup after a startup failure

The firmware calls `Wire.begin` once. If this call fails, both sensor
streams report invalid data until the controller restarts. The IMU retry
path checks the same flag as the sensor read functions. The implementation
plan specifies recovery after a bus failure.

The Pi decoder also saves the next wheel baseline before it verifies that
the angle agrees with the change in counts. A direct decoder test showed
that the next rate can use a rejected reading. The capture command resets
the baseline when it catches an error. The result applies to callers that
use the decoder directly.
[Bus startup](../../../ros2_ws/src/uamc_firmware/dinoco_esp32/dinoco_esp32.ino#L221) ·
[IMU retry](../../../ros2_ws/src/uamc_firmware/dinoco_esp32/dinoco_esp32.ino#L121) ·
[Wheel decoder](../../../ros2_ws/src/uamc_firmware/capture.py#L65) ·
[Firmware plan](../plans/2026-12-05-dinoco-esp32-sensor-streams.md)

**Possible fix**

- Use one state to manage bus setup and retries.
- Limit the duration of each attempt to keep the PWM watchdog checks on schedule.
- Give each sensor a small state model that returns a sample to the main loop.
- Let the main loop write the samples to the serial port.
- Make the decoder clear its own baseline on error and save a new one only after validation.

The project does not include the test harness from the firmware plan.
A small test harness with simulated I2C, UART, and PWM can give repeatable
results. It can also share protocol examples with the Pi reader tests.

- Test startup failure and recovery, invalid input, clock resets, missed samples, encoder wrap, and watchdog expiry.
- Keep the two clocks, checksums, and detection of missed samples.
- Keep actuator output disabled by default and retain the optional bench build.

The tests on the vehicle must check wiring and timing.

### 6. Medium · Basic scoring shares data through implicit steps

The Basic scorer copies the probe data into a dictionary. Each check
adds keys that later checks expect. The same six scenarios appear in the
logic for phases, holds, releases, and geometry. The Basic scorer uses
`run_path` to load functions from the Qualification command. The reader
returns receipt times separately. The scorer joins each time to its message
by list position and object identity.
[Scenario checks](../../../ros2_ws/src/uamc_bringup/scripts/score_basic#L92) ·
[Proof order and command entry](../../../ros2_ws/src/uamc_bringup/scripts/score_basic#L878) ·
[Bag reader](../../../ros2_ws/src/uamc_bringup/scripts/score_practice#L106) ·
[Smoke test probe](../../../ros2_ws/src/uamc_bringup/test/basic_smoke.py#L22)

**Possible fix**

- Move the bag reader and scoring geometry into Python modules that both commands can import.
- Store each message with its receipt time.
- Keep the production and acquisition times in their message fields.
- Read the probe inputs separately from the evidence that comes from the bag.
- Define the expected results for each scenario in one place.
- Return explicit results from the course, hold, terminal, and geometry checks.
- Write the same report format at the end.

The Basic scorer has 959 lines. A split before the next scenario would
reduce the number of steps that each change must update. The scoring
geometry and policy must stay independent of live motion decisions.

- Compare the report and verdict for historical and current bags.
- Test stale evidence, missing fields, and changes in receipt order.

### 7. Medium · Motion authority stores one run phase in many fields

Motion authority uses `armed`, `faulted`, message identities, and a pending
ID to represent the run phase. It stores the reservation deadline and
active run evidence in separate fields. When authority ends a run, it
must clear each field that belongs to that run. A new interlock or backend
can add combinations that callbacks must handle.
[Run phase fields](../../../ros2_ws/src/uamc_authority/src/motion_authority_node.hpp#L148) ·
[End of run](../../../ros2_ws/src/uamc_authority/src/motion_authority.cpp#L155) ·
[Periodic checks and expiry](../../../ros2_ws/src/uamc_authority/src/motion_authority_checks.cpp#L260)

**Possible fix**

- Store the deadline in the reserved phase.
- Store the candidate and finish evidence in the active phase.
- Discard that data when the phase ends.
- Keep the existing ROS status messages and retained terminal result.
- Record the current callback order and revision changes before the refactor.
- Test Stop during registration, reservation expiry, readiness, reset, the retained result, and the timing of neutral.
- Keep separate checks for source age, receipt age, and clock advancement.

### 8. Medium · Simulation can use settings that differ from the recording

Bringup saves the fixture and sensor settings in the session file.
It also sends these settings to the simulator as launch arguments.
The simulator uses the session file for geometry and the vehicle profile.
It uses launch arguments for the fixture and sensors.

Only the blocked fixture has an agreement check. The default launch sends matching values.
A change to one input can make the simulation differ from the recording.
[Session file and launch arguments](../../../ros2_ws/src/uamc_bringup/launch/practice.launch.py#L149) ·
[Simulator inputs](../../../ros2_ws/src/uamc_sim/launch/practice_sim.launch.py#L37) ·
[Sensor bridge selection](../../../ros2_ws/src/uamc_sim/launch/practice_sim.launch.py#L101)

**Possible fix**

- Use the validated session file for all selections in the combined launch.
- Use the launch arguments once in the standalone simulator.
- Keep the options for fault tests, the session file format, and standalone use.
- Test different values in the launch arguments and the session file.
- Check the Gazebo world, sensor bridges, and recorded settings for the selected case.

### 9. Medium · The Qt view stores one operator request in many fields

The Qt view uses a deadline, a callback, a request number, an arm ID,
and a flag to track one operator request. After a timeout, the view can
still confirm that Start succeeded. The callbacks change different fields
for each event.

The Qt view also puts V2 data into old ROS message types and sets
only some fields. A new widget can then show a default value for V2 and
a recorded value for the same field in an old bag.
[Operator request fields and callbacks](../../../ros2_ws/src/uamc_operator/src/practice_view.cpp#L368) ·
[Timeout and Start confirmation](../../../ros2_ws/src/uamc_operator/src/practice_view.cpp#L555) ·
[Message conversion](../../../ros2_ws/src/uamc_operator/src/practice_view.cpp#L266)

**Possible fix**

- Give the live view one state for pending services and for Start while it waits for confirmation.
- Keep direct Stop available when status is stale.
- Convert old and new ROS messages to the same data types for the fields that the view displays.
- Test late replies, repeat attempts for the same arm, confirmation from authority or result, and unavailable services.
- Test that Stop replaces an earlier request.
- Run the state tests without the Qt window.

## Fix groups and starting points

The effort estimates include the code change and its first regression
checks. **Small** means a local edit with a focused test. **Medium** means
a change across related files or a new integration test. **Large** means
a change to who owns state or data, with checks across several scenarios.
These estimates describe scope. Physical validation is a separate step.

Each group can be one task. For **Geometry**, fix finding 1 first and use
the assessment tests as the base for finding 2. For **Run control**, correct
the result in finding 3 before changing request or phase ownership.
**Launch** can share domain and simulation launch checks for findings 4
and 8. The **Operator** task can start separately. Its final tests should
include the result and Stop behavior from **Run control**.

| Finding | Possible fix | Effort and reason | Start here | Group | Done |
| --- | --- | --- | --- | --- | --- |
| **1 · Invalid transform returns `Clear`** | Reuse the existing geometry checks in the stopping assessment. | **Small.** One library boundary and focused tests. | [Assessment entry](../../../ros2_ws/src/uamc_assessment/src/assessment.cpp#L364) · [Assessment tests](../../../ros2_ws/src/uamc_assessment/test/test_assessment.cpp) | Geometry | ☑ |
| **2 · Bypass steering can use a different alignment** | Keep path, alignment, and source times together. Use the checked alignment at departure or check the new path. | **Large.** The change affects the reference, progress, and the Basic Heat cases. | [Departure clearance](../../../ros2_ws/src/uamc_mission/src/basic_course.cpp#L255) · [Bypass policy](../../../ros2_ws/src/uamc_mission/src/basic_policy.cpp#L221) | Geometry, after 1 | ☑ |
| **3 · Action status can disagree with the run result** | Set the status from the confirmed result. Then replace the three request slots with one pending operation. | **Small** for the status fix. **Medium** for request handling and integration tests. | [Result publication](../../../ros2_ws/src/uamc_mission/src/practice_mission.cpp#L444) · [Request handling](../../../ros2_ws/src/uamc_mission/src/practice_mission.cpp#L173) | Run control | ☑ |
| **4 · Replays can share a domain and mix data** | Add a replay domain lock. Use the same domain checks in both live launch files. | **Medium.** Test a second replay, shutdown, and a separate live launch. | [Replay launch](../../../ros2_ws/src/uamc_bringup/launch/replay.launch.py#L70) · [Live launch](../../../ros2_ws/src/uamc_bringup/launch/practice.launch.py#L92) | Launch | ☑ |
| **5 · Bus startup failure persists and the decoder can keep a rejected reading** | Add bounded bus retries. Validate wheel data before saving it. Add repeatable host tests. | **Small** for the decoder fix. **Medium** for bus retries and the test harness. | [Bus setup](../../../ros2_ws/src/uamc_firmware/dinoco_esp32/dinoco_esp32.ino#L221) · [Decoder](../../../ros2_ws/src/uamc_firmware/capture.py#L65) | Firmware | ☑ |
| **6 · Basic scoring depends on implicit steps** | Extract the bag reader and geometry first. Then make each check return its evidence. | **Large.** Both scorers and the smoke test use the shared code. Existing reports need comparison. | [Bag reader](../../../ros2_ws/src/uamc_bringup/scripts/score_practice#L106) · [Basic scoring steps](../../../ros2_ws/src/uamc_bringup/scripts/score_basic#L878) | Scoring | ☐ |
| **7 · Motion authority spreads each run phase across fields** | Give each phase its own data. Keep existing ROS messages. | **Large.** The change crosses callbacks and must preserve timing, result retention, and neutral output. | [Phase fields](../../../ros2_ws/src/uamc_authority/src/motion_authority_node.hpp#L148) · [End of run](../../../ros2_ws/src/uamc_authority/src/motion_authority.cpp#L155) | Run control, after 3 | ☑ |
| **8 · Gazebo can use settings that differ from the recording** | Use the session file for combined launch. Use launch arguments for standalone simulation. | **Small** for input selection. **Medium** for checking the world and bridges in both launch modes. | [Session setup](../../../ros2_ws/src/uamc_bringup/launch/practice.launch.py#L149) · [Simulator inputs](../../../ros2_ws/src/uamc_sim/launch/practice_sim.launch.py#L37) | Launch | ☑ |
| **9 · The Qt view spreads request state and uses partial messages** | Make the operator request state explicit. Convert both ROS message versions to the same display data. | **Medium.** Add state tests and check old and new recordings in the view. | [Operator requests](../../../ros2_ws/src/uamc_operator/src/practice_view.cpp#L368) · [Message conversion](../../../ros2_ws/src/uamc_operator/src/practice_view.cpp#L266) | Operator | ☑ |

## Verification and sequencing

- All nine ROS packages built in a clean workspace. Colcon reported **173 test entries** with zero errors, failures, or skips.
- An independent run of four bringup test modules passed 67 tests. These tests are part of the 173 entries.
- Both scorers passed **10 archived runs**. The S6 runs covered Qualification nominal and Basic nominal and stale.
- The S7 runs covered Qualification nominal and all six Basic cases. These were offline checks on existing recordings.
- Both firmware variants compiled for ESP32 Dev Module with Espressif Arduino core 3.3.7.
- The optional ESP32Servo dependency gave warnings about unused variables.
- Focused tests reproduced the invalid rotation, bypass clearance mismatch, terminal result mismatch, and rejected wheel baseline.
- Source inspection identified the replay and simulation settings problems. The review ran no new whole-track session or Qt interaction test.
- The firmware tests used host-side logic. Tests on the vehicle must still check sensors, timing, actuator output, and the cutoff.

The first implementation tasks are the geometry fixes and the terminal
result fix. The replay lock can proceed in parallel. The firmware needs
vehicle checks before the system uses its samples as measured motion.
The larger changes are the bypass reference, authority phase ownership,
and scoring. Motion authority, live stopping assessment, and independent
scoring keep their separate responsibilities. The ROS-free tracker, old
message definitions, and recorded source information stay available.

[Audit wiki record](../../wiki/2026-12-05-v2-thermo-nuclear-review.md) ·
[Prior cleanup](../../wiki/2026-12-05-deslop-review.md) ·
[Basic Heat evidence](../../wiki/2026-12-04-basic-heat-rehearsal.md)
