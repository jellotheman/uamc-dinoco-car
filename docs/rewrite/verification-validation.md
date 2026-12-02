# Verification and validation

All v2 checks are pending. Use the [requirements](system-requirements.md) for
the acceptance criteria, the [interfaces](interface-control.md) to find the
observables, and the [operating scenarios](concept-of-operations.md) to judge
whether a teammate can run and recover the car.

## First working simulation

Demonstrate the [default operator workflow](README.md#the-practice-operators-path)
on one scene with the marked straight, curve and stationary obstacle.
Before running, record the effective geometry, the start and obstacle
placement, and provisional settings for speed, lane clearance,
obstacle stop range, standstill and stop response. Use the [open inputs](system-requirements.md#acceptance-values-and-open-inputs)
to decide which values need a measurement. A working demonstration can guide
those measurements. A dependent acceptance check stays blocked while its
limit or measurement is missing. Before the teammate tries the moving run,
verify neutral output on blocked startup and withdrawal when a required
input expires. Use a simulation or an isolated integration fixture.

1. Ask a teammate to launch the default practice session from its documented
   entry point. Confirm the setup, disarmed state, ready or blocked status,
   and recording from that session.
2. Arm and start. Follow the marked lane to the obstacle. Compare independent
   simulator motion and footprint separation with the status and run events.
   Confirm the result follows measured standstill, then end the launch
   and open the saved recording.
3. Start a fresh session at the same pose. From the operator view, use
   **Stop** during motion and check that authorization is withdrawn. Read
   the cancellation reason and measured standstill when available. This
   run and the nominal run exercise the workflow without a separate recorder,
   diagnostic tool or terminal.

Retain the run IDs, result and evidence for both attempts. Complete the
checks below before accepting the increment.

## First-increment acceptance

Exercise the same entry point and practice profile. Declare the acceptance
limits and measurement method before scoring runs. Use the matrix to record
which requirements each run covers.

| Check set | What to exercise |
| --- | --- |
| Normal run and repeat | Use the default view and compare with a headless run at identical settings. Withhold startup inputs in turn, test the arm/start interlock, move the obstacle outside the swept path, and remove it after a completed obstacle stop. Inspect supported geometry, streams, frames and clock. Rehearse with the sensors expected on the vehicle, keeping independent simulator motion on the evaluation path. |
| Stop, loss and restart | Use Stop before Start, during driving and obstacle stopping, while Start is pending, and from a view that did not start the run. Interrupt required inputs, mission and command delivery. Inject delayed requests from an old session and attempt a restart under fault. Measure authorization withdrawal and vehicle motion separately. |
| Operator view | Verify the default view is sufficient to run and interpret a stop. Delay Arm, Start and Stop requests and replies across disarm, reconnect and server restart. Drop the live status streams separately. Verify pending or unknown remains visible until authoritative status resolves it. Check that live Stop remains available with stale status and the client avoids automatic Start retry. Keep confirmed historical results labeled separately and verify that late messages for them cannot resolve the live state of a new run. When adopting a saved v1 RViz view such as **Follow car** or **Overhead**, check that it helps the reviewer see the lane or obstruction. Check that optional diagnostics identify retained images as stale and show when a pose estimate is unavailable. |
| Recorded evidence and replay | Open the saved nominal, input-loss and interrupted sessions. Check coverage of startup through result or incomplete reason, and withhold a required recorder subscription before arm. In isolated playback, identify what ended each run, then feed selected original inputs to the computations under review. Keep displayed outputs historical and prevent recorded arm, start and motion traffic from driving a backend. Exercise replay restart or seek to expose stale caches. |
| Simulation exit and process failure | Quit the owning launch during motion, then launch again and confirm a fresh session. Expire authorized commands while moving, then repeat with adapter and bridge exit. Verify the documented response with independent simulator motion or simulator process exit. |

### Evidence to retain

Link each check to the requirement IDs and the tested revision and build.
If a rehearsal uses local changes, identify them with the result. Record the date, environment, effective scene and profile, calibration and
firmware where applicable, limits and how they were measured, result
(pass, fail or blocked), and any fault injection or intervention. Link the
saved recording or other evidence from a location the next teammate can
reopen. Keep the failed result and link the corrective revision and retest.
Include a plot or timestamped extract when it is needed to show lane
clearance, stopping distance or the order of events.

The simulation record should carry key state and terminal events along with
the observations and outputs that explain them. Confirm recording is ready
before practice arming and verify the record covers setup through shutdown or
identifies incomplete capture. Check the actual counts and coverage of
required streams. With Jazzy rosbag2 simulation-time recording, writes begin
after the first clock message. Preserve setup and session identity with the
record, including earlier events needed to explain readiness or startup. Use one clock and
preserve original source timestamps and frames when processing a recording.
Run a new simulation to measure vehicle motion after changing software.
[Jazzy rosbag2](https://github.com/ros2/rosbag2/blob/jazzy/README.md)

## System verification matrix

**Sim** uses the normal simulation launch unless a case needs an isolated
fixture or fault injection. **Replay** uses recorded inputs in isolation.
**Bench** uses the installed vehicle under supervision. **Physical** runs
require commissioning. **Inspect** uses an artifact or installation.
**First** rows close first-increment acceptance. A demonstration can cover
some of them whenever it collects the full evidence.

| Requirement | Stage / method | Setup and observable pass condition |
| --- | --- | --- |
| REQ-RUN-01 | First / Sim | Before arming, compare the reported environment, mode, course and task with the effective scene, pose and profile. Repeat when an override is supported. |
| REQ-RUN-02 | First / Sim | Withhold then restore each startup input. Observe neutral output and the named blocker, then readiness while still disarmed. |
| REQ-RUN-03 | First / Sim | Try Start while disarmed, then Arm alone and Arm followed by Start. Observe autonomous motion only in the last case. |
| REQ-RUN-04 | First / Sim | Follow setup, ready/disarmed, armed, driving, stopping, completion, cancellation and fault in the operator view. At each stage check authority and the reason for a stop. Repeat for healthy waiting when available. |
| REQ-RUN-05 | First / Sim | Stop while armed before Start, while Start is pending, while driving from a reconnected view without the goal handle, and during obstacle stopping. Observe withdrawal within the response bound. Stop before an accepted Start disarms without a result and rejects late Start. During an active run Stop yields cancellation if it takes effect before termination. |
| REQ-RUN-06 | First / Sim | After completion, cancellation and fault, restore inputs and inject delayed arm, start and motion requests from the old authority. Verify neutral output until a fresh arm and start and any required reset. Old requests remain ineligible during the next run. |
| REQ-RUN-07 | First / Sim and Replay | Drop status while driving and after Stop. After expiry live progress, permission and measured motion read unknown. Reconnect without a current snapshot and verify unknown persists. Test missing or mismatched mission, authorization and measurement streams independently. Acknowledging a request leaves standstill and result unconfirmed. Any confirmed historical result stays separately labeled and tied to its run. |
| REQ-RUN-08 | Deferred — Timed task / Sim and actual timed use | Let the configured deadline expire before completion. Verify a timed-out result with last progress and withdrawal of permission. Confirm timer responsibility and behavior in actual timed use when available. |
| REQ-RUN-09 | First / Sim. Timeout deferred | For completion, cancellation and fault, identify the run, course, task, settings, outcome, reason and last progress. Send late status and Stop and duplicate responses after terminal commit. Verify the result stays fixed. Repeat for timeout when available. |
| REQ-SAFE-01 | First / Sim | Maintain a nonzero request through startup, disarm, cancel, faults and mission loss with tracking still active. Verify final neutral output within the bound and explicit operator control of arm and reset. Keep requesting forward motion toward an occupied corridor from rest and in motion. Use an independent stopping envelope to verify motion is denied or inhibited before conflict. A clear adjacent obstruction can permit travel. |
| REQ-SAFE-02 | Physical / Bench and Physical | Request transfer while moving or armed and verify rejection. Transfer at disarmed standstill leaves the new mode disarmed and invalidates the previous source. |
| REQ-SAFE-03 | Physical / Bench and Physical | Release manual permission, expire enable and expire motion input in separate checks. Verify withdrawal within the bound and neutral after reconnection. |
| REQ-SAFE-04 | First / Sim | Withhold, invalidate and freeze each required input including lane and obstacle coverage. Check neutral output and the named reason within the response bound. Refresh derived messages with held source stamps and exercise clock pause/reset to verify age and authorization expire safely. |
| REQ-SAFE-05 | First / Sim | Expire the selected request and inject non-finite, obsolete-arm and wrong-source requests. Verify each stays ineligible. At requests beyond speed, steering, acceleration or direction limits, verify output stays within profile bounds. |
| REQ-SAFE-06 | First / Sim | Attempt another arm before reset and verify rejection. Reset is denied with an active fault, blocked readiness or unknown standstill. With all three cleared, reset returns disarmed. |
| REQ-SAFE-07 | Physical / Inspect and Bench | Verify installed controller, firmware, wiring, startup neutral, local link-loss stop, independent cutoff, genuine motion/health feedback and measured geometry, sensor and actuator calibration. With a prerequisite still unverified, attempt sensor-only capture and confirm that physical output remains disabled. |
| REQ-SAFE-08 | Physical / Bench | Silence or disconnect the host link. Verify installed output reaches neutral within the measured bound independently of the host and stays neutral after reconnection. |
| REQ-SAFE-09 | Physical / Bench | With software blocked or communications unavailable, actual independent cutoff stops propulsion, has priority, and restoration alone leaves motion disabled. |
| REQ-LANE-01 | First / Sim | Measure progress through both course segments and check the full footprint against lane boundaries using independent position, justified sampling and measurement margin. |
| REQ-LANE-02 | First / Sim | Place the obstacle in the swept corridor, then adjacent outside it. Verify an in-path stop indication before contact and that the car proceeds past the adjacent object without an obstacle finish. Obscure the required scan coverage and check the reported reason and motion inhibition under REQ-SAFE-04. |
| REQ-LANE-03 | First / Sim, then Physical after commissioning | Independently measure closest footprint separation throughout a moving approach and at standstill. Verify entry into the declared usable stop range, positive separation throughout, and final nearest separation inside that range after allowing for measurement uncertainty. |
| REQ-LANE-04 | First / Sim, then Physical after commissioning | Verify completion is attributable to a fresh in-path obstacle, includes measured motion over the standstill interval, and follows withdrawal of permission. Test a zero request alone, expiry of the obstacle observation, and measured standstill for an unrelated stop. Verify none produces success. |
| REQ-LANE-05 | First / Sim | Remove the obstacle after completion with current observations. Verify neutral until a new Arm and Start. |
| REQ-DEV-01 | First / Sim | Launch without overrides. Verify the practice setup, controls, status, visual context and automatic recording are present before Arm and Start without a second terminal. Relaunch with unchanged settings and compare visual and headless task outcomes. |
| REQ-DEV-02 | First / Sim | A teammate follows vehicle position and heading relative to the lane and obstruction in the default view and identifies the stop reason. In diagnostics or the recording, correlate camera, scan, lane, path, footprint, available pose estimate, and requested, authorized and measured motion. Make a displayed sensor stream stale and check its liveness indication. |
| REQ-DEV-03 | First / Sim | Compare independent simulator position and motion with the estimate, lane boundaries, obstacle and requested path. Label the sources for runtime standstill, estimated state and scoring. |
| REQ-DEV-04 | First / Sim and Inspect | Open the nominal and interrupted records from the announced location. Verify setup and configuration identity, revision, environment, inputs, time/frames, estimates/path, requested, authorized and measured motion, status, result or incomplete reason, and interventions. Check streams and first/last events, and surface recording failure or incompleteness. Withhold a recording prerequisite and verify practice Arm stays blocked. |
| REQ-DEV-05 | First / Replay | Isolate the replay graph from any command sink. A teammate distinguishes obstacle completion from input loss in historical playback and reprocesses selected inputs. Include captured or fixture-supplied arm, start and request traffic while a separate simulated live graph is running. Verify no live graph state or actuator changes and that all live controls are unavailable in the historical view. |
| REQ-DEV-06 | First / Sim | Exit the owning launch during an active run. Verify authority is withdrawn, owned processes end, the record is readable, and the same entry point relaunches from the intended start, disarmed. |
| REQ-DEV-07 | First / Sim | Inspect footprint, placement, streams, transforms and clock through the normal launch. Rehearse with the expected vehicle inputs and no wheel encoder. Identify simulated standstill feedback and use separate scoring truth. Record any gap in the proposed physical motion source. |
| REQ-BASIC-01 | Deferred — Basic Heat / Sim, then Physical | At a stop sign, observe full standstill before entry and a continued hold while right of way or clearance is unresolved. |
| REQ-BASIC-02 | Deferred — Basic Heat / Sim, then Physical | An occupied or uncertain crossing holds the vehicle outside. Fresh clearance and task permission allow continuation. |
| REQ-BASIC-03 | Deferred — Basic Heat / Sim, then Physical | A permitted clear bypass avoids contact and returns to the lawful lane. A prohibited or blocked path holds or ends with a reason. |
| REQ-BASIC-04 | Deferred — Basic Heat / Sim, then Physical | A crossing or obstruction produces a healthy wait at zero motion with an active task and reason. Resume requires the condition cleared, fresh observations and authorization. Input loss invokes a safety stop. |
| REQ-BASIC-05 | Deferred — Basic Heat / Sim, then Physical | One recorded run handles stop sign, crossing and static obstruction and completes at declared finish. |
| REQ-ROUTE-01 | Deferred — Intermediate Heat / Sim, then Physical | Take the assigned route at a choice of legal exits. Conflicting or missing guidance holds or ends with a reason. |
| REQ-ROUTE-02 | Deferred — Intermediate Heat / Sim, then Physical | Red, unknown and blocked cases hold before entry. A permitted signal and clear space allow the selected movement. |
| REQ-ROUTE-03 | Deferred — Intermediate Heat / Sim, then Physical | Yield to conflicting priority traffic, enter when permitted and exit on the assigned branch. |
| REQ-ROUTE-04 | Deferred — Intermediate Heat / Sim, then Physical | Park in the selected available bay within the declared boundary and pose with confirmed standstill. An unavailable or uncertain bay blocks completion with a reason. |
| REQ-COMB-01 | Deferred — Semifinal / Sim, then Physical | Complete earlier events in course order as one task. Holds preserve route and progress and one result closes the run. Repeat with another valid placement or timing. |
| REQ-COMB-02 | Deferred — Semifinal / Sim, then Physical | Compare independent speed and position through zone entry and exit with applicable limits and tolerances. |
| REQ-COMB-03 | Deferred — Semifinal / Inspect recording | Locate each scored event and intervention. The record identifies each outcome and when, where and why early stops or interventions occurred. |
| REQ-FINAL-01 | Deferred — Grand Finale / Sim, then Physical | Introduce slower traffic or a closing gap. Independently measure separation while the vehicle slows or stops and compare with the required separation. |
| REQ-FINAL-02 | Deferred — Grand Finale / Sim, then Physical | A permitted clear pass returns with clearance. A prohibited pass or insufficient gap produces following or stopping behind traffic. |
| REQ-FINAL-03 | Deferred — Grand Finale / Sim, then event | Rehearse a supported restriction and check the actual announced rule. Choose an allowed movement or hold with a reason if unable to proceed. |
| REQ-EVENT-01 | Physical — Timed event / Inspect and observe | Inspect setup and observe an actual timed run with teleoperation and remote driving disabled. Confirm permitted operator actions with officials and verify onboard driving decisions throughout. |
| REQ-EVENT-02 | Physical — Inspection / Inspect | Inspect installed battery output for fuse or current limiting. |
| REQ-EVENT-03 | Physical — Inspection / Inspect | Inspect shielding of hazardous high-torque moving parts and accessible edges for exposed sharp edges. |
| REQ-EVENT-04 | Physical — Qualification / Physical and video | Capture required 3–5 minute video on team practice track showing autonomous lane keeping and controlled obstacle stop with no visible remote control. |
| REQ-EVENT-05 | Physical — Qualification / Inspect submission | Check the 1–2 page design document covers sensors, compute, control, perception, emergency stop and failure handling. Retain evidence of team leader submission with video through the official channel. |

### Simulator process failures

Exercise adapter expiry and adapter or bridge death because the
[simulation architecture](system-architecture.md#deployment-and-evidence)
requires an explicit response to retention of the last steering target.
In an isolated simulator, inject a delayed nonzero backend command after
Stop and after restart. Verify commands with a stale decision sequence or
obsolete backend session, respectively, cannot restore motion.
[Actuation contract](interface-control.md#if-actuation)

Record when the authorized output expired and when motion ceased or the
simulation ended. When expiry occurs with the adapter and bridge alive,
verify the simulated car stops within the declared bound. On adapter or
command bridge exit verify simulation teardown and an interrupted record.
Report measured standstill only if observed. Check a second launch for
leftover processes, retained commands and old authority.

### Tracker reuse trial

Use the same declared scene and checks for the
[tracking and obstacle trials](system-architecture.md#first-increment).
For tracking, verify rolling path replacement with preserved source age,
valid TF and available odometry, stop/cancel/hold behavior, and bounded
Ackermann output near zero speed. Replacing a rolling path or reaching its
endpoint leaves mission completion under the task's own criteria. Report
the compute and timing results and any simulation-only prerequisites. For obstacle filtering, compare curved
swept coverage, in-path and adjacent obstacles, invalid or stale scans and
the observed stop. Compare along-path stopping distance and footprint-to-
obstacle separation in a curve. Record any failed fit criterion. Apply the same relevant
checks to the selected implementation.

## Scenario validation and increment gates

A teammate new to the workflow follows the documented entry point, then
explains the outcome using the view and saved evidence. Record where the
teammate needed help and any unexpected intervention. Repeat affected
checks when a later increment changes a shared interface.

| Increment and ConOps scenario | Representative validation and evidence |
| --- | --- |
| Qualification — [lane and obstruction](concept-of-operations.md#follow-a-lane-and-stop-at-an-obstruction), [interruption](concept-of-operations.md#handle-an-interrupted-run), [diagnosis](concept-of-operations.md#rehearse-investigate-and-confirm-a-fix) | Teammate launches the default practice run, explains completion, then distinguishes operator Stop from loss of a required input. Close all first-increment rows in simulation and replay. Commission the installed vehicle before collecting physical qualification evidence. |
| Basic Heat — [stops, crossing and static obstruction](concept-of-operations.md#drive-a-course-with-stops-crossings-and-a-static-obstruction) | Follow one task through all three events, distinguish healthy wait from failure, and explain the final outcome. Recheck qualification stops and faults. |
| Intermediate Heat — [route and park](concept-of-operations.md#follow-a-route-and-park) | Select route and observe signal, roundabout and selected-bay finish. Explain blocked guidance or unavailable bay. Recheck affected basic interfaces. |
| Semifinal — [combined course](concept-of-operations.md#complete-a-combined-course) | Repeat continuous runs with changed valid placement or timing. Follow progress across holds and locate scored events and interventions in the record. |
| Grand Finale — [moving traffic and changed rule](concept-of-operations.md#respond-to-moving-traffic-and-a-changed-course-rule) | Observe permitted overtake and prohibited or insufficient-gap response, apply a rehearsal restriction and check the actual announced rule when available. Recheck combined course. |

Use labeled practice assumptions until official layout, timing and maneuver
rules are available. Recheck the affected behaviors with the organizer's
actual inputs. Before physical qualification or heats, record commissioning
results from the installed vehicle. Then collect the qualification video,
submission and event inspection or timed-operation evidence required by the
[event mapping](README.md#event-mapping).

## v1 lessons carried into these checks

- The v1 practice run reached simulated standstill. Its full-course
  reference lost the lane at the start curve, earlier odometry drifted
  from simulator pose, and some detailed evidence remained in temporary
  files. Use independent motion and clearance measurements, exercise loss
  of a required observation and retain the actual trace. [Simulation validation](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md)
- v1 could report a stale heartbeat and retained image frames. Its action
  client treated late Start as uncertain and cancellation was tied to the
  viewer's own goal. Reuse the legible layout and current-versus-stale
  cues. Exercise late replies, Stop from another view and historical
  playback against authoritative status. [Dashboard code](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/dashboard) ·
  [Dashboard lifecycle review](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md#f6--let-the-dashboard-client-own-its-own-lifecycle)
- v1 used a separate recorder and captured action feedback and status.
  Start recording with the practice session and check the result or reason
  for incomplete capture is recoverable. Physical claims need evidence
  from the installed system. Synthetic transport tests can inform the cases.
  [Recording workflow](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/recording.md) ·
  [Software validation](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/software-validation.md)
- The v1 reviews distinguish action lifecycle from independent motion
  permission and finish from a healthy wait. Exercise sensor age with
  still-active tracking and retain stop, cancellation and restart as
  observable cases. [Authority review](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md#f1--separate-mission-execution-from-safety-authority) ·
  [Planning and control comparison](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/planning-control-comparison.md#stop-wait-and-resume)
