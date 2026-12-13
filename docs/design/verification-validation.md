# Verification and validation

Qualification practice passed its simulation and replay software gate on
the `qualification_sim_2` rehearsal profile. Commissioning, physical
qualification and event acceptance remain open. See the
[2026-12-02 qualification record](../wiki/2026-12-02-qualification-rehearsal.md).
Each increment adds an operating scenario to the same system and preserves
earlier task behavior. Use the
[delivery plan](README.md#event-mapping) to see when the capabilities are
needed, the [requirements](system-requirements.md) for the pass criteria and
the [interfaces](interface-control.md) for the signals to observe.
Start with the [first working simulation](#first-working-simulation) when
bringing up the first executable build.

## Scenario validation and increment gates

Run the whole scenario through the normal operator workflow. Use the
[system verification matrix](#system-verification-matrix) for individual
checks and the scenario gates below to verify that the behaviors work
together. A teammate follows the setup, start, observation and recovery
procedure and explains the outcome from the live view and saved evidence.
Record unexpected interventions and where the teammate needed help.

Carry forward the lane and obstacle practice run, a Stop during motion
and a required-input-loss run as shared regression cases. At each gate,
rerun the previous course scenario and the affected requirement checks
against the new build and profile. Include healthy waits and handoffs in
the new course's continuous task. When a shared interface changes, rerun
earlier cases that use it and any affected bench or physical checks before
using the changed profile.

| Increment and scenario | Whole-system check and evidence |
| --- | --- |
| Qualification practice ([lane and obstruction](concept-of-operations.md#follow-a-lane-and-stop-at-an-obstruction), [interruption](concept-of-operations.md#handle-an-interrupted-run), [diagnosis](concept-of-operations.md#rehearse-investigate-and-confirm-a-fix)) | Run the default straight and curve to the obstacle. In separate runs, use Stop during motion and inject required-input loss. Compare measured lane clearance, obstacle separation and stop response with the declared practice bounds. The records distinguish completion, cancellation and fault. Close the [first-increment checks](#first-increment-acceptance), including headless repeatability and isolated replay. The physical qualification checkpoint uses the installed car after commissioning. |
| Basic Heat ([stops, crossings and a static obstruction](concept-of-operations.md#drive-a-course-with-stops-crossings-and-a-static-obstruction)) | From one Start, stop before the intersection and wait for right of way, wait outside an occupied crossing, use a permitted clear static bypass and return to lane before the declared finish. Record each event, including where the car stopped and what allowed continuation. In variants, withhold clearance or prohibit the bypass. During a wait, expire a required observation and verify a fault with no automatic restart. Recheck the distinct obstacle finish in the qualification task. |
| Intermediate Heat ([route and park](concept-of-operations.md#follow-a-route-and-park)) | Add signal, roundabout and parking maneuvers to a run that keeps the Basic events. Check a red or unknown signal, conflicting traffic at roundabout entry, the assigned exit when another exit is legal, and the final bay pose and measured standstill. Withhold usable route guidance or offer an occupied bay and verify the visible hold or early end. Keep the earlier wait and static bypass evidence when scoring the routed run. |
| Semifinal ([combined course](concept-of-operations.md#complete-a-combined-course)) | Drive the full earlier course on a single arm and Start per run. Rehearse back-to-back runs with a fresh disarmed setup and a variation in valid placement or timing. At each handoff, record progress, observed rule or clearance, and the resulting activity. Verify that waits preserve progress and each run has one result. Check speed-zone compliance where applicable. In a timed rehearsal, expire the deadline mid-course and verify the record retains last progress and distinguishes timeout from completion. |
| Grand Finale ([moving traffic and a changed course rule](concept-of-operations.md#respond-to-moving-traffic-and-a-changed-course-rule)) | Drive the full circuit with slower or closing traffic. Show a permitted pass and return with clearance. In variants with a prohibited pass and an insufficient gap, show safe following or standstill. Carry forward the earlier route and maneuver evidence. Rehearse a rule such as an assigned detour and check the announced rule and its effect on the full course when known. Record applicable rules, the decision, minimum measured separation and the result. |

Later scenarios can be built and run with labeled practice geometry, traffic
timing, permitted maneuvers and route assignments. Declare the scene, expected
event order and boundaries before each scored rehearsal. Where checks depend
on a measured value, declare the local value, measurement method and margin
before scoring. For example, measure the full footprint at a stop line and
within a parking bay, the speed against position at zone boundaries, and
the nearest separation during a pass. Use the
[open acceptance inputs](system-requirements.md#acceptance-values-and-open-inputs)
to identify where the actual criteria come from. An unresolved criterion
blocks only the result that depends on it. Recheck the affected scenarios
with the official layout, route, rules and limits when supplied.

## Evidence by environment

| Environment | Evidence it can establish |
| --- | --- |
| Simulation | Use the normal launch for course runs and isolated fixtures for selected failure cases. Score the actual simulated trajectory and separation against independent world pose and scene geometry. Record the labeled motion source used for standstill in the driving graph and keep scoring truth outside runtime decisions. Practice course and simulation profile results apply to those settings. |
| Replay | Inspect recorded outcomes and reprocess selected inputs in an isolated graph. Use original frames and timestamps and distinguish recorded outputs from recomputed outputs. Run a new closed-loop simulation or course trial to establish how a change affects vehicle motion. |
| Output-disabled capture and bench | Begin with inspection and raw sensor recording on the installed car. Confirm installed controller and firmware, wiring, local link-loss stop, independent cutoff, measured calibration, genuine motion observation and health. Use supervised bench tests for the installed stop and interlock behavior. Synthetic feedback or a healthy transport link cannot demonstrate those physical behaviors. |
| Commissioned physical trials | Establish motion feedback accuracy and the permitted operating envelope, including loaded stopping response, before autonomous course trials. Then measure the actual vehicle's lane keeping, clearance and applicable maneuvers in supervised trials. Use the course plans above with the calibrated profile. Physical actuation stays disabled until the commissioning prerequisites for that profile are verified. |
| Qualification and event | Use the commissioned car for the team's qualification track video and design submission. Record the installation inspection and actual timed operation separately. Use official start, intervention and restart procedures, applicable scoring criteria and the announced Finale rule for event acceptance. |

The [competition authority](README.md#references-for-design-decisions) defines
qualification, on-site heats and final rounds (PDF p. 4), scoring (pp. 5-7),
and the required emergency stop and prohibition on live remote driving
(pp. 2, 7). Confirm timing responsibility and intervention procedures with
officials. The team's rehearsal limits and results remain attached to their
own scenarios.

## Evidence to retain

For each scored run, record its ID, date, tested revision and build, any
local changes, environment, course revision and effective setup, selected
task and profile, calibration and firmware where applicable, and rule inputs.
Link the requirements and scenario exercised. Record the criteria and
measurement methods, result (pass, fail or blocked), progress reached,
fault injection and any intervention, and a recording or extract another
teammate can reopen. Keep failed results linked to the fixing revision and
retest. Include timestamped evidence when needed to show clearance, speed
or the order of events. For competition rehearsals, match the scored
maneuvers and interventions to positions and times, including the reason
for any early end.

## System verification matrix

Keep shared checks as the system grows and repeat cases in the
environment needed for the claim. A demonstration can cover a matrix row
when it collects evidence for the full criterion. **Sim** uses the normal
simulation launch for course checks. **Bench** uses the installed vehicle
under supervision, and **Physical** course runs follow commissioning.

### Shared workflow and motion authority

| Requirement | First checked / method | Setup and observable pass condition |
| --- | --- | --- |
| REQ-RUN-01 | Practice / Sim | Before arming, compare the reported environment, mode, course and task with the effective scene, pose and profile. Repeat with a supported override and, when applicable, verify the assigned route, bay and active rules. |
| REQ-RUN-02 | Practice / Sim | Withhold then restore each startup input. Observe neutral output and the named blocker, then readiness while still disarmed. |
| REQ-RUN-03 | Practice / Sim | Try Start while disarmed, then Arm alone and Arm followed by Start. Observe autonomous motion only in the last case. |
| REQ-RUN-04 | Practice / Sim | Follow setup, ready/disarmed, armed, driving, stopping, completion, cancellation and fault in the operator view. At each stage check authority and the reason for a stop. In later tasks, verify the active course event and the reason for a healthy wait. For a timed run, check that the view identifies where the task ended. |
| REQ-RUN-05 | Practice / Sim | Stop while armed before Start, while Start is pending, while driving from a reconnected view without the goal handle, and during obstacle stopping. Observe withdrawal within the response bound. Stop before an accepted Start disarms without a result and rejects late Start. During an active run Stop yields cancellation if it takes effect before termination. |
| REQ-RUN-06 | Practice / Sim | After completion, cancellation and fault, restore inputs and inject delayed arm, start and motion requests from the old authority. Verify neutral output until a fresh arm and start and any required reset. Old requests remain ineligible during the next run. |
| REQ-RUN-07 | Practice / Sim and Replay | Drop status while driving and after Stop. After expiry live progress, permission and measured motion read unknown. Reconnect without a current snapshot and verify unknown persists. Test missing or mismatched mission, authorization and measurement streams independently. Acknowledging a request leaves standstill and result unconfirmed. Any confirmed historical result stays separately labeled and tied to its run. |
| REQ-RUN-08 | Timed task / Sim and actual timed use | Expire an enforced deadline before completion, including during a healthy hold. Verify withdrawal of permission, one timed-out result and last progress. Confirm the actual timer responsibility and start and timeout procedure with officials. |
| REQ-RUN-09 | Practice / Sim, then timed task | For completion, cancellation and fault, identify the run, course, task, settings, outcome, reason and last progress. Send late status and Stop and duplicate responses after terminal commit. Verify the result stays fixed. Repeat for timeout when available. |
| REQ-SAFE-01 | Practice / Sim | Maintain a nonzero request through startup, disarm, cancel, faults and mission loss with tracking still active. Verify final neutral output within the bound and explicit operator control of arm and reset. Keep requesting forward motion toward an occupied corridor from rest and in motion. Use an independent stopping envelope to verify motion is denied or inhibited before conflict. A clear adjacent obstruction can permit travel. |
| REQ-SAFE-04 | Practice / Sim | Withhold, invalidate and freeze each required input including lane and obstacle coverage. Check neutral output and the named reason within the response bound. Refresh derived messages with held source stamps and exercise clock pause/reset to verify age and authorization expire safely. |
| REQ-SAFE-05 | Practice / Sim | Expire the selected request and inject non-finite, obsolete-arm and wrong-source requests. Verify each stays ineligible. At requests beyond speed, steering, acceleration or direction limits, verify output stays within profile bounds. |
| REQ-SAFE-06 | Practice / Sim | Attempt another arm before reset and verify rejection. Reset is denied with an active fault, blocked readiness or unknown standstill. With all three cleared, reset returns disarmed. |

### Qualification practice and diagnostics

| Requirement | First checked / method | Setup and observable pass condition |
| --- | --- | --- |
| REQ-LANE-01 | Practice / Sim | Measure progress through both course segments and check the full footprint against lane boundaries using independent position, justified sampling and measurement margin. In later tasks, use the same method on declared lane-following segments and verify return to the lawful lane after a permitted maneuver. |
| REQ-LANE-02 | Practice / Sim | Place the obstacle in the swept corridor, then adjacent outside it. Verify an in-path stop indication before contact and that the car proceeds past the adjacent object without an obstacle finish. Obscure the required scan coverage and check the reported reason and motion inhibition under REQ-SAFE-04. |
| REQ-LANE-03 | Practice / Sim, then Physical after commissioning | Independently measure closest footprint separation throughout a moving approach and at standstill. Verify entry into the declared usable stop range, positive separation throughout, and final nearest separation inside that range after allowing for measurement uncertainty. |
| REQ-LANE-04 | Practice / Sim, then Physical after commissioning | Verify completion is attributable to a fresh in-path obstacle, includes measured motion over the standstill interval, and follows withdrawal of permission. Test a zero request alone, expiry of the obstacle observation, and measured standstill for an unrelated stop. Verify none produces success. |
| REQ-LANE-05 | Practice / Sim | Remove the obstacle after completion with current observations. Verify neutral until a new Arm and Start. |
| REQ-DEV-01 | Practice / Sim | Launch without overrides. Verify the practice setup, controls, status, visual context and automatic recording are present before Arm and Start without a second terminal. Relaunch with unchanged settings and compare visual and headless task outcomes. |
| REQ-DEV-02 | Practice / Sim | A teammate follows vehicle position and heading relative to the lane and obstruction in the default view and identifies the stop reason. In diagnostics or the recording, correlate camera, scan, lane, path, footprint, available pose estimate, and requested, authorized and measured motion. Make a displayed sensor stream stale and check its liveness indication. |
| REQ-DEV-03 | Practice / Sim | Compare independent simulator position and motion with the estimate, lane boundaries, obstacle and requested path. Label the sources for runtime standstill, estimated state and scoring. |
| REQ-DEV-04 | Practice / Sim and Inspect | Open the nominal and interrupted records from the announced location. Verify setup and configuration identity, revision, environment, inputs, time/frames, estimates/path, requested, authorized and measured motion, status, result or incomplete reason, and interventions. Check streams and first/last events, and surface recording failure or incompleteness. Withhold a recording prerequisite and verify practice Arm stays blocked. |
| REQ-DEV-05 | Practice / Replay | Isolate the replay graph from any command sink. A teammate distinguishes obstacle completion from input loss in historical playback and reprocesses selected inputs. Include captured or fixture-supplied arm, start and request traffic while a separate simulated live graph is running. Verify no live graph state or actuator changes and that all live controls are unavailable in the historical view. |
| REQ-DEV-06 | Practice / Sim | Exit the owning launch during an active run. Verify authority is withdrawn, owned processes end, the record is readable, and the same entry point relaunches from the intended start, disarmed. |
| REQ-DEV-07 | Practice / Sim | Inspect footprint, placement, streams, transforms and clock through the normal launch. Rehearse with the expected vehicle inputs. As of 2026-12-09 the car has an encoder and IMU filtered into `odom`. The sim has no encoder, IMU or EKF path: it supplies drift-free `odom` through a relay of `/sim/odometry`, so it does not rehearse the car's `odom` quality. Identify simulated standstill feedback and use separate scoring truth. Record any gap in the proposed physical motion source. |

### Course behavior

| Requirement | First checked / method | Setup and observable pass condition |
| --- | --- | --- |
| REQ-BASIC-01 | Basic Heat / Sim, then Physical | At a stop sign, observe full standstill before entry and a continued hold while right of way or clearance is unresolved. |
| REQ-BASIC-02 | Basic Heat / Sim, then Physical | An occupied or uncertain crossing holds the vehicle outside. Fresh clearance and task permission allow continuation. |
| REQ-BASIC-03 | Basic Heat / Sim, then Physical | A permitted clear bypass avoids contact and returns to the lawful lane. A prohibited or blocked path holds or ends with a reason. |
| REQ-BASIC-04 | Basic Heat onward / Sim, then Physical | Verify a healthy wait during a crossing or obstruction and again at later course waits. The reason and current activity remain visible at standstill. Resume requires the condition cleared, fresh observations and authorization. Expiring a required input causes a safety stop under REQ-SAFE-04. |
| REQ-BASIC-05 | Basic Heat / Sim, then Physical | One recorded run handles stop sign, crossing and static obstruction and completes at declared finish. |
| REQ-ROUTE-01 | Intermediate Heat / Sim, then Physical | At a choice of legal exits, use the logged course and assignment to score the branch actually taken. Conflicting or missing guidance holds or ends with a reason. |
| REQ-ROUTE-02 | Intermediate Heat / Sim, then Physical | Red, unknown and blocked cases hold before entry. A permitted signal and clear space allow the selected movement. |
| REQ-ROUTE-03 | Intermediate Heat / Sim, then Physical | Yield to conflicting priority traffic, enter when permitted and exit on the assigned branch. |
| REQ-ROUTE-04 | Intermediate Heat / Sim, then Physical | Measure footprint bounds, pose and standstill in the selected bay. An unavailable or uncertain bay blocks completion with a reason. |
| REQ-ROUTE-05 | Intermediate Heat / Sim, then Physical | In one recorded run, handle the Basic Heat events plus the signal and roundabout on the assigned route, then reach the selected bay and confirm standstill. Check retained run identity and progress through waits and one result at the declared finish. |
| REQ-COMB-01 | Semifinal / Sim, then Physical | Complete required earlier events in course order under one arm and Start. Check the handoffs, route and progress through waits and one result per run. Run back-to-back from a fresh disarmed setup each time. Repeat with a valid placement or timing variation. In the Finale, check the handoff from moving traffic to any remaining course elements. |
| REQ-COMB-02 | Course with speed zones / Sim, then Physical | Compare independent speed and position at entry, at maneuver transitions in the zone and at exit with the applicable limits and tolerances. Plan a representative combined-course test and apply the check earlier if the selected task includes a zone. |
| REQ-COMB-03 | Semifinal / Inspect recording | Locate each scored event and intervention in the combined run. Match the outcome to the applicable rule, position and time. Verify the record identifies progress at finish or timeout and why any run ended early. |
| REQ-FINAL-01 | Grand Finale / Sim, then Physical | In slower-traffic and closing-gap cases, compare independent nearest separation and actual speed through the response with the declared bounds. Verify following or stopping as the available gap requires. |
| REQ-FINAL-02 | Grand Finale / Sim, then Physical | Verify permission and observed gap before departure. Independently measure clearance through the permitted pass and return. For a prohibited pass and an insufficient gap, verify following or stopping behind traffic. |
| REQ-FINAL-03 | Grand Finale / Sim, then event | Rehearse a representative rule such as a detour. Record the active rule, where it applies and the actual movement. Check the rule announced by the organizer in the full-course run. Observe an allowed movement or an explained hold or early end when progress is blocked. |

**Status of the REQ-ROUTE checks (2026-12-11, Increment 3 partial).** None is
checked yet. Stages S and A built the foundations they need and verified them
in simulation and replay only: the course model and route planning, the
behaviour layer and per-tick decision record, task-neutral authority, route
localization (after a landmark, error at most 0.093 m; between landmarks at
most 0.154 m, with the sim's car-like odometry error and provisional bounds),
the course-driven sim with scheduled lights and a truth observer, per-event
scoring and an operator course view. Update 2026-12-13: stages B and C are built in sim. The detectors exist, and the
signal, roundabout and parking handlers and the end-to-end Intermediate run are checked in
simulation with the truth observer: `test-sim.sh signal` (REQ-ROUTE-02), `roundabout`
(REQ-ROUTE-03), `parking` (REQ-ROUTE-04) and `intermediate` (REQ-ROUTE-05: nominal, crosswalk
and red_green). T12 closed in simulation on the user's reduced gate at `54bf2dc` (one
`intermediate --cases nominal` pass; `test-scorer-compat.sh` 13 of 13), merged into
`increment-3`. The Intermediate run now includes the static-obstruction bypass on route
tasks (`6ae8d78`) and stop lines on the route (`6604499`, `e2c6871`). The sim scene still
places no stop-sign face; the stop-line event covers the stop rule. The checks the
reduced gate skipped are being run: the clean rebuild and per-mode sims in B1, replay in
B14 of the [current plan](../development/plans/2026-12-13-post-t12-task-architecture.md#current-plan-overhaul-2026-12-13);
no results are claimed here. The trained detector's hold-out meets its provisional targets
([verified training](../wiki/2026-12-13-verified-detector-training.md)), but no
real-detector Intermediate run has been made, so the closed-loop check stays open. Nothing is
physical evidence. The truth observer's output is
never perception evidence. See the
[Increment 3 plan](../development/plans/2026-12-10-increment-03-intermediate-heat.md)
and the [stage A handoff](../development/handoffs/2026-12-11-increment-03-stages-s-a.md).

### Installed vehicle and competition

| Requirement | First checked / method | Setup and observable pass condition |
| --- | --- | --- |
| REQ-SAFE-02 | Physical / Bench and Physical | Request transfer while moving or armed and verify rejection. Transfer at disarmed standstill leaves the new mode disarmed and invalidates the previous source. |
| REQ-SAFE-03 | Physical / Bench and Physical | Release manual permission, expire enable and expire motion input in separate checks. Verify withdrawal within the bound and neutral after reconnection. |
| REQ-SAFE-07 | Physical / Inspect and Bench | Verify installed controller, firmware, wiring, startup neutral, local link-loss stop, independent cutoff, genuine motion/health feedback and measured geometry, sensor and actuator calibration. With a prerequisite still unverified, attempt sensor-only capture and confirm that physical output remains disabled. |
| REQ-SAFE-08 | Physical / Bench | Silence or disconnect the host link. Verify installed output reaches neutral within the measured bound independently of the host and stays neutral after reconnection. |
| REQ-SAFE-09 | Physical / Bench | With software blocked or communications unavailable, actual independent cutoff stops propulsion, has priority, and restoration alone leaves motion disabled. |
| REQ-EVENT-01 | Physical — Timed event / Inspect and observe | Inspect setup and observe an actual timed run with teleoperation and remote driving disabled. Confirm permitted operator actions with officials and verify onboard driving decisions throughout. |
| REQ-EVENT-02 | Physical — Inspection / Inspect | Inspect installed battery output for fuse or current limiting. |
| REQ-EVENT-03 | Physical — Inspection / Inspect | Inspect shielding of hazardous high-torque moving parts and accessible edges for exposed sharp edges. |
| REQ-EVENT-04 | Physical qualification / Physical and video | Capture the required 3-5 minute video on the team practice track showing autonomous lane keeping and controlled obstacle stop with no visible remote control. Retain the measured lane and obstacle-stop evidence for the physical practice run. |
| REQ-EVENT-05 | Physical — Qualification / Inspect submission | Check the 1–2 page design document covers sensors, compute, control, perception, emergency stop and failure handling. Retain evidence of team leader submission with video through the official channel. |

## First working simulation

Demonstrate the [default operator workflow](../guides/practice-simulation.md#the-practice-operators-path)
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
[first-increment checks](#first-increment-acceptance) before accepting the
practice capability.

## First-increment acceptance

Exercise the same entry point and practice profile. Declare the acceptance
limits and measurement methods before scoring runs. Close every **Practice**
row in the [matrix](#system-verification-matrix) and record which requirements
each run covers.

| Check set | What to exercise |
| --- | --- |
| Normal run and repeat | Use the default view and compare with a headless run at identical settings. Withhold startup inputs in turn, test the arm/start interlock, move the obstacle outside the swept path, and remove it after a completed obstacle stop. Inspect supported geometry, streams, frames and clock. Rehearse with the sensors expected on the vehicle, keeping independent simulator motion on the evaluation path. |
| Stop, loss and restart | Use Stop before Start, during driving and obstacle stopping, while Start is pending, and from a view that did not start the run. Interrupt required inputs, mission and command delivery. Inject delayed requests from an old session and attempt a restart under fault. Measure authorization withdrawal and vehicle motion separately. |
| Operator view | Verify the default view is sufficient to run and interpret a stop. Delay Arm, Start and Stop requests and replies across disarm, reconnect and server restart. Drop the live status streams separately. Verify pending or unknown remains visible until authoritative status resolves it. Check that live Stop remains available with stale status and the client avoids automatic Start retry. Keep confirmed historical results labeled separately and verify that late messages for them cannot resolve the live state of a new run. When adopting a saved v1 RViz view such as **Follow car** or **Overhead**, check that it helps the reviewer see the lane or obstruction. Check that optional diagnostics identify retained images as stale and show when a pose estimate is unavailable. |
| Recorded evidence and replay | Open the saved nominal, input-loss and interrupted sessions. Check coverage of startup through result or incomplete reason, and withhold a required recorder subscription before arm. In isolated playback, identify what ended each run, then feed selected original inputs to the computations under review. Keep displayed outputs historical and prevent recorded arm, start and motion traffic from driving a backend. Exercise replay restart or seek to expose stale caches. |
| Simulation exit and process failure | Quit the owning launch during motion, then launch again and confirm a fresh session. Expire authorized commands while moving, then repeat with adapter and bridge exit. Verify the documented response with independent simulator motion or simulator process exit. |

### Practice recording

The simulation record should carry key state and terminal events along with
the observations and outputs that explain them. Confirm recording is ready
before practice arming and verify the record covers setup through shutdown or
identifies incomplete capture. Check the actual counts and coverage of
required streams. With Jazzy rosbag2 simulation-time recording, writes begin
after the first clock message. Preserve setup and session identity with the
record, including earlier events needed to explain readiness or startup. Use
one clock and preserve original source timestamps and frames when processing
a recording.
[Jazzy rosbag2](https://github.com/ros2/rosbag2/blob/jazzy/README.md)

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
the compute and timing results and any simulation-only prerequisites. For
obstacle filtering, compare curved swept coverage, in-path and adjacent
obstacles, invalid or stale scans and the observed stop. Compare along-path
stopping distance and footprint-to-obstacle separation in a curve. Record
any failed fit criterion. Apply the relevant checks to the selected
implementation.

On 2026-12-10 the `A6-sim` branch ran the tracking half of this trial in
simulation (commits `6b2ddb2`, `5b4de88`, `9b66e47`; results on the
[decisions page](../wiki/2026-12-09-a6-sim-rpp-decisions.md)): the tracker
contract suite runs against pure pursuit and the Nav2 host, mission and the host
run together in a test, and `./scripts/benchmark-trackers.sh` compares the two
trackers over the Qualification and Basic cases with clean and `car_like`
simulated odometry. The metrics are cross-track error against the course
centreline, steering rate and jerk, saturated and cannot-track ticks and
odometry error against `/sim/truth`. Every case passed with both trackers.
The simulation has no wheel slip or tilted scan plane, the sim `odom` is
optimistic even with the preset, and the courses are gentle, so none of this
shows how a tracker behaves on the car, and compute load and timing on the
target were not measured. Obstacle filtering is not part of it.

## v1 lessons carried into these checks

- The v1 practice run reached simulated standstill. The provisional
  full-course run aborted with an invalid lane or path on the start curve.
  Estimated odometry drifted from simulator pose in earlier runs, and some
  traces remained in temporary files. Use an independent pose to score
  clearance. Include the start curve in provisional course practice and
  retain the trace when lane observations are lost. [Simulation validation](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md)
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
