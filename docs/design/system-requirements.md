# UAMC system requirements

## Scope and status

These requirements define observable behavior for one vehicle from
qualification practice to the full competition circuit. The run lifecycle
and motion authority apply to every autonomous task. Course capabilities
accumulate across rounds and keep their own criteria when used in a larger
task. The [operating scenarios](concept-of-operations.md#operating-scenarios)
describe the workflow. The [verification and validation plan](verification-validation.md)
defines checks and evidence. All v2 acceptance results are pending.

The **First applies** column names the task or context that first needs
the behavior. **Practice** starts with the default single-launch
simulation and includes repeatability, fault and replay checks. Later
course tasks retain the applicable practice and maneuver requirements.
**Timed task** applies whenever a deadline is enforced. **Physical** rows
apply to the installed vehicle and the specified event use. The
[design overview](README.md) tracks delivery and the current checkpoint.

## Run setup and outcome

Scenarios include [preparing a run](concept-of-operations.md#prepare-start-and-close-a-run) and [handling interruption](concept-of-operations.md#handle-an-interrupted-run).

| ID | First applies | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-RUN-01 | Practice | Before arming, the operator shall see the selected environment, mode, vehicle profile, course, task and starting condition and any route, bay and rule settings the task uses. | Compare the display with the effective practice defaults or overrides, including world and initial pose. For a routed or rule-specific task, compare the shown selections or configuration identifiers with the prepared run. |
| REQ-RUN-02 | Practice | The system shall remain disarmed when a required startup input is missing or invalid. | Withhold a prerequisite. Readiness identifies it and the final propulsion output is neutral. Restoring it can make the system ready while it remains disarmed. |
| REQ-RUN-03 | Practice | Autonomous motion shall require an explicit successful arm followed by an explicit accepted Start. | Start while disarmed is denied. Arm alone keeps the car stationary. A later accepted Start for that arm can permit motion. |
| REQ-RUN-04 | Practice | One operator view shall show readiness, current activity, motion permission, Stop and the run result. | From the default session a teammate can arm, start, follow the driving and stopping phases and identify the reason for completion, cancellation or fault. As tasks grow, the teammate can identify the active course event, the reason for a healthy wait and where a timed run ended. |
| REQ-RUN-05 | Practice | An operator Stop shall withdraw current motion permission even when the view did not start the task. | Stop while armed before Start, while driving after reopening the view or losing status, and during obstacle stopping. Observe withdrawal within the response bound. An accepted Stop before a run finishes cancels that run. Stop before Start disarms without creating a run. A late Start cannot use that arm. |
| REQ-RUN-06 | Practice | A new autonomous run after a terminal outcome shall require a new arm and Start. | Completion, cancellation and fault leave output neutral. Restored inputs and requests from the ended run cannot move the car, including during a new run. Fault recovery also requires REQ-SAFE-06. |
| REQ-RUN-07 | Practice | The operator view shall distinguish current observations, unknown live state and confirmed historical results. | Delay a control response and interrupt status during motion and after Stop. The view shows pending or unknown until authoritative evidence arrives. Expired progress, permission and motion show unknown. Acknowledgement alone cannot establish standstill or a result. An already confirmed result stays attached to its run. |
| REQ-RUN-08 | Timed task | A task with an enforced time limit shall end when that limit expires. | Let the deadline pass before completion. Verify withdrawal of motion permission and a timeout result with last progress available for scoring. Confirm the timer source and event procedure with the organizer. |
| REQ-RUN-09 | Practice | Each run shall have one authoritative terminal result. | For completion, cancellation and fault, identify the run, course, task, settings, outcome, reason and last known progress. A late status, Stop or duplicate response preserves the committed result. Apply to timeout once supported. |

## Motion authority and vehicle readiness

A request says what the task wants. Authorization determines what may reach
the vehicle. A separately observed motion signal tells whether the car has
stopped. See [modes and authority](concept-of-operations.md#modes-and-authority)
and [operating constraints](concept-of-operations.md#operating-constraints-and-open-decisions).

| ID | First applies | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-SAFE-01 | Practice | Final motion authorization shall independently inhibit a request when permission is absent or the proposed motion would violate the obstacle stopping margin. | Maintain a forward request through startup, disarm, cancellation and fault. Observe neutral propulsion within the response bound. With an occupied swept corridor, verify inhibition when starting from rest and before the moving car breaches the stopping margin. Task logic cannot arm or reset itself. |
| REQ-SAFE-02 | Physical | Transfer between manual and autonomous control shall require disarm and confirmed standstill. | Deny the transfer while armed or moving. After a valid transfer, the old source loses control and the new source remains disarmed. |
| REQ-SAFE-03 | Physical | Manual motion shall require continuously held permission and fresh operator input. | Release permission or interrupt either the enable or the motion input. Authorization is withdrawn within its bound and reconnection alone keeps it withdrawn. |
| REQ-SAFE-04 | Practice | Loss, invalidity or expiry of a required observation shall withdraw motion permission. | Withhold, invalidate or freeze the required inputs in turn, including lane and obstacle data. Observe neutral output and the named cause within the response bound, even as derived paths or commands continue arriving. A clock pause or reset cannot extend permission. |
| REQ-SAFE-05 | Practice | Only a valid, current request from the selected source and arm session shall be eligible for motion within profile limits. | Wrong-source, obsolete, expired or non-finite requests cannot produce motion. Check authorized speed, steering, acceleration and direction against supported bounds. |
| REQ-SAFE-06 | Practice | Recovery from a motion fault or emergency stop shall require explicit reset before another arm. | Reset is denied while the cause remains, readiness is blocked or standstill is unknown. Once cleared with readiness and standstill established, reset returns the system to disarmed. |
| REQ-SAFE-07 | Physical | The system shall keep physical actuation disabled until the vehicle prerequisites for the selected profile are verified. | Inspect the actual controller, firmware, wiring, calibration, geometry, genuine feedback, startup neutral, local link-loss response and independent cutoff. With a prerequisite unverified, demonstrate sensor capture with physical output disabled. |
| REQ-SAFE-08 | Physical | Loss of the host command link shall remove propulsion locally on the vehicle. | Under supervised bench conditions interrupt the link. Observe neutral output within its declared bound without a host stop. Restoring the link alone keeps the output neutral. |
| REQ-SAFE-09 | Physical | The physical vehicle shall have an emergency cutoff independent of driving software and the command link. | With software or communication unavailable, verify the cutoff stops propulsion and takes priority. Restoring it alone leaves motion disabled. |

## Qualification practice lane and obstruction

The [practice task](concept-of-operations.md#follow-a-lane-and-stop-at-an-obstruction)
finishes at a stationary in-path obstruction after a marked straight and curve.
The [first working simulation](verification-validation.md#first-working-simulation)
demonstrates that workflow. [Full practice acceptance](verification-validation.md#first-increment-acceptance)
adds scoring, fault recovery, repeatability, replay and rehearsal with the
expected vehicle inputs. The tracker comparison informs component selection.
Physical commissioning and official course validation have their own evidence.

| ID | First applies | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-LANE-01 | Practice | The vehicle shall follow the selected marked lane through the task's lane-following segments. | Independent pose samples, the vehicle footprint and marked boundaries show progress through the practice straight and curve with the full footprint inside the lane. Apply the declared lane criteria in later course segments and verify return to the lawful lane after a permitted maneuver. Account for sampling and measurement uncertainty. |
| REQ-LANE-02 | Practice | The vehicle shall distinguish an obstruction in its intended swept corridor from an adjacent object outside it. | Place an object in each location in separate trials. The in-path case initiates the stop before contact. In the healthy adjacent case the car proceeds past the object without declaring an obstacle finish. |
| REQ-LANE-03 | Practice | The vehicle shall approach the in-path obstruction and stop within the task's declared clearance range. | Using independent footprint and obstacle geometry, verify positive separation throughout the moving approach and final nearest separation inside the predeclared range. Account for measurement uncertainty. |
| REQ-LANE-04 | Practice | Obstacle completion shall require a stop attributable to a fresh in-path observation, fresh measured standstill and withdrawal of motion permission. | Record the obstruction, the stopping phase and measured motion over the standstill interval. A zero request, a stale observation or standstill for another reason cannot produce success. |
| REQ-LANE-05 | Practice | The completed vehicle shall remain disarmed when the obstruction clears. | Remove the obstacle after completion while observations remain valid. Output stays neutral until a new arm and Start under REQ-RUN-06. |

## Simulation and diagnostic workflow

Scenarios cover [normal use](concept-of-operations.md#prepare-start-and-close-a-run) and [investigating a run](concept-of-operations.md#rehearse-investigate-and-confirm-a-fix).

| ID | First applies | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-DEV-01 | Practice | One documented simulation entry point shall open a reproducible practice session with working defaults. | From an installed checkout, open the session without specifying a profile, task, scene, pose or obstacle. Status, controls, visual context and recording are available without a second terminal. Repeat from the same start. Headless execution exercises the same task and gives a comparable result. |
| REQ-DEV-02 | Practice | The default operator view shall show where the simulated car is driving and why it stopped. Diagnostic views shall expose the observations and decisions behind that motion. | A teammate can follow vehicle position and heading relative to the lane and obstruction with run status visible. In optional views or the recording, correlate the camera, scan, detected lane, intended path, vehicle footprint, available pose estimate, requested and authorized motion, and measured response at the stop. Mark stale or unavailable visual inputs. |
| REQ-DEV-03 | Practice | Simulation shall provide an evaluation reference independent of the driving decisions and estimated trajectory. | Compare simulator vehicle position and motion against the lane boundaries, obstacle and intended path. Label the sources used for runtime standstill, any estimate and independent scoring. |
| REQ-DEV-04 | Practice | The default practice session shall record enough data to identify the run and explain its outcome. | At the end of nominal and interrupted runs a teammate can find the recording. It includes revision, environment, course, task, effective settings, interventions, relevant observations and time/frame references, path, requested and authorized motion, measured response, status and result. |
| REQ-DEV-05 | Practice | A recording shall support inspection and selected input reprocessing in isolation from physical actuation. | Use saved inputs to distinguish obstacle completion from input loss and rerun an affected computation. Recorded arm, start and motion messages cannot enable physical output. |
| REQ-DEV-06 | Practice | Exiting a simulation session shall end that session cleanly. | Exit the normal entry point during a run. Verify that permission is withdrawn, its processes end, the recording is readable and relaunch starts disarmed from the intended start. |
| REQ-DEV-07 | Practice | The simulator shall expose consistent vehicle geometry, sensor placement, input streams, transforms and time for the selected profile. | Inspect the practice setup. During first-increment acceptance rehearse the car's expected inputs without a wheel encoder. Identify any simulation-only standstill feedback and independently measure the run. Record any gap in the proposed physical motion source. |

## Later operating behavior

Each task declares its finish condition. A course hold preserves the active
task. A completed maneuver contributes to progress and completes the run
when it meets that task's declared finish. Use the same maneuver checks in
any task that includes the behavior. Apply deadline and speed-zone checks when
the selected task defines them. The [competition rules](README.md#references-for-design-decisions)
describe the escalating rounds and scoring (PDF pp. 4 and 6).

### Basic Heat

Drive one continuing course with a stop-sign intersection, pedestrian
crossing and static obstruction. Exercise the active-run wait used by later
traffic and junction maneuvers.
[Basic operating scenario](concept-of-operations.md#drive-a-course-with-stops-crossings-and-a-static-obstruction)

| ID | First applies | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-BASIC-01 | Basic Heat | The vehicle shall stop before entering a stop-sign intersection and proceed only when the stop rule, right of way and clearance are satisfied. | In a mapped or marked practice approach, observe full standstill before entry and hold entry while right of way or clearance is unresolved. |
| REQ-BASIC-02 | Basic Heat | The vehicle shall stay outside an occupied pedestrian crossing. | With the crossing occupied or its clearance uncertain, the vehicle stops before entry. It continues once the task permits entry and fresh observations establish clearance. |
| REQ-BASIC-03 | Basic Heat | The vehicle shall bypass a static obstruction in a continuing task when passing is permitted and a clear path out and back is available. | The permitted, clear case avoids contact and returns to the lawful lane. With a prohibited or obstructed path, the vehicle holds or ends the run with the reason reported. |
| REQ-BASIC-04 | Basic Heat | The system shall maintain the run and its progress while holding for a course condition in a continuing task. | A crossing or obstruction holds the active task at zero motion with the reason shown. Resume the same task when the condition clears, the rule permits movement and current observations and motion authorization support continuation. Repeat at a later signal, junction or traffic hold when supported. Loss of a required observation invokes REQ-SAFE-04. |
| REQ-BASIC-05 | Basic Heat | The vehicle shall finish a basic course task through the stop-sign, crossing and static-obstruction events. | In a single run, the recorded outcomes show each event handled and completion occurs at the declared finish. |

### Intermediate Heat

Add route choices, signals, a roundabout and parking to the Basic Heat
task. Check the parking maneuver against the selected bay and the whole
task against its declared finish.
[Intermediate operating scenario](concept-of-operations.md#follow-a-route-and-park)

| ID | First applies | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-ROUTE-01 | Intermediate Heat | The vehicle shall take the permitted movements of the selected route. | At a choice of legal exits, the vehicle takes the assigned exit. With conflicting or unavailable route guidance, the vehicle holds or ends the run with the reason reported. |
| REQ-ROUTE-02 | Intermediate Heat | The vehicle shall enter a signalized intersection only when the signal permits the selected movement and there is space to proceed. | Red, unknown and blocked cases hold before entry. A permitted clear case continues along the selected route. |
| REQ-ROUTE-03 | Intermediate Heat | The vehicle shall negotiate a roundabout according to its entry priority and assigned exit. | Observe yielding to conflicting priority traffic, entry when permitted and exit on the assigned branch. |
| REQ-ROUTE-04 | Intermediate Heat | The vehicle shall park in the selected available bay and reach confirmed standstill in the required position. | The selected-bay maneuver finishes within the boundary and pose criteria. An unavailable or uncertain bay prevents parking completion and produces a visible reason. The task result follows the declared whole-run finish. |
| REQ-ROUTE-05 | Intermediate Heat | The vehicle shall complete an intermediate course task through the Basic Heat events, signal, roundabout and parking. | In one recorded task, verify the stop-sign, crossing and static-obstruction events and the assigned movements through the signal and roundabout to the parking maneuver. Verify the declared task finish and a single result. |

### Semifinal

Run the earlier maneuvers on one circuit, trace each scored event and
prepare back-to-back starts. Apply the speed-zone requirement to any
course that includes zones.
[Combined operating scenario](concept-of-operations.md#complete-a-combined-course)

| ID | First applies | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-COMB-01 | Semifinal | The vehicle shall complete a combined course as one continuous task. | Use one arm and Start. Verify the required maneuvers in course order, the return to lane following or next legal movement at each handoff, route and progress across holds, and a single result at the whole-course finish. Repeat from a known disarmed start with another valid placement or timing, including back-to-back runs. In the final, include the moving-traffic segment and return to any remaining course elements. |
| REQ-COMB-02 | Course with speed zones | The vehicle shall obey the selected course's speed-zone limits. | Compare independently measured speeds and zone positions, including entry, exit and any maneuver transitions in the zone, with the applicable limits and tolerances. |
| REQ-COMB-03 | Semifinal | The run record shall identify the outcome of each scored event and any operator intervention. | A reviewer can trace event outcomes to one run, identify when, where and why an early stop or intervention occurred, and account for progress at the finish or timeout. Apply the same trace to the final and record the rule in effect. |

### Grand Finale

Extend the combined run with moving traffic, legal overtaking and the
officially announced surprise rule.
[Final operating scenario](concept-of-operations.md#respond-to-moving-traffic-and-a-changed-course-rule)

| ID | First applies | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-FINAL-01 | Grand Finale | The vehicle shall adjust or stop its motion for a moving obstruction. | With slower traffic or a closing gap, the vehicle maintains the required separation by slowing or stopping. |
| REQ-FINAL-02 | Grand Finale | The vehicle shall overtake slower traffic only where the applicable rule permits it and fresh observations establish a clear path to pass and return. | One permitted case passes and returns with clearance. A prohibited case or an insufficient gap results in following or stopping behind the obstruction. |
| REQ-FINAL-03 | Grand Finale | The vehicle shall obey the organizer's announced surprise rule during the full-circuit run. | Rehearse a representative rule such as a closed exit with an allowed detour. Validate the announced rule when available and include any behavior it requires. The run uses a permitted movement or records a hold or early end when it cannot proceed. |

## Competition acceptance

The [competition authority](README.md#references-for-design-decisions) identifies
the supplied rules PDF. Acceptance here uses the actual vehicle. Runtime
requirements above also support team practice, simulation and replay.

| ID | First applies | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-EVENT-01 | Physical — Timed event | The vehicle shall make all driving decisions onboard throughout a timed run. | Inspect the run setup and observe the run with teleoperation and remote driving disabled. Confirm permitted operator start, stop, monitoring and intervention procedures with event officials. PDF pp. 2–3, 7. |
| REQ-EVENT-02 | Physical — Inspection | The vehicle shall include fused or current-limited battery output. | Inspection of the installed power path verifies the required protection. PDF p. 2. |
| REQ-EVENT-03 | Physical — Inspection | The vehicle shall shield hazardous moving parts and present no exposed sharp edges. | Physical inspection verifies shielding of high-torque parts and checks accessible edges. Emergency cutoff is verified under REQ-SAFE-09. PDF pp. 2, 7. |
| REQ-EVENT-04 | Physical — Qualification | The team shall demonstrate the physical vehicle completing the autonomous obstacle-stop task on the team's practice track. | A 3–5 minute video shows lane keeping and a controlled obstacle stop with no visible remote control. PDF p. 4. |
| REQ-EVENT-05 | Physical — Qualification | The team shall document its submitted vehicle design in the qualification technical design document. | The 1–2 page submission describes sensors, compute, control, perception, emergency stop and failure handling. The team leader submits it with the video through the official channel. PDF p. 4. |

## Acceptance values and open inputs

Use exploratory runs to establish the practice settings. Before scored runs,
record the profile revision, applicable limits, measurement method and
uncertainty. Changing a limit requires a new scored run. Keep simulation
values labeled with their environment.

| What needs a value | How to establish it |
| --- | --- |
| Practice geometry and clearance (REQ-LANE-01–03, REQ-DEV-01–03) | Declare the start, lane boundaries, footprint, straight and curve, obstacle geometry and placement. Use the task to choose the near and far limits of a meaningful final stop. Check the sensor horizon, speed and demonstrated stopping distance for that scene. |
| Standstill and scoring (REQ-LANE-01, REQ-LANE-03–04) | Declare the motion source, speed tolerance and observation interval. Sample the independent simulator reference often enough to bound clearance between samples and report the margin. |
| Freshness and response (REQ-RUN-05, REQ-RUN-07, REQ-SAFE-01, REQ-SAFE-03–06, REQ-SAFE-08) | Measure normal input cadence and jitter, delay to neutral after interruption, and time and distance until measured standstill. Choose source-age, status expiry and response bounds that preserve the task's stopping clearance. |
| Physical motion evidence (REQ-SAFE-02–03, REQ-SAFE-07–09, REQ-LANE-03–04) | Inspect the installed equipment with output disabled. Confirm a genuine motion observation for standstill and measure its uncertainty. As of 2026-12-09 the car's encoder-plus-IMU filter provides dead-reckoned `odom` but is not that observation. Establish the vehicle stopping envelope in commissioning before a course trial. |
| Course and event criteria (REQ-RUN-08 and event tasks) | Confirm official layout, event order, any assigned route and bay, start and turnaround procedures, intervention rules, timer responsibility, speed zones, clearance and parking tolerances, and the announced final rule. Use labeled practice assumptions until those inputs arrive. |

## Basis and evidence

- The earlier planning/control comparison distinguishes a qualification finish
  from a continuing traffic wait. The architecture review shows why a fresh
  request alone cannot establish sensor freshness or permission. These
  observations inform REQ-LANE-04–05, REQ-BASIC-04 and REQ-SAFE-01–06.
  [Planning and control comparison](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/planning-control-comparison.md#stop-wait-and-resume) ·
  [Code quality review](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/code-quality-review.md#f1--separate-mission-execution-from-safety-authority)
- Prototype records document a measured practice finish and an invalid-lane
  abort on the provisional full-course start. Its visual tools showed the
  camera, scan, detected lane, path and requested, commanded and measured
  motion. These inform the practice scenarios and REQ-DEV-02–04.
  [Simulation record](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md#competition-reference-and-photo-informed-vehicle-2026-11-29) ·
  [Prototype views](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/operation.md#inspect-data)
- The physical requirements refer to the installed car. Published Dinoco
  source and earlier synthetic transport tests help identify commissioning
  checks. [Vehicle commissioning record](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/vehicle-commissioning-checklist.md)
