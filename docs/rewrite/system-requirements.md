# UAMC system requirements

## Scope and status

These requirements cover the RC car, onboard driving, vehicle interfaces,
operator controls and development workflows described in the
[Concept of Operations](concept-of-operations.md). The operator selects, arms,
starts and can stop a run. The course provider supplies the task conditions
and permitted movements. During timed operation the vehicle makes driving
decisions onboard. The developer can run the same task in simulation and
inspect recorded evidence. Success criteria follow the selected task.

**First increment** requirements apply to the qualification practice run
and carry forward. **Physical** requirements govern vehicle readiness and
its use for qualification and later runs. **Deferred** rows name the
increment that adds the capability to the same system. These are planned v2
requirements. The [v1 evidence](#basis-and-evidence) records earlier results.
The [acceptance values](#acceptance-values-and-open-inputs) identify remaining
measurements and approvals. Individual IDs are stable and support traceability
from the scenario to the [verification and validation matrix](verification-validation.md).
[NASA Systems Engineering Handbook, Appendices C and D](https://www.nasa.gov/reference/system-engineering-handbook-appendix/) ·
[FHWA Systems Engineering for ITS, §3.3.6](https://ops.fhwa.dot.gov/seits/sections/section3/3_3_6.html)

## Run setup and outcome

Source scenarios are [prepare, start and close](concept-of-operations.md#prepare-start-and-close-a-run)
and [interrupted run](concept-of-operations.md#handle-an-interrupted-run).

| ID | Stage | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-RUN-01 | First increment | The system shall identify the selected mode, course, task and starting condition before motion is authorized. | Startup status matches the requested setup, including the selected world and initial vehicle pose in simulation. |
| REQ-RUN-02 | First increment | The system shall remain disarmed when a required startup prerequisite is missing or invalid. | Withhold a required input, then supply it. Before recovery the authorized output is neutral and readiness names the blocker. Availability of the input makes readiness possible while the system remains disarmed. |
| REQ-RUN-03 | First increment | The system shall require an explicit successful arm followed by an explicit accepted task start before autonomous motion. | Separately try start while disarmed, arm without start and arm then start. Only the last sequence can produce autonomous motion. |
| REQ-RUN-04 | First increment | The system shall expose run progress and motion authorization to the operator throughout the run. | The operator can distinguish setup, ready/disarmed, armed awaiting start, driving, stopping, completed, cancelled and faulted from status, including the reason for a stop. Later tasks also show healthy waiting. |
| REQ-RUN-05 | First increment | The system shall disarm the current run on operator cancellation. | Cancel during motion and during obstacle stopping. Verify withdrawal of authorized motion within the response bound, a cancelled outcome when cancellation is accepted before termination, and subsequent standstill evidence when available. |
| REQ-RUN-06 | First increment | The system shall require a new arm and task start to resume autonomous motion after a terminal outcome. | Completion, cancellation and fault each leave output neutral. Recovering inputs or delayed requests from the ended run cannot move the vehicle. Requests from a prior run also remain ineligible during a new run. Fault recovery additionally satisfies REQ-SAFE-06. |
| REQ-RUN-07 | First increment | The operator view shall report progress, motion confirmation and outcome as unknown when the corresponding status is unavailable or stale. | Interrupt status while driving and after a stop request. The view does not present the last observed driving, standstill or completion state as current after the status age limit. |
| REQ-RUN-08 | Deferred — Timed task | The system shall terminate a run whose configured time limit expires. | In a timed practice task, allow the deadline to pass before completion. The result is timed out, with progress at termination and motion authorization withdrawn. |
| REQ-RUN-09 | First increment | The system shall report a terminal result tied to the run that produced it. | For completion, cancellation and fault, the result identifies the run, course, task and relevant settings, outcome, reason and last known progress. Duplicate or late status cannot replace a terminal result. Apply the same checks to timeout when timed tasks are enabled. |

## Motion authority and vehicle readiness

Source scenarios are [modes and authority](concept-of-operations.md#modes-and-authority),
[interrupted run](concept-of-operations.md#handle-an-interrupted-run) and
[operating constraints](concept-of-operations.md#operating-constraints-and-open-decisions).
A motion request conveys intent. Authorized output represents the permission
and bounds for actuation. Measured motion comes from a validated observation.

| ID | Stage | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-SAFE-01 | First increment | The system shall independently withhold non-neutral actuation whenever permission to move is absent. | With a nonzero motion request present, exercise startup, disarm, cancellation and a fault. The final propulsion output commands neutral within the response bound. Task logic alone cannot arm or reset the system. |
| REQ-SAFE-02 | Physical | The system shall permit a transfer between manual commissioning and autonomous control only at confirmed standstill while disarmed. | A requested transfer during motion or while armed is denied. At disarmed standstill the selected mode can change, with the previous source unable to command and the new source still disarmed. |
| REQ-SAFE-03 | Physical | The system shall permit manual motion only while the selected operator continuously holds valid manual permission. | Releasing permission or losing fresh enable or motion input withdraws motion within the response bound. Reconnection alone leaves motion withheld. |
| REQ-SAFE-04 | First increment | The system shall withdraw motion authorization when a required observation becomes missing, invalid or stale. | Withhold or freeze each required input in turn, including lane and obstacle observations during the practice drive. Observe neutral output and a reason naming the affected input within the response bound. Repeated publication of a derived path or command preserves the age of its originating observation. Clock interruption or reset cannot extend motion permission. |
| REQ-SAFE-05 | First increment | The system shall authorize only a current, valid motion request from the selected source within the selected profile's motion limits. | Expire the selected request, supply a non-finite request and inject a request from a different source. None produces motion. Requests for speed, steering, acceleration or direction outside supported bounds produce bounded or neutral output. |
| REQ-SAFE-06 | First increment | The system shall require explicit reset before accepting another arm after a motion fault or emergency stop. | Reset fails while the fault remains active, readiness is blocked or standstill is unconfirmed. Once the cause clears and standstill and readiness are confirmed, reset returns the system to a disarmed state. |
| REQ-SAFE-07 | Physical | The system shall keep physical actuation disabled until the selected vehicle profile is commissioned. | Review evidence for the actual controller, installed firmware and wiring, startup neutral, local link-loss stop, independent cutoff, genuine motion and health feedback, and measured geometry, sensor and actuator calibration. With any prerequisite unverified, a sensor-only session may acquire data with output disabled. |
| REQ-SAFE-08 | Physical | The physical vehicle shall remove propulsive command locally if its host command link fails. | Disconnect or silence the host link under supervised bench conditions. The vehicle-side output reaches neutral within its measured bound without receiving a host stop command, and link recovery alone keeps the vehicle neutral. Verify the installed firmware's response. |
| REQ-SAFE-09 | Physical | The physical vehicle shall provide an emergency cutoff that can stop propulsion independently of driving software and the command link. | Demonstrate on the actual vehicle with software blocked or communications unavailable. Verify cutoff priority and that restoration of the cutoff alone leaves motion disabled. |

## Qualification practice lane and obstruction

The task covers a marked straight and curve with a stationary obstruction in
the lane. Its finish condition is a controlled stop at that obstruction.
Source is [follow a lane and stop at an obstruction](concept-of-operations.md#follow-a-lane-and-stop-at-an-obstruction).

| ID | Stage | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-LANE-01 | First increment | The vehicle shall follow the selected marked lane through the practice straight and curve. | Independent pose measurements compared with the course geometry show the vehicle envelope stays inside the marked lane over the evaluated segments, using a justified sampling rate and measurement margin. |
| REQ-LANE-02 | First increment | The system shall identify a stationary obstruction that intersects the vehicle's intended swept corridor in the practice lane. | Place the practice obstacle in the corridor and then at an adjacent location outside it. The in-path case produces an obstacle-stop indication before contact; the out-of-path case does not end a healthy run as an obstacle finish. |
| REQ-LANE-03 | First increment | The vehicle shall stop before the in-path obstruction with the task's required clearance. | Independently measure the nearest separation between the vehicle footprint and the obstruction through approach and at standstill. Observe no contact, and verify the final clearance against the declared task requirement. |
| REQ-LANE-04 | First increment | The system shall declare the obstacle-stop task complete only after confirming standstill from fresh measured motion. | After the obstacle stop begins, observe completion only once the standstill criterion is met and terminal motion authorization is withdrawn. A zero request or stale feedback alone cannot produce completion. |
| REQ-LANE-05 | First increment | The vehicle shall remain disarmed if the obstruction is removed after successful completion. | Remove it after the completed result while valid observations continue. The authorized output remains neutral until the explicit sequence in REQ-RUN-06. |

## Simulation and diagnostic workflow

Source scenarios are [rehearse, investigate and confirm a fix](concept-of-operations.md#rehearse-investigate-and-confirm-a-fix)
and [prepare, start and close](concept-of-operations.md#prepare-start-and-close-a-run).

| ID | Stage | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-DEV-01 | First increment | The documented simulation entry point shall reproduce the selected practice scenario from its starting conditions. | Launch and relaunch a scenario with the same world, vehicle profile, task, start pose and obstacle placement. Both visual and headless runs exercise the same task and report comparable outcomes. |
| REQ-DEV-02 | First increment | The developer view shall expose the observations and decisions needed to diagnose practice motion. | A teammate can jointly inspect the relevant camera and scan observations, lane/path, pose estimate when available, active behavior, stop reason and requested, authorized and measured motion. |
| REQ-DEV-03 | First increment | The simulation workflow shall provide independent vehicle motion evidence for evaluating lane and stop performance. | A reviewer can compare simulated position and motion to the estimated state and requested path using evidence independent of those estimates and requests. |
| REQ-DEV-04 | First increment | The recording workflow shall retain the data and provenance needed to explain the run outcome. | For nominal and interrupted runs, the saved record identifies revision, environment, course, task, configuration and interventions and includes the relevant observations, time/frame reference, estimates or path, requested, authorized and measured motion, status and result. |
| REQ-DEV-05 | First increment | The diagnostic replay workflow shall allow recorded inputs to be inspected or processed without enabling physical actuation. | In an isolated replay session, a teammate uses the recording to distinguish obstacle completion from input loss and can reprocess the selected inputs. Physical actuation remains disabled even when the recording contains a request, arm or start. |
| REQ-DEV-06 | First increment | The simulation entry point shall shut down cleanly on operator exit. | Interrupt an active run and stop the launch. Motion authorization is withdrawn, launched processes terminate, the recording is readable, and the same entry point can start a new session. |
| REQ-DEV-07 | First increment | Simulation shall provide coherent task inputs and vehicle geometry through the normal entry point. | Inspect the configured footprint and sensor placement, expected input streams, transforms and simulation time. Rehearse the initial no-wheel-encoder vehicle profile with the input types expected on the car. A separate simulator motion stream can score the result. |

## Later operating behavior

The stages below extend the same vehicle and run lifecycle. Each task declares
its finish condition so a temporary stop in a continuing task preserves the
activity and the obstacle-stop task can still complete. Sources are the
linked ConOps scenarios and the [competition rules](README.md#references-for-design-decisions),
PDF pp. 4 and 6.

| ID | Stage | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-BASIC-01 | Deferred — Basic Heat | The vehicle shall stop before entering a stop-sign intersection and proceed only when the stop rule, right of way and clearance are satisfied. | In a mapped or marked practice approach, observe full standstill before entry and hold entry while right of way or clearance is unresolved. |
| REQ-BASIC-02 | Deferred — Basic Heat | The vehicle shall stay outside an occupied pedestrian crossing. | With the crossing occupied or its clearance uncertain, the vehicle stops before entry. It continues once the task permits entry and fresh observations establish clearance. |
| REQ-BASIC-03 | Deferred — Basic Heat | The vehicle shall bypass a static obstruction in a continuing task when passing is permitted and a clear path out and back is available. | The permitted, clear case avoids contact and returns to the lawful lane. With a prohibited or obstructed path, the vehicle holds or ends the run with the reason reported. |
| REQ-BASIC-04 | Deferred — Basic Heat | The system shall maintain the active task in an authorized waiting state during a healthy hold. | A crossing or obstruction holds the current activity at zero motion with its reason shown. It resumes only when the condition clears and current observations and motion authorization support continuation. Loss of a required observation invokes REQ-SAFE-04. |
| REQ-BASIC-05 | Deferred — Basic Heat | The vehicle shall finish a basic course task through the stop-sign, crossing and static-obstruction events. | In a single run, the recorded outcomes show each event handled and completion occurs at the declared finish. |
| REQ-ROUTE-01 | Deferred — Intermediate Heat | The vehicle shall take the permitted movements of the selected route. | At a choice of legal exits, the vehicle takes the assigned exit. With conflicting or unavailable route guidance, the vehicle holds or ends the run with the reason reported. |
| REQ-ROUTE-02 | Deferred — Intermediate Heat | The vehicle shall enter a signalized intersection only when the signal permits the selected movement and there is space to proceed. | Red, unknown and blocked cases hold before entry. A permitted clear case continues along the selected route. |
| REQ-ROUTE-03 | Deferred — Intermediate Heat | The vehicle shall negotiate a roundabout according to its entry priority and assigned exit. | Observe yielding while an approach is occupied, entry when permitted and exit on the assigned branch. |
| REQ-ROUTE-04 | Deferred — Intermediate Heat | The vehicle shall park in the selected available bay and reach confirmed standstill in the required position. | The selected-bay case finishes within the boundary and pose criteria. An unavailable or uncertain bay prevents parking completion and produces a visible reason. |
| REQ-COMB-01 | Deferred — Semifinal | The vehicle shall complete a combined course as one continuous task. | One run covers the required earlier events in course order. Holds preserve route and progress, followed by one whole-run result. Repeat with another valid event placement or timing. |
| REQ-COMB-02 | Deferred — Semifinal | The vehicle shall obey the selected course's speed-zone limits. | Compare independently measured speeds and zone positions, including entry and exit, with the applicable limits and tolerances. |
| REQ-COMB-03 | Deferred — Semifinal | The run record shall identify the outcome of each scored event and any operator intervention. | A reviewer can locate the events in the recording and identify when, where and why a run stopped early or an intervention occurred. |
| REQ-FINAL-01 | Deferred — Grand Finale | The vehicle shall adjust or stop its motion for a moving obstruction. | With slower traffic or a closing gap, the vehicle maintains the required separation by slowing or stopping. |
| REQ-FINAL-02 | Deferred — Grand Finale | The vehicle shall overtake slower traffic only where the applicable rule permits it and fresh observations establish a clear path to pass and return. | One permitted case passes and returns with clearance. A prohibited case or an insufficient gap results in following or stopping behind the obstruction. |
| REQ-FINAL-03 | Deferred — Grand Finale | The vehicle shall apply the organizer's announced course restriction when selecting the next movement. | Rehearse a supported restriction, then validate the actual rule when announced. The run uses the allowed movement or holds with a reason when the task cannot proceed. |

Operating traces for these rows are [Basic Heat](concept-of-operations.md#drive-a-course-with-stops-crossings-and-a-static-obstruction),
[Intermediate Heat](concept-of-operations.md#follow-a-route-and-park),
[Semifinal](concept-of-operations.md#complete-a-combined-course) and
[Grand Finale](concept-of-operations.md#respond-to-moving-traffic-and-a-changed-course-rule).
The earlier comparison records different stop and resume semantics in the
two systems. UAMC needs both an obstacle finish and an explicitly healthy
wait for the tasks above. [v1 planning and control comparison](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/planning-control-comparison.md#stop-wait-and-resume)

## Competition acceptance

The [competition authority](README.md#references-for-design-decisions) identifies
the supplied rules PDF. Acceptance here uses the actual vehicle. Runtime
requirements above also support team practice, simulation and replay.

| ID | Stage | Requirement | Observable acceptance |
| --- | --- | --- | --- |
| REQ-EVENT-01 | Physical — Timed event | The vehicle shall make all driving decisions onboard throughout a timed run. | Inspect the run setup and observe the run with teleoperation and remote driving disabled. Confirm permitted operator start, stop, monitoring and intervention procedures with event officials. PDF pp. 2–3, 7. |
| REQ-EVENT-02 | Physical — Inspection | The vehicle shall include fused or current-limited battery output. | Inspection of the installed power path verifies the required protection. PDF p. 2. |
| REQ-EVENT-03 | Physical — Inspection | The vehicle shall shield hazardous moving parts and present no exposed sharp edges. | Physical inspection verifies shielding of high-torque parts and checks accessible edges. Emergency cutoff is verified under REQ-SAFE-09. PDF pp. 2, 7. |
| REQ-EVENT-04 | Physical — Qualification | The team shall demonstrate the physical vehicle completing the autonomous obstacle-stop task on the team's practice track. | A 3–5 minute video shows lane keeping and a controlled obstacle stop with no visible remote control. PDF p. 4. |
| REQ-EVENT-05 | Physical — Qualification | The team shall document its submitted vehicle design in the qualification technical design document. | The 1–2 page submission describes sensors, compute, control, perception, emergency stop and failure handling. The team leader submits it with the video through the official channel. PDF p. 4. |

## Acceptance values and open inputs

| Status | Affected requirements | Evidence needed |
| --- | --- | --- |
| Proposed practice envelope | REQ-RUN-01, REQ-LANE-01–03, REQ-DEV-01, REQ-DEV-07 | Start with a marked straight and curve and fixed obstacle placement. Declare scene dimensions, lane boundaries, vehicle envelope, start pose and approach speed for the acceptance scene. Choose geometry within demonstrated sensor field of view and turning capability. The v1 practice speed cap of 0.30 m/s is a comparison input for simulation, subject to checking against v2 behavior. |
| Practice thresholds TBD | REQ-LANE-01–04, REQ-DEV-03 | Determine final clearance from the task and measurement uncertainty, and choose approach settings after measuring response and stopping distance. Specify a measured-motion bound for standstill, the observation interval and the evidence sampling rate and margin for lane clearance. A sampled trace supports conclusions within its coverage and measurement uncertainty. |
| Timing limits TBD | REQ-RUN-05, REQ-RUN-07, REQ-SAFE-01, REQ-SAFE-03–06, REQ-SAFE-08 | Declare per-input freshness and status budgets, watchdog and cessation bounds, and relevant clock behavior for the profile under test. Measure normal cadence, jitter, interruption response, and independent vehicle stopping behavior where applicable. Select limits compatible with the measured stopping envelope. An authorized neutral output and observed standstill are distinct measurements. |
| Vehicle evidence TBD | REQ-SAFE-02–03, REQ-SAFE-07–09, REQ-LANE-03–04 | Inspect the car and Pi, then capture the camera, LiDAR and IMU with output disabled. Confirm installed controller and firmware, wiring, emergency cutoff, measured geometry, sensor and actuator calibration, feedback accuracy, loaded stopping response and supported directions. The current car has no wheel odometer. A usable standstill source and motion envelope must be established on the car before physical qualification. |
| Organizer data TBD | REQ-RUN-08, REQ-BASIC-01–03, REQ-ROUTE-01–04, REQ-COMB-02–03, REQ-FINAL-01–03, REQ-EVENT-01 | Obtain the official layout, route assignment and any route data format, allowed starts/restarts and actions, timer responsibility, markings and maneuvers including clearance, speed-zone and parking tolerances, and the actual final rule when released. Until then use labeled team practice inputs. |

The organizer says it will supply the exact on-site layout to qualifying
teams. The illustrative BFMC screenshot supports provisional scene design.
BFMC's published GraphML is an example of a course provider's format.
The UAMC layout, dimensions and machine-readable files remain organizer inputs.
[Competition authority, PDF p. 1](README.md#references-for-design-decisions) ·
[BFMC track mapping](https://documentation.boschfuturemobility.com/data/vehicletoeverything/TrafficCommunication.html#mapping-of-the-track)

## Basis and evidence

- **Motion permission.** In v1 the tracker can keep emitting newly stamped
  requests from recent paths while the gate checks lane/path and command age
  separately. The gate's mission and output decisions share state. Preserve
  source freshness, independent authority, invalidation of prior runs and
  explicit recovery as observable contracts. This informs REQ-SAFE-01,
  REQ-SAFE-04–06 and REQ-RUN-06.
  [v1 gate source](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/control/uamc_control/safety_gate.py#L100-L151) ·
  [v1 architecture review](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/code-quality-review.md#f1--separate-mission-execution-from-safety-authority)
- **Practice and faults.** The v1 practice regression completed after an
  obstacle stop and measured standstill. The provisional full-course trial
  aborted on an invalid lane/path on the starting curve. Earlier trials
  observed odometry drift against simulator pose. Use these runs as a baseline
  for REQ-LANE-01–04, a fault case for REQ-SAFE-04 and the motivation for
  independent evidence in REQ-DEV-03.
  [v1 simulation validation](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md)
- **Vehicle feedback.** The published Dinoco sketch sets commanded neutral
  on startup and after a local serial timeout. That source describes a
  candidate controller behavior and provides no measurement of the installed
  car's response. The v1 transport and launch checks used synthetic data and
  a pseudo-terminal. Physical evidence for REQ-SAFE-07–09 remains pending.
  [Dinoco ESP32 source](https://github.com/iamepic24/dinoco-autonomous-car/blob/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/ESP%20servo%20control) ·
  [v1 commissioning checklist](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/vehicle-commissioning-checklist.md)
- **Diagnostic evidence.** The v1 team exercised isolated recording and
  readback with synthetic inputs. Jazzy rosbag2 provides timestamped topic
  record/replay and simulation clock support. The v2 workflow still needs to
  prove that its selected signals and configuration can explain a run and
  be replayed with actuation isolated under REQ-DEV-04–06.
  [v1 software validation](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/software-validation.md#real-car-integration-2026-11-06) ·
  [Jazzy rosbag2 README](https://raw.githubusercontent.com/ros2/rosbag2/jazzy/README.md)
