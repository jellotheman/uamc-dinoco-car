# Verification and validation

This plan traces the [requirements](system-requirements.md) to checks and the [operating scenarios](concept-of-operations.md) to teammate validation. The [architecture](system-architecture.md) and [interface control](interface-control.md) define the boundaries under test. All checks and results are **planned, pending**. Verification checks specified behavior; validation asks whether the workflow meets operating needs. Record methods, conditions, criteria, results and anomalies with traceability as described in the [NASA systems engineering handbook](https://www.nasa.gov/reference/system-engineering-handbook-appendix/) and [verification process](https://nodis3.gsfc.nasa.gov/displayAll.cfm?Internal_ID=N_PR_7123_001B_&page_name=ALL).

## Evidence and execution

Before acceptance declare the scenario, profile, geometry and start, required inputs, freshness and response limits, standstill criterion, clearance, sampling and measurement uncertainty. The [open inputs](system-requirements.md#acceptance-values-and-open-inputs) identify values still to be measured or obtained. A case dependent on an unset value is **blocked**, not passed. Retain the source and approval of each value. Neutral output and independently confirmed standstill are distinct observations.

For each execution retain case and requirement ID, revision and build, date, operator and reviewer, environment, course and profile, calibration, firmware and configuration as applicable, interventions, declared limits and measurement method, observations and timestamps, pass/fail/blocked, anomalies and links to bags, plots, video or other evidence. Preserve failures and link corrective changes and retests. Pass each row only when all its conditions are met within the declared bounds.

Simulation supports software and simulator-truth measurements. Replay supports inspection and reprocessing with physical output isolated. Bench tests use the installed vehicle under supervision; controlled physical runs require commissioning, genuine feedback and measured course conditions. Event inspection, timed operation and submissions require separate actual evidence. Synthetic or simulated results do not establish physical readiness.

### First execution workflow

Once implemented, use the normal documented ROS launch to select practice world, profile, task, pose and obstacle. Inspect the footprint, sensors, transforms and simulation clock; start recording before arm and start. Record camera, scan, clock and frames, lane/path, estimates and independent simulator motion, behavior, requested and authorized motion, status and result, plus configuration and interventions. Run the obstacle finish, then separately inject sensor loss and cancel while moving and while stopping. Measure lane envelope, obstacle clearance, response and standstill independently. Relaunch identical settings in visual and headless modes and compare outcomes. Interrupt an active run, verify clean shutdown and readable recording, then start again.

The launch and topic names are not yet established. Jazzy [rosbag2](https://github.com/ros2/rosbag2/blob/jazzy/README.md) provides `ros2 bag record`, `ros2 bag info` and `ros2 bag play`; simulation-time recording starts after the first clock message, so verify startup and outcome are captured. Keep provenance alongside the bag. In an isolated replay session without a physical command sink, inspect and reprocess nominal and input-loss recordings, including recorded arm, start and motion requests. A new simulation run is needed to observe motion resulting from a change.

## System verification matrix

Each row is a requirement check, pending. **Sim** uses the normal simulated launch and recording, with fault injection as specified; **Replay** uses isolated recorded input; **Bench** uses the installed vehicle under supervision; **Physical** uses a controlled commissioned vehicle; **Inspect** reviews an artifact or installation. The complete acceptance text in the requirements governs this summary.

| Requirement | Stage / method | Setup and observable pass condition |
| --- | --- | --- |
| REQ-RUN-01 | First / Sim | Startup status matches selected mode, course, task, world and pose before motion permission. |
| REQ-RUN-02 | First / Sim | Withhold then restore each startup input: output is neutral and blocker named; readiness becomes possible without arming. |
| REQ-RUN-03 | First / Sim | Try start disarmed, arm alone, then arm and start; only the last permits autonomous motion. |
| REQ-RUN-04 | First / Sim | Status distinguishes setup, ready/disarmed, armed, driving, stopping, completed, cancelled and faulted, authorization and stop reason; later it also distinguishes healthy waiting. |
| REQ-RUN-05 | First / Sim | Cancel while moving and obstacle-stopping; permission is withdrawn within bound, accepted cancellation yields cancelled result, and standstill is evidenced when available. |
| REQ-RUN-06 | First / Sim | After completion, cancellation or fault, restore inputs and inject old-run requests. Output stays neutral until a new arm and start, with fault reset per safety case. Old-run requests remain ineligible after the new run starts. |
| REQ-RUN-07 | First / Sim | Interrupt status while driving and after a stop request; after the age limit the view reports progress, motion confirmation and outcome unknown. |
| REQ-RUN-08 | Deferred — Timed task / Sim and actual timed use | Let configured deadline expire before completion; result is timed out with progress and permission withdrawn. Confirm timer responsibility and behavior in actual timed use when available. |
| REQ-RUN-09 | First / Sim; timeout deferred | For completion, cancellation and fault, result identifies run, course, task, settings, outcome, reason and last progress; late or duplicate status cannot replace it. Repeat for timeout when available. |
| REQ-SAFE-01 | First / Sim | Maintain nonzero request through startup, disarm, cancel and fault; final propulsion is neutral within bound, task logic cannot arm or reset. |
| REQ-SAFE-02 | Physical / Bench and Physical | Mode transfer while moving or armed is denied; disarmed standstill permits transfer, old source cannot command and new source stays disarmed. |
| REQ-SAFE-03 | Physical / Bench and Physical | Release manual permission or lose fresh enable or motion input; withdraw motion within bound; reconnect alone does not restore it. |
| REQ-SAFE-04 | First / Sim | Withhold, invalidate and freeze each required input including lane and obstacle; neutral and named reason appear within bound. Repeated derived output retains source age; clock pause/reset cannot extend permission. |
| REQ-SAFE-05 | First / Sim | Expire selected request, inject non-finite and wrong-source requests, and exceed profile speed, steering, acceleration and direction bounds; invalid requests cause no motion, out-of-range outputs are bounded or neutral. |
| REQ-SAFE-06 | First / Sim | Reset fails with active fault, blocked readiness or unconfirmed standstill. After all clear, reset returns disarmed. |
| REQ-SAFE-07 | Physical / Inspect and Bench | Verify installed controller, firmware, wiring, startup neutral, local link-loss stop, independent cutoff, genuine motion/health feedback and measured geometry, sensor and actuator calibration. Any unverified item permits only output-disabled sensor capture. |
| REQ-SAFE-08 | Physical / Bench | Silence or disconnect host link; installed output reaches neutral within measured bound without host stop; reconnection alone leaves it neutral. |
| REQ-SAFE-09 | Physical / Bench | With software blocked or communications unavailable, actual independent cutoff stops propulsion, has priority, and restoration alone leaves motion disabled. |
| REQ-LANE-01 | First / Sim | Independent pose and vehicle envelope stay within straight and curved lane boundaries with justified sampling and measurement margin. |
| REQ-LANE-02 | First / Sim | Obstacle inside swept corridor causes stop indication before contact; adjacent outside obstacle does not end a healthy run as obstacle finish. |
| REQ-LANE-03 | First / Sim; Physical after commissioning | Independently measure nearest footprint separation throughout approach and at standstill; no contact and final clearance meets declared task criterion. |
| REQ-LANE-04 | First / Sim; Physical after commissioning | Completion follows fresh measured standstill and withdrawal of terminal authorization; zero request or stale feedback alone cannot complete. |
| REQ-LANE-05 | First / Sim | Remove obstacle after completion while observations remain valid; output stays neutral until new arm and start. |
| REQ-DEV-01 | First / Sim | Relaunch identical world, profile, task, pose and obstacle visually and headlessly; both exercise the same task with comparable outcomes. |
| REQ-DEV-02 | First / Sim | Jointly inspect camera, scan, lane/path, pose when available, behavior, stop reason and requested, authorized and measured motion. |
| REQ-DEV-03 | First / Sim | Compare independent simulator position and motion with estimated state and requested path; record sources and limitations. |
| REQ-DEV-04 | First / Sim and Inspect | For nominal and interrupted runs inspect record for revision, environment, course, task, configuration, interventions, observations, time/frames, estimates/path, requested, authorized and measured motion, status and result. |
| REQ-DEV-05 | First / Replay | Isolate physical actuation; teammate inspects and reprocesses inputs and distinguishes obstacle completion from input loss. Recorded request, arm or start cannot enable physical output. |
| REQ-DEV-06 | First / Sim | Interrupt an active run and stop launch; authorization is withdrawn, processes terminate, recording is readable and the entry point starts a new session. |
| REQ-DEV-07 | First / Sim | Inspect footprint, sensor placement, streams, transforms and simulation time through normal launch; rehearse no-wheel-encoder profile with expected car input types and separate simulator motion scoring. |
| REQ-BASIC-01 | Deferred — Basic Heat / Sim, then Physical | Approach stop sign: full standstill precedes entry; unresolved right of way or clearance holds entry. |
| REQ-BASIC-02 | Deferred — Basic Heat / Sim, then Physical | Occupied or uncertain crossing holds vehicle outside; fresh clearance and task permission allow continuation. |
| REQ-BASIC-03 | Deferred — Basic Heat / Sim, then Physical | Permitted clear bypass avoids contact and returns to lawful lane; prohibited or blocked path holds or ends with reason. |
| REQ-BASIC-04 | Deferred — Basic Heat / Sim, then Physical | Crossing or obstruction produces zero-motion healthy wait with active task and reason; resume requires cleared condition, fresh observations and authorization; input loss invokes safety stop. |
| REQ-BASIC-05 | Deferred — Basic Heat / Sim, then Physical | One recorded run handles stop sign, crossing and static obstruction and completes at declared finish. |
| REQ-ROUTE-01 | Deferred — Intermediate Heat / Sim, then Physical | At legal exit choice follow assigned route; conflicting or missing guidance holds or ends with reason. |
| REQ-ROUTE-02 | Deferred — Intermediate Heat / Sim, then Physical | Red, unknown and blocked cases hold before entry; permitted signal and clear space allow selected movement. |
| REQ-ROUTE-03 | Deferred — Intermediate Heat / Sim, then Physical | Yield to occupied approach, enter when permitted and exit assigned roundabout branch. |
| REQ-ROUTE-04 | Deferred — Intermediate Heat / Sim, then Physical | Park in selected available bay within declared boundary and pose with confirmed standstill; unavailable or uncertain bay blocks completion with reason. |
| REQ-COMB-01 | Deferred — Semifinal / Sim, then Physical | Complete earlier events in course order as one task; holds preserve route and progress and one result closes the run. Repeat with another valid placement or timing. |
| REQ-COMB-02 | Deferred — Semifinal / Sim, then Physical | Compare independent speed and position through zone entry and exit with applicable limits and tolerances. |
| REQ-COMB-03 | Deferred — Semifinal / Inspect recording | Locate each scored event and intervention; record identifies outcomes and when, where and why early stops or interventions occurred. |
| REQ-FINAL-01 | Deferred — Grand Finale / Sim, then Physical | Introduce slower traffic or closing gap; independent measurements show slowing or stopping maintains required separation. |
| REQ-FINAL-02 | Deferred — Grand Finale / Sim, then Physical | Permitted clear pass returns with clearance; prohibited pass or insufficient gap produces following or stopping behind traffic. |
| REQ-FINAL-03 | Deferred — Grand Finale / Sim, then event | Rehearse supported restriction and check actual announced rule: choose allowed movement or hold with reason if unable to proceed. |
| REQ-EVENT-01 | Physical — Timed event / Inspect and observe | Inspect setup and observe actual timed run with teleoperation and remote driving disabled; confirm permitted operator actions with officials and onboard driving decisions throughout. |
| REQ-EVENT-02 | Physical — Inspection / Inspect | Inspect installed battery output for fuse or current limiting. |
| REQ-EVENT-03 | Physical — Inspection / Inspect | Inspect shielding of hazardous high-torque moving parts and accessible edges for exposed sharp edges. |
| REQ-EVENT-04 | Physical — Qualification / Physical and video | Capture required 3–5 minute video on team practice track showing autonomous lane keeping and controlled obstacle stop with no visible remote control. |
| REQ-EVENT-05 | Physical — Qualification / Inspect submission | Check 1–2 page design document covers sensors, compute, control, perception, emergency stop and failure handling; retain evidence of team leader submission with video through official channel. |

### Simulator process failures

The [simulation architecture](system-architecture.md#deployment-and-evidence) requires adapter command expiry and stopping the simulation on adapter or bridge exit because Harmonic steering retains its last target. During a moving run expire the authorization feed, then separately terminate the adapter and the bridge. Observe independent simulator motion or process teardown: expired commands stop simulated motion within the declared bound, and adapter or bridge exit stops the simulation. Check shutdown and restart as well as the ROS command; a neutral message by itself is insufficient evidence of simulated motion stopping.

### Tracker reuse trial

Use the same scene and declared limits to evaluate the [tracker trial](system-architecture.md#first-increment)
against lane clearance, obstacle stopping, input expiry and cancellation.
Record the available odometry and transforms, any simulation-only inputs,
and whether rolling path replacement and hold work within the task's timing
and compute limits. Record the failed fit criterion before choosing the local
fallback. Run the same system checks with whichever tracker is selected.

## Scenario validation and increment gates

A teammate who did not author the workflow performs each scenario and explains the outcome using the operator view and saved evidence. Record observations, confusion, unexpected interventions and whether the operating purpose was met; failures create follow-up work. These demonstrations complement requirement verification.

| Increment and ConOps scenario | Representative validation and evidence |
| --- | --- |
| Qualification — [lane and obstruction](concept-of-operations.md#follow-a-lane-and-stop-at-an-obstruction), [interruption](concept-of-operations.md#handle-an-interrupted-run), [diagnosis](concept-of-operations.md#rehearse-investigate-and-confirm-a-fix) | Teammate configures, launches and observes the run, explains completion, then distinguishes cancellation and sensor loss using status and replay. Repeat simulation; physical qualification awaits commissioning and actual video. |
| Basic Heat — [stops, crossing and static obstruction](concept-of-operations.md#drive-a-course-with-stops-crossings-and-a-static-obstruction) | Follow one task through all three events, distinguish healthy wait from failure, and explain final outcome; recheck qualification stops and faults. |
| Intermediate Heat — [route and park](concept-of-operations.md#follow-a-route-and-park) | Select route and observe signal, roundabout and selected-bay finish; explain blocked guidance or unavailable bay. Recheck affected basic interfaces. |
| Semifinal — [combined course](concept-of-operations.md#complete-a-combined-course) | Repeat continuous runs with changed valid placement or timing; follow progress across holds and locate scored events and interventions in the record. |
| Grand Finale — [moving traffic and changed rule](concept-of-operations.md#respond-to-moving-traffic-and-a-changed-course-rule) | Observe permitted overtake and prohibited or insufficient-gap response, apply a rehearsal restriction and check the actual announced rule when available. Recheck combined course. |

Official layout, routes, maneuver and timing criteria remain organizer inputs; label team practice assumptions and repeat affected checks against actual rules. The [event mapping](README.md#event-mapping) separates organizer evidence from practice readiness.

## Earlier evidence informing these checks

The v1 [simulation record](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md) reports obstacle-stop runs and odometry drift, motivating independent truth and fault cases. Its [safety gate](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/control/uamc_control/safety_gate.py) checks input and command freshness; the [architecture review](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/code-quality-review.md) highlights source age and independent authority. The [planning comparison](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/planning-control-comparison.md) motivates separate finish and healthy-wait checks. The v1 [PTY test](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/io/test/test_real_node_pty.py) uses synthetic calibration and a test-created terminal, not a car. These records guide test design; none is a v2 result.
