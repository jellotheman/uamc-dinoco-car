# UAMC rewrite

UAMC is an autonomous RC car for marked, controlled courses. The target is a
complete urban run: follow lanes, obey signs and signals, yield at crossings
and roundabouts, navigate an assigned route where required, avoid obstacles,
park, and handle moving traffic under the applicable rules. The timed drive
runs onboard. The team prepares the car and course, observes the run and
reviews the evidence, with independent emergency cutoff available on the
physical car.

The same driving system supports a short practice lane, progressively richer
courses and the full competition. Each task selects a course, start, allowed
maneuvers and finish. The mission owns the run's progress and outcome.
Motion authorization independently decides what the vehicle may execute.
A traffic wait can continue the same run when conditions permit. Completion,
cancellation and faults end the run and require a fresh arm and Start.
[Operating workflow](concept-of-operations.md#operating-scenarios) ·
[System responsibilities](system-architecture.md#responsibilities-and-command-flow) ·
[Course and rule inputs](interface-control.md#if-course)

The design targets ROS 2 Jazzy, Gazebo Harmonic and C++17 in the
[v2 worktree](../../AGENTS.md). v2 has design documents and pending
implementation and acceptance. The v1 practice stop is prior simulator
evidence. Physical output stays disabled until the installed controller,
firmware, wiring, feedback, calibration and independent cutoff are verified.

## Event mapping

Build capabilities cumulatively on the same run, vehicle and motion
interfaces. This is the proposed delivery sequence. The organizer's brief
defines event obligations and scoring. Team-defined scenes and rules support
practice until the official layout, route instructions and procedures are
confirmed. Prepare vehicle commissioning in parallel with simulation and
replay. Later routed and parking tasks also need qualified vehicle state and
maneuver limits for the selected profile.
[Scenario gates](verification-validation.md#scenario-validation-and-increment-gates)

| Delivery checkpoint | What the vehicle does | What this adds to the system | Design details |
| --- | --- | --- | --- |
| [Qualification practice](concept-of-operations.md#follow-a-lane-and-stop-at-an-obstruction) | Follow a marked straight and curve, then finish at measured standstill with clearance from a stationary obstruction. | Establish one reproducible session with perception, local tracking, run control, independent authorization, operator Stop and a readable record. Collect actual qualification evidence on the team's track after commissioning. | [Requirements](system-requirements.md#qualification-practice-lane-and-obstruction) · [Practice bindings](interface-control.md#first-practice-bindings) |
| [Basic Navigation Heat](concept-of-operations.md#drive-a-course-with-stops-crossings-and-a-static-obstruction) | Stop at an intersection, yield at a crossing and take a permitted clear bypass before continuing to the finish. | Add traffic observations, rule-based waits and local maneuver references. Preserve run progress during a hold and verify a lawful return to the lane. | [Requirements](system-requirements.md#basic-heat) · [Observations](interface-control.md#if-observations) · [References](interface-control.md#if-reference) |
| [Intermediate Navigation Heat](concept-of-operations.md#follow-a-route-and-park) | Add a signal-controlled intersection, roundabout and autonomous parking to the preceding driving capabilities. | Select legal branches and a designated bay from the task's course and route inputs. Qualify the state and steering each maneuver needs. Prove parking with measured standstill and the required bay position. | [Requirements](system-requirements.md#intermediate-heat) · [Vehicle state](interface-control.md#if-state) · [Route](interface-control.md#if-course) |
| [Semifinal](concept-of-operations.md#complete-a-combined-course) | Complete the earlier events in one continuous circuit while obeying applicable speed zones. Repeat from a fresh start. | Carry progress and applicable rules across transitions and holds. Exercise different valid placements or timing and retain evidence of scored events, interventions and the run outcome. | [Requirements](system-requirements.md#semifinal) · [Run contract](interface-control.md#if-run) |
| [Grand Finale](concept-of-operations.md#respond-to-moving-traffic-and-a-changed-course-rule) | Run the full circuit with moving traffic, a pass when legal and clear, and the organizer's announced rule. | Qualify moving-object and gap evidence. Rehearse following, stopping, passing and returning to the lane. Test a practice rule change and check what the actual rule requires when announced. | [Requirements](system-requirements.md#grand-finale) · [Design decisions](system-architecture.md#competition-capabilities-and-decisions) |

The brief specifies the round sequence on p. 4 and scores speed-zone
compliance on p. 6. Include speed-zone behavior wherever the selected
course and rules require it. The brief calls for onboard autonomy and a
working emergency stop during timed operation, and for battery output
protection and shielding of hazardous parts at inspection (pp. 1–3, 7).
Officials govern interventions and restarts. Scoring distinguishes touching
or intervening from the disqualification rule for live remote control
(pp. 6–7).

For remote qualification the team leader submits a 3–5 minute video of
the autonomous practice-track run with no visible remote control and a
1–2 page design document covering sensors, compute and control, perception,
emergency stop and failure handling (p. 4). Use the applicable organizer
instructions for submission and the on-site inspections and timed runs.
[Competition requirements](system-requirements.md#competition-acceptance)

## How the five documents evolve

| Document | What it owns |
| --- | --- |
| [Concept of Operations](concept-of-operations.md) | Who operates the car, what happens on each type of course and how a run starts, waits, ends and recovers. |
| [System requirements](system-requirements.md) | Observable behavior, requirement IDs and the acceptance conditions for each capability. |
| [System architecture](system-architecture.md) | Enduring responsibilities, information and command flow, deployment profiles and component decisions. |
| [Interface control](interface-control.md) | Data and authority between owners, including source age, validity, run identity and the bindings selected as capabilities are built. |
| [Verification and validation](verification-validation.md) | Requirement checks, scenario gates, regressions and [evidence by environment](verification-validation.md#evidence-by-environment). |

When a capability changes, update its scenario, affected requirements,
owners and interfaces, and verification checks together. Keep IDs stable and
record measured limits with their sources. At a checkpoint, record the
revision, profile, result and next open check here or link to its evidence.
Keep dated decisions in the [rewrite wiki](wiki/index.md).

## First working simulation

The next proposed build is a repeatable Gazebo practice run with a marked
straight and curve and a fixed obstruction. This is the first exercise of the
shared vehicle and run interfaces. Follow the
[initial implementation design](system-architecture.md#first-increment) and
[first demonstration checks](verification-validation.md#first-working-simulation).
Publish the actual build and launch commands when the implementation lands.

1. Bring up the default scene, simulated vehicle, task and start together.
   Check camera, scan, frames and clock. Supply separately identified
   measurements for scoring motion, lane position and clearance.
2. Connect the simulated adapter, motion authorization and basic operator
   view. Show readiness and its blockers and verify neutral output before
   enabling tracking.
3. Connect lane and obstruction perception, mission and tracking. Follow the
   lane, stop with measured clearance and standstill, and record the result.

### The practice operator's path

1. Launch the default practice session from one documented entry point. It
   opens the operator view, starts automatic recording and stays disarmed.
2. Verify the displayed practice setup and wait for **Ready** or read the
   blocker. Select **Arm**, wait for confirmation, then select **Start**.
3. Follow run progress and use **Stop** to end an active run. Read the
   confirmed outcome and reason, and use measured motion to confirm
   standstill. The view marks missing live status as unknown.
4. End the launch and open the recording from its reported location. Launch
   again to repeat from the same starting conditions.

The standard visual run needs one terminal. Use the same launch and defaults
for headless checks. Scene overrides, additional RViz displays and isolated
playback support development and diagnosis. After the first working
demonstration, close the [first-increment checks](verification-validation.md#first-increment-acceptance)
for recorded scoring, faults, repeatability and replay.

## External dependencies

| Evidence | Where it comes from | Work that can proceed |
| --- | --- | --- |
| Official course layout, route instructions and any map or graph data | The organizer. The brief says qualifiers receive the exact layout (p. 1). The available BFMC screenshot is a practice reference. | Use team-defined straight, curved and multi-event scenes and named routes. Keep official course validation pending. |
| Event procedures and maneuver criteria | The organizer's interpretation of starts, restarts, interventions, stop and parking criteria, speed zones, static avoidance and the surprise rule. The qualification obstacle finish is specified in the brief (p. 4). | Exercise expected behaviors with labeled rehearsal assumptions. Recheck them with the actual event inputs. |
| Installed controller, genuine feedback, measurements and independent cutoff | Inspection and tests of the actual car when Pi and vehicle access return. Published Dinoco code provides interface evidence. | Continue simulation and replay. Capture sensors with movement disabled once access returns. Commission the vehicle before physical driving or acceptance. |

## References for design decisions

- **Track construction and practice.** The
  [TechFest racetrack reference](../reference/techfest-racetrack.md)
  documents the published arena, its BFMC-derived graph and the geometry
  available for practice scenarios.
- **Competition authority.** The supplied `UAMC_Problem_Statement_compressed.pdf`
  defines the rounds, judging and safety rules. Page references use the PDF's
  page order. SHA-256
  `1ff32a4d7bba7d0f0ecc486d9edd5cd8387b3e3010dfd5768f4e6518b2fe11a5`.
- **Planning and control comparison.** The earlier project comparison traces
  actual implementation paths in UAMC and Simon Li's AD. In AD the behavior
  state machine lives in control, and the mapped planner computes graph paths
  and spline references. The comparison's former proposal to put UAMC's state
  machine in planning was superseded by the architecture review. Keep the
  earlier evidence about behavior, route planning and tracking roles.
  [Planning and control comparison](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/planning-control-comparison.md)
- **Architecture review.** Evaluate reuse before creating interfaces. Give
  the mission one owner and keep permission to move independently enforced.
  Preserve source freshness, clear stop and resume semantics, and a single
  source of calibrated geometry. The review's Python recommendations were for
  the earlier project. This rewrite uses C++17 and `rclcpp`.
  [Code quality review](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/code-quality-review.md)
- **Worked examples.** AD uses ROS 1 and different hardware. Study its graph
  routing, maneuver logic and diagnostics when the corresponding needs arise.
  Check component licenses, data contracts and measured fit before porting.
  BFMC documents useful embedded and operator practices. Its graph and track
  assets describe BFMC. Obtain the UAMC course information separately.
  [AD source](https://github.com/simonli357/AD/tree/cb73d5ad6a407273e125e53a8b559687431cc6f0) ·
  [AD root license](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/LICENSE) ·
  [BFMC embedded platform](https://documentation.boschfuturemobility.com/data/embeddedplatform.html) ·
  [BFMC track graph](https://documentation.boschfuturemobility.com/data/vehicletoeverything/TrafficCommunication.html#mapping-of-the-track)
- **Physical vehicle.** Dinoco upstream has a Pi sender and an ESP32 sketch.
  Inspect the running configuration and firmware when Pi access returns. Treat
  the published sources as interface evidence and confirm permission before
  copying. The inspected revision has no repository license.
  [Pi client](https://github.com/iamepic24/dinoco-autonomous-car/blob/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/uamc_pi/esp_link.py) ·
  [ESP32 sketch](https://github.com/iamepic24/dinoco-autonomous-car/blob/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/ESP%20servo%20control)
