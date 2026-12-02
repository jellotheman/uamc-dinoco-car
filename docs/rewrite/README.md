# UAMC rewrite

## Start here

The v2 checkout contains the design. The first implementation is a repeatable
Gazebo run on one marked straight and curve, ending in a controlled stop at a
stationary obstacle. Work in the v2 checkout with ROS 2 Jazzy, Gazebo Harmonic
and C++17. The [project instructions](../../AGENTS.md) identify the checkout.
Practice simulation can proceed while vehicle access and official course
details are pending.

### The practice operator's path

1. Launch the default practice session from one documented entry point. It
   selects the scene, simulated vehicle profile, task, start and obstacle, and
   opens the operator view. The session starts disarmed with automatic
   recording.
2. Check the displayed practice setup and wait for **Ready** or read the
   reason it is blocked. Select **Arm**, wait for confirmation, then select
   **Start**. The view shows what the system has accepted.
3. Follow progress and use **Stop** to end the active run early. Read the
   result and its reason. Use measured standstill to confirm the stop. If
   status is missing, the view shows the live state as unknown.
4. End the launch and use the reported recording location to review it.
   Launch again to repeat from the same starting conditions.

These steps specify the workflow to build. Add the actual command and build
instructions when the implementation lands. Use the same launch and defaults
for headless checks. Scene overrides, additional RViz displays and playback
are developer options. The standard visual run needs one terminal.

### First working simulation

| Build | Done when |
| --- | --- |
| Bring up the default practice scene. | One launch starts a disarmed session on a straight and curve with a fixed obstacle. It reports the effective setup, checks camera, scan, frames and clock, and exposes separate simulator evidence for motion and clearance. |
| Connect motion authorization, the simulated adapter and a minimal operator view. | A teammate can explain a blocked start and verify neutral output before enabling tracking. The view shows explicit Arm, Start and Stop decisions, measured motion and the recording location. |
| Connect perception, mission and tracking for the first moving run. | The car follows the marked lane and stops at the obstruction with clearance. The result follows measured standstill. A teammate can repeat the launch, use Stop and open the recordings. |

Read [the practice and interrupted-run scenarios](concept-of-operations.md#operating-scenarios)
before choosing the first task behavior. Use the [requirements](system-requirements.md)
and [acceptance plan](verification-validation.md) to define the scene and how to
measure the outcome. The [architecture](system-architecture.md) gives component
ownership and the reuse trials. The [interface control document](interface-control.md)
defines what each owner must publish and enforce. Use the same scene and interfaces for the
tracking and obstacle component trials. Close the [first-increment checks](verification-validation.md#first-increment-acceptance)
for fault handling, replay and headless repeatability after the
[first working simulation](verification-validation.md#first-working-simulation).
Retain the evidence against the tested revision.

## How the five documents evolve

| Document | Update when |
| --- | --- |
| [Concept of Operations](concept-of-operations.md) | A teammate's goals, operating conditions or workflow change. |
| [System requirements](system-requirements.md) | Observable behavior or acceptance criteria change. Keep IDs stable and record the source of measured limits. |
| [System architecture](system-architecture.md) | A responsibility, deployment or component choice changes. Record which trial result informed a significant choice. |
| [Interface control](interface-control.md) | A producer, consumer, wire binding, timing or authority rule changes. |
| [Verification and validation](verification-validation.md) | A criterion needs a check, or an execution produces evidence against a specific revision and environment. |

Keep the documents current as increments land. At each checkpoint update this
index with the tested revision, evidence and next open check. The
[rewrite wiki](wiki/index.md) holds dated decision records.

## Event mapping

Use the rounds to prioritize additions to the same system. The organizer's
course data and rules govern each event demonstration. Rehearse with labeled
practice assumptions while event details are pending.

| Increment | Operating scenario and addition | Show that it works |
| --- | --- | --- |
| Round 1 qualification | [Lane and obstruction](concept-of-operations.md#follow-a-lane-and-stop-at-an-obstruction). Launch, observe and record a short practice run. | Repeat the simulated run and explain the stop from the recording. Verify that cancellation and sensor loss end motion and report the reason. Verify the required physical behavior after commissioning. |
| Basic Navigation Heat | [Stops, crossings and a static obstruction](concept-of-operations.md#drive-a-course-with-stops-crossings-and-a-static-obstruction). Add intersection and crossing decisions and the on-site static obstacle behavior. | Drive the three events in one basic run. Recheck qualification stop and fault handling. |
| Intermediate Navigation Heat | [Route and park](concept-of-operations.md#follow-a-route-and-park). Add signal handling, roundabout navigation and parking. | Drive the intended route into a valid parking position. Recheck the basic behaviors at any changed interfaces. |
| Semifinal | [Combined course](concept-of-operations.md#complete-a-combined-course). Integrate earlier events into one continuous run. | Repeat combined runs with different valid event placements or timing. Inspect transition and scoring evidence. |
| Grand Finale | [Moving traffic and a changed rule](concept-of-operations.md#respond-to-moving-traffic-and-a-changed-course-rule). Add dynamic obstacle response and permitted overtaking. Apply the organizer's surprise rule. | Show both a permitted maneuver and the response when its conditions are unmet. Rehearse a representative restriction and check the actual rule once announced. Recheck the combined course. |

The event rules require onboard autonomy during timed runs and a working
emergency stop (PDF pp. 1–3, 7). The team leader submits a 3–5 minute
qualification video with no visible remote control and a 1–2 page technical
design document covering sensors, compute and control, perception, emergency
stop and failure handling. The video shows the autonomous run on the team's
test track (p. 4). Event inspection and qualification evidence are separate
from simulation milestones.

The PDF also requires battery output protection and shielding of hazardous
parts for inspection (p. 2). Its scoring includes static avoidance, speed
zones, and penalties for touching or intervening (pp. 6–7). Apply the event's
intervention rules separately from the prohibition on remote driving. The
organizer's interpretation governs when a run can continue or restart.

## External dependencies

| Evidence | Where it comes from | Effect while pending |
| --- | --- | --- |
| Official course layout, route assignment and any map or graph data | The organizer. The PDF says qualifiers receive the layout (p. 1). The available BFMC screenshot is an illustrative practice reference. | Use team-defined practice scenes and named routes. Keep official course validation and route import pending. |
| Event procedures and maneuver criteria | The organizer's rules for starts, restarts, interventions, static avoidance, stop and parking criteria, speed zones and the final surprise rule. | Use labeled rehearsal assumptions. The controlled obstacle finish for qualification is already specified (p. 4). |
| Installed controller, genuine feedback, measurements and independent cutoff | Inspect and test the car when Pi and vehicle access return. Published Dinoco code is interface evidence. | Simulation and replay continue. Capture sensors with movement disabled once available. Physical actuation and acceptance remain pending until commissioned. |

## References for design decisions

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
