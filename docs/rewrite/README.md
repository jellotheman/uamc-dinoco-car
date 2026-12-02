# UAMC rewrite

This is the entry point for the rewrite. It records the current work, links
the documents that govern it, maps capabilities to event milestones and
identifies evidence still needed. The car's operating behavior lives in the
[Concept of Operations](concept-of-operations.md).
The [rewrite wiki](wiki/index.md) keeps dated decision records.

## Current checkpoint

The five design documents cover the full operating scope and detail the first
increment: a repeatable practice lane and obstruction run with visible status
and replay. The design is documented. Implementation and acceptance are pending.

Start implementation with one practice scene and the standard launch and
recording path. Exercise the tracker trial and the authority and stale-input
interfaces using the planned verification cases. Measure the profile's timing
and stopping behavior, then record the acceptance values and evidence beside
the requirements they affect. Practice simulation and replay can proceed
while vehicle access and organizer data are pending.

## How the five documents evolve

Keep one set of documents across increments. Later scenarios inform shared
boundaries today. Detail the next behavior, acceptance criteria and affected
interfaces together before implementing that behavior.

| Document | What it owns | Current status |
| --- | --- | --- |
| [Concept of Operations](concept-of-operations.md) | People, conditions, modes and end-to-end behavior. Update it when operating behavior or expectations change. | Full operating scope written. |
| [System requirements](system-requirements.md) | Observable behavior and constraints, with stable IDs and links to a scenario or rule. | Requirements and acceptance criteria written. Measurement and organizer inputs are listed separately. |
| [System architecture](system-architecture.md) | Responsibilities, deployment, package choices and evidence for significant reuse decisions. | First design and later additions described. Tracker and controller choices have explicit trial or commissioning gates. |
| [Interface control document](interface-control.md) | Ownership, payload semantics, units, frames, timing, freshness, authority and fault behavior. | First contracts described. Conditional wire bindings and profile limits remain marked. |
| [Verification and validation matrix](verification-validation.md) | Requirement and scenario checks, methods, pass conditions and evidence by environment and revision. | Checks planned. v2 results pending. |

### Maintain this index

- Update **Current checkpoint** and the document status when a deliverable
  lands or work moves to another increment. Link each document when it exists.
- Put design decisions, contracts and test evidence in their owning documents.
  At a checkpoint, link the tested revision and evidence from this index and
  identify the remaining checks. Use the same requirement IDs in design and
  tests. Keep simulation, replay, bench and physical results distinguishable.
- Update **Event mapping** if an organizer rule or a demonstration changes.
  Update **External dependencies** when new evidence changes what can proceed.
  Resolve routine decisions from source material or a bounded test. Record
  provisional assumptions where they affect the work. Bring a question to the
  team only when its answer materially changes a decision and available
  evidence cannot resolve it.

For example, the [lane and obstruction scenario](concept-of-operations.md#follow-a-lane-and-stop-at-an-obstruction)
defines what a completed stop looks like and how an operator can distinguish
it from a fault. The first requirements specify the needed clearance and define
evidence for standstill. The architecture identifies who requests motion and
who authorizes it. The interface description defines what happens when an
observation expires or a command is withdrawn. The verification matrix links
those requirements to a normal obstacle stop and a sensor-loss run. To validate
the workflow, a teammate starts a representative practice run and uses status
and the recording to explain whether the stop was completion or a fault.
Physical evidence remains pending until commissioning. Later crossing scenarios
add a healthy wait-and-resume behavior with its own criteria and checks. The
obstacle-stop scenario remains valid for tasks that use it.

## Build one system in increments

Start with one complete practice run working through the normal
launch, with recording, visible run status and a clear stop condition. That
run establishes the basis for later capabilities. Read ahead for decisions
that are shared, such as who can move the car, how a run can wait or end, and
which data a developer needs to see. The first course can use visible lane
markings and local observations. Later route guidance can supply intended
movements where the lane alone leaves a choice.

For the first simulation, verify vehicle geometry, sensor topics, transforms,
simulation time and clean shutdown through that launch. Exercise the initial
vehicle profile with the inputs expected on the car. Keep a simulated wheel
encoder or ground-truth pose available to measure results independently.

## Event mapping

Use the event's rounds to prioritize additions and plan demonstrations. Use
organizer rules and course data to define the event conditions for operating
the same vehicle. Keep supported variation in task and course inputs. A new
rule that needs an unimplemented behavior requires development and testing.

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

## Start with maintained components

Use standard ROS launch and include upstream launch descriptions for common
nodes. Begin with Gazebo's documented ROS launch, its `ros_gz_bridge` mappings
for needed topics, and saved RViz displays. Start with an SDF world, a vehicle
model and launch arguments for selecting the world and start pose. Keep the
first scenario as data and add configuration only when a variation needs it.
Use `rosbag2` to record and replay the topics needed to diagnose a run. Compose
the launch first and consider in-process node composition when a documented
need warrants it.
[ROS 2 Jazzy launch](https://docs.ros.org/en/jazzy/How-To-Guides/Launch-file-different-formats.html) ·
[Gazebo Harmonic ROS integration](https://gazebosim.org/docs/harmonic/ros2_integration/) ·
[RViz displays and configurations](https://github.com/ros2/rviz/blob/jazzy/rviz2/doc/index.rst) ·
[Jazzy rosbag2](https://github.com/ros2/rosbag2/tree/jazzy)

Keep team-owned code at the differences that matter for this car and course.
Before writing a controller or a collision filter, compare a maintained
candidate against the task using its documented inputs, output and operating
assumptions. For tracking that includes the rolling lane path, stop and cancel,
Ackermann motion limits, sensor age and available compute. The earlier
geometric tracker gives us a reference run. Compare it with a small trial of
Jazzy Nav2 Controller Server and Regulated Pure Pursuit before choosing the
tracking implementation. Choose integrations that can be tested in isolation.
Add project code where an upstream feature leaves a specific responsibility
unmet.
[Jazzy Controller Server](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_controller/src/controller_server.cpp) ·
[Jazzy Regulated Pure Pursuit](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)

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
