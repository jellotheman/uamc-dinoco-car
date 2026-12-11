# UAMC v2 system architecture

UAMC is one onboard autonomous vehicle for the full competition. It follows
lanes, negotiates crossings and junctions, takes assigned routes, parks and
responds to traffic and course restrictions. The same run lifecycle, vehicle
model and independent motion authorization apply to each task. Practice,
simulation and replay serve development and verification of that vehicle.
ROS 2 Jazzy, Gazebo Harmonic and C++17 are the implementation targets.
The responsibilities below are proposed. Implementation and acceptance
evidence remain pending. [Operating concept](concept-of-operations.md) ·
[Requirements](system-requirements.md) · [Interface contracts](interface-control.md) ·
[Verification and validation](verification-validation.md)

## Responsibilities and command flow

~~~mermaid
flowchart TB
    course["Course, task and rules"] --> route["Route selection"]
    course --> mission["Mission"]
    route --> mission
    sensors["Onboard observations"] --> state["State estimation and course matching"]
    sensors --> perception["Lane, feature and traffic perception"]
    state --> mission
    perception --> mission
    state --> reference["Maneuver reference generation"]
    perception --> reference
    mission -->|"Selected maneuver"| reference
    reference --> tracker["Tracking"]
    state --> tracker
    start["Operator Start"] --> mission
    mission -->|"Run intent, speed cap or hold"| auth["Independent motion authorization"]
    tracker -->|"Attributable motion request"| auth
    tracker -->|"Candidate geometry"| clearance["Swept stopping assessment"]
    sensors --> clearance
    clearance --> mission
    clearance --> auth
    feedback["Backend health and measured motion"] --> mission
    feedback --> auth
    controls["Arm, Stop, Reset and interlocks"] --> auth
    auth --> adapter["Selected adapter"]
    adapter --> controller["Vehicle controller"]
    controller --> actuators["Actuators"]
    cutoff["Independent physical emergency cutoff"] -->|"Drive enable"| actuators
~~~

Motion authorization runs independently and checks required safety inputs
from their sources. The operator view and recorder consume observations,
progress, permission decisions and measured response from their respective
owners. Operator controls send requests to mission or motion authorization.

| Owner | Responsibility |
| --- | --- |
| Bringup and vehicle description | Select the operating context and compose the graph. Publish effective configuration. One revisioned profile supplies wheelbase, dimensions, footprint, sensor mounting/calibration, supported directions and motion bounds to all consumers. |
| Acquisition and perception | Source-stamp sensor observations. Interpret lane geometry, control lines and features, signal indications, crossing occupancy and traffic or bay evidence as tasks require them. Carry the frame, time, applicability and uncertainty of each observation. Assess stopping clearance and observed coverage against candidate geometry as a distinct product. |
| State estimation and course matching | Provide the metric vehicle state and transforms needed by each consumer. Where the course needs it, associate observations and vehicle progress with a lane, segment or feature on the selected course revision. Report ambiguous or unavailable associations and their evidence. |
| Course and route selection | Resolve the applicable course revision, assigned movements, available connections and permitted alternatives. Provide the selected route and its revision to mission. A named sequence of movements can serve a known assignment. A graph becomes useful when the layout and task require the system to choose among alternatives. |
| Mission | Own one run action, the current task and progress, the maneuver selected under the route and applicable rules, and one authoritative terminal outcome. Select a travel reference or explicit hold with a speed cap, and renew that intent to motion authorization. Determine whether the task can continue after a wait and recognize its declared finish. |
| Maneuver reference generation | Supply feasible local geometry for the movement mission selected. A lane centreline can already be suitable. A turn, bypass, pass and return, or parking approach may need a generated reference that connects the currently observed vehicle state to the intended lane or target pose. Carry the identity, frame, direction and source dependencies needed by tracking and authorization. |
| Tracking | Track the selected current reference within its motion constraints and issue an attributable Ackermann request. Preserve its original observation and reference ages, report inability to track, and honor explicit zero-speed intent. The tracker reaching a local endpoint is evidence for mission to evaluate. On 2026-12-10 the A6-sim branch (`A6-sim`, `6b793ee`, `ac87ca5`) put tracking behind a `Tracker` seam in `uamc_tracking` (a reference path, a speed setpoint and a state in, a steering angle or a reason it cannot track out); mission supplies speed and holds, and the tracker supplies steering only. |
| Motion authorization | Run independently of mission and tracker. Own arm, disarm, reset, fault state and the sole final motion output. Independently check session and run intent, requested motion, original source ages, the speed cap or hold, swept stopping coverage, measured motion and interlocks. Veto propulsion for occupancy in the stopping envelope even while mission requests travel. Revoke permission when a required safety input expires or fails. |
| Vehicle adapter and controller | Accept only current authorized output for this backend session. Translate into the target's measured envelope, expire delivery locally and report link, health and available measurements. A verified local link-loss stop and independent physical emergency cutoff protect the physical car. |
| Operator view and recording | Show the effective setup, blockers, mission progress, permission and last confirmed outcome with provenance. Display requested, authorized and measured motion separately. Record inputs, decisions, transitions, interventions and results. |

Use `ament_cmake`, `rclcpp` and straightforward C++17 under `ros2_ws/src`.
Keep launch and configuration in bringup. These responsibilities define who
decides and what evidence crosses a boundary. Mission and reference logic
may use ordinary C++ values in one process. Mission and tracking may share
one process or library. Add a package or ROS endpoint
where deployment, dependencies or an independent owner warrants one.
Use standard ROS payloads where they carry the necessary semantics and small
typed bindings for missing provenance or authority fields at process
boundaries. [Interface conventions](interface-control.md#shared-conventions) ·
[v1 mission and safety ownership review](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md#f1--separate-mission-execution-from-safety-authority)

### Course position, observations and maneuver references

The course says which movements connect and which rules apply. A route
says which of those movements the car should take. Metric state tells where
the car is and how it is moving in a suitable frame. An observed lane can
supply a body-relative path for a local task. A routed junction can use an
observed feature to identify the current lane or approach if the association
is reliable enough to select the correct movement. A parking maneuver needs
metric position and heading relative to the bay, with error compatible with
its tolerances. Specify which representation each decision needs. A route
assignment, a single local pose and the independent scorer's true trajectory
serve different consumers. [Course and rules](interface-control.md#if-course) ·
[State](interface-control.md#if-state) · [Observations](interface-control.md#if-observations)

At a signalized junction, the selected route identifies the movement, the
associated signal and occupancy observations establish the evidence for
entry, and mission decides when to select the turn. Reference generation
and tracking then supply candidate motion. At a static bypass or moving pass,
mission also needs evidence that the approach, departure and return are
permitted and that the candidate has observed clearance. Moving traffic
requires time-aligned relative motion, uncertainty and evidence over the
decision horizon. A clear scan along the current lane alone only supports the
stopping-envelope decision it actually assessed. Motion authorization checks the candidate's stopping envelope throughout
any permitted maneuver.
[Maneuver reference](interface-control.md#if-reference) ·
[Stopping assessment](interface-control.md#if-obstacle)

**Where this stands (2026-12-11, Increment 3 partial).** In simulation the
course layer exists as separate owners: a ROS-free course library
(`uamc_course`, the one reader of the graph and overlay, with route planning
and reference building), task definitions read by mission and authority
(`uamc_task`), a behaviour layer inside mission (rule handlers, a fixed arbiter
and a per-tick decision record), a course matcher (`uamc_localization`:
route progress and the `map` frame from odometry and landmark events), and a
course-driven sim world with a sim-only truth observer standing in for the
detectors. Perception stays separable from behaviour: the truth observer's
output is never perception evidence. Not built: the detectors, the signal,
roundabout and parking handlers, reverse driving, and any physical evidence
(stages B to D). The
[Increment 3 plan](../development/plans/2026-12-10-increment-03-intermediate-heat.md)
holds the status.

### Run state and permission to move

Mission progress, permission and measured motion remain independently
observable throughout a run. A requested hold is explicit and current.
Authorization independently inhibits unsafe output, even before mission
responds. An observed transient obstruction can veto motion while a
continuing task stays active. The mission may continue when the rule,
observations and motion authorization support that decision. A latched fault
or emergency stop revokes the arm. Clear the cause, establish measured
standstill and readiness, then reset explicitly before a fresh arm and Start.

| Condition | Mission and authorization |
| --- | --- |
| Stop sign, occupied crossing, blocked signal or uncertain right of way | Slow or hold before entry. Preserve run and route progress while evidence sources remain healthy. Include required standstill, dwell or clearance before proceeding under the selected rule. |
| Qualification obstacle finish | Approach, stop inside the declared interval and confirm fresh approach evidence, clearance and measured standstill. Commit completion after permission is withdrawn. |
| Parking finish | Confirm the selected bay, final footprint/pose and measured standstill. Withdraw permission before reporting completion. |
| Operator Stop, deadline or fault | Withdraw permission promptly and end the run with its recorded cause and progress. Report measured motion separately. A completed result stays fixed. |

Stop goes directly to motion authorization independently of the goal
client's state. Manual commissioning uses one separately selected requester
with a fresh held enable. Transfer modes only while disarmed and at confirmed
standstill. Timed event driving decisions stay onboard. Event procedures
determine which observer and operator actions are permitted.
[Run lifecycle](interface-control.md#if-run) · [Authority](interface-control.md#if-auth)

## Competition capabilities and decisions

Each new maneuver exercises the same evidence, reference and permission
paths in one vehicle. In a combined run mission carries one run ID, the
selected route, current maneuver and scored progress across waits. Speed
caps reflect the current movement, vehicle profile and active zone. When a
named timed task has a deadline, mission and authorization observe it through
the same terminal withdrawal path. A supported restriction can remove a
movement or limit a zone. Mission can choose a permitted alternative if the
route assignment allows one and hold or end with a reason if it cannot
proceed. The actual final rule may require additional capability.

| Choice | Evidence that decides it |
| --- | --- |
| Course data and route representation | Obtain the official layout, assignments, legal connections and restriction semantics. Use labeled named practice routes to exercise movement selection. Choose a graph or another representation if needed for actual alternatives, and demonstrate correct movement under ambiguity and closure. |
| Localization and feature association | Define errors and coverage from junction, zone and parking tolerances. Qualify usable local and course-relative observations on the physical profile, whose `odom` is dead-reckoned from the encoder and IMU (as of 2026-12-09) with no absolute position. Evaluate `robot_localization` for supported inputs and mapped localization where the task and available data call for it. |
| Maneuver generation and tracking | Exercise crossing entry, roundabout exit, static bypass and parking against the measured turning and stopping envelope, available sensing and compute. Qualify reverse, visibility and any stationary steering needed by an applicable maneuver before enabling them. Evaluate optimization or navigation orchestration against those tasks. |
| Dynamic traffic and rule changes | Use controlled practice traffic to measure time alignment, gap and clearance evidence for following, yielding and pass/return. Exercise unavailable observations and prohibited maneuvers. Verify the organizer's actual restriction and timing criteria when available. |

The v1 comparison traces AD's control-side maneuver selection and
graph/spline planner. Use that distinction to evaluate concrete course and
motion needs. Select the UAMC representations and components against the
actual course, permitted movements and measured state.
[AD controller](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L42-L52) ·
[AD planner](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/planning/src/PathPlanner.cpp#L109-L155) ·
[Event mapping](README.md#event-mapping) · [Course and event dependencies](README.md#external-dependencies)

## Deployment and evidence

| Profile | Boundary and evidence |
| --- | --- |
| Simulation | Feed the driving graph camera and LiDAR observations. A labeled simulated motion observation can establish standstill for the software run. Use independent world pose with the known scene geometry to score lane envelope, separation and actual motion. Keep evaluator truth out of perception, tracking and authorization. Rehearse the intended physical profile and report any unsupported input. As of 2026-12-09 the sim has no encoder, IMU or EKF path: it supplies `odom` by relaying `/sim/odometry`, never `/sim/truth`, and that `odom` is drift-free, so it does not rehearse the car's estimate. The final adapter sends a one-way Twist to Harmonic's Ackermann steering system. Expire authorizations in the adapter. Stop the simulation on adapter or bridge exit because the steering system retains the last target. A simulation terminated during a run reports an interruption. Standstill requires a measurement. |
| Replay | Use an isolated ROS domain with no actuator adapter, no route to a live vehicle and a read-only operator view. Inspect recorded outputs or run selected compute nodes from original inputs with separately identified outputs. Choose one clock and reset consumers on seek/loop. Replay explains a decision. A new simulation observes the changed vehicle trajectory. |
| Physical | Start with output-disabled onboard sensor capture. Verify installed firmware, actuator and sensor calibration, dimensions, wiring, health, commanded neutral and genuine motion feedback. Demonstrate a local watchdog on host/link loss and an independent cutoff on the actual car. Loss/recovery of the link or release of the cutoff cannot restore permission. Commission the permitted envelope on measured hardware. As of 2026-12-09 the encoder-plus-IMU filter gives `odom` but is not a standstill source, so qualify one and any other state the selected tracker needs. Keep unsupported physical motion gated. |

[Harmonic Ackermann system source](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/ackermann_steering/AckermannSteering.cc) ·
[Physical interface and provenance](interface-control.md#if-actuation) ·
[v1 commissioning evidence and open checks](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/vehicle-commissioning-checklist.md)

## First increment

Use the first practice simulation to exercise the lifecycle from setup
through a measured obstacle finish. After the documented build and environment
setup, **one ROS launch entry point with no required arguments** selects a
marked straight and curve, simulated vehicle, start, stationary obstruction
and task. Bringup starts Gazebo, the driving graph, operator view and recorder.
The view shows **Simulation**, the selected task and **Ready · disarmed**
or a specific blocker. The recorder is ready before arming. The operator
selects **Arm** and then **Start**. The stopped and disarmed finish leaves
its result and recording location visible. **Stop** remains available after
reconnect or an uncertain Start. The viewer may close independently of the
run. Exiting the owning launch ends the session, flushes the bag on orderly
exit and releases its processes.

Publish the actual command and build instructions with the executable launch.
Headless checks use the same launch, scene and operations with the viewer
disabled. The practice task selects the observed lane directly. Its obstacle
finish is a mission-specific success condition. Course matching and route
selection can first bind when a task needs them. [Practice checks](verification-validation.md#first-working-simulation) ·
[Run interface](interface-control.md#if-run) · [First practice bindings](interface-control.md#first-practice-bindings)

### Reuse the dashboard where it saves operator work

The practice Qt view carries forward **Follow car**, **Overhead**, the
vehicle footprint, camera and scan, and the selected lane path from the v1
operator workflow. It reads the effective course and session settings
directly so the first scene and controls fit in one window. RViz remains
available for additional diagnostics. In the default simulation view show the car's position
and heading relative to the actual lane and obstruction. v1's RViz layout shows sensor data and paths. Add course boundaries and the
obstruction from the scene through a simulation-only overlay in the same
reference frame. Keep the overlay on
the observation path. Show one path when the lane is the reference. Make
the lane diagnostic, assessed obstacle corridor and estimated history
available for investigation. Use the local `base_link` view when odometry
is absent. Historical trajectory and simulator truth must be identifiable
when shown. A retained camera image needs an age/validity indication.
The physical and replay views must identify their context from the active
session. A saved RViz setting cannot attest to the installed vehicle.
[v1 operator layout](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/sim/config/dashboard.rviz) ·
[v1 field layout](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/dashboard/config/real.rviz) ·
[v1 operator guide](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/operation.md#inspect-data)

Adapt the client and its tests for pending/uncertain Start, late replies,
stale status and reconnection. Keep asynchronous operation state in the
client. The panel renders status and sends operator intentions. In v1,
Cancel requires the panel's own goal handle, and a single gate reports
both safety and run state. v2 takes run progress from mission and permission
from motion authorization. Stop goes directly to motion authorization from
any live operator view. The vehicle backend has no command path from the
panel. A saved layout, old service name or v1 startup script has no bearing
on these contracts. [v1 C++ client](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/dashboard/include/uamc_dashboard/ros_client.hpp) ·
[v1 dashboard tests](https://github.com/jellotheman/uamc-dinoco-car/tree/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/dashboard/test) ·
[v1 review, finding F6](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md)

### Build and component decisions

Build the disarmed path first. A teammate should see a plausible robot,
coherent camera, scan and frames and a readable recording through the
default launch. Next connect the motion authority and simulated adapter,
prove neutral on blocked startup and loss, then connect perception,
mission and tracking for the first moving run. Repeat with a missing
sensor and with Stop while moving. A first engineering trace may use
labeled simulation-only feedback. Record which inputs are unavailable when
rehearsing. v1 completed the practice stop in simulation,
lost its lane on the provisional competition start curve, and showed odometry
drift on hairpins. These results motivate a small reproducible scene and a
separate position reference for scoring. [v1 simulation record](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md)

| Choice | Decision and exit criterion |
| --- | --- |
| Standard infrastructure | Adopt Harmonic `ros_gz_sim`, explicit `ros_gz_bridge` directions, URDF/Xacro, `robot_state_publisher`, standard sensors/TF, RViz and Jazzy `rosbag2`. One vehicle profile supplies wheelbase, sensor transforms, dimensions, conservative footprint and motion bounds to all consumers. Distinguish provisional and commissioned values. |
| Lane perception and mission | Use the v1 projected lane geometry and paired-marking evidence as a baseline. Test it on actual images before field use. Mission selects this path directly for practice. Use a small C++17 state machine for task behavior. There is no first-run routing decision or need for a lane-forwarding node. |
| Local tracker | Evaluate Jazzy Nav2 Controller Server with Regulated Pure Pursuit against the geometric reference. First check whether the candidate deployment can supply valid `odom`, TF and a rolling local costmap. As of 2026-12-09 the physical car and the sim supply all three, with the costmap advisory. The car's `odom` is dead-reckoned and has no freshness gate yet (A6-phys), so it coasts after input loss; the sim's `odom` has no drift. If a deployment cannot, select the small sensor-relative geometric tracker for that profile. A simulation with richer state can test Nav2 separately. On 2026-12-10 the `A6-sim` branch delivered that trial in simulation only (`6b2ddb2`, `cd08d99`, `117cefa`, [decisions](../wiki/2026-12-09-a6-sim-rpp-decisions.md)): `tracker:=lane_steering\|rpp` and `bypass_tracker:=` select pure pursuit (the default) or Nav2 Regulated Pure Pursuit for the lane and for the Basic bypass, and `odom_error:=car_like` runs the trial on a sim `odom` that drifts from truth. Both trackers passed the same scorers; the benchmark found equal tracking error and a smoother RPP steering command. It is not evidence about the car, and the default did not change. |
| Obstacle assessment | Compare Nav2 Collision Detector/Monitor on the scan to one local swept-corridor assessment. A configured zone that cannot report observed coverage, distinguish unknown space or validate the path being authorized cannot alone supply the interface. Choose the smallest option that passes the curved, adjacent, occluded and stale-input cases. Any filtered output stays upstream of authorization. |
| Later components | Evaluate `robot_localization` when a profile has qualified state inputs. As of 2026-12-09 the car runs a wheel-plus-IMU `robot_localization` filter on its AS5600 and BNO055, with no absolute position. Add graph routing, a navigator, behavior trees or trajectory optimization when an actual task needs their inputs and behavior. |

[Harmonic launch](https://gazebosim.org/docs/harmonic/ros2_launch_gazebo/) ·
[Harmonic ROS bridges](https://gazebosim.org/docs/harmonic/ros2_integration/) ·
[Jazzy rosbag2](https://github.com/ros2/rosbag2/blob/jazzy/README.md) ·
[v1 planning and control comparison](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/planning-control-comparison.md) ·
[v1 filter configuration](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/bringup/config/ekf.yaml)

For the Nav2 trial, verify the installed controller's `FollowPath`, odometry,
local costmap, and configured velocity message type. Update rolling paths at
their actual reference time. Exercise goal replacement, cancellation, holds,
near-zero speed and source expiry. Reject in-place turning and unsupported
steering or reverse. Evaluate measured lane, stop and latency performance
and compute load on the target. Record the observed pass or failed gate,
and use the same launch and acceptance checks with the selected tracker.
On 2026-12-10 `A6-sim` ran this trial in the simulator through an in-process
host rather than the Controller Server (see
[IF-REQUEST](interface-control.md#if-request)); it did not cover
car latency, compute load on the target, wheel slip or a tilted scan plane.
A controller goal reaching its local endpoint cannot complete the mission.
[Jazzy Controller Server source](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_controller/src/controller_server.cpp) ·
[Jazzy RPP](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_regulated_pure_pursuit_controller/README.md) ·
[Jazzy Collision Monitor and Detector](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_collision_monitor/README.md)
