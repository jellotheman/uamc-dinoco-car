# UAMC v2 system architecture

The first implementation is a practice car that follows a marked straight
and curve and stops at an obstruction. This design targets ROS 2 Jazzy,
Gazebo Harmonic and C++17. No v2 launch, ROS package or vehicle profile
has been commissioned. The same mission and motion boundaries must support
later continuous runs through junctions, traffic and parking.
[Operating concept](concept-of-operations.md) · [Requirements](system-requirements.md) ·
[Interface contracts](interface-control.md) · [Verification and validation](verification-validation.md)

## First increment

After the documented build and environment setup, **one ROS launch entry
point with no required arguments** opens the practice run. It selects the
world, vehicle, pose, task and obstruction together. Bringup starts Gazebo,
the driving graph, the operator view and the recorder. The operator sees
**Simulation**, the selected task and either **Ready · disarmed** or the
specific blocker. Recording is ready before practice motion is enabled.
The operator selects **Arm**, then **Start**. Finishing the obstacle stop
disarms the car and leaves the result and recording location visible.
**Stop** withdraws permission even after a dashboard reconnect or a start
whose response was lost. Closing a viewer is distinct from stopping the
task. Exiting the entire simulation launch ends the session, flushes the
bag on orderly exit and releases its processes.

This is a proposed operator path. Publish the actual command and build
instructions with the first executable launch. Headless tests use the same
launch, scenario and ROS operations with the viewer disabled. Choosing
another scene, opening Gazebo's GUI or enabling expensive diagnostic overlays
are optional. Keep replay explicitly separate from a live session. The
physical deployment starts onboard in a selected, disarmed profile. Its
driving decisions and stop handling must work with a remote viewer
disconnected. Event procedures determine which observer and operator
actions are permitted. [Development requirements](system-requirements.md#simulation-and-diagnostic-workflow) ·
[Run interface](interface-control.md#if-run) · [Deployment and evidence](#deployment-and-evidence)

### Reuse the dashboard where it saves operator work

Start with v1's saved RViz layout and C++ panel/client. Keep **Follow car**
and **Overhead**, the vehicle footprint/model, camera and scan, and the
selected lane path. In the default simulation view show the car's position
and heading relative to the actual lane and obstruction. v1's RViz layout
shows sensor data and paths; the SDF course is not rendered there. A simple
simulation-only overlay of course boundaries and obstruction from the scene
in the same reference frame can supply that context. Keep the overlay on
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

## Responsibilities and command flow

~~~text
Operator Arm / Stop / Reset ────────────────────────────► Motion authorization
Operator Start ─► Mission ─── reference + speed / hold ─► Tracker
                     └──── current run + intent ───────► Motion authorization
Tracker ───────────── attributable motion request ──────► Motion authorization
Lane, obstacle assessment, backend state, measured motion ─► Mission / authorization
Motion authorization ─► Selected adapter ─► Controller ─► Actuators
Independent physical emergency cutoff ─────────────────► Drive enable
~~~

| Owner | First implementation |
| --- | --- |
| Bringup | Install one default scenario and vehicle profile. Use standard ROS launch and upstream includes for scene, model, one-way bridges, recorder and viewer. Record effective configuration and expose readiness. Use launch exit handling for critical simulation processes. |
| Acquisition and perception | Source-stamp the camera, calibration and scan. Produce a metric local lane and a scan-based assessment of the proposed swept footprint, including coverage, clearance and the steering geometry assessed. Publish invalid/unknown observations explicitly. |
| Mission | Own one run action, the selected reference, allowed speed or hold, progress and immutable terminal outcome. Bind the accepted start to the current arm. Renew the active intent to authorization. In the practice task, begin a controlled stop for an in-path obstruction and complete after fresh standstill, valid finish evidence and withdrawal of permission. |
| Tracking | Follow the current lane at or below mission's speed limit, report the reference used and issue a bounded Ackermann request. A stopped wait has explicit zero-speed intent. A tracker cannot renew an old mission or image. |
| Motion authorization | Run independently of mission and tracker in its own process. Own arm, disarm, reset, fault state and the sole final command. Check run intent, requested motion, observation ages, swept stopping envelope, feedback and interlocks directly. Occupancy inside the needed stopping envelope vetoes propulsion even if mission fails to stop. Unknown required coverage or loss of a required source during a run revokes permission. |
| Vehicle adapter and controller | Accept only current authorized output for this backend session. Translate to the target, expire delivery locally and report link/health and available measurements. A physical controller needs an independently verified link-loss stop. The physical emergency cutoff must remain effective through host, communications or controller software failure. |
| Operator view and recording | Display requested, authorized and measured motion separately. Show the live blocker, run identity and last result with provenance. Record the inputs, decisions, feedback, interventions and result. Neither observation nor recording produces a drive command. |

The authority also checks the current mission speed cap or hold. Loss of
mission must end permission even if the tracker still publishes. A valid
obstruction is a normal input to the practice stop. Revocation due to an
invalid input is a fault, and must not be misreported as an obstacle finish.
An operator Stop cancels a still-active run. Faults and emergency stops
need cause clearance, measured standstill, readiness and explicit reset.
Later tasks may wait and resume while run intent and safety evidence remain
current. Manual commissioning uses one separately selected requester with
a fresh held enable. Transfer modes only while disarmed and stopped.
[Run and authority](interface-control.md#if-auth) · [Tracking requests](interface-control.md#if-request) ·
[v1 mission and safety ownership review](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md#f1--separate-mission-execution-from-safety-authority)

### Build and component decisions

Build the disarmed path first. A teammate should see a plausible robot,
coherent camera, scan and frames and a readable recording through the
default launch. Next connect the motion authority and simulated adapter,
prove neutral on blocked startup and loss, then connect perception,
mission and tracking for the first moving run. Repeat with a missing
sensor and with Stop while moving. A first engineering trace may use
labeled simulation-only feedback. Record exactly which inputs remain unavailable for rehearsal without a
wheel odometer. v1 completed the practice stop in simulation,
lost its lane on the provisional competition start curve, and showed odometry
drift on hairpins. These results motivate a small reproducible scene and a
separate position reference for scoring. [v1 simulation record](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md)

| Choice | Decision and exit criterion |
| --- | --- |
| Standard infrastructure | Adopt Harmonic `ros_gz_sim`, explicit `ros_gz_bridge` directions, URDF/Xacro, `robot_state_publisher`, standard sensors/TF, RViz and Jazzy `rosbag2`. One vehicle profile supplies wheelbase, sensor transforms, dimensions, conservative footprint and motion bounds to all consumers. Distinguish provisional and commissioned values. |
| Lane perception and mission | Use the v1 projected lane geometry and paired-marking evidence as a baseline. Test it on actual images before field use. Mission selects this path directly for practice. Use a small C++17 state machine for task behavior. There is no first-run routing decision or need for a lane-forwarding node. |
| Local tracker | Evaluate Jazzy Nav2 Controller Server with Regulated Pure Pursuit against the geometric reference. First check whether the candidate deployment can supply valid `odom`, TF and a rolling local costmap. If it cannot, select the small sensor-relative geometric tracker for that profile. A simulation with richer state can test Nav2 separately. |
| Obstacle assessment | Compare Nav2 Collision Detector/Monitor on the scan to one local swept-corridor assessment. A configured zone that cannot report observed coverage, distinguish unknown space or validate the path being authorized cannot alone supply the interface. Choose the smallest option that passes the curved, adjacent, occluded and stale-input cases. Any filtered output stays upstream of authorization. |
| Later components | Evaluate `robot_localization` when a profile has qualified state inputs. v1's wheel/IMU filter assumes wheel speed that the car lacks. Add graph routing, a navigator, behavior trees or trajectory optimization when an actual task needs their inputs and behavior. |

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
A controller goal reaching its local endpoint cannot complete the mission.
[Jazzy Controller Server source](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_controller/src/controller_server.cpp) ·
[Jazzy RPP](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_regulated_pure_pursuit_controller/README.md) ·
[Jazzy Collision Monitor and Detector](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_collision_monitor/README.md)

Use `ament_cmake`, `rclcpp` and straightforward C++17 under `ros2_ws/src`.
Keep launch/configuration in bringup. Mission and tracking may share a
process or library. Only split packages when their code, dependencies or
deployment warrant it. Reuse stock ROS payloads. Carry missing authority
or observation provenance in small typed bindings at real process boundaries.
[Interface conventions](interface-control.md#conventions-shared-by-the-active-increment)

## Deployment and evidence

| Profile | Boundary and evidence |
| --- | --- |
| Simulation | Feed the driving graph camera and LiDAR observations. A labeled simulated motion observation can establish standstill for the software run. Use independent world pose with the known scene geometry to score lane envelope, separation and actual motion. Keep evaluator truth out of perception, tracking and authorization. Rehearse the intended no-wheel-odometer profile and report any unsupported input. The final adapter sends a one-way Twist to Harmonic's Ackermann steering system. Expire authorizations in the adapter. Stop the simulation on adapter or bridge exit because the steering system retains the last target. A simulation terminated during a run reports an interruption. Standstill requires a measurement. |
| Replay | Use an isolated ROS domain with no actuator adapter, no route to a live vehicle and a read-only operator view. Inspect recorded outputs or run selected compute nodes from original inputs with separately identified outputs. Choose one clock and reset consumers on seek/loop. Replay explains a decision. A new simulation observes the changed vehicle trajectory. |
| Physical | Start with output-disabled onboard sensor capture. Verify installed firmware, actuator and sensor calibration, dimensions, wiring, health, commanded neutral and genuine motion feedback. Demonstrate a local watchdog on host/link loss and an independent cutoff on the actual car. Loss/recovery of the link or release of the cutoff cannot restore permission. Commission the permitted envelope on measured hardware. With no wheel odometer, qualify another source of standstill and any state the selected tracker needs. Keep unsupported physical motion gated. |

[Harmonic Ackermann system source](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/ackermann_steering/AckermannSteering.cc) ·
[Physical interface and provenance](interface-control.md#if-actuation) ·
[v1 commissioning evidence and open checks](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/vehicle-commissioning-checklist.md)

## Cumulative delivery

| Increment | Architecture addition |
| --- | --- |
| Qualification | Demonstrate the practice stop, operator Stop, faults, restart, recording and replay. Actual vehicle qualification follows commissioning. |
| Basic Navigation Heat | Add stop-line and crossing observations, right-of-way waits and a local path for a permitted static bypass. Preserve run identity through waits. |
| Intermediate Navigation Heat | Add course/route input, signal and roundabout decisions and a parking reference. Qualify pose and steering for each maneuver and reverse before any task requiring it. |
| Semifinal | Carry route progress and active rules through the combined course. Record transitions, zones, compliance and outcome. |
| Grand Finale | Add moving-object evidence and gap assessment for following/overtaking. Validate the organizer's surprise condition once known. |

Named practice routes or a small lane graph are candidates when the first
assignment has ambiguous exits. Simon Li's AD offers a reference for
control-side maneuver selection and graph/spline planning. Actual course
data, required movements and independently validated vehicle state govern
adoption. [AD controller](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L42-L52) ·
[AD planner](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/planning/src/PathPlanner.cpp#L109-L155) ·
[Course and event dependencies](README.md#external-dependencies)
