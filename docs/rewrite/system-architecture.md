# UAMC v2 system architecture

This is the planned architecture for the autonomous RC car and its development
environment. The car follows marked courses, makes route and right-of-way
decisions onboard, handles traffic and obstacles, and finishes tasks such as
parking. The competition deploys the same system with organizer-supplied tasks,
course data and operating rules. The first implementation is a repeatable
practice lane and obstacle-stop run. [Operating concept](concept-of-operations.md) ·
[Delivery increments](README.md#event-mapping)

The design allocates operating responsibilities before choosing packages. A
package trial tests the assumptions that affect deployment. The
[requirements](system-requirements.md) define observable outcomes. The
[interface control document](interface-control.md) defines the contracts and the
[verification and validation matrix](verification-validation.md) records their
checks. [NASA system design processes](https://www.nasa.gov/reference/4-0-system-design-processes/) ·
[SEI Views and Beyond](https://www.sei.cmu.edu/library/documenting-software-architectures-views-and-beyond-second-edition/)

## Responsibilities and command flow

~~~text
Course, task, operator start ─► Mission ─► Tracking ─► Motion authorization
Sensors ─► Perception and state ─► Mission, tracking and motion authorization
Controller feedback and operator interlocks ──────────► Motion authorization
Motion authorization ─► Vehicle adapter ─► Controller ─► Actuators
Independent emergency cutoff ──────────────────────────► Physical drive enable
~~~

| Owner | First increment | Later use |
| --- | --- | --- |
| Sensor acquisition, perception and state estimation | Publish time-stamped camera images with calibration and LiDAR scans for the practice task. Use verified IMU data where the profile requires it. Perception supplies a metric local lane path and obstacle clearance with validity. State estimation and TF supply the supported local frames and any qualified motion estimates. | Add observations for stops, crossings, signals, traffic and bays, then local or map-relative pose where a maneuver needs it. |
| Mission | Own the run action, the current behavior, speed or hold intent, cancellation and the terminal result. Select the perceived lane as the local path. Confirm standstill before declaring the obstacle-stop task complete. | Select maneuvers and paths for one continuous run, based on route guidance, observed events and the selected rules. Maintain route progress through a wait. |
| Tracking | Turn a current local reference and allowed speed into a bounded Ackermann motion request. | Track maneuver references for passing, turns and parking under the same request authority. |
| Motion authorization | Own arm, disarm, reset and faults. Check fresh inputs, current mode and run authority, achievable motion and the stopping envelope. Publish the sole final command. | Enforce the same authority when maneuver constraints, sources and speed zones change. |
| Vehicle adapter and controller | Translate the final command for the selected target, reject expired commands and report link state and measured motion where available. The physical controller must stop on host or link loss. | Deliver calibrated physical operation and support its verified stopping and steering behavior. |
| Bringup and observation | Select one profile, start the required modules, and expose status and recordable data. | Reuse the entry point and status workflow across course and task configurations. |

Mission, tracking and motion authorization are distinct responsibilities. Keep
their interfaces small and run motion authorization in its own process, as the
only software producer accepted by the selected vehicle adapter. The
authorization process receives required observations, feedback and operator
interlocks independently of tracking. An arm enables one selected mode. A run
start and current authority are both needed for an autonomous request. Manual
commissioning uses a separately selected requester with a fresh deadman signal.
Switch modes while stopped and disarmed. [Run interface](interface-control.md#if-run) ·
[Motion authorization](interface-control.md#if-auth) ·
[Motion request](interface-control.md#if-request) ·
[Final actuation](interface-control.md#if-actuation)

An intentional hold carries an explicit zero-speed intent while required data
continues to arrive. The first task ends after a controlled obstacle stop and
verified standstill, and clearing the obstacle leaves it disarmed. Later
continuing tasks can resume from a healthy wait under current authorization
and fresh evidence. Motion authorization independently vetoes motion when the
stopping envelope is occupied or insufficiently observed. Input loss, faults,
cancellation and disarm revoke authority and invalidate old requests. Bound
source age and local receipt age, including when simulation time pauses or
jumps. Repeated publication preserves the original observation time.
The adapter reports availability and the configured motion source provides
standstill evidence.
[Lane observation](interface-control.md#if-lane) ·
[Obstacle observation](interface-control.md#if-obstacle) ·
[Vehicle feedback](interface-control.md#if-feedback) ·
[v1 ownership and freshness review](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md#f1--separate-mission-execution-from-safety-authority)

## First increment

Use a small SDF scene with visible lane boundaries, a straight, a curve and a
known stationary obstruction. Select the world and start pose at launch.
Start disarmed and report missing prerequisites. After arming and starting,
use the camera-derived path and current LiDAR observations to follow the
lane, slow and stop with clearance. Report whether the run completed, was
cancelled or faulted. Exercise sensor loss, cancellation and restart through
the same entry point. Show setup, motion, stop reasons and the run result.
Mark stale status unknown. Save run settings, source data and outcome with the
recording. Close it and stop the launched processes on exit.
[Status interface](interface-control.md#if-status)

Bringup, mission, authorization and operator observation cover `REQ-RUN-01`
through `REQ-RUN-07` and `REQ-RUN-09`. Perception, tracking, authorization and
mission cover `REQ-LANE-01` through `REQ-LANE-05`. The development workflow
covers `REQ-DEV-01` through `REQ-DEV-07`. [Run requirements](system-requirements.md#run-setup-and-outcome) ·
[Practice requirements](system-requirements.md#qualification-practice-lane-and-obstruction) ·
[Diagnostic requirements](system-requirements.md#simulation-and-diagnostic-workflow)

The v1 practice run on the updated model completed at measured simulated
standstill. The provisional competition reference run aborted on the start
curve after losing a valid lane. Earlier hairpin runs showed substantial
odometry drift even when Gazebo pose samples stayed within the course
envelope. These are v1 results. They motivate lane-validity checks, an
independent evaluator for clearance, and a small repeatable practice case.
v2 implementation and acceptance are pending. [v1 simulation validation](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md)

| Choice | Disposition and fit |
| --- | --- |
| Launch, sensors, TF, observation and recording | **Adopt as defaults.** ROS 2 Jazzy, standard launch includes, Gazebo Harmonic using `ros_gz_sim` and narrow, explicitly directed `ros_gz_bridge` mappings, URDF/Xacro with `robot_state_publisher`, RViz configurations, and `rosbag2`. Use supported sensor drivers, `sensor_msgs` inputs and acquisition-time transforms. Use launch arguments for profile, world, start pose and optional visualization. Start headlessly or with the same saved views. Add launch supervision only for a demonstrated lifecycle gap. |
| Course-specific perception and run policy | **Implement.** Start with the v1 camera method as a reference for calibrated projection and paired marking evidence, and test on real images when available. Use LiDAR for the swept Ackermann corridor and report unknown when observations or transforms fail. Use a small C++17 mission state machine for the task contract. Mission can use the validated lane path directly, as v1's separate relay simply forwarded it. |
| Local tracking | **Trial.** Compare Jazzy Nav2 Controller Server and Regulated Pure Pursuit (RPP) with the v1 geometric baseline. Use `FollowPath` and remap controller output to a private tracker input for a narrow Ackermann conversion if needed. Pin the installed version and verify its velocity message type. Keep the local costmap, TF and odometry prerequisites visible in the trial. |
| Obstacle filtering | **Trial.** Evaluate Jazzy Nav2 Collision Detector or Collision Monitor on the actual scan interface. Check zone coverage against the swept footprint in curves, in-path versus adjacent obstacles, clearance, TF loss, stale scans and stopping response. Use its observations or filtered requests upstream of motion authorization if it meets those checks. **Fallback.** Keep one small scan-to-corridor assessment. |
| Global navigation and optimization | **Defer.** Evaluate route, localization and collision checking independently when a maneuver calls for them. Defer a full Nav2 navigator, behavior-tree engine and MPC until an actual task and measurements justify the additional interfaces and compute. |

[Gazebo Harmonic launch](https://gazebosim.org/docs/harmonic/ros2_launch_gazebo/) ·
[Gazebo bridge](https://gazebosim.org/docs/harmonic/ros2_integration/) ·
[Jazzy rosbag2](https://raw.githubusercontent.com/ros2/rosbag2/jazzy/README.md) ·
[v1 perception and identical-path relay](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/planning-control-comparison.md#findings)

The tracking trial has four adoption gates. Preserve source timestamps and
valid transforms when placing rolling paths in a stable local frame. Show
that updating paths, cancelling, stopping and deliberately waiting meet the
requirements without a rolling-horizon endpoint ending the run. Convert the
installed velocity output to bounded, achievable steering and speed with
defined near-zero behavior and forward-only motion for the first increment.
Meet the lane, obstacle, freshness, response-time and target compute budgets
using a state source the intended deployment can supply. The same launch and
checks apply to the **fallback**, a small geometric tracker using the v1
pure-pursuit math with current lane observations and explicit speed or hold
intent. Compare traces and record the failed gate if the trial fails. Controller
output is a request under either choice. [Jazzy Controller Server source](https://raw.githubusercontent.com/ros-navigation/navigation2/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_controller/src/controller_server.cpp) ·
[Jazzy RPP configuration](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/) ·
[Jazzy Collision Monitor and Detector source](https://raw.githubusercontent.com/ros-navigation/navigation2/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_collision_monitor/README.md)

Keep team runtime in straightforward C++17 with `rclcpp` and `ament_cmake`
under `ros2_ws/src`. Use a small bringup package for descriptions, launch,
worlds and configurations and group custom runtime by cohesive responsibility
as it lands. Separate nodes where deployment or authority requires it. Use
standard messages such as `nav_msgs/msg/Path`, `nav_msgs/msg/Odometry` when
available, and an Ackermann drive payload. Add project messages only for
meaning the stock messages cannot carry, such as authority, source validity
and run outcomes. Keep geometry in one profile per deployed target, supplying
the model, footprint, sensor transforms, tracker and conversion consistently.
Identify conservative envelopes and measured physical calibration in the
profile. v1 repeated wheelbase across the model and runtime, allowing drift
between consumers after tuning. Evaluate `robot_localization` when the profile
supplies valid state observations. The v1 filter depends on wheel speed and IMU.
[v1 filter configuration](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/bringup/config/ekf.yaml) · [v1 geometry review](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md#f3--make-deployed-simulation-geometry-one-contract)

## Deployment and evidence

| Profile | What runs and what it can demonstrate |
| --- | --- |
| Simulation | The normal mission, perception, tracking and authorization run against Gazebo sensors and the simulated vehicle adapter. Use Harmonic's Ackermann steering system and the standard Twist bridge with a narrow adapter. Expire authorization in the adapter and stop the simulation on an adapter or bridge exit. The stock steering system retains its last target. Give the intended no-wheel-odometer profile the sensor inputs the car can actually supply. Keep ground-truth poses on the evaluation path. A labeled simulated motion measurement can confirm standstill in the simulation run. Any trial that feeds simulated wheel odometry to tracking is a separate simulation-only variant. |
| Replay | Play recorded topics to passive views or to compute nodes in an isolated profile with no vehicle command sink. Record clock, transforms, source observations, requested, authorized and measured motion, both status streams and configuration identity. Compare decisions and reasons on the same inputs. Use a new simulation run to observe the motion resulting from a change. |
| Physical | The onboard computer runs the ROS driving graph and selects the commissioned drivers and controller adapter. A separate viewer observes status as permitted. Start with disarmed sensor capture. The actual car has no wheel odometer. Keep unavailable estimates and feedback explicit. Use the sensor-relative lane path where suitable and qualify a measured motion or standstill source before allowing a physical run that depends on it. Integrated IMU acceleration alone can drift. Qualify later route localization separately. |

[Harmonic Ackermann steering source](https://raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8/src/systems/ackermann_steering/AckermannSteering.cc) ·
[Simulation interface](interface-control.md#if-sim) ·
[Replay interface](interface-control.md#if-replay) ·
[Estimation and frames](interface-control.md#if-state) ·
[Prior commissioning evidence and open checks](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/vehicle-commissioning-checklist.md)

Keep physical actuation disabled until the installed controller and firmware,
feedback, calibration, wiring and independent cutoff pass commissioning.
Verify neutral at startup and on command-link loss, braking or coast-down
behavior, and restart requiring explicit authorization. The vehicle adapter
has its own delivery deadline. The controller needs a verified local watchdog
to stop independently of a failed command link. Confirm that the independent
cutoff removes drive authority if the host, controller software or
communications fail. The published Dinoco ESP32 sketch accepts
normalized steering and throttle over serial and shows startup neutral and a
watchdog. The running version, health and motion feedback remain to be
verified. Confirm permission before reusing code. These responsibilities
span `REQ-SAFE-01`–`REQ-SAFE-09`. Vehicle deployment also owns the onboard
operation and physical inspection requirements. [Motion authority requirements](system-requirements.md#motion-authority-and-vehicle-readiness) ·
[Competition acceptance](system-requirements.md#competition-acceptance) ·
[Pinned Dinoco firmware](https://raw.githubusercontent.com/iamepic24/dinoco-autonomous-car/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/ESP%20servo%20control) ·
[BFMC embedded practice reference](https://documentation.boschfuturemobility.com/data/embeddedplatform.html)

## Cumulative delivery

| Increment | Architecture addition |
| --- | --- |
| Round 1 qualification | Establish the repeatable lane and obstruction run, visible status, fault handling and recording. Run the simulation and replay checks, then collect physical qualification evidence after commissioning. |
| Basic Navigation Heat | Add stop-line and event observations, right-of-way and crossing holds, and verified local paths for allowed static bypass (`REQ-BASIC-01`–`REQ-BASIC-05`). |
| Intermediate Navigation Heat | Add route guidance, pose evidence as required, signal handling, roundabout exit selection and a parking reference. Select the course format after receiving the relevant data. Verify parking steering and any needed reverse before enabling them (`REQ-ROUTE-01`–`REQ-ROUTE-04`). |
| Semifinal | Carry the route and active rule through a sequence of maneuvers and waits. Record transitions, speed-zone compliance and the overall outcome (`REQ-COMB-01`–`REQ-COMB-03`). |
| Grand Finale | Add moving-object observations and gap assessment for following and permitted overtaking. Apply supported changes through course and task inputs. Verify any newly required behavior against the actual surprise rule (`REQ-FINAL-01`–`REQ-FINAL-03`). |

For the first routed tasks, try team-defined named routes and a small lane
graph if the data supports graph routing. Local observations and maneuver
planning turn the route into a drivable reference. In Simon Li's pinned AD
implementation, the control-side state machine chooses behaviors and the
planner builds graph paths and spline references. AD's ROS 1 runtime and
moving-state MPC illustrate implementation options. Evaluate data, license
and measured fit before porting. Use the BFMC screenshot as a practice
reference and BFMC's GraphML as a format example. Event acceptance needs
the UAMC organizer's own layout, assignment and rules. [AD controller](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L42-L52) ·
[AD planner](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/planning/src/PathPlanner.cpp#L109-L155) ·
[BFMC track mapping](https://documentation.boschfuturemobility.com/data/vehicletoeverything/TrafficCommunication.html#mapping-of-the-track) ·
[Course data dependencies](README.md#external-dependencies)
