# Interface control document

Proposed contracts for the practice lane and obstruction run, its interrupted
cases, and diagnosis by simulation and replay. The [ConOps](concept-of-operations.md)
defines the intended behavior. The [system requirements](system-requirements.md)
define observable acceptance conditions and the [architecture](system-architecture.md)
assigns endpoint responsibilities. The [rewrite index](README.md) tracks
the implementation checkpoint. Review changes to these contracts with both endpoint
owners and update the associated requirements and verification cases together.
[NASA Systems Engineering Handbook, §6.3](https://www.nasa.gov/reference/6-0-crosscutting-technical-management/)

The IDs name logical interfaces. ROS types named below are proposed bindings.
Names shown for v1 are references to working interfaces at that revision.
Component selection, node placement, topic names and effective QoS are launch
decisions. Exercise publisher/subscriber compatibility and freshness at the
configured input rates before setting acceptance limits. Physical operation
starts disarmed and remains disabled until commissioning clears the profile.

## Conventions shared by the active increment

- Use metres, seconds and radians. Use a right-handed body frame with x
  forward, y left and z up. Place `base_link` at the rear-axle centre for the
  proposed control reference. Sensor frame poses come from the vehicle
  description. Resolve dynamic transforms at the observation or explicitly
  identified coordinate-reference time. One owner publishes each TF edge.
  [REP 105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst) ·
  [v1 vehicle description](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/description/README.md)
- ROS stamps use the session time domain. On the vehicle this is ROS time
  backed by system time, with sensor times mapped into that domain. In
  simulation or timed replay it uses the selected `/clock`. Acquisition
  time, coordinate-reference time, assessment or command production time,
  and receipt time have distinct meanings. Carry or correlate original
  acquisition stamps of the actual observations used, through transforms,
  path generation and command updates. Where an operation uses multiple
  observations, check each required source against its own age budget.
- Check source age in the ROS domain and elapsed time since local receipt
  with a monotonic watchdog. Reject required data that are missing, invalid,
  too old, stamped too far in the future or from an earlier session. A
  repeated stamp still ages even when receipt is recent. Invalidate buffered
  inputs and motion authority on time reset, mode or authority change, or
  backend restart. Require fresh inputs and new authorization after recovery.
  An unstarted or paused simulation clock cannot keep motion authorized.
- The profile fixes required sources, expected rates, source and receipt
  age limits, allowed clock skew, motion bounds and geometry. Record the
  effective values with the run. Derive limits from sensor and processing
  timing, stopping evidence and each backend's watchdog. The v1 settings
  provide trial inputs. Confirm the physical values by measurement and
  commissioning. Commands use bounded queues so expired samples never
  acquire authority when delivered late.
  [v1 safety gate](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/control/uamc_control/safety_gate.py#L100)

## Active interfaces

### IF-SENSORS

**Acquisition or simulator bridge → perception, state estimation and
recording.** Use `sensor_msgs/msg/Image` and `CameraInfo` for the calibrated
camera, `LaserScan` if the profile selects planar lidar, and `Imu` if the profile
selects a verified IMU. The camera header identifies the optical frame
(x right, y down, z forward) and image acquisition time. Bind intrinsics and
distortion to the stream and image size. A scan is sourced at first-ray
acquisition, with angles in radians and ranges in metres in the lidar frame.
Use the scan timing when compensating for motion. IMU samples use the IMU
frame, with rad/s and m/s². Honor covariance and availability flags. Missing
calibration, unavailable time-matched TF, invalid or unsupported samples
invalidate any assessment depending on them. Confirm actual ROS drivers,
mounts, rates, coverage and timestamp behavior before enabling the vehicle
profile. A simulator-supplied or optional feed becomes a required source
only when the profile declares the dependency.
[v1 perception guide](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/perception/README.md)

### IF-STATE

**Vehicle description and state estimation → perception, tracker, motion
authorization and recording.** Use TF for `base_link` to sensor frames and,
when available, `odom` to `base_link`. Proposed `nav_msgs/msg/Odometry` carries
pose in `odom`, body twist in `base_link` and the state reference time. `odom`
is continuous within a session and can drift. No global frame is needed for
the first run. Record estimate validity and the ages of required inputs
separately when propagating an estimate forward. If a lookup at the required
time fails or the state loses required quality, mark the affected path or
decision invalid. The physical car has no wheel odometer. A derived IMU
estimate may be evaluated for local tracking. Standstill requires the
independently qualified observation in [IF-FEEDBACK](#if-feedback).
[REP 105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst) ·
[ConOps constraints](concept-of-operations.md#operating-constraints-and-open-decisions)

### IF-LANE

**Lane perception or local path generation → mission, tracker and motion
authorization.** Use `nav_msgs/msg/Path` for the ordered, forward centreline
poses in metres. Carry lane validity, reason and source image stamp with the
assessment or correlate them unambiguously with that exact path. A body-frame
path describes the body at its reference time. A consumer that reuses a
rolling path across vehicle motion must transform it through valid state at
that time to a continuous local frame, or evaluate it with an equivalent
time-aware transform. Empty geometry, invalid lane, unknown timestamp,
unavailable required transform and expiry all make the path unusable. An
intentional hold comes from the mission, with a reason. The mission selects
the path for the active run and passes its identity, speed target in m/s
or hold intent, and the path's source validity to the tracker. The v1 lane node
preserves the original image stamp, while its tracker creates a fresh request
stamp on each tick.
[v1 lane publication](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/perception/uamc_perception/lane_node.py#L45) ·
[v1 tracker](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/control/uamc_control/path_controller.py#L28)

### IF-OBSTACLE

**Obstacle assessment → mission and motion authorization.** Report
`occupied`, `clear` within the observed horizon, or `unknown`, with reason,
original observation stamp, checked corridor and its pose/time reference,
and the motion geometry used to evaluate it. For an occupied corridor,
longitudinal clearance is forward travel in metres along the path to first
contact of the swept footprint. Zero can mean current contact. Verification
of final clearance uses the required footprint-to-obstruction separation.
Clear means no obstruction observed within a stated, adequately observed
horizon. Missing coverage, invalid scan, stale assessment or a corridor
that no longer covers the proposed motion yields unknown. Keep clearance
unknown when it cannot be measured. The authorization check covers the
motion about to be permitted, including when preparing to move from rest.
The run profile sets the needed coverage and stopping margin for the
authorized speed. The mission uses the valid obstruction and standstill
evidence to finish the task. Authorization can inhibit motion independently.
Any Collision Monitor or Detector trial stays upstream of authorization
and must preserve the validity, coverage and expiry semantics above.
[v1 obstacle algorithm](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/perception/uamc_perception/obstacle.py) ·
[v1 assessment message](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/interfaces/msg/Obstacle.msg)

### IF-RUN

**Operator → mission owner, with feedback and result → operator and
recording.** Use a ROS action for the proposed run binding. Identify the
selected task and effective profile, and correlate feedback and result
with the goal ID. Only one active run can request autonomous motion.
Accept start after separate arming and readiness checks. Feedback includes
activity and current stop reason when applicable. Accepted cancellation
invalidates the run's motion request and initiates disarm within the
configured response bound. Report a terminal outcome and reason, including
cancellation, fault, completion, or timeout for a timed task, with last
known progress and standstill evidence or unknown. Completion requires an
obstruction stop with the required clearance and fresh standstill evidence.
Completion revokes authorization even if the obstruction clears. A new
run requires a new arm and start. The v1 `DriveRound1` action accepts no
external target and is a reference for lifecycle behavior.
[v1 run action](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/interfaces/action/DriveRound1.action)

### IF-AUTH

**Operator, mission and interlocks → motion authorization.** Use explicit
arm, disarm and fault-reset operations with accepted/rejected responses
and reasons. Authority is scoped to the selected mode and current arm
session. An autonomous arm permits a subsequent task start. A manual
commissioning profile requires a fresh held enable associated with its
selected manual input, and ends motion on release or expiry. Transfer
mode only when stopped and disarmed. Cutoff, interlock failure, disarm,
cancel or invalid required input takes priority over a motion request.
Fault or emergency-stop recovery requires the cause cleared, standstill
confirmed, readiness verified and explicit reset before another arm.
Reset clears prior run and command authority. Reset and arm are distinct.
[ConOps modes and authority](concept-of-operations.md#modes-and-authority)

### IF-REQUEST

**Selected tracker or manual input adapter → motion authorization.** Use
`ackermann_msgs/msg/AckermannDriveStamped` as the proposed motion payload,
with command production time and `base_link`. Speed is signed m/s at the rear
axle (first autonomous profile is forward only), and steering is the virtual
front-wheel angle in radians, positive left. Carry or correlate the current
authority session, run ID for autonomous motion, and the source path or
observations used by the request. An unselected source, obsolete session,
expired dependency, invalid numeric value or out-of-contract request cannot
authorize motion. Zero speed requests a stop or hold. The mission identifies
which holds are intentional and when a task ends. Document effective rate
limits in the profile. A stock zero steering-rate, acceleration or jerk
field requests the fastest response the receiver permits. Authorization and
the backend still enforce configured limits.
[Stock Ackermann drive fields](https://raw.githubusercontent.com/ros-drivers/ackermann_msgs/ros2/msg/AckermannDrive.msg)

If the Controller Server trial proceeds, `nav2_msgs/action/FollowPath`,
the trial's configured Twist output and any required path transformation or
conversion are internal tracker wires. Verify the deployed output type.
For a Twist-to-Ackermann adapter use `delta = atan(L * omega / v)` only for
valid supported forward speeds, with wheelbase `L` in metres and yaw rate
`omega` in rad/s. Define a zero/near-zero test range and reject in-place
turning and infeasible steering. The adapter must correlate requests with
the active lane reference and invalidate them on cancellation or expiry.
The trial consumes observations under the same source-age rules and its
action result cannot declare mission completion.
[v1 tracking reuse assessment](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md#tracking-try-controller-server-and-rpp-first)

### IF-ACTUATION

**Motion authorization → one selected backend.** The proposed payload is
`AckermannDriveStamped` with the same units and frame as [IF-REQUEST](#if-request).
Its stamp marks the authorization decision. Motion authorization alone
publishes final commands. Enforce the selected session and the effective
limits before authorizing nonzero output. The backend accepts only current
authorized output and falls back to its safe stop on expiry, shutdown or
loss of authorization. Bind each accepted command to the current backend
session. Discard queued commands on disconnect or restart.
The stop convention is zero speed and the configured safe steering and
traction behavior. A zero command is a request. Observed stopping comes
from [IF-FEEDBACK](#if-feedback).
[v1 vehicle command architecture](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/reference/vehicle-command-architecture.md#one-command-contract-different-backend-outputs)

The physical serial binding is conditional. At Dinoco revision `8b8262d`,
the Pi sends `S,<steer>,<throttle>\n` with three decimal places and normalized
fields in [-1, 1]. It applies steering trim and waits for `READY`. The
published ESP32 sketch listens at 115200 baud. It describes positive steer
as right and configures GPIO 18 for steering, GPIO 19 for ESC, 50 Hz output,
1500 µs neutral with respective ±400 and ±300 µs ranges, and a 300 ms
watchdog. These are repository settings. Confirm controller identity,
flashed build, pins, wiring, signalling, signs, steering and throttle
calibration, neutral, braking and time-to-stop on the real car. Measure
the independent cutoff and confirm it brings the vehicle to a safe state
with host or link unavailable. The v1 serial adapter and simulated
calibration remain implementation evidence. Choose the physical binding
and authorize motion only after the profile is commissioned.
[Dinoco Pi sender](https://github.com/iamepic24/dinoco-autonomous-car/blob/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/uamc_pi/esp_link.py) ·
[Dinoco ESP32 sketch](https://github.com/iamepic24/dinoco-autonomous-car/blob/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/ESP%20servo%20control) ·
[v1 serial adapter](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/io/uamc_io/vehicle_io.py#L91)

### IF-FEEDBACK

**Backend and independent vehicle measurements → motion authorization,
mission and recording.** Report link readiness, fault and cutoff state
as known, unavailable or expired, with source timestamps and reasons.
Standstill evidence uses fresh, qualified speed in m/s at the rear axle
or an independently qualified equivalent, with the threshold and duration
set in the effective profile. Distinguish stationary, moving and unknown.
Use the measurement's stamp and a validity indicator, even if the measurement
comes over a separate channel. A successful ROS publish, serial write,
`READY` or commanded zero speed only indicates its own event. The published sketch has no motion or
cutoff-state measurements. Confirm the available physical feedback and
cutoff-state source and keep actuation disabled where required evidence
is unavailable. The physical cutoff acts independently of ROS status.
[Dinoco ESP32 sketch](https://github.com/iamepic24/dinoco-autonomous-car/blob/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/ESP%20servo%20control) ·
[ConOps commissioning constraints](concept-of-operations.md#operating-constraints-and-open-decisions)

### IF-STATUS

**Mission and motion authorization → operator and recording.** A current
snapshot identifies the session, run, selected course, task and setup,
mode, readiness, authorization, activity, outcome and reason, and
standstill validity. Report which source
or check blocked motion and enough age information to distinguish stale
inputs from stale commands. Distinguish requested, authorized and observed
motion. Mark stale or absent live status unknown, including after reconnect
until fresh status arrives. The run action result and recorded terminal
event retain the outcome already established for that run. Wires may use
action feedback and focused status messages. Neither subscriber status nor
a retained result grants authorization.
[v1 safety status](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/interfaces/msg/SafetyStatus.msg) ·
[ConOps interruption](concept-of-operations.md#handle-an-interrupted-run)

### IF-SIM

**Scenario selection → launch and Gazebo. Bridge → ROS acquisition.
Actuation backend → Gazebo. Independent truth → verification.** Record
world, start pose, vehicle profile and clock source. Bridge sensor data
and TF inputs for the selected profile. The simulator publishes one
`/clock` for the session. Preserve the [IF-ACTUATION](#if-actuation) payload
on the ROS side. If using the v1-style combined Twist backend, send
`linear.x = v` and `angular.z = v * tan(delta) / L`; this wire carries no
steering position when stopped. Keep simulator truth labelled and on an
instrumentation path for independent clearance, motion and standstill
verification. If a simulated wheel or other measurement serves as an
operational input, preserve its provenance separately from the truth
channel. Reset returns the world to its starting state with obsolete
authority and samples invalidated. Shutdown expires the backend command
and ends the run.
[v1 bridge mappings](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/sim/config/bridge.yaml) ·
[v1 simulator adapter](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/sim/uamc_sim/ackermann_adapter.py)

### IF-REPLAY

**Live run → recorder and run record. Bag player → isolated analysis
consumers.** Record scenario and settings, software revision, time domain,
TF, relevant original inputs and stamps, assessments, requests, authorized
output, measurements and terminal events. Preserve topic types, observation
stamps and frame semantics. Choose a single playback clock strategy and
prevent competing publishers per replayed input. On replay seek, loop or
restart, invalidate cached data and prior inferred state. Publish only
the inputs selected for recomputation, or inspect recorded outputs separately.
Replay has no connection to physical actuation, including when recorded
command topics are displayed. Keep replay results identified with their
source recording and playback configuration.
[v1 recording workflow](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/recording.md)

## Later interfaces and their gates

- **Traffic and maneuver observations.** Add signal, sign, occupied crossing,
  moving-object or parking observations when the corresponding task requires
  them. Associate observations with the relevant course feature, carry
  time/frame and unknown state, and establish the observed coverage needed
  to continue. A mission wait can resume only with current evidence, valid
  authorization and a still-active task.
- **Course and route input.** Introduce a binding after the first routed
  task and organizer or practice course evidence establish the needed route
  choices, localization reference and format. Carry course revision, route
  assignment and allowed movements. An ambiguous, unsupported or missing
  required movement leaves the mission holding or ending with a reason.
- **Course restrictions and task limits.** When speed zones, closures or
  passing rules become active, bind them to the selected course revision and
  mission. Define their scope and activation conditions from course evidence
  before validating the associated maneuver. For a timed task, define who
  supplies the deadline and which clock governs it before binding the timer
  or external end signal to the run. Backend watchdogs use monotonic time.
