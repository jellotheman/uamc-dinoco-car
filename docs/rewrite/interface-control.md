# Interface control document

These contracts describe the **planned** practice lane and obstacle-stop run.
The IDs identify producers, consumers and failure behavior. Listed sensor and
geometry types are the first integration choices. Project message and action
names have yet to be installed. Bind them, their remappable names and their
effective QoS in the first launch and test them at both endpoints before
publishing a run command. A logical boundary inside one process may use a
C++ value. [Responsibilities](system-architecture.md#responsibilities-and-command-flow) ·
[Requirements](system-requirements.md) · [Verification cases](verification-validation.md)

## Conventions shared by the active increment

- Use metres, seconds and radians. For first integration choose rear-axle
  centre as `base_link` control origin, x forward, y left, z up. Sensor
  mounts, wheelbase and footprint come from the selected vehicle profile.
  Keep physical values provisional until measured. For every transform
  identify its single publisher, frame convention and reference time.
  [REP 105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst)
- Acquisition, frame reference, command production and receipt are distinct.
  Use ROS time in one session domain, with mapped sensor time on the car
  and one selected clock in simulation or replay. Carry the original stamp
  and identity of each required observation through derived outputs. Assess
  source age in ROS time. Use a steady clock for local receipt, source
  advancement and command-delivery watchdogs. Repetition with a new
  receipt time or a paused simulation clock cannot renew motion permission.
- Declare which sources each profile requires, their rates, age and skew
  tolerances, bounded response times, stopping envelope and measured
  standstill criterion. Reject missing, future-dated beyond tolerance,
  invalid, expired or obsolete inputs. Clock rollback, backend restart and
  authority changes invalidate previous requests. Use distinct session and
  arm identities across restarts. Establish values from measurements and
  record the effective profile with the run.
- Start with sensor-data QoS for streaming sensors, a compatible recorder
  and viewer, and volatile latest-value delivery for motion commands.
  Match the static TF publisher's durability for late join and playback.
  Test endpoint discovery, startup, reconnect, delayed delivery and expiry.
  A queue depth or reliable transport alone supplies no authority guarantee.
  [Harmonic bridge configuration](https://gazebosim.org/docs/harmonic/ros2_integration/) ·
  [Jazzy recording and playback](https://github.com/ros2/rosbag2/blob/jazzy/README.md)

## Active interfaces

### IF-SENSORS

**Drivers or simulation bridge → perception, state estimation and recording.**
The default scene supplies `sensor_msgs/msg/Image`, `sensor_msgs/msg/CameraInfo`
and `sensor_msgs/msg/LaserScan`. Camera data carry the acquisition time and
optical frame (x right, y down, z forward). Match calibration to the frame,
image size and source. A scan identifies its frame and first ray time, angles
in radians and ranges in metres. Account for scan motion when material to
the declared error margin. An optional verified `sensor_msgs/msg/Imu`
supplies its IMU frame, rad/s, m/s² and covariance/availability indicators.
Missing calibration, unusable ranges or missing acquisition-time TF
invalidate dependent assessments. Resolve actual field drivers, mounts,
coverage, rates and clock mapping in disarmed capture.
[v1 perception guide](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/perception/README.md)

### IF-STATE

**Description and state provider → perception, tracker, view and recorder.**
The description supplies fixed sensor-to-body geometry through TF. When the
profile has qualified local state, its estimator owns `odom` → `base_link`
and may publish `nav_msgs/msg/Odometry` with pose in `odom`, twist in
`base_link`, reference stamp and covariance. Record quality and ages of
inputs used by a propagated estimate. Missing odometry leaves local sensors
viewable in `base_link`. A consumer requiring dynamic TF or velocity must
declare and check that dependency. The car lacks wheel odometry. Qualify
any substitute for its purpose, including the separate standstill check.
[Standstill evidence](#if-feedback) · [First deployment choices](system-architecture.md#deployment-and-evidence)

### IF-LANE

**Lane perception → mission, tracking and authorization.** A lane assessment
pairs the source image identity and acquisition stamp with validity/reason
and an ordered metric centreline (`nav_msgs/msg/Path`), with frame and
coordinate-reference time. A small aggregate is the proposed cross-process
binding. The saved RViz layout may consume a display projection of the path.
An empty or nonfinite path, expired observation or unavailable transform is
invalid. The practice mission selects the observed lane directly.

A sensor-relative tracker can compute once on each fresh body-frame observation
with an age bound justified by the maximum unmodeled motion. Reusing a
rolling path after body motion requires a valid time-aware transform or
equivalent motion compensation. Transforming or republishing the path keeps
its source image identity. A valid mission hold uses an explicit zero-speed
intent and reason. [v1 lane publisher](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/perception/uamc_perception/lane_node.py) ·
[v1 tracking review](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md#f2--replace-the-identity-relay-with-a-validated-tracking-contract)

### IF-OBSTACLE

**Tracker candidate geometry and scan → obstacle assessment → mission and
authorization.** While disarmed, assess the default starting corridor from live scans so
readiness does not require an accepted run or nonzero output. Before the
first nonzero command, check coverage against the actual proposed motion.
Evaluate the intended steering or curvature through turns. Report the original scan stamp, assessment frame/time,
footprint, assessed geometry and observed horizon. Proposed binding is one
assessment carrying **occupied**, **clear to the stated horizon** or
**unknown**, reason and valid distance fields. A new request can use a
recent assessment only when its swept stopping envelope is covered. Check
coverage again after any change to steering or speed limits. This permits a
conservative envelope covering several admissible steering angles.

For braking, report forward travel along the assessed curve to first swept
footprint contact. For the task finish, supply a fresh estimate of nearest
footprint-to-target separation (or bounds demonstrating it lies inside the
declared finish interval). These distances can differ on a curve. Mission
recognizes a valid in-lane target on a moving approach, commands a controlled
stop, and tests the finish evidence and measured standstill. An adjacent
object, a stop at startup or an unknown target cannot produce success.
Occlusion, missing scan/TF, invalid ranges or insufficient horizon for the
motion make that motion ineligible. Loss of required obstacle evidence
during practice faults the run. Independent verification measures separation
against course geometry; operational inputs never consume the scorer.
[v1 swept footprint assessment](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/perception/uamc_perception/obstacle.py) ·
[Qualification requirements](system-requirements.md#qualification-practice-lane-and-obstruction)

### IF-RUN

**Operator Start → mission; mission → tracker, authorization, operator and
recording.** Use a project ROS action for an autonomous run. The proposed
goal carries the selected task/profile reference and current arm identity.
The action goal UUID identifies the run. Mission registers its proposed run
with authorization against the current arm before accepting Start. Serialize
registration, Stop and terminal revocation at authorization. Resolve races
by its decision order and recorded cause. Accept at most one compatible
goal while ready and armed. A duplicated, late or rejected Start cannot
create a second run or regain a previous arm. An uncertain client looks
up authoritative run/arm status before allowing a new Start.

Mission sends the selected path identity and allowed speed or hold to
tracking. It also periodically supplies authorization with the accepted
run and arm identities, active intent and allowed speed or hold. Authority
expires that independent input if mission stalls, even while tracking
continues to publish plausible requests. Hold, cancellation, fault and
termination each have a distinct reason. Mission alone issues terminal
results. Confirm terminal revocation before reporting successful completion.

When Stop wins the authority decision for an active run, mission records
it as cancelled. If Stop wins before a Start is registered, the old arm is
invalid and there is no new run result. An already committed terminal result survives
later replies, Stops and reconnection. A goal client's accepted action
cancel uses the same revoke-and-end behavior. No client needs to own the
goal to use operator Stop. A fault ends the run as faulted. When timed tasks
are added, expiration ends the run as timed out. Indicate standstill
evidence or unknown separately for each outcome. [Operator Stop](#if-auth) ·
[v1 action reference](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/interfaces/action/DriveRound1.action)

### IF-AUTH

**Operator and interlocks → motion authorization; authorization → mission
and operator.** Explicit Arm, Stop/disarm and fault Reset are request/reply
operations. The reply reports accepted/rejected and a reason. Arming enables
one selected mode and gives it a new arm identity. The live operator Stop
targets the current vehicle session, including a pending or unowned goal.
It invalidates the arm and any pending start eligibility even while disarmed.
Reject a delayed Arm issued against an earlier authority state. A proposed
binding uses a fresh authority revision as an Arm precondition and publishes
the updated revision and active run on authority status. Exercise delayed
Arm, Start, Stop and replies across disarm, reconnect and server restart.

An accepted Stop withdraws permission within the declared bound without
waiting for mission acknowledgement, the dashboard or standstill. Notify
mission of the revoked run and reason. If Stop delivery/acknowledgement is
uncertain, display that uncertainty. A software Stop depends on its live
delivery path; the vehicle has a separate physical emergency cutoff.
Reset requires cleared fault/interlock, confirmed standstill and readiness,
and returns disarmed. Manual commissioning additionally requires a fresh
held enable and selected request; release or expiry ends permission. Mode
transfer requires confirmed standstill while disarmed.
[Authority requirements](system-requirements.md#motion-authority-and-vehicle-readiness)

### IF-REQUEST

**Selected tracker or manual input adapter → motion authorization.** Use
`ackermann_msgs/msg/AckermannDriveStamped` as the motion payload. Its
stamp is production time, frame `base_link`, speed in m/s at the rear
axle and steering the virtual front-wheel angle in radians, positive left.
The first autonomous task is forward only. At the process boundary propose
one project message wrapping that payload with the arm identity, active
run for autonomy, and the selected source reference/observation identity.
A receiver must be able to reject a late request from an earlier arm or
lane without correlating by arrival order. A zero speed requests stop or
hold. Check finite values, effective rate/direction bounds and original
observation ages. Stock zero steering-angle velocity, acceleration and jerk fields
request the fastest response for their respective quantities. The profile still
bounds achievable motion. [Ackermann payload semantics](https://raw.githubusercontent.com/ros-drivers/ackermann_msgs/ros2/msg/AckermannDrive.msg)

If using Nav2, `nav2_msgs/action/FollowPath` and its configurable velocity
output are internal tracker bindings. Check the installed wire type. Convert
a valid supported forward twist with `delta = atan(L * omega / v)`, where
`L` is wheelbase in metres. Define a measured near-zero range, reject
in-place or infeasible turning, and invalidate outputs from a superseded
path or cancelled goal. The tracker must prove which active reference produced
a velocity before publishing its request. [Jazzy Controller Server](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_controller/src/controller_server.cpp)

### IF-ACTUATION

**Motion authorization → one selected backend.** Use the same Ackermann
units/frame as the request, with a new authorization decision stamp. The
proposed final message binds that payload to the current backend session,
arm and monotonically increasing decision sequence. Start the backend
inhibited, establish its session with authorization, and reject queued or
out-of-order nonzero commands from obsolete sessions or decisions. A bare Ackermann payload lacks the session and decision fields. Configure
one command publisher; dashboard, tracker, replay and Nav2 output have
no direct route to the backend in the deployed graph.

The adapter checks freshness and session locally and issues the configured
safe stop on expiry, loss of authorization or orderly shutdown. Its deadline
and controller-side watchdog cover different failures. Record how zero
traction, braking/coasting and steering affect stopping for each target.
A serial write or a requested neutral cannot confirm actual standstill.

Physical transport selection awaits a disarmed inspection of the installed
controller. Published Dinoco code is evidence for a candidate normalized
serial steering/throttle protocol, startup neutral and a firmware timeout.
The repository settings do not establish calibration, brake behavior, cutoff
status, health feedback or stopping time on this car. Keep output disabled
until commissioning establishes the actual binding, sign, bounds, watchdog,
feedback, wiring and independent cutoff. Verify permission before copying
external code. [Dinoco host sender](https://github.com/iamepic24/dinoco-autonomous-car/blob/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/uamc_pi/esp_link.py) ·
[Dinoco firmware](https://github.com/iamepic24/dinoco-autonomous-car/blob/8b8262dc1074f3d1216be4f0959e61e6c54dd76f/ESP%20servo%20control)

### IF-FEEDBACK

**Backend and motion measurement → authorization, mission, view and recorder.**
Report link readiness, fault and cutoff evidence with source time, validity
and reason. Report measured motion independently of command delivery. For
practice, use fresh speed magnitude in m/s at the rear axle below a declared
threshold for a declared continuous dwell, or a separately qualified
equivalent. A gap or stale measurement invalidates the dwell. Distinguish
stationary, moving and unknown. Distinguish qualification of the source
from a single sample being current. Identify simulation-only feedback
explicitly. A physical source of standstill and genuine health feedback
remains to be qualified. `READY`, an accepted goal, zero output, wheel
setpoint and integrated IMU acceleration alone provide no such qualification.
[Commissioning constraints](concept-of-operations.md#operating-constraints-and-open-decisions)

### IF-STATUS

**Mission, authorization and measurement owners → operator and recording.**
Mission owns task, goal identity, progress and terminal result. Authorization
owns current session/arm, readiness, permission and blocker. The measurement
source owns motion confirmation. Correlate snapshots by session and run,
check each stream's freshness independently and show conflicting or missing
information as unknown. Expose original ages, requested, authorized and
measured values so a teammate can explain an unexpected stop.

The operator view exposes Arm, Start and Stop. Show Reset only for fault
recovery. Keep Stop reachable in a live session when Start is pending,
status expires, or a different client started the run. Show command sent,
permission withdrawn and measured standstill separately. Use the action
result for the client and a recordable terminal status/event including
run ID, settings reference, outcome, reason and last progress. A restarted
viewer can display that confirmed historical result even while live status
is unknown. Replay identifies recorded state and disables all live controls.
[v1 dashboard behaviors](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/dashboard/README.md) ·
[Dashboard adaptation](system-architecture.md#reuse-the-dashboard-where-it-saves-operator-work)

### IF-SIM

**Default scenario → bringup; sensor bridge → ROS; selected adapter → Gazebo;
independent world state → scorer.** One launch starts the configured world,
pose, robot, practice task, view and recorder. Record the selected values.
Use one `/clock` source. Use explicit Gazebo-to-ROS sensor bridges. On the
combined Ackermann backend use one ROS-to-Gazebo
`geometry_msgs/msg/Twist` → `gz.msgs.Twist` bridge. Set `linear.x = v`
and `angular.z = v * tan(delta) / L`. This wire cannot express independent
stationary steering; qualify another binding for a maneuver that needs it.
The stock steering system stores its last target. The adapter expires
authorized commands on a steady deadline. Bringup ends the simulation on
adapter or command bridge exit. Record a session interruption when torn down;
claim stopped only if observed. Reset invalidates old sessions and data.
[Harmonic steering system](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/ackermann_steering/AckermannSteering.cc) ·
[v1 bridge example](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/sim/config/bridge.yaml)

### IF-REPLAY

**Live graph → recorder; bag player → isolated diagnostic consumers.** Start
practice recording automatically, confirm clock and required subscriptions
before enabling practice arm, and show the record location. Save settings,
revision, interventions, clock, TF, original inputs and derived observations,
requested/authorized/measured motion, both status streams and terminal
event. Preserve the last confirmed observations after interruption; label
a missing terminal outcome unknown. On orderly exit flush and close the bag.
Jazzy simulation-time recording waits for the first clock message.
[Jazzy rosbag2](https://github.com/ros2/rosbag2/blob/jazzy/README.md)

Replay uses a distinct ROS domain isolated from the live command graph,
one playback clock and zero physical or simulated drive sinks. Inspect
recorded outputs or replay only the selected inputs for recomputation.
Distinguish recomputed outputs from historical ones. Reset consumers on
loop, restart or seek. A bag containing a recorded command, service event
or arm/start state must remain observational. Validate isolation while a
separate live graph is present. [Replay verification](verification-validation.md)

## Later interfaces and their gates

- For crossings, signals, traffic or parking, carry feature identity,
  frame, sample time, coverage and unknown state. A continuing mission
  can resume a valid hold only with fresh evidence and current permission.
- For a route, bind course revision, assigned movements, usable localization
  reference and permitted alternatives when a real routed task establishes
  the format. Ambiguous required guidance holds or ends the task with a reason.
- For restrictions, bind speed zones, closures and passing conditions to
  their course revision and activation rules. For a timed task, determine
  the source and clock of its deadline from the actual operating rules.
  Expiry uses the same terminal revocation path as other run ends.
