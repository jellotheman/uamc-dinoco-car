# Interface control document

These proposed contracts describe the information and authority exchanged
by the competition vehicle, its operator and its evidence tools. Interface
IDs name logical producer and consumer boundaries. The
[first practice bindings](#first-practice-bindings) give initial ROS
payload choices. Bind names, types, QoS and measured timing at the
applicable integration checkpoint. A boundary within one process can use
a C++ value. [Responsibilities](system-architecture.md#responsibilities-and-command-flow) ·
[Requirements](system-requirements.md) · [Verification cases](verification-validation.md)

## Shared conventions

- Use metres, seconds and radians. The control origin is the rear-axle
  centre of `base_link`, x forward, y left, z up. Sensor mounts, wheelbase
  and footprint come from the selected vehicle profile. Physical values
  remain provisional until measured. Each transform has one owner,
  declared frame conventions and a reference time.
  [REP 105](https://raw.githubusercontent.com/ros-infrastructure/rep/master/rep-0105.rst)
- Acquisition, frame reference, command production and receipt have
  distinct times. Use ROS time in one session domain, with mapped sensor
  time on the car and one selected clock in simulation or replay. Carry
  original stamps and identities of required observations through derived
  outputs. Use ROS time for source age and a steady clock for local receipt,
  source advancement and command-delivery watchdogs. Republishing an old
  observation or pausing the simulation clock cannot renew permission.
- For each profile and task, declare required sources, rates, age/skew
  tolerances, bounded response times, stopping envelopes and a measured
  standstill criterion. Base the applicable limits on measurements and record
  the effective values with the run.
  Reject missing, invalid, expired and obsolete required data and
  timestamps beyond the allowed future skew. Invalidate old requests
  across clock rollback, backend restart and authority changes. Use
  distinct session and arm identities across restarts.

## System contracts

### IF-COURSE

**Course and rule selection → route selection, mission and recording.**
Identify the course revision, task, assigned movements or finish, and
applicable rules. Describe permitted connections and use stable identities
for the lane segments, controlled movements, zones and target bays that
the task references. A route selection names the ordered movements on that
course revision and any permitted alternatives. Mission records the active
selection and progress. It may switch to an allowed alternative under
the task rules. Ambiguous required route guidance holds the vehicle or
ends the run with a reason.

Each rule or restriction identifies its source, revision, scope and
activation condition. Examples include a stop or yield criterion, a
speed limit in a zone, or a closure that removes a turn or pass. A run
records the rule effective for each affected decision. A change invalidates
affected maneuver choices and references before motion relies on them.
For an enforced deadline, the practice session records the setting and clock basis;
authority enforces it as described in IF-RUN. Practice rules and assignments are team inputs.
As of 2026-12-11 `uamc_course` loads the TechFest graph and the team's overlay
into one typed snapshot (stable IDs, traffic side, route planning); the red bus
lane and fog zone rules are still due from the organiser.
The source and format of official course data, alternative route authority,
and whether changes can apply during a run depend on the actual task.
As of 2026-12-13 (Increment 3, simulation only) a route task (one with a declared start) names the
kinds of rule it handles, and mission binds each to the features on the planned route (every
crosswalk to its overlay zone, the signal, the roundabout entry, the bay) and runs them in route
order. The sim-only `intermediate` task finishes on the bay pose with reverse allowed; the route
tasks' reference is the `CourseReference` source. Each overlay crosswalk may name the zone its
crossing is observed in. Snapshot validation refuses unknown zone-rule types, including
in unused zones. `visibility` is retained as informational practice metadata only:
it neither imposes a fog speed cap nor demonstrates fog support. Closures use `closures`.
[Course and event dependencies](README.md#external-dependencies)

### IF-SENSORS

**Acquisition or simulation bridge → perception, state estimation and
recording.** Deliver observations with acquisition timestamp, source and
frame. Match camera calibration to the source, optical frame and image
size. Identify scan range validity and timing across samples, and account
for scan motion where it affects the declared margin. Missing calibration,
unusable data or unavailable acquisition-time transforms make dependent
products invalid. Verify field drivers, mounts, coverage, rates and clock
mapping during output-disabled capture.
[v1 perception guide](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/perception/README.md)

### IF-STATE

**Description, state estimation and course matching → perception, mission,
reference generation, tracker, view and recorder.** The description owns
fixed sensor-to-body geometry. A qualified state provider reports pose
and motion in declared frames, reference time, original input timing,
quality or uncertainty and validity for the use. Consumers that need
dynamic transforms or velocity check availability, age and quality.
Keep local sensor visualization available in `base_link` when permitted by
the selected profile.

Course matching reports probable lane, segment, or feature association
and progress with the course revision, supporting evidence and ambiguity
or unknown status. A junction observation may establish a reliable approach
identity while metric state is available only in a local frame. Parking and
maneuver tracking may need metric bay-relative or lane-relative pose with
tighter bounds. Qualify both the position representation and its precision
against the decision. Identify which provider owns any course-to-local
transform. As of 2026-12-09 the physical car's AS5600 on the rear differential
input is fused with the BNO055 yaw rate in `robot_localization`. It gives
`odom` → `base_link` and `/odometry/filtered` by dead reckoning, with no
absolute position and a covariance that grows at rest. The sim supplies the
same topic and transform by relaying `/sim/odometry`, never `/sim/truth`.
Qualify available state sources for each function, including the separate
standstill check, which this filter cannot supply. As of 2026-12-11 (Increment
3, simulation only) the course matcher owns the course-to-local transform: it
publishes `RouteProgress` and the `map` to `odom` transform from
`/odometry/filtered` and landmark events, holds the transform between landmark
snaps, and starts a run at the task's declared start pose on Arm. Its lateral
offset and heading error (`d`, `psi`) come from the start, a line-like snap or,
for a task that declares the lane, the lane camera on the route's lane spans
(B8b, S-8); `s` is corrected by landmarks only. The matcher refuses a route
whose longest stretch without a landmark pass exceeds `dead_reckoning_after_m`
(S-23); in a run, dead reckoning still faults. The bounds are provisional until
the car loop (C4).
`TaskState` starts a new epoch whenever its handler changes as well as its phase or hold
(T12: a route task hands over between handlers in phase 0). The matcher reads a landmark line's
yaw against the route, not against the line, so a line drawn off square to the route does not tilt
`map` to `odom`.
[Motion observation](#if-feedback) ·
[Deployment and evidence](system-architecture.md#deployment-and-evidence)

### IF-OBSERVATIONS

Simulation route tasks declare required camera, landmark and task-specific signal,
conflict-zone and bay capabilities in the task registry. Bringup records selected
providers; authority refuses missing, placeholder, oracle, wrong or duplicate typed
publishers, and refuses truth unless explicitly in Simulation. Current valid
zone/bay envelopes, and camera-adapter signal envelopes, establish liveness, not
visibility or clear occupancy. Truth signal and landmark event publishers need not
have observed an item at admission. The raw image stream independently remains
fresh and well-formed within 0.50 s acquisition and advancing receipt age through
motion; its loss faults the arm. This is separate from B8's lane fallback and
Basic's derived course-feature `Camera` join. These checks are not source
authentication, detector accuracy, or physical readiness.

**Perception and association → mission, reference generation and recorder.**
Identify what was observed, where and when, original sources, coverage,
validity and uncertainty, and any course feature association used. Make
unknown and invalid explicit. Report a signal indication with the
movement it controls, occupancy with the region observed, and a bay with
its identity, relative geometry and availability. A healthy source may
report uncertainty, such as an occluded crossing. Mission can hold for
that condition. Loss of a source required for motion invokes the authority
fault path.

Route crosswalks stop first under session rule `crosswalk_full_stop`, then go on the release
window's whole clear view taken in the window or during the stop, with none occupied since (B9, Q-1).

Route handlers may use the camera's stop-line distance only with the mission
parameter `route_camera_stop_lines` (B8b, S-22), which is off pending the
stop-bar answer (D10) and a perception producer for the course bars.

For moving traffic, supply relative position, observed motion or its
availability, uncertainty, and the time basis and usable horizon of any
gap evidence. Distinguish observed and predicted intervals. Mission
needs evidence covering the movement it is selecting, including the
return to lane when passing. The immediate stopping assessment remains
a separate required input. Qualify coverage, time alignment and uncertainty
in the controlled traffic scenarios before enabling their maneuvers.
[Stopping evidence](#if-obstacle)

As of 2026-12-11 the only source of these observations is the sim-only truth
observer (`source = truth`); camera, LiDAR and Wi-Fi sources, gap evidence and
moving-traffic fields are not built (stage B, Increment 5). Consumers read
`ObservationMeta` and must not branch on the source.

**Raw 2-D detections (T8a).** The camera detector (`uamc_perception`
`object_detector`, off unless started) publishes `/perception/detections`,
`vision_msgs/Detection2DArray`, below the typed layer. It is the input of the
observation node (T8b), not a consumer-facing observation, and nothing in the
motion path reads it.
- **Header.** The source image's own `stamp` and `frame_id`, never `now()`;
  every `Detection2D.header` repeats it. A frame with a zero stamp is skipped.
- **Detection.** One `ObjectHypothesisWithPose` per box: `hypothesis.class_id` is
  the class name from the configured class list (the nine sign names as the
  overlay's `signs[].type`, `traffic_light`, `pedestrian`, `obstacle_car`),
  `hypothesis.score` is objectness times class score in 0..1, and `bbox` is the
  centre and size in the source image's pixels (x right, y down). `id` is empty
  (no tracking).
- **Rate and loss.** At most `rate_hz` (default 7) frames per second, always the
  newest frame, so the array's age is the processing delay and older frames are
  dropped without notice. An empty array is a processed frame with nothing in
  it. With no usable model the topic has no messages at all, which is not the
  same as an empty array: the observation node must treat it as no detector.
- **QoS.** Reliable, depth 5. Light state is not a class (T8b reads the crop).
- Recorded and replayed only in a session started with `detector:=true`.

**Camera observations (T8b).** The observation node (`uamc_perception` `observation_node`, off
unless started with `observation:=true`, which needs `detector:=true`) publishes the typed layer
from the detector's boxes, `meta.source = SOURCE_CAMERA`, `meta.source_id = "observation_node"`:
`/perception/signs` (`SignObservation`), `/perception/signals` (`SignalObservation`) and
`/perception/objects` (`ObjectObservation`: pedestrians and obstacle cars, `CLASS_PEDESTRIAN` and
`CLASS_CAR`). The header carries the detection's image stamp and `base_link`; `meta.inputs` names
the image (and the scan used for range). One message per processed detector frame, empty when
nothing is confirmed; no detector messages, no observation messages.
- **Voting.** Signs and lights are confirmed at 3 of the last 5 detector frames, pedestrians and
  cars at 2 of 3, and published only while also in the current frame. `SignInstance.votes` and
  `vote_window` are those numbers. One instance per class at a time.
- **Range.** Signs and the light housing by known size (6 cm face, 24 cm housing) through the
  shared camera model; pedestrians and cars from the LiDAR returns inside the box's bearing
  span. `range_m` and `bearing_rad` are polar about the `base_link` origin; `range_valid` is
  false when no calibration, transform, scan or large enough box exists. A sign's range is not a
  stop distance. An object with no LiDAR range is not published (its absence is logged).
- **Light state.** Read from the housing crop (brightness per lamp band, hue, lamp position) and
  voted 3 of 5; a housing in view with no confirmed state is `UNKNOWN`, explicit and meaning
  hold. `movement_id` and `signal_id` are filled only with a course and a fresh route progress
  (the next overlay signal ahead and all its movements); otherwise empty.
- **Landmark binding.** A confirmed sign gets the `landmark_id` of the next overlay sign of its
  type on the route (route cursor and overlay, not range); empty without a course.
- **Truth reference.** When the camera node and truth observer both run in a course session, the truth observer's signs
  and signals are published on `/sim/truth_signs` and `/sim/truth_signals` instead, so a topic
  never mixes sources.

**Truth-off route occupancy (B11b; opt-in Intermediate simulation).** The only writer
of `/perception/{landmarks,signals,zones,bays}` is `observation_node`. Its landmarks and
signals use `SOURCE_CAMERA`; zones use `SOURCE_FUSED` with image and aligned scan input
stamps; bays use `SOURCE_LIDAR` with the scan stamp alone. All name `observation_node`,
use `base_link`, and keep their original acquisition time (image for zones, scan for
bays). No timer renews old samples. Ordinal coverage and `pose_valid` are independent;
bay pose is not measured by the scan query. An unreadable matching image invalidates
signals; an empty but healthy camera envelope is not a detection.

- `CLEAR`/`FREE` (coverage 1) requires the assessment library to certify the whole
  authored rectangle from a qualified stamped scan. A blind or occluded portion is
  `UNKNOWN` absent a contact. A scan return inside marks `OCCUPIED`, even on a partial
  view. Unknown geometry cannot authorize clearance. Diagnostic camera coverage is a
  conservative geometric fraction of the full zone, including kerbs; it never certifies
  Clear. Placed camera pedestrians/cars can mark Occupied and unresolved overlapping
  boxes can block Clear. The historical sign/signal model is not qualified for either class.
- Parking still requires approach Free. In this mode it also requires a fresh, advancing
  Free for the assigned bay acquired after the positioning hold starts and no earlier
  than the end of a measured standstill dwell. Cached Free, stale/partial and wrong-source
  evidence cannot permit first reverse. Independent rear swept stopping and bay finish
  remain in authority.
- Ready/Arm/Start use the existing provider registry and 0.50 s envelopes, not positive
  detections. Landmarks need a matching endpoint before Arm, not a heartbeat; Start needs
  a localised route. Basic, Basic-white and hybrid `observe` retain their original sources.

### IF-LANE

**Lane perception → mission, reference generation, tracking and authorization.**
Provide a metric lane centreline or other declared lane geometry with
validity, reason, frame, coordinate-reference time and original image
identity and acquisition stamp. An empty or nonfinite path, an expired
observation or an unavailable required transform makes the geometry
invalid. Display paths keep the source identity or label any separate
diagnostic projection. A sensor-relative tracker can compute on fresh
body-frame observations within an age bound justified by unmodeled
motion. Reusing a rolling path after body motion requires a time-aware
transform or equivalent motion compensation. Transforming or republishing
the lane retains the original source stamp.
[v1 lane publisher](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/perception/uamc_perception/lane_node.py) ·
[v1 tracking review](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/code-quality-review.md#f2--replace-the-identity-relay-with-a-validated-tracking-contract)

### IF-REFERENCE

Speed zones (B9, S-18; sim only) are overlay `speed` zones with a `speed_limit` rule. A route
with a limit below cruise gets a standing constraint, active from front-bumper entry until the
rear bumper leaves; it remains active across holds and maneuvers and never raises cruise. The
decision record names `speed_zone` as `cap_owner` when it wins, without changing mission phases.

**Maneuver reference generation and mission → tracker, authorization and
recording.** The selected motion reference identifies the active run and
maneuver, reference revision, applicable course/route/rule context where
used, and source times and frames for the observations and estimates it
depends on. A travel reference describes trackable local geometry, its
usable extent, supported direction and applicable speed limit. A hold
states zero-speed intent and its reason with current run and observation
context. It can refer to a stop location or active maneuver where relevant.
A local tracking endpoint can inform progress. Mission checks the declared
task criteria before reporting completion.

Reject requests from superseded references and invalidate references whose
required evidence expires. When a rule changes, bind the replacement
reference to the newly selected movement or hold. Evaluate geometry and
coverage for the actual direction and footprint, including reverse if the
profile and task qualify it. Choose a path or trajectory binding once the
maneuver establishes the geometry and any timing it needs.
[Motion request](#if-request)

Route tasks that declare the lane (the signal, roundabout and Intermediate
tasks, B8) steer by it inside `lane_following` spans and by the course
reference elsewhere. `DriveRequestV2.source` names the source that steers and
`lane_source.stamp` is that source's stamp. Authority requires the course
reference itself on a route task: a current lane never stands in for it.

As of 2026-12-11 `uamc_course` builds the course reference for a planned route
(fillet-smoothed, one arc-length parameter shared with the matcher) and the
reference adapter outputs it as `ReferencePath`. Movements tighter than the
0.411 m minimum radius are refused by name rather than driven. Forward travel
only; reverse remains refused until the parking stage (T11).

### IF-OBSTACLE

**Scan and candidate geometry → swept stopping assessment → mission and
authorization.** Report the original observations, reference frame/time,
assessed footprint and steering or curvature, and observed horizon.
Distinguish **occupied**, **clear to the stated horizon** and **unknown**,
with a reason and valid distance fields. While disarmed, assess the
starting corridor to support readiness. Before nonzero output, check
coverage against the candidate's actual swept stopping envelope. A
recent assessment may cover more than one steering angle or request
only if its observed coverage bounds the entire needed envelope. Changes
to speed, steering or direction require a new coverage check.

For braking, report travel along the assessed curve to first swept
footprint contact. For an obstacle finish, report fresh nearest
footprint-to-target separation or bounds demonstrating it is in the
declared range. These distances can differ in a turn. Occupied coverage
can independently veto propulsion while a continuing mission waits.
A rolling local costmap on `/local_costmap/costmap`
(`nav_msgs/msg/OccupancyGrid` in `odom`, reliable, transient-local) is
read by route tasks only (B7). The route bypass takes its departure
and return clearance from it: a lethal cell under the swept footprint is
occupied; an unknown cell, a footprint off the window, a stale grid or
another frame is unknown, so the car waits. The RPP lane tracker of a
route task checks collisions against a copy of it. Authorization and the
stopping assessment read the scan, not the costmap. Occlusion, broken scan/TF, invalid ranges or insufficient horizon make
the corresponding movement ineligible. Loss of required safety evidence
faults an active run. Independent scorer geometry stays outside operational
assessment. [v1 swept footprint assessment](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/perception/uamc_perception/obstacle.py)

### IF-RUN

**Operator Start → mission. Mission → tracker, authorization, operator
and recording.** Start identifies the selected task, profile and current
arm. Mission registers the proposed run with authorization against that
arm before accepting Start. In practice registration reserves the arm for
the proposed run and waits for a fresh matching intent before activating it.
A reservation that gets no intent expires and disarms the session.
Authorization serializes registration, Stop and terminal revocation, and
records the cause of each decision. Accept at most one compatible run while
ready and armed. A duplicated, late or
rejected Start cannot create a second run or regain a previous arm. A
client with an uncertain response checks authoritative run/arm status
before allowing a new Start.

Mission sends the selected reference or explicit hold to tracking and
renews the active run, arm, selected reference identity and speed cap or
hold at authorization. Expiry of this independent input ends permission
even if the tracker keeps publishing. A healthy wait remains active,
retains route and progress, and can resume with fresh evidence and
authorization. A timed task uses its declared deadline and the same
revocation path. An accepted action cancellation uses the same withdrawal
as operator Stop. Stop before Start registration invalidates the arm
without creating a run. If Stop wins for an active run, the outcome is
cancelled. Record deadline expiry and latched fault with their own reasons.

For simulation routes, `run_deadline_s` is default-off, bounded to 0–3600 s,
and starts at accepted registration on steady elapsed time (including holds).
Expiry withdraws permission and latches FAULTED (3), reason `Run deadline expired`;
reset and a fresh arm are required. `route_hold_give_up_s` defaults to 75 ROS
seconds, zero disables it, and faults a continuous selected course-rule wait
with `Hold give-up: <reason>`. Session settings record both values and clocks;
legacy records without them do not imply an enforced setting. Neutral command
is not proof of measured standstill. COMPLETED=1 and CANCELLED=2 remain distinct.

Mission owns the one authoritative terminal result. A successful result
requires the task's finish evidence, measured standstill where required,
and confirmation of terminal revocation. Apply the declared obstacle
or parking finish criteria through that path. Report measured motion or
unknown separately for every result. A committed outcome survives late
responses, Stops and viewer reconnects. For a bay finish (`parking` or
`intermediate`), authority independently checks the session's `parking_bay`
against the current, post-task-epoch `map → base_link` pose and the task's bay
clearance and heading tolerances. A refusal reports: "Finish requires the bay
pose measured in the bay and continuous measured standstill". This pose is
still the localisation estimate, not an independent observation of the bay.
[Operator Stop](#if-auth) ·
[v1 action reference](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/interfaces/action/DriveRound1.action)

### IF-AUTH

**Operator and interlocks → motion authorization → mission and operator.** Explicit Arm, Stop/disarm and fault Reset are request/reply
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
delivery path. The physical vehicle also has an independent emergency cutoff.
Reset requires cleared fault/interlock, confirmed standstill and readiness,
and returns disarmed. Manual commissioning additionally requires a fresh
held enable and selected request. Release or expiry ends permission. Mode
transfer requires confirmed standstill while disarmed.
[Authority requirements](system-requirements.md#motion-authority-and-vehicle-readiness)

### IF-REQUEST

**Selected tracker or manual input adapter → motion authorization.** Carry
command production time, selected source, current arm and run for autonomy,
reference/observation identity and a bounded Ackermann motion request.
Zero speed requests stop or hold. Check finite values, freshness of the
command and required original evidence, supported directions and the
effective speed, steering and rate bounds. Authorization can reject a
request tied to old intent or observations without matching messages by
arrival order. A request does not renew mission intent, authorize itself
or attest to measured response. [First practice request binding](#first-practice-bindings)

### IF-ACTUATION

**Motion authorization → one selected backend.** Use the same Ackermann
units/frame as the request, with a new authorization decision stamp. The
final command carries the current backend session, arm and monotonically
increasing decision sequence. Start the backend inhibited, establish its
session with authorization, and reject queued or out-of-order nonzero
commands from obsolete sessions or decisions. The final binding supplies
session and decision fields alongside the Ackermann payload. Configure
motion authorization as the sole command publisher, with no direct route
to the backend from the dashboard, tracker, replay or Nav2 output.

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

**Link handshake (drive firmware).** The firmware sends its `READY,UAMC,2,DRIVE` banner once,
after its startup neutral, and opening the port may not reset it. The host therefore flushes its
input, sends a `Q` query line at once and every 250 ms, and tolerates a bounded number of
unknown or partial lines (ESP32 boot text) until the banner arrives. It fails at once on a
sensors-only banner, the old `LEGACY_PWM` banner, a firmware fault or a line over the length
limit. After the banner the first frame is the calibrated neutral, and a later banner or fault
is session loss: the link fails closed and needs a new process. A query never moves the car; the
firmware answers it with neutral.

**Commissioning exception.** `actuator_sweep` is a supervised commissioning tool that drives
the backend directly: it opens the ESP32 port itself and sends raw steering and throttle frames
with no mission, motion authorization or adapter core in the path. Its own rules stand in for
authorization's checks (throttle within [0, 0.45], steering within [-1, 1], a typed
confirmation, neutral on any input, signal or end of input, aborts on a telemetry stall, the
speed cap and the motion-time cap), and the firmware watchdog is the backstop. It never runs
with mission or authority and is in no launch file. The advisory lock the transport takes on
the serial device (`flock`, held for the life of the link and effective against root, which
bypasses the exclusive-open flag) excludes it while `vehicle_link` or `physical_adapter` hold
the port, and excludes them while it holds it. Its recordings only produce the calibration the
adapter later loads; a run never uses it.

### IF-FEEDBACK

**Backend and motion measurement → authorization, mission, view and recorder.**
Report link readiness, fault and cutoff evidence with time, validity and
reason. Report measured motion independently of command delivery. Declare
the reference point, scale, permitted age, uncertainty and motion criterion.
Report stationary, moving or unknown and distinguish current sample status
from source qualification. For a standstill dwell, a gap or stale
measurement invalidates the dwell. Label simulation-only feedback. A
physical standstill source and genuine health feedback remain to be
qualified. Use measured motion to confirm standstill. Controller readiness,
an accepted goal, requested zero, a wheel setpoint and integrated IMU
acceleration alone provide insufficient evidence.
[Commissioning constraints](concept-of-operations.md#operating-constraints-and-open-decisions)

### IF-STATUS

**Mission, authorization and measurement owners → operator and recording.**
Mission owns task, run identity, the active movement or wait, and outcome.
Authorization owns current session/arm, readiness, permission and blocker.
The motion source owns motion confirmation. Display or record applicable
course and route revision, progress, rule/hold reason, and requested,
authorized and measured motion. Expose the original source ages. Correlate
by run and session and check
each live stream's freshness independently. Missing or conflicting evidence
produces unknown for the affected live state. Record scored events and
interventions with time, run and progress, and preserve confirmed terminal
records with setup, outcome, reason and last progress.

Expose Arm, Start and Stop in the live view, and Reset for fault recovery.
Keep Stop reachable when Start is pending, live status expires or another
client started the run. Show command status, permission withdrawal and
measured standstill separately. A restarted viewer can show a confirmed
historical outcome while live state is unknown. Replay identifies recorded
state and disables live controls.
[v1 dashboard behaviors](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/dashboard/README.md) ·
[Dashboard adaptation](system-architecture.md#reuse-the-dashboard-where-it-saves-operator-work)

### IF-REPLAY

**Live graph → recorder. Bag player → isolated diagnostic consumers.** Save
settings, revision, interventions, clock, TF, original inputs and derived
observations, course/route/rule revisions and selected references where
used, requested/authorized/measured motion, mission and authority status,
and the terminal event. Preserve the last confirmed observations after an
interruption. Label a missing terminal outcome unknown. On orderly exit flush and close the bag.
Jazzy simulation-time recording waits for the first clock message.
[Jazzy rosbag2](https://github.com/ros2/rosbag2/blob/jazzy/README.md)

Replay uses a distinct ROS domain isolated from the live command graph,
one playback clock and zero physical or simulated drive sinks. Inspect
recorded outputs or replay only the selected inputs for recomputation.
Distinguish recomputed outputs from historical ones. Reset consumers on
loop, restart or seek. A bag containing a recorded command, service event
or arm/start state must remain observational. Validate isolation while a
separate live graph is present. [Replay verification](verification-validation.md)

## S7 authority and provenance binding

This binding revises the first practice binding for the S7 migration. The
first practice table below describes the historic binding and remains the
reference for archived recordings. The declarations are available before
runtime migration; their presence alone does not change the live graph.

`RunIdentity` carries session, arm and run IDs. The action goal still carries
session and arm, and its UUID supplies the run ID. Empty arm or run retains
its disarmed or reservation meaning. The seven versioned messages
`AuthorityStatusV2`, `AuthorizedDriveV2`, `DriveIntentV2`,
`DriveRequestV2`, `StoppingAssessmentV2`, `MissionStatusV2` and
`BasicStateV2` use that identity. Their remaining fields retain the historic
roles, including command and header stamps, authority revision, separate
backend session and sequence, and `reference_since`. Stamp-only `SourceRef`
preserves acquisition or production time: the named lane, request, camera
and scan fields identify the known source. These times remain distinct and
their existing freshness and coverage semantics apply.

For Basic bypass, `BasicStateV2` in `WAIT_BYPASS` and the first `BYPASS`
decision identify the lane image and scan used for the checked candidate; the
latter carries the observed-clear departure reason and its reference epoch.
The mission selects a fresh scan paired with its straight assessment and a
fresh, bounded-skew lane image with a valid matching course observation.
Subsequent `BYPASS` decisions identify current course-feature and scan samples,
not another full-path clearance assessment. Coverage remains the departure
assessment. Authority still joins state and intent and requires receipt and
freshness of the referenced observations and an independent stopping assessment.
If the recorder misses the first departure decision, later tracking evidence is
not a substitute for departure proof. No message layout or archive schema changes.

| Endpoint | Request | Owner and decision |
| --- | --- | --- |
| `/authority/arm` | session ID, expected revision | Operator requests a fresh arm against current readiness and standstill. |
| `/authority/reset` | session ID, expected revision | Operator requests fault reset when fault, readiness and standstill conditions permit; reset ends disarmed. |
| `/authority/stop` | session ID | Operator withdraws permission directly for the current session, including pending starts and an unused arm. |
| `/authority/register_run` | run identity | Mission reserves the current unused arm for the proposed run; fresh matching intent activates it. |
| `/authority/cancel_run` | run identity | Mission cancels the matching reservation or active run without affecting a later run. |
| `/authority/complete_run` | run identity, expected revision, reason | Mission requests completion for the matching active run; authority independently requires current continuous finish proof. Qualification or invalidation advances the revision so delayed proof is rejected. |
| `/authority/fault_run` | run identity, reason | Mission requests fault revocation for the matching active run. |

Each response contains `AuthorityReply`: accepted, reason, session ID,
revision and arm ID. Authority serializes decisions and retains direct neutral
on withdrawal; mission owns the terminal result. The typed endpoints replace
the live `/authority/control` binding as consumers migrate. That endpoint is
deprecated, while `ChangeAuthority` and all historic message and action
schemas remain unchanged for archive decoding. Live topic paths, session JSON
and the action binding remain unchanged; versioned message type names require
consumer migration. Historical and new replay each need independent
verification, including isolation and service-event evidence.

## Increment 3 interface set (T3a)

These messages in `uamc_interfaces` declare the Intermediate Heat bindings of
[IF-COURSE](#if-course), [IF-STATE](#if-state) and
[IF-OBSERVATIONS](#if-observations). Increment 3 is partial (stages S and A
done in simulation, 2026-12-11): mission publishes `TaskState` and
`DecisionRecord` (see [Task-neutral authority](#task-neutral-authority-t3b) and
[Decision record](#decision-record-t4)), the course matcher publishes
`RouteProgress`, and the sim-only truth observer is the only publisher of the
observation messages and `LandmarkEvent`. Stage B's detectors and stage C's
signal, roundabout, parking and `intermediate` uses are built in sim (2026-12-13;
the `intermediate` run uses the truth observer). `MissionStatusV2`
stays live until its consumers migrate. All IDs (edges, landmarks, movements, signals, bays,
zones) are the stable strings of the course overlay.

| Message | Binds |
| --- | --- |
| `TaskState` | IF-STATE task and run progress: task, course revision, handler, phase, hold-engine state, `epoch` and `epoch_since`, route edge and `s`, runtime `reverse_allowed` and `finish_status`, named source references, reason. Carries Basic and Qualification state. |
| `RouteProgress` | IF-STATE course matching: edge, `s`, `d`, heading error, localisation status, age and size of the last correction. |
| `LandmarkEvent` | IF-OBSERVATIONS feature association: overlay landmark ID, kind, body-relative and along-route measurement, variance, confidence, source. |
| `SignalObservation`, `SignObservation`, `BayObservation`, `ZoneObservation`, `ObjectObservation` | IF-OBSERVATIONS typed layer. Each carries an acquisition stamp, `ObservationMeta` (source camera, lidar, wifi, truth or fused; input `SourceRef`s; validity) and a list of items. Unknown is explicit in every item. |
| `DecisionRecord` | IF-COURSE rule effect per decision: each handler's proposal, the chosen cap, hold and path owner. |

`Detection2DArray` stays the detector output (T8a, see IF-OBSERVATIONS). These
messages are the team's typed layer above it, so the interface package itself
adds no `vision_msgs` dependency.

Topics (T6b): the observations are published on `/perception/signs`
(`SignObservation`), `/perception/signals` (`SignalObservation`),
`/perception/bays` (`BayObservation`), `/perception/zones` (`ZoneObservation`)
and `/perception/landmarks` (`LandmarkEvent`). The sim-only truth observer
publishes them (`source = truth`, D11). The lane node also publishes
`/perception/landmarks` with `source = camera` (T7), for the stop line and
crosswalk (and the finish, with no landmark ID), when its `publish_landmarks`
parameter is true: the white-marked Basic variant sets it, and a course session
leaves it off so the matcher is fed by one publisher. The real detectors publish
the other topics later, one source at a time, and consumers must not branch on
the source.

Zone semantics (T12): a zone with someone seen in any covered part is Occupied; Clear needs
full coverage; the practice overlay's crosswalk zones cover the crossing kerb to kerb plus a
provisional 0.125 m kerb strip on each side (B9, S-10). Basic and route tasks use
`zone_observation` to read zones; Basic keeps its own stamp. Bay
observations come from the truth observer today (`/perception/bays`, the stand-in for the LiDAR).

One "is the conflict area clear?" message (T8f-c, audit finding 6): `ZoneObservation` on
`/perception/zones`, one `ZoneState` per area the source observed (an area it did not observe is
absent), with the one unknown/clear/occupied definition (`uamc_assessment::Coverage`, which
the `ZoneState`, `TaskState.COVERAGE_*` and `StoppingAssessmentV2` constants pin). Its producers:
the truth observer (course sessions) and the LiDAR region check in `stopping_assessment` (Basic:
the intersection and crosswalk areas, anchored on the camera's stop line and crosswalk marks, under
the zone IDs the Basic scene names in `basic.conflict_zones`; `meta.source = lidar`,
`meta.inputs` = camera image, then scan). Mission's Basic adapter pairs the image with its
course-feature sample. The two never run together (a course scene runs Qualification only, and
the launch refuses Basic on a course scene). `CrossingOccupancy` on
`/perception/crossing_occupancy` is archived: recordings made before T8f-c carry it, and
`score_basic` and replay still read it. The lamp truth the observer reads is `/sim/signal_truth`
(`SignalObservation`, from the light scheduler). Details and defaults:
[uamc_sim README](../../ros2_ws/src/uamc_sim/README.md#truth-observer-sim-only).

Topics (T5): the course matcher publishes `RouteProgress` on `/localization/route_progress` and the
`map` to `odom` transform on `/tf`, from `/odometry/filtered` and `/perception/landmarks`
([uamc_localization README](../../ros2_ws/src/uamc_localization/README.md)). `RouteProgress` gained
`route_s_m` (distance along the whole route, the one arc-length parameterisation) and
`snaps_accepted` / `snaps_rejected`. For scoring only, the sim-only truth observer (or `route_truth` when truth observations
are disabled) projects `/sim/truth` onto the route and publishes `/sim/route_truth`.
It is not a driving reference or a capability provider.

Field-by-field review (2026-12-10). Mismatches left open:
- IF-COURSE asks for each rule's source, revision, scope and activation. The
  set carries the course revision and a feature ID per proposal, not a per-rule
  revision; the overlay checksum stands in until rules change during a run.
- IF-COURSE practice deadline and clock are session settings enforced by authority
  from registration, not a `TaskState` field. Official event timing and intervention
  interpretation remain unconfirmed.
- IF-STATE asks for quality or uncertainty. `RouteProgress` has `s` variance
  and a status, not a full covariance; `d` and heading carry validity only.
- IF-OBSERVATIONS moving traffic asks for the time basis and usable horizon of
  gap evidence, and observed against predicted intervals. `ObjectInstance`
  carries observed pose and velocity with a validity flag only; prediction is
  deferred to Increment 5.
- `TaskState.epoch` is a counter. Basic's `reference_since` stamp is kept as
  `epoch_since`, so freshness rules that compare request stamps to it carry over.

### Task-neutral authority (T3b)

`/mission/task_state` (`TaskState`) replaces `/mission/basic_state`
(`BasicStateV2`). Mission publishes it for Basic (every tick, idle states
included) and for Qualification. `BasicStateV2` stays only to decode archived
recordings (`uamc_bringup` `archive.py`, `score_basic`). Mapping for Basic:
`phase_id` is the old phase number, `epoch_since` the old `reference_since`,
`epoch` counts its changes, `sources` carries `camera` and `scan`, `evidence_coverage`
the bypass coverage, `state` is `STATE_FAULT` in the old FAULT phase, and
`finish_status` is not `NOT_REACHED` while the stop-at-finish phase holds.

Motion authority reads a per-task definition (`uamc_task`) instead of a Basic
flag:

- **Required inputs.** The definition lists the inputs a run needs (scan; for
  Basic also course features and a joined `TaskState`) and the `TaskState`
  sources that must be named, fresh and in authority's own history.
- **Epoch order.** An accepted state keeps its handler, phase and hold within
  an epoch (the epoch changes with the handler, T12), progress only rises within an epoch, and an epoch never goes down.
  A later epoch may revisit any phase and must begin after the previous state.
- **Reference source.** A run needs at least one declared reference source
  current. A `DriveRequestV2` names its source in `source` and binds it with
  the stamp in `lane_source` (the field name predates other sources). The
  stopping assessment answers every request whose source the task declares.
  `lane_tracker` and, for the sim-only route tasks, `course_reference` exist today.
- **Finish rule.** Data in the definition: an obstacle band (Qualification) or
  a marker band (Basic), with the band values still session parameters.
- **Reverse.** A negative request is refused unless the definition and the live
  `TaskState.reverse_allowed` both allow it. Only the sim-only `parking` and
  `intermediate` tasks do, with a rear stopping arc (T11).

### Decision record (T4)

`/mission/decision_record` (`DecisionRecord`) is published once per mission tick
while a run is active, for Qualification and Basic, and is recorded and replayed.
It lists every live rule handler's `HandlerProposal` and the arbiter's choice:
the lowest speed cap and its owner, the strongest hold and its owner, the one
path owner (`lane` when no maneuver owns the path), the reference source, and the
reason. `hold` is the commanded hold (the same value as `TaskState.hold`); when
the hold engine's measured-standstill dwell holds the car without any handler
asking, `hold_owner` is the handler whose proposal narrates the tick. `epoch`
equals the `TaskState` epoch of the same tick. The record is evidence, not a
command: motion authority neither reads nor trusts it. `TaskState.handler` is the
handler that owns the current phase, so an epoch never changes handler.
`reference_source` is the source that steered this tick. On a route task with lane
spans (B8) the record's `reason` is the task-state reason followed by the source
reason in parentheses, for example "Following the route (Lane observation stale:
steering by the course reference)"; `TaskState.reason` is unchanged.

Joining an intent to a task state (T12): authority keeps the last intent that matched the state
and uses the lower speed cap of it and the newest intent; a newer hold applies at once. This is
expected to remove a one-tick neutral when an intent arrives before its state (not measured).

## First practice bindings

The first scene exercises source-stamped local lane following, tracking,
independent authorization and a measured obstacle finish. The launch
defines remappable names, project action and message types, response
limits and effective QoS before the team publishes the run command.
Start with sensor-data QoS for streaming sensors, volatile latest-value
delivery for motion commands and static TF durability compatible with
late joining and playback. Verify discovery, startup, recorder/viewer
compatibility, reconnect, delayed delivery and expiry. Transport
durability and reliability leave source age and authority checks in force.
[Harmonic ROS bridges](https://gazebosim.org/docs/harmonic/ros2_integration/) ·
[First integration design](system-architecture.md#first-increment)

| Interface | Proposed binding and scenario behavior |
| --- | --- |
| IF-SENSORS | Use `sensor_msgs/msg/Image`, `sensor_msgs/msg/CameraInfo` and `sensor_msgs/msg/LaserScan`. Camera optical x points right, y down and z forward. The scan carries first-ray time, angles in radians and ranges in metres. Optional verified `sensor_msgs/msg/Imu` reports rad/s, m/s² and covariance/availability. |
| IF-STATE, IF-LANE, IF-REFERENCE | Use static TF from the vehicle description. If qualified state is available, one provider owns `odom` → `base_link` and may publish `nav_msgs/msg/Odometry` with pose in `odom` and twist in `base_link`. Practice mission selects the observed body-relative lane directly. Use `nav_msgs/msg/Path` for lane geometry and a small aggregate for source and validity data across a ROS process boundary. |
| IF-OBSTACLE, IF-FEEDBACK | Use one scan-based assessment bound to observed coverage and candidate geometry. The practice task must observe an in-path target during a moving approach and finish in range with fresh target evidence and measured standstill. An adjacent object or a stop at startup cannot complete it. Use labeled simulated rear-axle speed magnitude under the declared threshold for the continuous standstill dwell, or a qualified equivalent. |
| IF-RUN, IF-AUTH, IF-STATUS | Use a project action whose goal UUID identifies the run, request/reply services for Arm, Stop and Reset, and recordable mission and authority status. The action result serves its client. Confirm the recorder clock and required subscriptions before Arm and surface the recording location. |
| IF-REQUEST, IF-ACTUATION | Use `ackermann_msgs/msg/AckermannDriveStamped` as the request and authorized-motion payload, with each stamp set by its respective owner. Speed is m/s at the rear axle, steering is the virtual front-wheel angle in radians positive left, and the frame is `base_link`. A wrapper carries reference and run/arm identity on the request and backend session, arm and decision sequence on the authorized output. The practice task drives forward. Stock zero steering-angle velocity, acceleration and jerk fields request the fastest response for the respective quantity. The effective profile limits still apply. |

[Ackermann payload semantics](https://raw.githubusercontent.com/ros-drivers/ackermann_msgs/ros2/msg/AckermannDrive.msg) ·
[Qualification requirements](system-requirements.md#qualification-practice-lane-and-obstruction)

On 2026-12-10 `A6-sim` bound Nav2 in simulation without
`controller_server` or `FollowPath` (`6b2ddb2`): `uamc_tracking_nav2` hosts any
`nav2_core::Controller` plugin in the mission process, behind the tracker seam,
with its own lifecycle node and an empty in-process costmap per instance
(`/tracker/lane`, `/tracker/bypass`). The reference is a stamped list of 2D
poses in `odom`, forward only (a reverse reference is refused), with a new path
id on every call (the reference identity the result is tied to); the host
reads curvature `omega / v` from the plugin's twist. The conversion below lives in one function,
`steering_from_twist`, which clamps to the steering limit and reports
saturation; a speed that is not positive and finite is an error, not a steering
angle. This describes the simulation binding, not the car.

Since B7 (2026-12-13) a route task's lane host mirrors
`/local_costmap/costmap` (one `StaticLayer`, `costmap_mirror_topic`) and
RPP checks collisions against it; every other host keeps the empty
costmap.

If using Nav2, `nav2_msgs/action/FollowPath` and its configurable velocity
output are internal tracker bindings. Check the installed wire type. Convert
a valid supported forward twist with `delta = atan(L * omega / v)`, where
`L` is wheelbase in metres. Define a measured near-zero range, reject
in-place or infeasible turning, and invalidate outputs from a superseded
path or cancelled goal. The tracker must prove which active reference produced
a velocity before publishing its request. [Jazzy Controller Server](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_controller/src/controller_server.cpp)

### IF-SIM

**Default scenario → bringup. Sensor bridge → ROS. Selected adapter → Gazebo.
Independent world state → scorer.** One launch starts the configured world,
pose, robot, practice task, view and recorder. Record the selected values.
Use one `/clock` source. Use explicit Gazebo-to-ROS sensor bridges. On the
combined Ackermann backend use one ROS-to-Gazebo
`geometry_msgs/msg/Twist` → `gz.msgs.Twist` bridge. Set `linear.x = v`
and `angular.z = v * tan(delta) / L`. This wire cannot express independent
stationary steering. Qualify another binding for a maneuver that needs it.
The stock steering system stores its last target. The adapter expires
authorized commands on a steady deadline. Bringup ends the simulation on
adapter or command bridge exit. Record a session interruption after teardown.
Report standstill only when measured. Reset invalidates old sessions and data.
[Harmonic steering system](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/ackermann_steering/AckermannSteering.cc) ·
[v1 bridge example](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/ros2_ws/src/sim/config/bridge.yaml)

## Later interfaces and their gates

Bind the logical contracts as the selected task, available data and measured
vehicle envelope establish the fields, wire types, timing and consumers.
Use the same run, request and authorization paths through each increment.
[Event mapping](README.md#event-mapping) ·
[Scenario checks](verification-validation.md#scenario-validation-and-increment-gates)

| Increment | Contracts to exercise | Binding decision and evidence |
| --- | --- | --- |
| Basic Heat | [Course rules](#if-course), [traffic observations](#if-observations), [maneuver reference](#if-reference), [run intent](#if-run) and [stopping assessment](#if-obstacle) | Associate a stop line or crossing with the observed approach and applicable rule. Carry coverage and uncertainty. Qualify a local bypass and return against measured direction, steering and stopping limits. Demonstrate an explicit hold on the same run, and verify that loss of required evidence invokes the fault path. |
| Intermediate Heat | [Course and route](#if-course), [vehicle state](#if-state), [observations](#if-observations) and [reference](#if-reference) | Confirm legal movements and route and bay assignments. Bind position, frame, feature identity and precision for the signal, roundabout and bay. Check conflicting or unavailable guidance, and qualify coverage and motion limits for any new maneuver. |
| Semifinal | [Run continuity](#if-run), [speed-zone and deadline context](#if-course), [status](#if-status) and [recording](#if-replay) | Preserve run and progress across maneuver changes. Correlate scored outcomes and interventions with the relevant course and time. Confirm applicable speed-zone limits and the event's deadline source and withdrawal behavior wherever a limit applies. |
| Grand Finale | [Moving-object and gap evidence](#if-observations), [rules and allowed alternatives](#if-course), [reference](#if-reference) and [request](#if-request) | Choose geometry and time representation for following, passing and returning, backed by observed coverage and clearances. Verify a rule revision invalidates an affected selection and request before movement relies on it. Apply the actual rule and procedures once known. |
