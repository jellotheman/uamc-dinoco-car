# Increment 3 codebase survey

Surveyed on 2026-12-10 at `increment-3` 96c4f69. This page is a factual map of
the code as it stood at that commit, written so a planner can decide where
Increment 3 (Intermediate Heat: GraphML route following, a traffic-light
intersection, a roundabout, parking and sign detection) plugs in, and so
Increments 4 (one continuous combined circuit) and 5 (moving traffic,
overtaking, a surprise rule) do not become a list of missing pieces. Every
claim cites a file and line at that commit. It was read from the source; the
READMEs and design documents were used for orientation and are cited only
where the page compares them with the code. Nothing was built or run, so
behaviour claims mean "the code says", not "a run showed".

Paths are relative to `ros2_ws/src/` unless they start with `docs/` or
`scripts/`. "Mission" is `practice_mission`; "authority" is `motion_authority`.
Jargon: a *tracker* turns a path into a steering angle; a *seam* is a place
where one implementation can be swapped for another or a new capability can be
attached; a *hold* is a zero-speed request that keeps the run alive; *odom* is
the vehicle's dead-reckoned frame (it starts at zero and drifts), and a *map*
or *world* frame would be a fixed frame tied to the course.

## Findings that matter most for planning

1. Mission is two hard-coded branches, not a state machine framework. The
   run object is either `QualificationPolicy` or `BasicCourse`
   (`uamc_mission/src/practice_mission.cpp:375-379`), chosen by comparing the
   `task` string to `"basic_heat"` (`practice_mission.cpp:123,136,159`). Any
   other task throws at construction (`practice_mission.cpp:159-160`).
2. The reusable part is small and good: `TaskPolicy` (hold, standstill dwell,
   release, fault latch; `uamc_mission/include/uamc_mission/task_policy.hpp:64-99`),
   the `ReferenceAdapter` and tracker seam, `TerminalDriver`, and the
   `BypassReference`. The heat logic itself (`BasicPolicy`, 11 phases in one
   `switch`) is a linear script with no loops (`uamc_mission/src/basic_policy.cpp:122-317`).
3. Authority refuses any `BasicState` whose phase number goes down
   (`uamc_authority/src/motion_authority_checks.cpp:119-121`) or exceeds
   `FAULT` (`:109`). A roundabout re-yield, a retry, or a route loop cannot be
   expressed in that message as it stands. The same message carries Basic's
   phase list as constants (`uamc_interfaces/msg/BasicStateV2.msg:3-13`).
4. Authority has a boolean `basic_` and one Basic finish rule plus one
   Qualification finish rule (`uamc_authority/src/motion_authority.cpp:56-57`,
   `motion_authority_finish.cpp:99-108`). Parking, a route end or a zone has no
   finish proof today.
5. Authority and stopping assessment require a current, valid paired-lane
   observation for every drive (`motion_authority_checks.cpp:251-253`;
   requests carry a `lane_source` stamp that must be fresh,
   `motion_authority_checks.cpp:346-351`). A roundabout, a junction turn or a
   parking bay has no paired lane paint to satisfy that.
6. The only request source the stopping assessment accepts is the literal
   `"lane_tracker"` (`uamc_perception/src/stopping_assessment.cpp:110`; set at
   `uamc_mission/src/practice_mission.cpp:611`). A second kind of reference
   would be silently ignored unless this check changes.
7. There is no `map` or world frame in the live graph. The tracker seam knows
   only `Body` and `Odom` (`uamc_tracking/include/uamc_tracking/tracker.hpp:15`).
   `odom` is dead-reckoned on the car and rebased to zero in the sim. Nothing
   implements IF-COURSE (route, GraphML, rules); it exists only as prose
   (`docs/design/interface-control.md:38-59`).
8. Reverse is not representable end to end. The seam has `Direction::Reverse`
   but trackers refuse it (`tracker.hpp:17`; `uamc_tracking/README.md`), and
   authority only accepts a non-negative speed from motion feedback
   (`motion_authority_checks.cpp:238`).
9. Perception is "latest frame only": a paired-white-stripe lane fit, plus
   (Basic only, same node) blue/green/magenta rehearsal-paint edge fits. There
   is no object, sign, light or tracking-over-time code anywhere.
10. The simulator can only draw straight or arc chains of paired white stripes,
    coloured rectangles and static boxes (`uamc_sim/uamc_sim/scene.py:39-109`).
    No junctions, lights, signs, moving actors or parking bay exist.

## 1. Runtime graph

### 1.1 Launch files

| Launch file | What it assembles |
| --- | --- |
| `uamc_bringup/launch/practice.launch.py` | The whole practice session. Argument `environment` is `simulation` (default) or `physical` (`:424-426`); `task` is `obstacle_stop`, `qualification` or `basic_heat` (`:431-433`). It validates the inputs, writes `session.json`, then starts children (`:211-418`). |
| `uamc_sim/launch/practice_sim.launch.py` | Simulator half only: Gazebo server, spawn, `robot_state_publisher`, two `ros_gz_bridge` instances (`:38-135`). Included by the practice launch with a settings path (`practice.launch.py:331-336`). |
| `uamc_bringup/launch/replay.launch.py` | Read-only playback: bag player, `practice_view`, and optionally a recompute copy of `lane_perception` (`replay.launch.py:108-156`). No mission, authority or adapter. |
| `uamc_bringup/launch/physical_sensors.launch.py` | Sensor bring-up for the car without the driving graph (138 lines; not read in detail). |

The task string is checked in several places, so a new heat is a change in each:
launch `choices` (`practice.launch.py:431-433`), `load()` which only accepts
`obstacle_stop` and `basic_heat` (`uamc_bringup/uamc_bringup/effective_session.py:399-401`),
the `basic = task == 'basic_heat'` switch that picks the scene file and record
topics (`practice.launch.py:250-251,271`), mission (`practice_mission.cpp:74,123,136,159`),
authority (`uamc_authority/src/motion_authority.cpp:56-57,78`) and the operator
view title (`uamc_operator/src/practice_view.cpp:174-176,194`).

### 1.2 Processes in simulation (`practice.launch.py:331-401`)

Each team node is its own OS process, started through an "owner" wrapper that
ties its life to the launch (`practice.launch.py:230-232`).

| Process (executable) | Hosts | Source |
| --- | --- | --- |
| `gz sim -r -s` (server only) | Gazebo world, camera/LiDAR/IMU sensors, Ackermann drive plugin | `practice_sim.launch.py:88-92` |
| `practice_sensor_bridge`, `practice_command_bridge` (`ros_gz_bridge`) | GZ to ROS sensors, ROS to GZ `/sim/cmd_vel` | `practice_sim.launch.py:109-120`, `uamc_sim/config/sensors.yaml`, `config/command.yaml` |
| `practice_robot_state_publisher` | Static TF from the Xacro (base_link, camera, laser, imu frames) | `practice_sim.launch.py:99-102` |
| `sim_adapter` | `/drive/authorized` to `/sim/cmd_vel`; publishes `/sim/backend`, `/feedback/motion` | `uamc_bringup/src/sim_adapter.cpp:40-47` |
| `sim_odom_relay` | `/sim/odometry` to `/odometry/filtered` and `odom -> base_link` TF | `uamc_bringup/src/sim_odom_relay/sim_odom_relay_node.hpp:23-26` |
| `local_costmap` (`nav2_costmap_2d`) | Rolling costmap on `/scan`, started only if the LiDAR is on; nothing in the motion path reads it | `practice.launch.py:383-394` |
| `session_monitor` | Publishes `/session/setup`, `/session/recorder`; checks the bag has the required topics | `uamc_bringup/src/session_monitor.cpp:38-39`, `practice.launch.py:343-357` |
| `ros2 bag record` | Recorder over `RECORD_TOPICS` and `RECORD_SERVICES` | `practice.launch.py:36-54,358-368` |
| `lane_perception` | Lane fit, and (Basic) course-mark fits | `uamc_perception/src/lane_perception.cpp` |
| `stopping_assessment` | Scan-based stopping coverage, and (Basic) crossing occupancy | `uamc_perception/src/stopping_assessment.cpp` |
| `motion_authority` | Arm/Stop/Reset, run registration, final motion output | `uamc_authority/src/motion_authority.cpp` |
| `practice_mission` | The run action, the policies, both trackers (and, for `rpp`, the Nav2 host nodes and costmaps inside this process), a TF listener | `uamc_mission/src/practice_mission.cpp` |
| `practice_view` (Qt operator view; omitted with `headless:=true`) | Display, and the Arm/Reset/Stop clients and the run action client | `practice.launch.py:396-401`, `uamc_operator/src/practice_view.cpp:153-156` |

The four team "drive" nodes are created by one loop over
`(package, executable)` pairs (`practice.launch.py:369-382`); mission also
receives the tracker parameters (`:373`). All nodes share one ROS domain with
localhost-only discovery (`:403-406`).

Mission contains two separate TF buffers: its own (`practice_mission.cpp:131-132`,
only created for an odom-frame tracker) and `BasicCourse`'s
(`uamc_mission/src/basic_course.hpp:119-120`, used for the bypass scan
transform at `basic_course.cpp:429-431`).

### 1.3 Processes on the car (`environment:=physical`)

Built by `physical_practice.build_nodes` (`uamc_bringup/uamc_bringup/physical_practice.py:364-448`),
in the order listed at `:67-70`: `session_monitor`, `vehicle_link`,
`robot_state_publisher` (static TF), `ekf_node` (`robot_localization`),
`scan_watchdog`, `rplidar_node`, `nav2_costmap_2d`, `usb_cam_node_exe`,
`lane_perception`, `stopping_assessment`, `motion_authority`,
`practice_mission`, `practice_view`. `vehicle_link` replaces `sim_adapter`
(it reads `/drive/authorized` and publishes `/feedback/motion` and the backend
status, `uamc_bringup/src/vehicle_link/vehicle_link_node.cpp:153,170-173`); the
authority's `/sim/backend` input is remapped to `/physical/backend`
(`physical_practice.py:431-434`). Physical mode runs only the Qualification task:
`task:=basic_heat` is refused because the real track marks stop lines and
crosswalks in white and perception does not read them
(`physical_practice.py:103-115`). Physical mode does not record
`/mission/basic_state` or the course topics (`physical_practice.py:58-65`).
Mission is given `required_diagnostics` naming the two `vehicle_link` streams
(`physical_practice.py:46-47,438-441`).

### 1.4 Topics, services and actions between the team nodes

Message types are in `uamc_interfaces` unless noted. "V2" types are the live
ones; the unversioned types remain for archived bags (`uamc_interfaces/README.md`).

| Topic / endpoint | Type | Producer to consumers | Source |
| --- | --- | --- | --- |
| `/camera/image_raw`, `/camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | sim bridge or `usb_cam` to `lane_perception` | `lane_perception.cpp:55-61` |
| `/scan` | `sensor_msgs/LaserScan` | sim bridge or `rplidar_node` to `stopping_assessment`, `motion_authority`, `BasicCourse`, costmap, view | `stopping_assessment.cpp:94`, `motion_authority.cpp:92`, `basic_course.cpp:178` |
| `/perception/lane` | `LaneObservation` (`nav_msgs/Path` + valid + reason) | `lane_perception` to mission, authority, view | `lane_perception.cpp:54`, `practice_mission.cpp:189`, `motion_authority.cpp:84` |
| `/perception/course_features` | `CourseFeatures` | `lane_perception` (only if `observe_course_marks`) to `stopping_assessment`, `BasicCourse`, authority | `lane_perception.cpp:51-53`, `basic_course.cpp:164`, `motion_authority.cpp:69` |
| `/perception/crossing_occupancy` | `CrossingOccupancy` | `stopping_assessment` (Basic only) to `BasicCourse` | `stopping_assessment.cpp:85`, `basic_course.cpp:174` |
| `/perception/stopping` | `StoppingAssessmentV2` | `stopping_assessment` to mission, authority, view | `stopping_assessment.cpp:93`, `practice_mission.cpp:195`, `motion_authority.cpp:110` |
| `/mission/intent` | `DriveIntentV2` (hold, speed cap) | mission to authority | `practice_mission.cpp:163,592-602` |
| `/drive/request` | `DriveRequestV2` (Ackermann command, source, lane stamp) | mission to authority, `stopping_assessment`, view | `practice_mission.cpp:164,604-617`, `stopping_assessment.cpp:106` |
| `/mission/status` (10), `/mission/result` (transient local) | `MissionStatusV2` | mission to view, recorder | `practice_mission.cpp:165-166` |
| `/mission/basic_state` | `BasicStateV2` | `BasicCourse` to authority only | `basic_course.cpp:163`, `motion_authority.cpp:67` |
| `/authority/status` | `AuthorityStatusV2` | authority to mission, view | `motion_authority.cpp:83`, `practice_mission.cpp:208` |
| `/drive/authorized` | `AuthorizedDriveV2` | authority to `sim_adapter` / `vehicle_link` | `motion_authority.cpp:82`, `sim_adapter.cpp:43` |
| `/feedback/motion` | `MotionFeedback` | adapter to mission, authority, view | `sim_adapter.cpp:42`, `practice_mission.cpp:206` |
| `/sim/backend` (`/physical/backend` on the car) | `BackendStatus` | adapter to authority | `sim_adapter.cpp:41`, `motion_authority.cpp:100` |
| `/session/recorder`, `/session/setup` | `RecorderStatus`, `SessionSetup` | `session_monitor` to authority, view | `session_monitor.cpp:38-39`, `motion_authority.cpp:104` |
| `/odometry/filtered` and TF `odom -> base_link` | `nav_msgs/Odometry` | `sim_odom_relay` or `ekf_node` to mission (odom-frame tracker only), costmap | `practice_mission.cpp:170`, `sim_odom_relay_node.hpp:23-26` |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | car only, to mission, only if `required_diagnostics` is set | `practice_mission.cpp:175-188` |
| `/authority/arm`, `/reset`, `/stop` | `ArmAuthority`, `ResetAuthority`, `StopAuthority` | view to authority | `motion_authority.cpp:112-126` |
| `/authority/register_run`, `/cancel_run`, `/complete_run`, `/fault_run` | `RegisterRun`, `CancelRun`, `CompleteRun`, `FaultRun` | mission (client) to authority | `practice_mission.cpp:220-223`, `motion_authority.cpp:127-` |
| `/mission/drive_practice` | action `DrivePractice` | view (client) to mission (server) | `practice_mission.cpp:224-239`, `practice_view.cpp:156` |
| `/sim/truth`, `/sim/odometry` | `PoseStamped`, `Odometry` | Gazebo, for scoring/view and the relay only | `uamc_sim/config/sensors.yaml:36-45` |

Rates and source times: camera 20 Hz in the sim (`uamc_sim/urdf/vehicle.urdf.xacro:202`),
LiDAR 10 Hz with 960 samples (`:223`, `uamc_sim/config/profile.yaml:22`), IMU
50 Hz (`:246`), mission and authority tick at 30 ms and a timer
(`practice_mission.cpp:240`); the mission README says images arrive at 10 Hz
(`uamc_mission/README.md`), which does not match the 20 Hz Xacro setting. The
car's camera was measured at 13.8 Hz on 2026-12-10
(`docs/wiki/2026-12-10-a6-phys-decisions.md`, sensor probe table).

## 2. Mission

### 2.1 Structure of `practice_mission`

One class `PracticeMission : rclcpp::Node` in a single 795-line file
(`practice_mission.cpp:68-789`). It owns:

- The run lifecycle: an action server on `/mission/drive_practice`
  (`:224-239`), start admission that first reserves the arm with authority
  (`admit`, `:350-383`; `reserve_start`, `:244-262`), and the terminal path
  `Cancel`/`Complete`/`Fault` via a one-slot pending request
  (`:264-348`) and `TerminalDriver` (state enum `Ready, Pending, Accepted,
  Committed`, `uamc_mission/include/uamc_mission/terminal_driver.hpp:25`). The result is published only when authority's status confirms the
  revocation (`tick`, `:425-429`; `finish_authoritative`, `:706-734`). This
  part is task-independent and is a clean seam.
- Perception intake: latest lane, assessment, motion and authority samples
  held in `Sample<T>` (value, original stamp, steady-clock receipt time;
  `uamc_perception/include/uamc_perception/sample.hpp:31-53`). A sample is
  "current" only if both its ROS-stamp age and its steady receipt age are
  within the timeout (`:44-48`).
- Run state in a `MissionStatusV2` (`state_`): `phase` and `reason` are
  free-form strings, `progress_m` is integrated measured speed
  (`practice_mission.cpp:385-412`), `outcome` is the action result code.
- The tracker plumbing (section 5).

### 2.2 How Qualification and Basic are represented

There is no `std::variant` of tasks and no shared task interface. Mission holds
an `std::optional<QualificationPolicy>` and a `std::unique_ptr<BasicCourse>`
(`practice_mission.cpp:769-770`) and every call site branches on which one
exists: `admit` (`:375-379`), `record_task_motion` (`:414-421`), `tick`
(`:434`), `drive` (`:478-516` for Basic, `:517-542` for Qualification),
`fresh_motion` (`:545-555`), `finish_authoritative` (`:729-732`).

Three layers exist:

1. **`TaskPolicy`** (`task_policy.cpp`, 74 lines): the generic hold engine. State
   enum `TaskState {Travel, Hold, Finish, Fault}` and
   `HoldDirective {ReleaseWhenStopped, Wait, FinishWhenStopped,
   FaultWhenStopped, ObstacleLost, RequiredEvidenceLost}`
   (`task_policy.hpp:26-46`). `step` (`task_policy.cpp:29-60`) implements: a
   release request keeps travelling if there is no hold, or releases only after
   a measured standstill dwell (`:33-39`); otherwise it begins/keeps a hold and
   latches a fault (`:41-54`). `observe_motion` tracks the continuous standstill
   interval (`:10-19`). `step_continuing` (`:62-73`) is a ready-made "wait while
   evidence is uncertain, continue when clear and the rule permits" step with
   `ContinuingEvidence {condition, rule_permits_motion,
   required_observations_current}` (`task_policy.hpp:55-62`). It is only called
   from unit tests (`uamc_mission/test/test_task_policy.cpp`); no runtime code
   uses it.
2. **`QualificationPolicy`** (`qualification_policy.cpp`, 51 lines): one
   `TaskPolicy` plus a "saw a moving approach" flag; approaches an obstacle,
   holds in a stop band, finishes (`:92-124`). It has no phase enum.
3. **`BasicPolicy`** (`basic_policy.cpp`, 320 lines): an `enum class BasicPhase`
   with 11 values (`ApproachStop, StopIntersection, ApproachCrosswalk,
   YieldCrosswalk, ApproachObstruction, WaitBypass, Bypass,
   VerifyLaneReturn, ApproachFinish, StopAtFinish, Fault`;
   `basic_policy.hpp:8-21`), and one `switch` (`basic_policy.cpp:122-317`)
   in which each case either drives, waits, or `enter()`s the next phase and
   falls through (`[[fallthrough]]` at `:134,176,219,295`). The phase list is a
   fixed script: stop line, crosswalk, obstacle, bypass, return, finish. Faults
   are strings from `fault()` (`:44-56`), which also latches the policy
   (`:81-83`).

`BasicCourse` (`basic_course.cpp`, 597 lines) is the ROS-facing adapter around
`BasicPolicy`. It subscribes to course features, occupancy and `/scan`
(`:164-185`), assembles one `BasicEvidence` struct per tick (`step`, `:470-542`),
publishes `/mission/basic_state` (`publish_state`, `:544-596`), and holds the
bypass candidate logic (`assess_departure`, `:329-468`). Its evidence struct
(`basic_policy.hpp:44-66`) contains named fields for each Basic event
(`stop_line_m`, `crosswalk_m`, `finish_marker_m`, `intersection`, `crosswalk`,
`bypass`, ...), so a new event means new fields and a new phase.

Waits, holds and run end:

- A *hold* is `TaskState::Hold` or `Fault`: `publish_command` sets
  `DriveIntentV2.hold = (state != Travel)` and speed 0
  (`practice_mission.cpp:557-561`). A *wait* in Basic is a `HoldDirective::Wait`
  with a reason string, for example "Waiting for fresh intersection clearance"
  (`basic_policy.cpp:103-107,151`). Waits do not end the run.
- Faults end the run: the policy returns `decision.task.fault` and mission calls
  `request_terminal(Fault, reason)` (`practice_mission.cpp:512-514`; Qualification
  `:575-589`). Basic also publishes phase `FAULT`, which makes authority revoke
  directly (`motion_authority_checks.cpp:406-412`).
- Completion: `TaskState::Finish` triggers `request_terminal(Complete)`
  (`practice_mission.cpp:510-511`, Qualification `:572-575`). Authority only
  accepts it after its own dwell proof (section 3).
- Cancel: from the action (`:229-235`) or a direct Stop (authority revokes;
  mission reports `ABORTED` with a `CANCELLED` result code,
  `uamc_mission/README.md`).

### 2.3 Where task and course definitions come from

For Basic, the course is one JSON manifest, `uamc_sim/config/basic_practice.json`
(67 lines): spawn, one straight segment (`:7-14`), a `basic` block with event
positions (`:15-53`) and obstacle placements (`:54-66`). The same file is
- validated and range-checked by `_select_basic_scene` (`effective_session.py:201-277`);
  it insists on exactly one straight +x segment through the spawn
  (`:238-244`);
- flattened into ROS parameters `basic_<key>` plus `course_*` by `_basic_parameters`
  (`effective_session.py:322-330`) and added to every driving node's parameters
  (`practice.launch.py:285-299`);
- rendered into Gazebo by `write_world` (`uamc_sim/uamc_sim/scene.py:80-109`);
- re-read by the scorer and the operator view (`score_basic`,
  `uamc_operator/src/course_view.cpp:60`).

Mission does not read the JSON. `BasicCourse` re-declares each number as a ROS
parameter with a built-in default (`basic_course.cpp:110-142`), and authority
declares its own copy of the finish band (`motion_authority.cpp:59-60`). The
shared source of truth is the launch snapshot, not a typed course message.
Qualification's `practice.json` has the same shape without the `basic` block
(`effective_session.py:148-182`). There is no YAML course file, no route file
and no graph; `grep` for `graphml`, `route`, `roundabout`, `traffic light`,
`parking` and `sign` over source, messages, JSON and YAML found no
implementation hits (only physical sign conventions and unrelated words).

Heat-specific versus generic:

| Generic today | Heat-specific today |
| --- | --- |
| Run lifecycle, action, `TerminalDriver`, authority service calls (`practice_mission.cpp:244-348,706-734`) | The `task` string compare, in mission, authority, launch and view |
| `TaskPolicy` hold/dwell/fault engine | `BasicPhase`, `BasicEvidence`, `BasicCourse`, `BasicState*`, `basic_*` parameters |
| Reference adapter and tracker seam | `CourseFeatures` (fixed stop/crosswalk/finish fields), `CrossingOccupancy` (fixed intersection/crosswalk fields) |
| `BypassReference`/`BypassGeometry` (`bypass.hpp`; "departs left, passes the obstacle, returns to the same straight lane", `:35-36`) | Authority `basic_` join and finish-marker rule |
| `Sample<T>`/freshness helpers | `score_basic` phase order (`score_basic:342-363`) |

### 2.4 How mission picks the reference for the tracker

There is no reference selector. The reference is always the latest lane
observation's `nav_msgs/Path`, except while Basic is in its `Bypass` phase
(and while `WaitBypass` prepares its departure steering):

- Lane: `drive()` takes the current valid lane whose path frame is `base_link`
  and calls `track_lane` (`practice_mission.cpp:454-476,623-631`), which turns
  the path poses into 2D points and calls `track_reference(*tracker_, *adapter_,
  ...)` (`:635-668`). The resulting steering is `desired`.
- Bypass: `BasicCourse::step` computes `evidence.bypass_steering_rad` from a
  `BypassReference` re-anchored to a fresh straight-lane fit
  (`basic_course.cpp:516-531`), by calling the bypass tracker lambda built in
  the mission constructor (`practice_mission.cpp:147-158`); the final steering
  is chosen by phase (`basic_course.cpp:539-541`).
- Speed and holds come from the policy, never the tracker
  (`publish_command`, `practice_mission.cpp:557-561`); the request's source field
  is the constant `"lane_tracker"` (`:611`) and its `lane_source.stamp` is the
  lane's stamp (`:615`).

`ReferenceAdapter` (`uamc_mission/src/reference_adapter.cpp`, 75 lines;
declared `reference_adapter.hpp:45-60`) converts body-frame points to the
frame the tracker asks for: `Body` leaves them alone, `Odom` transforms them
through `odom -> base_link` at the image stamp, prepends the axle origin, fills
tangents, and gives each call a new path id.

## 3. Motion authority

What it checks (`motion_authority_checks.cpp`), in order of `blocker()`
(`:243-289`) and `authorize_run()` (`:396-481`):

- Clock advancing and not rolled back (`:245-249`); current valid lane
  (`:251-253`); current scan (`:254-256`); in Basic only, a current valid
  `CourseFeatures` in `base_link` (`:257-261`); (when starting) a known scan
  assessment (`:262-266`); backend session unchanged and ready (`:267-281`);
  valid, current, non-negative motion feedback (`:231-241,282-284`); recorder
  ready (`:285-287`).
- Run intent current (`:402-405`); a request matched to a scan assessment with
  the same lane stamp and steering (`:419-443`, `matches_assessment`
  `:382-386`); stopping coverage reaches the stopping distance
  (`covers_stopping_distance` `:388-394`, `stopping_distance` `:226-229`);
  veto propulsion if an obstacle is within the stopping envelope (`:468-473`);
  speed bounded by the intent cap, the request, a braking curve and
  acceleration limits (`:475-480`).
- A phase machine, `std::variant<Disarmed, Faulted, Armed, Reserved, Active>`
  (`motion_authority_node.hpp:122`), with a monotonically increasing revision
  (`:218`) that `CompleteRun` must echo (`motion_authority_finish.cpp:169-170`).

What it takes from mission: `/mission/intent` (hold, speed cap), `/drive/request`
(speed, steering, lane stamp), and, in Basic only, `/mission/basic_state`
(`motion_authority.cpp:58-77`). The join for Basic (`motion_authority_checks.cpp:92-171`):

- Accepts a state only if its stamp advances, its frame is `base_link`,
  `phase <= FAULT`, progress is finite and non-negative, and
  `reference_since` is valid (`:105-114`); within an epoch the phase and hold
  flag may not change, `phase` and `progress_m` may not decrease (`:115-123`);
  a new epoch (a change of `reference_since`) resets the finish dwell
  (`:124-129`).
- `basic_intent_joined` requires the state, intent and their camera/scan source
  stamps to match in time and be in history (`:142-150`); mismatch for longer
  than the command timeout faults the run (`:152-164`).
- Requests must fall inside the epoch (`request_in_basic_epoch`, `:166-171`).
- `phase == FAULT` revokes immediately (`:406-412`).

Finish proof (`motion_authority_finish.cpp`): Basic requires phase
`STOP_AT_FINISH` with a hold and a finish marker whose distance is in
`[basic_finish_marker_distance_min_m, max_m]` (`:7-28`, `motion_authority.cpp:59-60`);
Qualification requires an occupied scan with separation in
`[stop_near_m, stop_far_m]` (`:103-108`). Both require a continuous measured
standstill dwell (`:30-60`), a zero-speed request, and a qualified exact
request-bound assessment (`:130-159`).

What authority needs to know per task today: a boolean (`basic_`), the finish
band, and (for Basic) the phase constants. For a new task it would need: which
phase/hold status to join (if any), what counts as a finish (a bay pose, a
route end, a zone), which observations are required to be current, and whether
reverse and curved-path stopping coverage are acceptable (the assessment is
computed for the requested steering arc, forward only: `stopping_assessment.cpp:204-205`,
horizon default 0.85 m `:56`, limited to at most 3 m `effective_session.py:350`).

## 4. Perception

### 4.1 What is detected today

Two nodes, `lane_perception` and `stopping_assessment`, plus a ROS-free library
`uamc_assessment` (swept footprint geometry,
`uamc_assessment/src/assessment.cpp`, 536 lines).

1. **Lane** (`lane_perception.cpp:65-113`): converts the image to mono8
   (`:89`), looks up camera-to-base transform at the image stamp (`:85-86`),
   builds a ground projection, samples brightness along 27 ground rows from
   0.35 to 1.00 m ahead (`GROUND_ROW_STEP` 0.025, `NEAR_ROW`, `FAR_ROW`,
   `:34-39`) at 5 mm lateral steps (`stripe_centers`, `:145-164`), pairs stripes
   whose spacing matches `paint_center_spacing_m` (`paired_centers`, `:166-201`)
   and fits a quadratic centre line through at least 9 points spanning at
   least 0.24 m (`fit_reference`, `:203-236`). Output `LaneObservation` has
   the path in `base_link`, stamped with the image acquisition time, with
   `valid` and `reason` (`:67-69,106`). It publishes a result for every image,
   including failures (`:106`). It knows one lane (one pair of stripes); there
   is no lane identity, no left/right neighbour and no junction.
2. **Course marks** (`course_observations.cpp:133-175`), run inside the same
   node when `observe_course_marks` is true (`lane_perception.cpp:51-53,97-99`):
   classifies pixels by BGR thresholds as blue, green or magenta
   (`classify`, `course_observations.cpp:22-36`), scans a 73-column by 101-row
   ground grid at 1 cm steps (`:145-151`), and fits one near edge per colour
   (`fit_edge`, `:38-91`, width 0.22 to 0.33 m, `:14-15`). Mapping is hard
   wired: blue is `stop_line`, green is `crosswalk`, magenta is `finish`
   (`:171-173`). Output `CourseFeatures` has three fixed observed-flag plus
   distance/lateral/yaw groups (`uamc_interfaces/msg/CourseFeatures.msg:1-16`),
   with `header` = original image stamp and frame `base_link`.
3. **Stopping assessment** (`stopping_assessment.cpp`): for every scan it
   publishes a straight-ahead `StoppingAssessmentV2` (`:93-101`); for every
   mission request from source `"lane_tracker"` it publishes one bound to that
   request's steering arc (`:106-118`, `:187-215`). Coverage is UNKNOWN, CLEAR
   or OCCUPIED, with a contact travel distance and nearest separation
   (`StoppingAssessmentV2.msg:7-14`). The geometry uses a footprint rectangle
   and the 360-degree scan plane assumption (`uamc_perception/README.md`).
4. **Crossing occupancy** (Basic only, `stopping_assessment.cpp:71-91,137-185`):
   when a camera feature and a scan pair within `course_pair_max_skew_s`
   (0.10 s), it checks two fixed rectangles (intersection and crosswalk) placed
   at the observed marks (`observe_course_region`,
   `course_observations.cpp:185-201`), padded for time skew, and publishes
   `CrossingOccupancy` (`CrossingOccupancy.msg`).

### 4.2 Sim specificity

The colour thresholds and the rectangle sizes are tuned to the rehearsal
paint: in the world, stop is `0.035 0.12 0.82`, crosswalk `0.05 0.66 0.09`,
finish `0.73 0.037 0.78` (`uamc_sim/uamc_sim/scene.py:71-75`). The real track
marks stop lines and crosswalks in white, which this code cannot tell apart from
lane paint (`physical_practice.py:106-110`;
`docs/development/plans/2026-12-06-pre-increment-03-physical-navigation.md`
open item "Basic on the car", lines 681-684). The lane detector's brightness
threshold (`lane_min_brightness`, default 145, `lane_perception.cpp:50`) and
camera model read the real calibration (the camera model supports plumb-bob and
rational distortion, `uamc_perception/README.md`), and `lane_perception` ran on
the car in Qualification.

### 4.3 CPU cost notes

None measured for perception. By structure: both detectors sample roughly
7,000 projected pixels per frame (27 x 261 for lanes, 73 x 101 for marks), each
with a 3D transform, not a full-image pass; the colour path also converts the
whole frame to BGR8 (`lane_perception.cpp:124`) and the lane path to mono8
(`:89`). The only Pi CPU figure on record, 15.8 percent of one core on 2026-12-10,
was for the sensor graph (bridge, EKF, scan) and `usb_cam` with no perception
or mission running (`docs/wiki/2026-12-10-a6-phys-decisions.md`, sensor probe
paragraph; the table lists only sensor streams). The Nav2 costmap's CPU on the
Pi is recorded as unmeasured (`docs/wiki/2026-12-09-a5-rolling-local-costmap-decisions.md`,
"Size" paragraph). The Basic rehearsal page defers neural detector trials until
Pi measurements exist (`docs/wiki/2026-12-04-basic-heat-rehearsal.md:55-57`).
The camera reached 13.8 Hz on the car (sensor probe table); lane perception
runs per frame, so frame rate bounds its rate.

### 4.4 Where a sign, light or object detector attaches

The code has one pattern for a new camera or scan observation, shown by
`CourseFeatures`:

1. A node subscribes to `/camera/image_raw` (+ `/camera/camera_info`) or
   `/scan`, and publishes a message whose header is the original sensor stamp
   with frame `base_link` and explicit valid/observed flags
   (`CourseFeatures.msg:1-2`, `lane_perception.cpp:70-72,126-142`).
2. Consumers keep a `Sample<T>` and a short history deque of 12 messages, and
   join by exact stamp equality with other products (`basic_course.cpp:164-177,
   281-286, 361-368`; authority `motion_authority.cpp:69-77`).
3. The topic is added to `RECORD_TOPICS`/`BASIC_DIAGNOSTICS`
   (`practice.launch.py:36-46`), to the monitor's required topics
   (`:352-356`), and, for replay recompute, to `replay.launch.py:150-156`
   (and the legacy name map in `uamc_bringup/uamc_bringup/archive.py:12`).

Today the mark detector is inside the lane node (a single process, one
subscription to the image), so a sign or light detector either becomes a second
image subscriber in its own node (more cost per frame) or joins `lane_perception`
behind another flag. `lane_perception` treats failure of the lane as invalid
output but does not fail the node. There is no inference runtime, no model
loading, no tracker across frames, and no object message type.

## 5. Tracking

`uamc_tracking` is ROS-free except for `pluginlib`
(`uamc_tracking/README.md`). Its seam, `uamc/Tracker` (`tracker.hpp:87-95`):

- Input: `ReferencePath` (stamp, id, direction, vector of `{x, y, yaw}`,
  `:27-33`), a speed setpoint, and `TrackerState` (stamp, pose, speed, yaw rate,
  `odometry_trusted`, `:37-46`). So the input is a plain C++ path, not a
  `nav_msgs/Path`; the `Path` is converted by mission (`practice_mission.cpp:623-631`).
- Output: `TrackResult` = either `Steering {steering_rad, curvature, saturated}`
  or `CannotTrack {failure, reason}` (`:60-83`). Tracker never outputs speed
  (`:85-86`).
- Frame choice: the tracker declares `ReferenceFrame::Body` or `Odom`
  (`:15,92`). No `Map`.
- Loading: pluginlib class name through `load_tracker` (`:99`,
  `uamc_tracking/src/tracker_loader.cpp`); the two implementations are
  `uamc_tracking/PurePursuitTracker` (body frame, wraps `lane_steering`) and
  `uamc_tracking_nav2/Nav2ControllerTracker`.
- `uamc_tracking_nav2` hosts a `nav2_core::Controller` (Regulated Pure Pursuit
  today) in the mission process behind an in-process lifecycle node and an
  empty rolling costmap per instance (`uamc_tracking_nav2/README.md`;
  `/tracker/lane` and `/tracker/bypass`), frame `Odom`, and converts the
  controller's twist to steering with `delta = atan(L*omega/v)` in
  `steering_from_twist` (`nav2_controller_tracker.cpp`). It is not Nav2's
  `controller_server`; there is no `FollowPath` action and no global planner.
- Mission uses two instances: `lane` and `bypass`
  (`practice_mission.cpp:114-125`; the bypass has a fixed 0.35 m lookahead,
  `:66,119`). Selection is by `tracker:=` and `bypass_tracker:=` and the
  entries in `uamc_bringup/config/trackers.yaml`.

Consequences for Increment 3 to 5: the seam is a clean place to hang any
path follower, including a graph-derived route or a parking approach; it needs
no change to carry a path from a route. What it does not provide: a reference
that is longer than the sensor's field of view in `Body` frame (a route path
would have to be re-expressed in `Body` or `Odom` each tick, which the adapter
does for the lane only from points mission gives it), a notion of path
completion (the Nav2 host deliberately never reports a goal reached and leaves
completion to mission, `uamc_tracking_nav2/README.md`), and reverse.

## 6. Interfaces package (`uamc_interfaces`)

Registered at `uamc_interfaces/CMakeLists.txt:11-47`. Message, service and
action files: 1 action, 25 msgs, 8 srvs.

| Type | Role | Heat-specific? |
| --- | --- | --- |
| `action/DrivePractice` (goal: `session_id, arm_id, task`; result: outcome 1 completed, 2 cancelled, 3 faulted, `run_id, reason, progress_m`; feedback: `phase, reason, progress_m`) | The run | Name says "Practice" and `task` is a free string; otherwise generic |
| `msg/RunIdentity`, `SourceRef` | Session/arm/run IDs; a stamp-only source reference | Generic |
| `msg/MissionStatusV2` (header, identity, `task`, `phase` string, `reason`, `progress_m`, `outcome`) | Mission state for the view and recorder | Generic (strings) |
| `msg/DriveIntentV2`, `DriveRequestV2`, `AuthorizedDriveV2` | Hold/speed cap, request, authorized output | Generic; `DriveRequestV2.lane_source` is lane-specific by name |
| `msg/AuthorityStatusV2`, `AuthorityReply` | Authority state | Generic |
| `msg/StoppingAssessmentV2` | Scan coverage along a steering arc | Generic (but carries `lane_source`) |
| `msg/LaneObservation` | Path + valid + reason | Lane-specific by design |
| `msg/MotionFeedback`, `BackendStatus`, `RecorderStatus`, `SessionSetup` | Motion, backend, recorder, session | Generic (`SessionSetup.obstacle`, `course` are strings) |
| `msg/WheelEncoder` | Physical encoder frame | Car only |
| `msg/BasicStateV2` | Basic phase, hold, progress, epoch stamp, camera/scan provenance, bypass coverage | **Basic-specific** (phase constants `:3-13`) |
| `msg/CourseFeatures` | Stop/crosswalk/finish edges | **Basic-specific** (fixed fields) |
| `msg/CrossingOccupancy` | Intersection and crosswalk coverage | **Basic-specific** (fixed fields) |
| `srv/ArmAuthority`, `ResetAuthority`, `StopAuthority`, `RegisterRun`, `CancelRun`, `CompleteRun`, `FaultRun` | Run control | Generic |
| Unversioned `AuthorityStatus`, `AuthorizedDrive`, `BasicState`, `DriveIntent`, `DriveRequest`, `MissionStatus`, `StoppingAssessment`, `srv/ChangeAuthority` | Kept for archived bags; not published live | Legacy |

There is no message for: a route or course, a rule, a traffic light or sign
observation, a detected object, a parking bay, a speed zone or a per-event
trace. `MissionStatusV2.phase` is a string while `BasicStateV2.phase` is a
numbered enum, so the viewer shows text and authority joins on numbers. The
known open item that `BasicStateV2` and authority's `basic_` join tie mission
state to the Basic heat is recorded in
`docs/development/plans/2026-12-06-pre-increment-03-physical-navigation.md:632-637`
("add a generic task-state interface rather than renaming the Basic one").

## 7. Simulation, scorers and smoke tests

### 7.1 How scenes are built

- A scene is a JSON manifest (`uamc_sim/config/practice.json` for
  Qualification, `basic_practice.json` for Basic). Validated at launch by
  `_validate_scene` (`effective_session.py:148-182`): `segments` are a list of
  `straight` or `arc` records only (`:170-177`), with one spawn pose, lane
  clear width and paint width, and named obstacle variants.
- `write_world` (`uamc_sim/uamc_sim/scene.py:80-109`) starts from the fixed
  `worlds/practice_base.sdf` (ground plane 20 m by 20 m, `:29,32`, world name
  `practice`, validated at `practice.launch.py:81-90`) and adds a static `lane`
  model with two paint strips per segment (`:86-95`), the three coloured rectangles
  if `basic` is present (`_basic_marks`, `:67-77`), the occupied or occluded
  crossing box (`:97-102`) and the selected obstacle box (`:104-106`). The
  generated SDF is written to a temporary directory at launch
  (`practice_sim.launch.py:59-76`). There is no generator for branching roads.
- Vehicle: Xacro driven by `config/profile.yaml` (wheelbase 0.232 m,
  footprint, camera 640 x 480, LiDAR 960 samples).
- Scene objects are all static. Removing the crossing occupant is done by a
  `gz service` call from the smoke test (`basic_smoke.py:73-97`); there is no
  moving actor or scripted traffic.

### 7.2 Tests and scorers

- `scripts/test-sim.sh` selects cases by mode (`:274-291`): `quick` = 
  `qual:nominal`, `basic:nominal`; `basic` = nominal, uncertain, withheld,
  prohibited, blocked, stale; `qual` = nominal, operator_stop, adjacent,
  input_loss; `all` = both. The runner has an `if suite == qual ... else basic`
  structure (`:336` and `:429`): a third suite means a third branch, a new smoke
  script, a new scorer and edits to `usage`.
- `uamc_bringup/test/practice_smoke.py` (464 lines) drives Qualification
  scenarios (20 listed at `:404-410`); `uamc_bringup/test/basic_smoke.py`
  (314 lines) drives the Basic cases through the normal launch and one Start
  (`CASES` at `:25-32`: each case is a map of launch arguments).
- `scripts/score_practice` (255 lines) and `uamc_bringup/scripts/score_basic`
  (964 lines) read the closed bag and `/sim/truth` and score independently of the
  driving graph. `score_basic` hard-codes the exact Basic phase sequence
  (`:342-363`) and uses chain-of-segments geometry (`course_position` in
  `score_practice:49-69`, which projects onto the nearest segment of a chain).
- Mission unit tests exist per layer (`uamc_mission/CMakeLists.txt:43-73`:
  `basic_policy_test`, `qualification_policy_test`, `task_policy_test`,
  `reference_adapter_test`, `terminal_driver_test`, `practice_mission_node_test`,
  `basic_mission_bypass_test`, `bypass_tracking_test`, `mission_nav2_host_test`);
  `uamc_bringup/test/test_mission_authority_contract.py` (710 lines) and
  `test_basic_effective_session.py` (160 lines) cover the launch contract.
  `scripts/test-scorer-compat.sh` checks frozen S6/S7 bags only.

### 7.3 What an Intermediate course scene would need (from the code, not a plan)

- A manifest and validator for it. The Basic validator forces one straight lane
  (`effective_session.py:238-244`), and the loader accepts only two task names
  (`:399-401`). A route needs several segments with junctions; the manifest
  schema has only a linear chain.
- A world writer that can draw: a roundabout (a ring of arcs with entries and
  exits, currently each segment is drawn as two parallel strips,
  `scene.py:39-52,91-95`), a parking bay (paint rectangle plus boundary
  objects; `_static_box` and rectangle visuals exist, `:55-77`), a traffic light
  (a model whose visible colour changes over time; the world has only static
  models and no actors or time-driven plugins, `practice_base.sdf:8-14`), and
  signs (static textured models; there is no texture or sign model code). The
  20 m ground plane and the 7.65 m Basic lane are the only extents used.
- Perception that can see these (section 4.4); a camera-visible traffic light
  also needs the camera to look above the ground plane, because current
  detectors only project ground points (`GroundProjection::pixel`,
  `course_observations.cpp:109-131`); the sim camera pitches 0.30 rad down at
  0.17 m height (`profile.yaml:11-15`), so a signal head at normal height may
  be out of frame.
- Launch plumbing: a new `task` choice, a scene file name switch
  (`practice.launch.py:251`), added recording topics and monitor requirements,
  replay recompute, and `session.json` fields.
- A mission task that can route through the scene, new authority finish rules,
  a smoke script and scorer, and `test-sim.sh` cases.

## 8. Frames and positioning

- Live transform tree: static `base_link` to sensor frames from the Xacro
  (`practice_sim.launch.py:99-102`); `odom -> base_link` from `sim_odom_relay`
  in the sim (`sim_odom_relay_node.hpp:25-26`, `sim_odom_relay_node.cpp:67-85`) or from `ekf_node`
  on the car (`uamc_bringup/uamc_bringup/physical_graph.py:42-45`). The costmap's
  global frame is `odom` (`local_costmap.py:20`, `config/trackers.yaml:49,92`).
- No node publishes or subscribes a `map` frame. `map_frame: 'map'` appears only
  as an EKF parameter name (`physical_graph.py:42`) with `world_frame: 'odom'`
  (`:45`). No global pose, no localization, no AMCL, no map server.
- The sim rebases `odom` to zero at start (`odom_rebaser`; `uamc_sim/README.md`).
  `/sim/truth` is the Gazebo world pose, used only for scoring and display
  (`uamc_sim/README.md`; `score_basic:924`; `practice_view.cpp:317`), and
  `session_monitor` receives start `x, y, yaw` as parameters
  (`practice.launch.py:350-351`) for display. On the car, odom is dead reckoned
  from encoder plus IMU yaw rate with no absolute position
  (`docs/design/interface-control.md:92-98`).
- Mission measures progress by integrating rear-axle speed
  (`practice_mission.cpp:404-411`), which `uamc_mission/README.md` says is not a
  global pose.

IF-COURSE (`docs/design/interface-control.md:38-59`) says: identify course
revision, task, assigned movements or finish; describe permitted connections
with stable identities for lane segments, controlled movements, zones and
target bays; a route selection names ordered movements; mission records the
selection and progress and may switch to an allowed alternative; each rule
carries source, revision, scope and activation; a run records the rule in
effect for each decision. IF-STATE adds course matching (probable lane,
segment or feature association with ambiguity) and says a junction observation
may give an approach identity while metric state is only local. What is
implemented: none of this. The only course data are the per-heat JSON scene
manifests, passed as flattened ROS parameters, plus `SessionSetup` carrying
`course` and `task` strings (`uamc_interfaces/msg/SessionSetup.msg`). IF-OBSERVATIONS
(signal with the movement it controls; bay with identity, relative geometry,
availability; moving traffic with relative motion) has no message or code.

## 9. Seams for Increments 3 to 5, and where the current design fights them

### 9.1 Places to attach

| Seam | Where | What can attach |
| --- | --- | --- |
| Run lifecycle and terminal path | `admit`, `request_terminal`, `TerminalDriver`, `finish_authoritative` (`practice_mission.cpp:244-348,350-383,706-734`) | Reusable unchanged for every heat. One run ID across a combined circuit already works: the run ends only on Complete, Fault or Cancel. |
| Hold/wait/release engine | `TaskPolicy::step`, `step_continuing` (`task_policy.cpp:29-73`) | A generic "wait for clear, then go" step already exists and is unused. Traffic light, roundabout yield, stop sign and parking dwell can all be directives to it. |
| Tracker seam | `uamc::Tracker` (`tracker.hpp:87-95`), `track_reference` (`practice_mission.cpp:635-668`) | Any path follower; a route or a parking approach is "give it a `ReferencePath`". A third instance (like `bypass`) needs a config name and a parameters file; the class-loading code is already generic (`:114-125`). |
| Reference adapter | `ReferenceAdapter` (`reference_adapter.hpp:45-60`) | Already converts body points to odom. A route in a fixed frame would be a third frame (`ReferenceFrame` has two values, `tracker.hpp:15`). |
| Bypass geometry | `BypassReference`, `BypassGeometry` (`bypass.hpp:24-57`) | Overtaking in Increment 5. The code states a left departure and return to the same straight lane (`:35-36`), and the mission-side candidate logic (`BasicCourse::assess_departure`) is entangled with Basic (`basic_course.cpp:329-468`). |
| Observation pattern | stamped, `base_link`, valid/observed flags, `Sample<T>` + stamp-keyed history (section 4.4) | Traffic light, sign, bay, object observations. |
| Task parameter flattening | `_basic_parameters` (`effective_session.py:322-330`) and the `parameters` snapshot in `session.json` (`practice.launch.py:285-299`) | A generic course/route parameter block. |
| Authority requirement checks | `blocker()` (`motion_authority_checks.cpp:243-289`) | Add per-task required-observation sets (replace the `basic_` boolean with a table). |
| Recording and replay | `RECORD_TOPICS`/`BASIC_DIAGNOSTICS` (`practice.launch.py:36-46`); replay recompute (`replay.launch.py:150-156`) | New topics follow the same lists. |
| Per-event trace (Increment 4) | `BasicStateV2` phase plus `reason`, recorded and checked by `score_basic` | A generic task-state message would carry the same fields. The operator view does not subscribe to it today (grep: no `basic_state` in `uamc_operator`). |

### 9.2 Places that will fight

1. **Phase monotonicity in the authority join.** `message.phase < old.phase`
   is rejected (`motion_authority_checks.cpp:119-121`), and `progress_m` may not
   fall (`:120`). A roundabout loop, a retry after a wait, or a route that
   revisits a state is rejected as an invalid message. Either the generic
   state message drops these rules (for example, use an `epoch` counter only,
   which exists as `reference_since`) or the heat must be a strictly forward
   script.
2. **`basic_` is a boolean and a name.** Authority subscribes only when
   `task == "basic_heat"` (`motion_authority.cpp:56-77`), and `phase == FAULT`
   means the value 10 in a Basic enum (`BasicStateV2.msg:13`). Increment 3 adds
   phases, so either the enum is extended in one place used by
   mission/authority/scorer, or the state message is made generic. Phase
   numbers are also duplicated by `static_cast` from the enum
   (`basic_course.cpp:560`) with no `static_assert` linking `BasicPhase` to
   `BasicState` constants (unlike coverage, which has them,
   `stopping_assessment.cpp:35-40`).
3. **Finish rules.** Only a stop-at-marker band (Basic) and an obstacle band
   (Qualification) exist (`motion_authority_finish.cpp:99-108,7-28`). Parking
   (pose in a bay), "route end" and "whole course" have none.
4. **The lane gate.** Every drive needs a current valid `/perception/lane`
   and a request-bound lane stamp (`motion_authority_checks.cpp:251-253,346-351`,
   `DriveRequestV2.lane_source`). Where lane paint is absent or ambiguous
   (roundabout interior, junction, parking), mission would have to keep
   publishing a lane or this check must become "a current reference source",
   with the lane as one kind of source.
5. **`"lane_tracker"` source literal.** `stopping_assessment.cpp:110` ignores any
   other source, so no assessment is produced for a different request.
6. **Straight-ahead stopping coverage, forward only.** The assessment arc comes
   from the requested steering and the horizon is a fixed 0.85 m
   (`stopping_assessment.cpp:56,204-205`); reverse parking needs different
   geometry, and motion feedback rejects negative speeds
   (`motion_authority_checks.cpp:238`).
7. **No course or global frame.** Route following over a GraphML graph needs
   (a) a graph node/edge identity attached to the vehicle's position, and
   (b) a frame where a node has coordinates. There is neither: `Odom` is the
   only fixed frame, drifts, and in the sim is not the world frame
   (`sim_odom_relay`, `/sim/truth` is separate). Choices to be made: matching
   by observed features (as IF-STATE suggests, `interface-control.md:90-95`),
   an odom origin set at start with graph coordinates relative to it, or a
   localization layer. Each changes what IF-COURSE and the scorer's course
   definitions look like.
8. **Course data are copied across consumers.** The same event numbers are
   parameters in mission, authority, perception, the validator and the scorer
   (section 2.3). A GraphML-derived course would multiply this unless a single
   typed course snapshot is read by all.
9. **Detector placement and rehearsal paint.** Basic's marks are rehearsal
   colours detected inside the lane node (`course_observations.cpp:22-36`);
   physical marks are white. Sign and light detection will arrive in the same
   node unless split, and the per-frame cost is unmeasured on the Pi.
10. **Sim scene model.** Linear chain only (`effective_session.py:164-177`),
    static world only, single lane (`scene.py:92`), `score_practice`'s course
    position projects onto the nearest segment (`score_practice:49-69`), and the
    operator course view draws the chain (`course_view.cpp:60`).
11. **Task-name checks spread over six places** (section 1.1), and the
    smoke/score/test-sim layers each branch on suite (section 7.2).
12. **Bypass is a Basic phase pair plus mission-side evidence assembly.** The
    reference class is neutral, but its candidate selection, drift bounds and
    state publication live in `BasicCourse` (`basic_course.cpp:17-29,329-468,516-531`);
    Increment 5's overtaking needs the same ideas with a moving obstacle and
    a variable return, which is not what these constants model
    (`DEPARTURE_DRIFT_M`, "straight lane" fit, `fit_straight_lane`
    `basic_course.cpp:46-86`).
13. **`DrivePractice` goal has only `task` as a string.** No route, no start
    node, no deadline field. IF-COURSE and the Semifinal ("one Arm and Start",
    deadline semantics, `docs/design/concept-of-operations.md:136-146`) need
    them somewhere (action goal, `SessionSetup`, or a course file).

## 10. What this survey did not check

`physical_sensors.launch.py` and firmware were not read. The Qt operator
view was read only for its subscriptions and task title. `uamc_assessment`
internals were read only through their callers. Test contents were read only
by name and in the places cited. No bag, simulation or build was run, so no
statement here is evidence of behaviour on the car or in Gazebo.
