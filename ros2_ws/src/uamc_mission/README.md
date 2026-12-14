# Qualification practice mission

The [practice launch](../uamc_bringup/README.md) starts the mission process.
The practice mission steers through the [tracker seam](../uamc_tracking/README.md)
(parameters `tracker` and `bypass_tracker`, default `uamc_tracking/PurePursuitTracker`;
`tracker_parameters_file` and `bypass_tracker_parameters_file` are the ROS parameters files for a
tracker made of ROS nodes, such as the [Nav2 host](../uamc_tracking_nav2/README.md), default none;
the launch fills them from `session.json`)
on the perceived path and measures progress from simulated rear-axle speed. It holds at a fresh in-path obstacle, then confirms the
declared clearance and measured standstill dwell before asking motion
authority to complete the run. The action goal UUID identifies the run.

Start reserves the current arm before the action server admits the goal.
The first fresh matching intent activates the reservation. An unused
reservation expires at twice the command watchdog and disarms without
producing an active run. The action server allows up to 180 ms for its
registration reply on a separate executor thread to preserve this ordering.
Direct Stop remains available during that wait. Cancel, Complete and Fault
share one asynchronous terminal request slot. Completion uses the latest
observed authority revision for the matching run and arm. Mission keeps
renewing the hold and can retry on a later revision while its own finish
criteria remain met.

A service reply is not a terminal result. On matching revocation from motion
authority, the mission publishes `/mission/result` once. A completed run
succeeds and a faulted run aborts, even if action cancellation was accepted.
A cancelled run reports `CANCELED` only for a canceling goal; direct Stop
without action cancellation reports `ABORTED` with a `CANCELLED` result.

## Route tasks (sim only)

Speed zones (B9, S-18): a route with a `speed` zone below cruise gets a standing `speed_zone` constraint
that caps from when the front bumper reaches the zone until the rear bumper has left it, across holds
and maneuvers; it never narrates and never raises the speed. The decision record names it as `cap_owner`
when it wins.

`signal_junction` and `roundabout` drive the course reference (route progress, not the lane). Both
run one `TaskRunner<RouteEvidence>`: `SignalHandler` holds at the stop line unless a fresh green and a
fully observed clear exit say go. The roundabout entry and every route crosswalk share one rule,
`YieldHandler` (`yield_handler.hpp`), configured with its wording (`kRoundaboutYield`,
`kCrosswalkYield`), its line and the overlay zone it yields to: it holds at the hold point while the
zone is occupied (anyone seen in any part of it, even a partly seen zone), unknown, stale or not
fully observed, and releases on a fresh, fully observed clear there. Crosswalks stop first (Q-1, B9): a full stop at the hold point, then go on the release window's whole clear view (taken in the window or during the stop, none occupied since), under route rule `crosswalk_full_stop`. A crosswalk also releases on such a view taken up to 1.5 m before the hold point
(the session parameter `crosswalk_release_window_m`, 1.5 m in `route_rules.yaml`; `cw_east_road` is approached out of a turn and is seen whole only
there). Once a crosswalk is released, only a fresh occupied observation holds it again, because the
camera loses a zone that starts at the line during the last few centimetres; the release expires
after the evidence timeout plus the time to drive the window and the stop distance at cruise. The
roundabout has no window and keeps no release: every tick it goes only on a fresh clear ring. It never holds once the front is past the
line. The ring arc and the exit are the route's own (`RouteFinishHandler` ends the run). Evidence comes
from the truth observer by default or `observation_node` in truth-off Intermediate;
`RouteEvidence::zones` carries each bound zone by ID.

`intermediate` (T12, sim only) is one run on the connected route: crosswalks, signal, roundabout,
parking. The task lists the kinds it handles, and mission binds each to its features on the route from
the snapshot (the binders `signal_routes`, `roundabout_routes`, `crosswalk_routes`, `stop_line_routes`
and `parking_route` are in `route_binding.hpp`; the evidence types in `route_evidence.hpp`). `crosswalk_routes` makes one binding per crosswalk pass, each to the crosswalk's overlay
`zone`; a crosswalk with no zone is refused. `route_sequence` orders the bindings by route position and
ends at the finish (parking or `route_finish`), so a crosswalk beyond the bay (`cw_bottom_road`, where
the route ends) is never yielded to. Mission also refuses a crosswalk on the parking manoeuvre's
forward approach. The runner's factory gets the step index, so one kind can bind several features. The
older route tasks compose the same scripts as before.
A roundabout entry yields to its own overlay zone when the roundabout's entries name zones (B6, S-20).
Every pass of a signal, roundabout entry,
crosswalk or stop line is its own visit, with its own binding and handler,
in route order (B6). The run reads the signal evidence of the first visit
whose exit is not yet cleared. A pass that cannot be bound is refused at
start, named with its route position.

**Never stop on a crosswalk (T12 rules, sim only).** No hold may leave any part of the car on a
crosswalk. Mission moves each bound line's stop point once, when it composes the route
(`hold_short_of_crosswalks` in `stop_target.hpp`): when a hold at the line could leave the footprint on
a crosswalk on the route (one that starts before the stop point and ends within the route margin, stop
distance and rear overhang behind it), the car holds short of that crosswalk's near edge instead, with
the same margins (`ExpectedStop::hold_short_m`; `decide_stop_target` measures to that point). The line
itself does not move, but a handler commits to entry once the front passes the stop point
(`ExpectedStop::hold_s_m`, decision Q-2, post-T12 plan B2): the signal when it has a fresh green and a
clear exit there, a stop line after its full stop and clear view. Permission lost while the car
crosses the crosswalk before the line (a light turning amber or red) is then crossed on, not held on
the crosswalk. `sl_junction_south` lies 3.7 cm past
`cw_junction_south`, so the signal now holds 0.39 m earlier, outside the crosswalk, in `signal_junction`
and `intermediate`. A step whose stop point lies at or before the place the step before it begins to
act is live together with it (`RouteStep::with_previous`, `TaskRunner`'s `with_previous`): in
`intermediate` the signal and the crosswalk before it are live at once, and the car holds for either.
Qualification and Basic have no course route, so nothing changes for them. Mission also refuses a route whose signal, roundabout,
crosswalk or stop line (line or stop point) lies inside a bypass stretch:
its handler could not be live while the bypass is (B6, S-17).

**Steering (B7a, D-6).** A route task publishes one steering choice
(`route_steering.hpp`). While a hold, finish or fault is in force, it
publishes the steering frozen when the hold began. In travel it publishes
the path owner's steering (the bypass), else the lane tracker's (the parking
tracker's while parking reverses). With none usable in travel the car holds
with "Cannot track course: <reason>".

**Steering source (B8).** A task that declares the lane steers by the lane
camera inside the route's `lane_following` spans (route rules
`route_lane_entry_margin_m`, `route_lane_exit_margin_m`) while its newest valid
lane is no older than `route_lane_max_age_s`, and by the course reference
elsewhere. The choice and its reason are in each decision record;
`/drive/request.source` names it.

**Maneuver seam (B7a, Q-4).** Parking and the route bypass hand tracking
one type, `ManeuverPath` (`maneuver_path.hpp`). That type is body-frame
points from the rear axle, for a forward tracker; a reverse maneuver hands
its path mirrored. Both are tracked by one call, `track_maneuver`. The
handlers keep the rules: one path owner, their holds, no parking path before
the measured standstill, and a hold or fault with a reason when a maneuver
has no path. The Finale's overtake is the third adapter.

**Clearance from the local costmap (B7, GC).** The bypass's departure and
return are checked in the newest `/local_costmap/costmap` grid
(`costmap_clearance.hpp`). A lethal cell under the swept footprint holds
with "Bypass departure or return is occupied". An unknown cell, a footprint
off the 6 m window, a grid older than `route_bypass_costmap_timeout_s`
(1.5 s) or another frame holds with "Waiting for observed-clear bypass and
return". The scan still gives the obstacle contact and the return check.
Authority keeps its own scan check.

**Obstacle outside a bypass stretch (B7, S-16).** In a task with a route
bypass, an obstacle within the hold distance (0.5 m), swept along the lane
steering's arc, holds the run outside every bypass stretch. It does not
apply while parking stops or reverses. The reason is "Obstacle in the lane
outside a bypass stretch" (handler `lane_obstacle`, a standing constraint
passed to `TaskRunner::tick`). The hold releases when the obstacle goes.
Other route tasks still rely on authority's scan veto.

**Camera stop lines (B8b, S-22).** Wired through `route_camera_line`; off
(`route_camera_stop_lines` false) until the stop-bar answer (D10) and a
perception producer for the course bars.

**No bypass of a detected car (B7, S-29).** With
`route_bypass_refuse_cars` true, the bypass refuses before its departure
when `/perception/objects` shows a car in its reach that cannot be classed
as static. Today no object has a valid velocity. The reason is "A detected
car is not bypassed until the overtake is built", or "Waiting for current
object observations before the bypass" without a current observation. Off
by default: no task sets it until B10 declares moving traffic.

B11b Amendment 1 defers S-29 activation to qualified car-class detection and B15.
The existing fixed reach (2.85 m ahead by ±0.475 m) and refusal behavior remain
unchanged and off by default. A static-post run with the guard off is not proof
of a qualified static-obstacle policy; do not activate physical routed bypass on it.

### Parking (sim only, T11)

B11b truth-off Intermediate additionally sets `route_parking_recheck`. After the
positioning hold starts, advancing stopped-motion stamps must span the existing
dwell; moving, missing or discontinuous measured motion resets it. First reverse
requires the latest assigned-bay LiDAR Free acquired at or after the end of that
dwell. An expired, occupied, incomplete or earlier result leaves `refused_bay`
without a reverse path. This only gates entry; the sweep, signed motion permission
and finish dwell remain independent in authority. The truth rehearsal retains
its original planner behavior.

`parking` drives the course route to its bay (`parking_bay` parameter, the overlay's `bay_s2`) with one
`ParkingHandler` (`parking_handler.hpp`). Approach: it refuses with a reason and holds where it stands
(not entering) when the bay is seen occupied, or when it has not been seen free, fully and freshly, by
the time the car must decide. Positioning: it stops past the bay at a start point computed from the bay
(`parking_route`), and at measured standstill plans the manoeuvre from the stopped pose
(`parking_plan.hpp`: a straight back, two arcs of radius 0.60 m, a 0.10 m tail). Reversing: it owns the
path, with `Proposal::reverse`, at 0.06 m/s (`ParkingConfig::reverse_mps`); mission steers by mirroring the plan in x (padded straight past the plan's end along its final heading by the tracker's lookahead, so the end is not steered at as a point) for a separate
short-lookahead pure pursuit (`parking` tracker; the tracker interface is unchanged and still refuses
reverse), and publishes a negative request speed. Forward entry is not built: an `either` bay is reversed into and a forward-only bay is refused (deferred, per D7/Q7 default). Once the bay is seen free it is remembered; the forward camera cannot see it again from the reversing point (a rear re-check, e.g. LiDAR on the car, is open). Settling: the pose is judged against the finish criteria, which the parking task definition owns
(`uamc_task`, `FinishRule::bay_min_clearance_m` and `bay_max_heading_rad`: at least 1 cm from every
footprint corner to a line, heading within 8 degrees, then measured standstill; the offline scorer reads
the same numbers from `tasks.json`). They were relaxed from 2 cm and 5 degrees and are provisional until
the organiser gives tolerances. The car's own pose is not exact (about 1.4 cm sideways and 1 degree in
the sim), so the handler aims 1.5 cm and 1 degree better than the criteria. A pose short of the aim
makes at most two corrections (D7), each from a measured standstill: `plan_correction` is a short
smooth move in the bay's frame, forward or back toward the end with room, that removes as much of the
sideways and heading error as a 0.50 m radius can follow, then a 0.04 m straight run; the same pure
pursuit tracks it. After two, a pose inside the criteria finishes and one outside faults. Sim only; the
corrections were checked by unit tests and have not yet been exercised in a sim run (the free case parked
in the aim without one). The radius is provisional. The unit tests are `parking_plan_test` and `parking_handler_test`. Reverse needs the C1/C2 car checks
before it can go on the car.

## Behaviour layer: handlers, arbiter, decision record

Mission's decisions come from small rule handlers combined by a fixed arbiter, then applied
by the unchanged hold engine (`TaskPolicy`: measured-standstill dwell, hold and fault
latching). Motion authority is still a separate gate: a handler can only make the car stop
sooner. Decision: [Increment 3 D1](../../../docs/wiki/2026-12-10-increment-03-decisions.md).
All of it is ROS-free C++17 with an explicit enum state per handler, an injected
clock (`HandlerInput::now_ns`) and no behaviour-tree or state-machine library; the code
that runs in simulation is the code that runs on the car.

- **Handlers** (`rule_handler.hpp`). `RuleHandler<Evidence>`: `propose(input, evidence)`
  returns a `Proposal` (hold request, speed cap, path ownership with steering, narrative,
  fault); `settle(...)` sees the hold engine's outcome of the same tick and may move on
  (a release means the stop dwell is over), revise its narrative or fault; `done()` says the
  handler's rule is over and it can be removed. A *constraint* handler can only slow or hold;
  a *maneuver* handler can also own the path. `HandlerStack` keeps the live handlers in
  activation order.
- **One task runner** (`task_runner.hpp`, T8f-c). `TaskRunner<Evidence>` is the one tick loop
  every task runs: the live handlers propose, the arbiter combines, a requested standstill
  restart resets the dwell, the hold engine decides, the handlers settle, and finished handlers
  are replaced by the next kind of the task's list where the last one stopped. A fault is final
  for the run: the first one (a handler's, refused path ownership, an exhausted list, or evidence
  the task adapter found lost) latches and every later tick is a `run` fault with that reason.
  `QualificationPolicy` and `BasicPolicy` only shape their task's evidence (and Basic's
  lost-evidence checks and phase); the route tasks (T9 onward) add an evidence type and a
  factory, not a loop. `TaskPolicy::step_continuing` is gone (it had no caller).
- **Task handler lists** come from the task definition (`uamc_task`, `handlers`, by kind ID).
  The runner builds them through the task's factory (`make_basic_handler`,
  `make_qualification_handler`; an unknown kind is refused when the runner is made).
  Qualification: `obstacle_stop`. Basic, in order: `stop_line` (APPROACH_STOP,
  STOP_INTERSECTION), `crosswalk` (APPROACH_CROSSWALK, YIELD_CROSSWALK), `bypass`
  (APPROACH_OBSTRUCTION, WAIT_BYPASS, BYPASS, VERIFY_LANE_RETURN; the only maneuver),
  `finish_marker` (APPROACH_FINISH, STOP_AT_FINISH). Basic runs one handler at a time because
  the course is a script; the arbiter is built for several at once (signal, speed zone,
  roundabout and parking are T9 to T11, see Route tasks and Parking below).
- **One handler style (the contract for a new handler).** A handler owns its own phase and
  state and starts in its own first phase. It never writes another handler's state, and the
  order handlers run in is **not** in the handlers: the `TaskRunner` starts
  the next kind of the definition's list, at the progress the last one stopped, as soon as
  the live one reports `done()`. What one handler must leave for the next (Basic: where the
  conflict area it just left ends) goes through the small shared `BasicRunState`, not a
  shared phase. Before and after, for the Basic stop sign handing to the crosswalk:

  ```cpp
  // before: handlers shared one phase enum; "done" meant "the phase is no longer mine"
  class BasicHandler { bool done() const override {return !owns(run_.phase);} };
  void StopLineHandler::settle(...) { ...; run_.enter(BasicPhase::ApproachCrosswalk, p); }

  // after: a handler owns its phase and says when it is over; the runner sequences the list
  class BasicHandler { BasicPhase phase_; bool done_; void hand_on() {done_ = true;} };
  void StopLineHandler::settle(...) { ...; leave_conflict(evidence, d, len); /* done_ = true */ }
  // TaskRunner::tick: stack_.prune(); if (stack_.empty()) activate_next(along_track_m);
  ```
  The tick's phase and handler are the live handler's (`BasicDecision`), so a `TaskState`
  epoch never changes handler. Qualification's single handler never finishes.
- **Narration** has one path: a handler's narrative lives in its proposal, `settle` revises
  it there (`apply_settlements`), and the tick's line is the narrator's proposal (see the
  arbiter). The status line of both tasks reads it.
- **Arbiter** (`arbiter.hpp`, `arbitrate`). Pure and deterministic. Speed: the lowest cap
  (the default, cruise speed, when none). Hold: the strongest, in the order none < finish
  < wait < fault-when-stopped < obstacle-lost < required-evidence-lost (a finish is the
  weakest hold on purpose: a run only finishes when no other handler asks the car to wait).
  Path: exactly one maneuver, else the lane. Ties go to the earlier proposal. Two maneuvers
  asking for the path, or a constraint handler asking, is an error: the tick becomes a fault.
  Steering handed to the hold engine is the hold owner's, else the path owner's, else the
  narrator's, else the lane's. The narrator (whose activity and reason the tick shows) is
  the hold owner, else the cap owner, else the path owner.
- **One stop position, one along-track number (T8f-b).** The overlay decides the stop RULE (a stop
  line's `kind`; `uamc_course` refuses a signal, sign or roundabout entry that contradicts it); mission
  decides the stop POSITION in one place, `decide_stop_target` (`stop_target.hpp`). `StopLineHandler`
  (kind ID `stop_line`, formerly `StopSignHandler` / `stop_sign`: it never read a sign) asks it where the
  line is. The answer is the camera's stop line, when there is no course expectation (Basic, which is
  unchanged) or the camera sees it within `camera_agreement_m` (0.30 m) of where the route says it is;
  otherwise the overlay line's place on the route (`expected_stop_ahead`, through `ArcLengthPath`) minus
  the car's `route_s_m`, plus `route_margin_m` (0.15 m, so the car stops short; on a route task the session parameter `route_margin_m` from `route_rules.yaml`, which the scorers read to judge the hold); the route is used only
  while the matcher is LOCALISED. A sign the camera confirms (`BasicEvidence::confirmed_sign_type`) is a
  cross-check only: with a course, a stop or yield sign that disagrees with the line's rule holds the car
  with the reason "A confirmed sign disagrees with the course's rule for this stop line", which the
  decision record carries; it never changes the distance. The matcher still uses camera lines as snaps
  (its jump gate). Provisional, sim values: both distances; nothing here is calibrated on the car.
  Handlers also read one position, `HandlerInput::along_track_m`: the route `s` when the evidence has a
  route cursor, otherwise the odometry progress (`along_track`, the one place that chooses). Not wired to
  a running node yet: the Basic adapter supplies no route cursor and no confirmed sign, and the
  Crosswalk handler still reads the stop line's camera distance only to know the intersection mark is in
  view. T9 supplies the expected stop and the sign.
- **Route cursor hook** (`route_cursor.hpp`). `RouteCursor` (edge ID, distance along it, `route_s_m` along the whole route so the two passes of an edge differ, and the matcher's status) is
  the one input a route-following handler reads (`HandlerInput::route`). `route_cursor_from_progress` (`route_progress_cursor.hpp`) turns the course matcher's
  `RouteProgress` into it (no cursor while uninitialised or lost); no handler is handed it until T9. `sim_route_driver` (a test driver) refuses to start outside a Simulation session through the shared [sim guard](../uamc_sim_guard/README.md); it stays here because it uses the practice driving library, and goes at T9. Mission does not estimate
  position, and Qualification and Basic have no route.
- **Decision record** (`/mission/decision_record`, `DecisionRecord`). One per tick while a
  run is active, for both tasks: every live handler's proposal and the arbiter's choice (see
  [interface control](../../../docs/design/interface-control.md#decision-record-t4)).
  Recorded and replayed. `TaskState.handler` names the handler that owns the phase. The
  ticks on which the car holds before any handler runs (Basic waiting for the tracker,
  Qualification waiting for a lane) are recorded too, with a `run` proposal carrying the
  reason; no `TaskState` is published for them.
- **Publishing** (`task_state_publisher.hpp`). `TaskStatePublisher` is the one publisher of
  `/mission/task_state` and `/mission/decision_record` for both tasks. It owns the epoch (a
  new one begins when the phase or hold differs from the previous tick's; Qualification's
  `phase_id` is 0, so it counts hold changes), so a state and its record always agree.
  Source names are the task definition's (`Source`), not literals.
- **Bypass side** (`course_context.hpp`). The bypass passes on the side of oncoming traffic:
  left for keep-right (today's courses), right for keep-left. The value is read from the
  course snapshot's traffic side (`make_practice_mission(options, CourseContext)`), never
  from a parameter. The existing Basic and Qualification scenes have no course file yet, so
  the default context means keep-right and the bypass is left, as before. The mirrored
  geometry (`BypassGeometry::side`) is unit-tested; no scene exercises the right-hand pass yet.

A task is chosen by its definition: mission refuses a task it does not know, and decides
whether it loads a bypass tracker and which course policy runs from the handler list, not
from the task name.

## Tracking through the seam

Lane following and the Basic bypass share one function, `track_reference`, which
turns points into a tracker call. A `ReferenceAdapter` (`reference_adapter.hpp`,
no ROS) builds the `ReferencePath` in the frame the tracker declares. A body-frame
tracker (pure pursuit) gets the points as they are. An odom-frame tracker (the
[Nav2 host](../uamc_tracking_nav2/README.md)) gets them transformed through
`odom -> base_link` at the lane's image stamp, with the pose, speed and yaw rate
from `/odometry/filtered` as the `TrackerState`; missing odometry is
`PoseUnavailable`, and `odometry_trusted` is the odometry's age within
`sensor_timeout_s`. Mission creates its TF listener only for an odom-frame tracker.
One TF buffer serves both instances.

**Sim route driver (T5, simulation only).** `RouteDriver` (ROS-free, `route_driver.hpp`) and the node `sim_route_driver` move the car along a course route through this seam for the course matcher's sim check ([bringup](../uamc_bringup/README.md#course-matcher-sim-check-sim-only)). They steer from the true pose, publish `/sim/cmd_vel` directly, have no authority, hold rules or behaviour, and refuse to start unless the session file says `Simulation`. Not the car's driver. `route_driver_test` drives the real route in a kinematic loop (worst cross-track error under 12 cm, offset odom frame).

`ReferenceAdapter::adapt_course` (T2) is the same seam for a route reference:
it slices `[s, s + length]` out of an `uamc_course::ArcLengthPath`, transforms it
from the course frame by an `OdomFromCourse` pose (and then to the body frame
for a body-frame tracker), cuts the window where forward becomes reverse, and
refuses a stale, empty or untransformable window like `adapt`. Only the sim route driver
calls it so far; T9 onward drive the route from mission, with `s` and the transform from the course matcher (T5).

Behaviour that differs only for an odom-frame tracker:

- **Lead tolerance.** Images arrive at 10 Hz and odometry about every 34 ms, so an
  image stamp can lead the newest `odom -> base_link` transform. The lookup uses the
  newest transform when the stamp leads it by at most 50 ms (under 1 cm of pose
  error at 0.16 m/s); a larger gap is refused. The bypass's points are stamped now.
- **Status reason.** In the Qualification path a failure to track becomes
  `MissionStatusV2.reason` `Cannot track: <reason>` and is restored to
  "Tracking camera lane" on recovery. The Basic course does not surface it
  (`decision.reason` is authoritative there); mission logs each change.
- **Startup hold (Basic).** The host's costmap activates in the background (about
  2.5 s), so the first ticks of a run can have no steering. While the tracker fails
  on a lane that is current and valid and has not steered yet in this run, Basic
  holds at zero speed. The hold ends at `tracker_startup_hold_s` (default 10 s) after
  the run was admitted: the run then faults with `Tracker not ready at the startup
  deadline: <reason>`. A new run starts with no hold and no cannot-track reason from
  the one before.
- **`SteeringHold`.** After the tracker has steered, a tick on which it fails (a
  transform that has not caught up with a fresh lane) keeps the last steering for
  `sensor_timeout_s`, but only while the lane is current and valid. A stale or invalid
  lane is never held: it is lost evidence at once, as on `lane_steering`. A persistent
  failure outlasts the hold and faults as before. `BasicCourse` keeps its own hold for
  the bypass, used on the same terms (a failed tick while the lane steering exists).

## Sensor health gate (car)

On the car the odometry is only as good as the sensors behind it, so mission can require the
bridge's diagnostics before it trusts `/odometry/filtered`. Both parameters default to off, so the
simulator (which has no bridge) and the current launches behave exactly as before and mission does
not even subscribe to `/diagnostics`.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `required_diagnostics` | `[]` (off) | Exact `DiagnosticStatus.name` values that must all be healthy, for example `["vehicle_link: imu topic status", "vehicle_link: wheel topic status"]` (standalone `sensor_bridge` publishes `sensor_bridge: ...` instead; the names are configured, never hardcoded). |
| `diagnostics_max_age_s` | `3.0` | How long ago a required status may last have been received. The bridge's updater reports once a second, so this tolerates two lost reports. |

`TrackerState::odometry_trusted` becomes the odometry's age within `sensor_timeout_s` **and** every
required status having been seen, its newest report being OK, and that report having been received
within `diagnostics_max_age_s`. Only OK is trusted: WARN means the stream rate or content is
outside its limits, ERROR means it is broken, STALE means the reporter lost it, and any of those
makes the pose a guess. Age is measured from receipt on the node's steady clock, because
`/diagnostics` carries one array stamp and a status that stops arriving must age out regardless of
the publisher's clock (the [interface control](../../../docs/design/interface-control.md) rule:
ROS time for source age, steady clock for local receipt). The newest report of a status wins, so
trust recovers as soon as fresh OK reports arrive.

When distrusted, an odom-frame tracker takes its existing "pose unavailable" path, and the reason
names the failing status, for example `Cannot track: odometry not trusted: diagnostic
'vehicle_link: wheel topic status' is WARN` (`... not received`, `... is too old`). It is shown in
`MissionStatusV2.reason` like other tracker reasons, and Basic's startup hold and `SteeringHold`
apply as for any tracker failure. Motion authority is unchanged. A body-frame tracker
(`lane_steering`, the default pure pursuit) never reads odometry, so this gate does not affect it.
The decision lives in `DiagnosticTrust` (`diagnostic_trust.hpp`, no ROS).

A body-frame tracker never sets the reason, so the default pure-pursuit path keeps
its existing texts and timing. `DriveLimits` (`task_policy.hpp`: cruise speed, stop
distances, standstill speed and dwell) are the speed and stop-hold limits shared by
the Qualification and Basic policies; they are not tracker settings. Mission
chooses speed and holds, and the tracker supplies steering only.

## Basic bypass tracking

The mission retains the clearance-checked lane-frame path and departure anchor.
It checks a fresh lane fit against the path's expected alignment and transforms
those same path points into the observed vehicle frame only inside the existing
drift bounds. Measured rear-axle travel approximates progress along the path;
it is not a global pose estimate. The bypass plans its swerve and proves the
footprint and lane containment (`BypassReference`, `bypass.hpp`) before any
tracker is asked. Its re-anchored points then go through the same reference
adapter as the lane path to the tracker selected for the bypass: parameter
`bypass_tracker` (a pluginlib class, default `uamc_tracking/PurePursuitTracker`),
with `bypass_tracker_parameters_file` for the Nav2 host. It is a separate
instance from the lane's (named `bypass`, so a host runs as `/tracker/bypass`
and `/tracker/bypass_costmap`) with a fixed 0.35 m lookahead for the supported
Basic practice profile; the shared lane and Qualification lookahead remains
unchanged. An odom-frame bypass tracker reads the same odometry and transform
tolerance as the lane tracker, and a single missed tick while driving the
bypass keeps the last steering for the sensor timeout (`SteeringHold`); a
persistent failure is still lost evidence. Qualification loads no bypass
tracker. This simulation setting does not validate other geometry or physical
operation.

The intersection and crosswalk right of way come from `/perception/zones` (`ZoneObservation`,
T8f-c): the zones named by `course_intersection_zone_id` and `course_crosswalk_zone_id` (required
for Basic, no default; the session's Basic scene names them), paired with the course-feature image
in `meta.inputs[0]`. An absent zone is an area not observed. Clear, occupied and unknown are the
one `uamc_assessment::Coverage` (mission's own `CourseCondition` is gone).

The route tasks' rules are required session parameters with no code default too, from
`uamc_bringup/config/route_rules.yaml` (the launch records the same values in `session.json` as `route_rules`, and
`score_intermediate` reads them there): `crosswalk_release_window_m` and `route_margin_m` for every route task, and for a task with a
bypass `route_bypass_hold_distance_m`, `route_bypass_offset_m`, `route_bypass_length_m`,
`route_bypass_shift_out_end_m`, `route_bypass_return_start_m` and `route_bypass_aligned_lateral_m` (the return
tolerance). The pure-logic types keep their struct defaults for unit tests; the node never falls back to them.

Every Basic number (`basic_*`, `course_intersection_length_m`, `course_crosswalk_length_m`,
`course_pair_max_skew_s`, `paint_center_spacing_m`, the two permissions) is a required session
parameter with no code default, and `BasicLimits` has no default values (T8f-c, audit finding 1):
the session's Basic scene (derived from the Basic practice course and its manifest `uamc_sim/config/course_basic.json`, through the effective session)
is their one source, and a launch that leaves one out fails when the node starts. The finish band
is read under the parameter names the task definition gives it (`TaskDefinition::finish`), the
same names motion authority reads. Tests take their numbers from `test/basic_test_session.hpp`
and `test/basic_test_parameters.hpp`.

The first bypass state preserves the checked lane image and scan for departure
proof. Later bypass states reference independently current course-feature and
scan observations; their coverage is still the departure assessment, not a new
full-path clearance claim. Motion authority continues to require matching live
observations and independent stopping evidence.

The [interface control document](../../../docs/design/interface-control.md#if-run)
defines run identity and outcomes. The
[verification gate](../../../docs/design/verification-validation.md#first-increment-acceptance)
defines scoring. This package implements a simulation profile only.

## Task state (`/mission/task_state`)

Mission publishes a generic `TaskState` for both tasks, replacing `/mission/basic_state`.
Basic publishes one every tick (idle states, with no run identity, included); its
`phase_id` is the Basic phase number, `epoch` counts phase or hold changes, and
`sources` names the camera and scan the decision used, and `finish_status` is `IN_BAND` only
while the stop-at-finish phase holds with the marker inside the declared window (otherwise
`NOT_REACHED`, and `PROVEN` once finished). Qualification publishes one
during a run (phase from the arbiter's narrative, `epoch` counts hold changes);
authority does not join it. Motion authority consumes the Basic state, the scorer reads
it, and archived recordings keep their `BasicStateV2`.

## Route wait give-up (B10)

For simulation routes, `route_hold_give_up_s` is 75 ROS seconds in the practice
launch, 0 off at the unwired node, bounded to 0–3600. One continuous selected
Wait owned by signal, crosswalk, stop line, roundabout, bypass, lane obstacle or
parking is timed; an owner change, release, ineligible tick or clock regression
resets an unexpired interval. The last reason may change without resetting the
same wait. Release wins at the boundary. Expiry latches `Hold give-up: <reason>`
and requests a fault, never a different bay, permission to move or completion.
It does not cover authority vetoes or general simulator stalls. The independent
steady authority deadline, when enabled, covers all run phases.
