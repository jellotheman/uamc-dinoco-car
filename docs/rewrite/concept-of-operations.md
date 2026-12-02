# UAMC concept of operations

## Purpose and scope

UAMC is a small autonomous car for marked, controlled courses. An operator
chooses a task. The car uses onboard observations to follow the lane, decide
when it can proceed and recognize the task's finish. A local practice lane
has one way forward. A course with several legal exits also needs a route.
The full competition adds traffic rules, parking and interactions with moving
objects. The [event mapping](README.md#event-mapping) identifies which round
needs each capability and which rules the organizer still has to supply.

**First working simulation.** A teammate opens the default practice session,
sees the simulated car ready and disarmed, arms it and presses Start. The car
follows a marked straight and curve, approaches a stationary obstruction and
stops with clearance. The display shows why it stopped and confirms completion
after measured standstill. The car stays disarmed. The teammate can open the
recording or repeat from the same start. A Stop control is available throughout.

**First-increment acceptance.** Repeat that run, measure where the car drove
and stopped, and deliberately interrupt it. The operator must be able to tell
a successful finish from a cancellation or the loss of a required input. The
[verification matrix](verification-validation.md) defines the additional
fault, replay and profile checks. Physical qualification is a later
demonstration on the team's track after vehicle commissioning.

The earlier prototype recorded a simulated obstacle finish on its practice
course and an invalid-lane abort on the provisional full-course start curve.
These give the team two outcomes worth reproducing and explaining. Its
successful practice log did not measure clearance to the lane boundaries.
[Prior simulation evidence](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md#competition-reference-and-photo-informed-vehicle-2026-11-29)

## People, operating environment and inputs

| Who | Responsibility |
| --- | --- |
| Operator | Verifies the selected setup, starts a ready run, observes progress, stops it when needed and recovers the car. |
| Vehicle technician | Verifies the controller, firmware, wiring, feedback, power protection, calibration and independent emergency cutoff before enabling physical motion. |
| Developer | Builds repeatable scenes, diagnoses runs and records which build and environment demonstrated each behavior. |
| Course provider | Supplies the layout, permitted movements, start and finish conditions and any assigned route. The team supplies these for practice. |
| Event officials and team leader | Officials inspect and judge the entry and set intervention and restart procedures. The team leader submits qualification evidence. |

One person can fill several roles. The course needs a clear preparation and
recovery area. Markings, lighting, surface, turns and visibility affect where
the car can drive. Record the relevant conditions for each evaluated task.
The first simulator scene supplies the start pose, lane boundaries, obstacle
position and finish condition as defaults. A routed trial can use team-defined
instructions until the organizer releases the official layout and route data.

## Modes and authority

| Operating context | Who may move the vehicle |
| --- | --- |
| Sensor setup | The technician can capture observations with physical output disabled. |
| Manual commissioning | In a controlled area, an operator actively holds manual permission for the selected input. Releasing permission or losing fresh manual input withdraws motion. |
| Autonomous vehicle run | After arming and starting, the onboard system directs the car. The operator can stop it. An independent physical cutoff remains available if software or communication fails. |
| Simulation | The same task and motion-permission rules drive the simulated car using a labeled simulation profile. |
| Replay | The team inspects or reprocesses a saved run in isolation from physical actuation. |

**Ready** means the selected run has its prerequisites. **Armed** permits
a subsequent Start. No autonomous motion is allowed until that Start succeeds.
The task decides the intended movement. Independent motion authorization can
withhold it even while the task requests forward motion, for example when its
path is obstructed or a required observation expires. Change between manual
and autonomous control at confirmed standstill while disarmed.

| What the operator sees | What happens next |
| --- | --- |
| Waiting | A continuing task is healthy and holds for a course condition such as an occupied crossing. It can resume once current observations, the rule and motion permission allow it. |
| Completed or cancelled | The task has ended with its result recorded and the car disarmed. A new run needs a new arm and Start. Cancellation can be accepted while the car is still slowing. |
| Fault or emergency stop | Motion permission is withdrawn. Clear the cause, confirm standstill and readiness, reset explicitly, then arm and start a new run. |
| Live status unknown | The operator has lost current evidence of progress, permission or motion. The display identifies the missing information. A previously confirmed run result remains available as history. |

## Operating scenarios

### Prepare, start and close a run

After installation, one documented entry point opens a practice session with
its defaults, live operator view and recording. The view identifies simulation,
the selected task and whether the car is ready. A missing prerequisite leaves
it disarmed with the blocker visible. The operator uses that view to arm, start
and follow the run. Scene overrides, headless execution and developer tools
are optional. Routine operation needs no second terminal or individual
service calls.

The normal Stop control withdraws permission for the current run even when the
view reopens mid-run. If Stop is accepted before the run ends, the result is
cancelled. The view shows the confirmed run result, current permission and
measured motion as each becomes known. A delayed response is visible as pending
or unknown, and Stop remains accessible if status expires. A click cannot establish
standstill. At the end the operator can find the saved run and return to the
default starting conditions. On the actual course the operator first positions
the car, checks the area and follows the applicable start and recovery rules.

### Follow a lane and stop at an obstruction

The car makes progress along a marked straight and curve and stays inside the
lane. It approaches the in-path obstruction, slows and stops in the practice
task's declared clearance range. A nearby object outside the swept vehicle
footprint should allow continued progress. A successful finish requires
fresh evidence of the obstruction and standstill. Removing the obstacle
after completion leaves the car disarmed. Losing lane or obstacle observations
during approach produces a fault, even if the car happens to stop near the
obstruction.

### Drive a course with stops, crossings and a static obstruction

In the Basic Heat the finish lies beyond the traffic events. The car stops
before a stop-sign intersection, then enters when the stop rule, right of
way and observed clearance allow it. At a pedestrian crossing it waits
outside the occupied area, then continues when clear. At a static obstruction
it takes a permitted, observed-clear path out and back into its lane. If
there is no permitted clear route, it holds or ends with a visible reason.
A healthy wait preserves progress. Clearing an obstruction can allow a
continuing task to proceed.

### Follow a route and park

On an assigned route, the car waits at a signal until its movement is
permitted and there is space to enter. It yields at a roundabout, takes the
assigned exit and approaches the designated parking area. It finishes after
reaching measured standstill within the bay's required position. An uncertain
exit or unavailable bay causes a hold or an explained early end.

### Complete a combined course

The car handles the earlier events in course order as one task, retaining
its route and progress through traffic waits. It obeys applicable speed
zones. The operator can locate each scored maneuver and any intervention
in the saved run. The result identifies the finish or where and why the
task ended early. When a task has an enforced deadline, expiry withdraws
permission and records the progress reached.

### Respond to moving traffic and a changed course rule

The car adjusts its speed for moving traffic. It passes a slower object only
where the rule permits it and the observed gap allows a pass and safe return.
Otherwise it follows or stops behind the object. A rehearsal restriction
can close one exit and leave another legal route. Apply the announced event
rule when known and develop and test any additional behavior it requires.

### Handle an interrupted run

A healthy observation can show a traffic condition whose right of way is
uncertain. The car waits. Loss of a required sensor, estimate, motion request
or controller link during a drive withdraws motion permission and identifies
the fault. Restoring the signal alone leaves the car disarmed. On the vehicle,
loss of the host link triggers a local stop. The operator also has an
independent physical cutoff. Before recovery, confirm actual standstill
and the event's permission to intervene or restart.

### Rehearse, investigate and confirm a fix

The operator can watch the car's position and heading relative to the lane
and obstruction alongside run status. For diagnosis the developer can inspect
the camera image, scan, detected lane and intended path, vehicle footprint,
and requested, authorized and measured motion at the time of a stop. Label
the estimated trail and independent simulator measurement so a reviewer can
tell where the car thought it went and where it drove. The prototype's
follow-car and overhead views and camera/lane overlays are useful examples.
[Prior visual workflow](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/operation.md#inspect-data)

Use the recording to identify the first relevant change, such as a disappearing
lane observation while commands were still arriving. Replay can show how a
changed computation responds to the same observations. Rerun the scene to
see how the changed decisions affect the car's motion. Record the build,
settings, environment and outcome for the check.

## Operating constraints and open decisions

- Physical motion depends on verified controller, installed firmware, wiring,
  feedback, calibration and independent cutoff. Once vehicle access returns,
  begin with output-disabled inspection and sensor recording. Bench and vehicle
  evidence must establish the real motion and stopping envelope before an
  autonomous course trial. [Vehicle commissioning evidence](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/vehicle-commissioning-checklist.md)
- The current car has no wheel odometer. The first simulation can use labeled
  simulated motion feedback. Rehearse with the expected camera, LiDAR and IMU
  inputs and document any missing capability. Physical standstill needs a
  genuine observation with demonstrated accuracy.
- Confirm official layouts, routes, permitted operator actions, qualifying
  evidence and maneuver criteria against the organizer's instructions.
  [Event mapping and external dependencies](README.md#event-mapping)
