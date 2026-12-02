# UAMC concept of operations

Operating concept, 2026-11-30. This describes the intended operation of the
full vehicle and its development tools. The [rewrite index](README.md) maps the
run scenarios to delivery milestones and tracks implementation and evidence.

## Purpose and scope

UAMC is a small autonomous vehicle for marked, controlled courses. It follows
lanes using onboard observations, obeys the rules of the selected course,
handles obstacles, and finishes the assigned task. A task can be as short as
following a visible lane to a controlled stop. A larger task can include route
choices, interactions with traffic, and parking. The development team can
rehearse the same behavior in simulation and inspect a failed attempt from a
recording. The competition is a target deployment of this system, with its
own course, operating restrictions and judging criteria.

The earlier prototype completed a practice obstacle stop in simulation and
aborted when it lost its lane estimate on the provisional full-course start
curve. These are reference runs for repeatable practice and for diagnosing
loss of a required input. The team reports physical operation with the separate
Dinoco program. The ROS system still needs commissioning on the car.
[Prior simulation evidence](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md#competition-reference-and-photo-informed-vehicle-2026-11-29)

## People, operating environment and inputs

| Role | Responsibility |
| --- | --- |
| Operator | Chooses the intended course and task, prepares and starts the run, watches readiness and outcome, and can stop the car. During autonomous driving the car makes motion decisions onboard. |
| Vehicle technician | Inspects the chassis and emergency cutoff, checks wiring and feedback, and verifies geometry, calibration and the firmware in use before enabling physical motion. |
| Developer | Prepares practice scenes, repeats and diagnoses runs, and records what the current build has demonstrated. One person can fill multiple roles. |
| Course provider | Supplies the layout, start and finish conditions, permitted movements, and any assigned route. On a practice course the team fills this role. For an event it uses the organizer's information. |
| Event officials | Inspect the entry, judge the run and decide what start, intervention and restart procedures apply. The team leader handles submissions. |

The operating area is a controlled model road course with room for preparation
and recovery. The intended cases include lane markings, straights,
curves, junctions, crossings, signals, obstacles and marked parking areas as
the task calls for them. Record the surface, lighting, markings and starting
conditions when they affect a run. Course drawings and trials establish the
usable conditions, including marking visibility and any relevant changes in
grade or lighting. When a run reaches a condition the vehicle cannot handle,
the operator must be able to identify that outcome and recover it safely.

For lane following, the operator supplies a start and an intended finish
condition. A task that offers a choice of exits also needs route guidance or
an agreed course rule for making that choice. The organizer's course data may
be a map, route instructions or another published format. A practice track
can use team-defined information. The supported route input will be selected
when that information is available and the first routed task needs it.

The physical system depends on the onboard computer, sensors, vehicle
controller, power and an independent emergency cutoff. The operator can see
readiness, current activity, reasons for a stop and the run outcome. The
support environment includes a development host, simulation, visualization,
recordings and a place for sensor and actuator checks. Before a timed event,
the team checks the permitted way to start, what monitoring is allowed, and
what evidence it may collect. The car's driving decisions remain onboard.

## Modes and authority

| Mode | What the team does | Who may move the vehicle |
| --- | --- | --- |
| Sensor and vehicle setup | Inspect live signals, power and readiness with the car disarmed. | Movement stays disabled. |
| Manual commissioning | In a controlled area, the technician checks steering response, stopping and feedback after the applicable checks. | One operator actively holds permission for manual motion. Releasing it or losing fresh manual input ends motion. Emergency cutoff retains priority. |
| Autonomous vehicle run | The operator confirms readiness and starts the selected task. The car reports the active behavior and outcome. | The onboard system controls driving within the active task and motion authorization. The operator can cancel or use the cutoff as appropriate. |
| Simulation | Select a scene, spawn the vehicle, and observe or record the same type of task. | The simulator moves the simulated car. Simulator truth can measure the result independently of its sensor inputs. |
| Replay | Inspect a recording or reproduce a computation from recorded inputs in an isolated session. | Movement on the physical car stays disabled. |

Readiness, arming and task start are separate decisions. Arming permits the
selected mode to request motion. Task start begins an autonomous run. A task
decides where to go and when to wait or finish. Permission to move is checked
independently and can be withdrawn during any of those activities. The selected
command and its required observations must remain current. Continuing to issue
commands from an older path cannot renew those observations. The operator
switches between manual and autonomous control with the car stopped and
disarmed. [Planning/control comparison](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/planning-control-comparison.md#stop-wait-and-resume) ·
[Code quality review](https://github.com/jellotheman/uamc-dinoco-car/blob/cdfd243aa8ab7cd321dbcd38f0f2fba7c188bc9e/docs/development/code-quality-review.md#order-impact-and-preservation-gates)

| Stopped outcome | What happens next |
| --- | --- |
| Waiting | The active task has a valid reason to hold, such as an occupied crossing. It can continue once the condition clears, current observations support the next movement, and authorization remains valid. |
| Completed or cancelled | The task ends and the car returns to a disarmed state. A new run requires a new start after arming. |
| Fault or emergency stop | Movement permission is withdrawn. The operator identifies and clears the cause, confirms standstill and readiness, then explicitly resets before another attempt. |

## Operating scenarios

### Prepare, start and close a run

The operator selects a course, task and starting position. In simulation this
selects the world and initial conditions. On the car the operator checks the
course is clear for preparation, verifies the setup and places the car at the
start. The system identifies the selected mode and reports readiness or the
reason it is blocked. The operator checks that the reported setup matches the
intended run, arms the car when ready and starts the task when permitted. If
the prerequisites are missing at startup, the car stays disarmed and reports
what is missing.

During motion the operator can tell whether the car is driving, holding for
traffic, finishing or faulted. At the finish the car stops and reports what
ended the run. If a task has a time limit and the run runs out of time, it ends
with the progress and reason recorded. The operator makes the car safe to
recover and retains the run result and recording when available. The record
identifies the course, task and settings so a teammate can inspect or repeat
the run.

### Follow a lane and stop at an obstruction

The car enters a marked lane, follows it through a straight and a curve, and
detects a stationary obstruction in its path. It slows and stops with
clearance. In a task whose finish condition is an obstacle stop, it reports
completion after standstill is confirmed. The operator can see whether the
car stopped for the obstacle or due to a fault. A continuing task can hold
for clearance or take a permitted bypass when the course and observations
support that maneuver. The chosen task defines which of these outcomes applies.
In the obstacle-stop task the car stays disarmed if the obstacle is removed
after completion. The operator can recover the car and repeat from the start.

### Drive a course with stops, crossings and a static obstruction

The operator starts a course task whose goal is to reach the finish. The car
follows the lane to a stop-sign intersection and stops before entering it. It
proceeds once the stop rule is satisfied and right of way and clearance are
established. At an occupied pedestrian crossing it waits before the crossing
and continues when clear. An unconfirmed movement keeps the car waiting.

When it encounters a static obstruction, it slows or stops. If the task permits
passing and a clear path out and back is available, the car passes and resumes
lane following. If the obstruction clears, the car can continue under the
task's rules. If it cannot safely proceed, it holds or ends the attempt with
the reason visible. It reports completion only on reaching the task's finish
condition. The operator can tell which events caused the car to wait and
which state it ended in.

### Follow a route and park

The operator selects a route that ends in a marked parking bay. After start,
the car follows the selected route to a signalized intersection. It stops
when the signal prohibits entry, waits for permission and available space,
then continues along the intended movement. At a roundabout it yields as
required, enters when clear and takes the assigned exit. It follows the lane
to the parking area, identifies the intended bay and checks clearance before
parking. The car reports success after it is stopped in the required position.
If the intended exit is uncertain or the bay becomes unavailable, it holds
or ends the task with a reason visible to the operator.

### Complete a combined course

The operator starts one task that combines the earlier maneuvers. In a
representative practice run the car checks a stop sign, yields to a pedestrian,
handles a static obstruction, waits at a signal, chooses the roundabout exit
and parks. A course may define a different order or finish condition. The car
retains its route and current activity through a traffic wait and applies the
local rules again when it reaches another event. If the course defines speed
zones, it observes each applicable limit. The operator sees progress and an
end result for the whole run. Individual maneuvers and any intervention are
recorded for review. If a task ends early, the record identifies where and why.

### Respond to moving traffic and a changed course rule

The operator starts a combined course with a published restriction. In a
practice example, a closure makes one exit unavailable and the selected task
uses another allowed movement. On the way, the car encounters a slower moving
object. It adjusts its motion to the available space. It passes only when the
course permits it and the observed gap allows the maneuver and a safe return.
Otherwise it remains behind or stops. It continues the selected route and
finishes under the same completion rules as the combined course. Review the
record to see how it respected the restriction and why it passed or held.
An event's actual surprise rule will determine the maneuver to rehearse and
validate. A rule outside the demonstrated capabilities needs a separate check
before use.

### Handle an interrupted run

The car may hold when a signal or right of way is uncertain while the system
is otherwise healthy. Loss of a required sensor, lane or position estimate,
command, or controller link during a movement ends driving and reports the
reason. A vehicle-side stop must still take effect if the command link is
lost, and the independent emergency cutoff remains available if software or
communications fail. After operator cancellation or a fault, the operator
can confirm that the car stopped before recovering it. If status is lost, the
operator's display shows the outcome as unknown until it can be established.
Another attempt starts only after the applicable recovery checks and any
permission required by the course rules.

### Rehearse, investigate and confirm a fix

A developer selects a small, repeatable practice scene, launches it from a
documented entry point, and verifies the configuration shown at startup. The
developer can run with a visual display or run the same scene headlessly.
Useful views show the relevant sensor observations, lane or intended path,
estimated pose when available, and the active behavior. They distinguish
requested, authorized and measured motion. A missing or stale status is
shown as unknown. For an unexpected stop, the record shows which condition
blocked motion and what was observed at the time. Reset the scene and traffic
to their starting conditions to repeat the same case. The developer can
inspect the relevant signals live or replay them separately from the vehicle.
[Prior operation and diagnostic workflow](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/operation.md#inspect-data)

Replay can reproduce how software handled recorded inputs. Simulation can
show how changed decisions affect motion in a repeatable world. Vehicle
commissioning checks actual sensing, stop behavior, feedback, power and the
cutoff. The team repeats the affected scenario on the appropriate platform
and records that platform with the evidence. In simulation, compare the
estimated position and planned path with the simulated vehicle's observed
motion when evaluating course clearance. A displayed odometry trail alone
does not establish where the vehicle actually drove. Save the inputs,
configuration, result and the reason for any intervention with each run used
as evidence.

## Operating constraints and open decisions

- Pi access is pending. Start with sensor-only acquisition and recording when
  access is available. Physical driving depends on evidence from the installed
  firmware and wiring, measured geometry and calibration, genuine feedback,
  neutral at startup and on link loss, and an independently working cutoff.
  [Prior commissioning checklist](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/vehicle-commissioning-checklist.md)
- The car currently has no wheel odometer. The initial vehicle profile needs
  to run with the available observations. Pose or speed estimated from
  integrated IMU acceleration can drift. Confirm the accuracy available for
  each type of task and obtain independent evidence before depending on that
  estimate for motion or standstill decisions. The lack of verified feedback
  can block a physical motion mode while simulation and sensor capture proceed.
- Confirm the official course inputs, start procedure, allowed operator
  actions and maneuver criteria for the event. The [event mapping](README.md#event-mapping)
  tracks rule questions separately from the operating behavior above.
