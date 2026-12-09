# UAMC concept of operations

## Purpose and scope

UAMC is one autonomous RC car for marked, controlled courses. A teammate
selects a course, a task and any assigned route before the run. The car
uses onboard observations to follow lanes, choose permitted movements, handle
traffic and obstacles, and recognize the declared finish. The competition
builds from a practice-track lane and obstacle stop to a full urban circuit
with intersections, crossings, parking and moving traffic. A practice task
uses the same run workflow and can exercise a single part of that circuit.

On a combined run the car might stop at a stop sign, wait for a crossing
to clear, bypass a static obstruction and resume lane following. It then
uses its assigned route through signals and a roundabout, observes any
speed zones and performs the designated parking maneuver. The operator sees
the current part of the task and why the car is driving, holding or stopping.
Course waits and maneuver handoffs preserve the active run, including its
route and progress. The run closes once at the declared finish or when an
early stop ends the task. In the final the same circuit also exercises
moving traffic and an announced rule. The organizer supplies the actual
event sequence and procedures. [Event mapping](README.md#event-mapping)

## People, operating environment and inputs

| Who | Responsibility |
| --- | --- |
| Operator | Verifies the selected setup, starts a ready run, observes progress, stops it when needed and recovers the car under the applicable procedures. |
| Vehicle technician | Verifies the controller, firmware, wiring, feedback, power protection, calibration and independent emergency cutoff before enabling physical motion. |
| Developer | Builds repeatable scenes, diagnoses runs and records which build and environment demonstrated each behavior. |
| Course provider | Supplies the layout, permitted movements, start and finish conditions and any assigned route. The team supplies these for practice. |
| Event officials and team leader | Officials inspect and judge the entry and set intervention and restart procedures. The team leader submits qualification evidence. |

One person can fill several roles. Each task identifies its course and
starting condition, any route or bay assignment, the applicable rules and
the criteria for finishing. The local practice lane has one way forward.
A task with a choice of legal exits also specifies the intended route.
Markings, lighting, surface, turns and visibility
affect where the car can drive. Record the relevant conditions for each
evaluated task and keep the preparation and recovery area clear. Practice
uses team-defined layouts and rules. Use the organizer's layout, legal
movements and judging criteria to prepare the event run once supplied.

## Modes and authority

| Operating context | Who may move the vehicle |
| --- | --- |
| Sensor setup | The technician can capture observations with physical output disabled. |
| Manual commissioning | In a controlled area, an operator actively holds manual permission for the selected input. Releasing permission or losing fresh manual input withdraws motion. |
| Autonomous vehicle run | After arming and starting, the onboard system directs the car. The operator can stop it. An independent physical cutoff remains available if software or communication fails. During a timed event, the officials' procedures govern operator actions and live remote driving is prohibited. |
| Simulation | The same task and motion-permission rules drive the simulated car using a labeled simulation profile. |
| Replay | The team inspects or reprocesses a saved run in isolation from physical actuation. |

**Ready** means the selected run has its prerequisites. **Armed** permits
a subsequent Start. Autonomous motion requires that Start to succeed.
The task decides the intended movement. Independent motion authorization
can withhold it while the task requests motion, for example when the path
is obstructed or a required observation expires. Change between manual and
autonomous control at confirmed standstill while disarmed.

| What the operator sees | What happens next |
| --- | --- |
| Waiting | A continuing task remains active and holds for an unresolved course condition such as an occupied crossing. It can resume once current observations, the rule and motion permission allow it. |
| Stopping for the finish | The task has reached its finish conditions or is confirming them. The qualification task completes only after fresh evidence of the obstruction, measured standstill and withdrawal of motion permission. |
| Completed, cancelled or timed out | The task has ended with its result recorded and the car disarmed. If cancellation is accepted while the car is still slowing, the view continues to show measured motion separately. Every new run needs a new arm and Start. |
| Fault or emergency stop | Motion permission is withdrawn. Clear the cause, confirm standstill and readiness, reset explicitly, then arm and start a new run if allowed. |
| Live status unknown | The operator has lost current evidence of progress, permission or motion. The display identifies the missing information. A previously confirmed run result remains available as history. |

## Operating scenarios

### Prepare, start and close a run

1. Open the session and check the environment, selected vehicle profile,
   course, task and starting condition. For a routed run check the assigned
   route, bay assignment when used and applicable rules. On the actual
   course position the car, check the area and follow the officials' start
   procedure when applicable.
2. Wait for **Ready** while disarmed. If a prerequisite is missing, read
   the reason for the block in the same view. Select **Arm**, confirm
   acceptance, then select **Start** and observe progress. During a course
   wait, look for the active maneuver and reason for holding.
3. Use **Stop** to end an active run early. It withdraws permission even
   after the view reconnects or status expires. The view reports a delayed
   response as pending or unknown. An accepted Stop during the active run
   records cancellation. The result, permission and measured motion each
   become known from their own evidence.
4. Read the run result and find the saved evidence. Confirm standstill before
   handling the physical car, and follow the applicable recovery, intervention
   and restart procedures. Prepare the next start while disarmed.

For an ordinary practice run, one documented launch opens the default
simulation, operator view and automatic recording. The defaults select a
marked straight and curve, start pose, simulated vehicle profile and fixed
obstruction. Relaunch to restore the default setup. One terminal launches
the view, which provides all routine controls. Scene overrides, headless
use and detailed diagnostics are developer options.
[Practice delivery and verification](../guides/practice-simulation.md#first-working-simulation)

### Follow a lane and stop at an obstruction

The car makes progress along a marked straight and curve and stays inside
the lane. It approaches the in-path obstruction, slows and stops in the
practice task's declared clearance range. A nearby object outside the swept
vehicle footprint should allow progress. A successful finish requires fresh
evidence of the obstruction and standstill, and withdrawal of motion
permission. Removing the obstacle after completion leaves the car disarmed.
Losing lane or obstacle observations during approach produces a fault, even
if the car happens to stop near the obstruction. Physical qualification
demonstrates the task on the team's practice track after commissioning.

### Drive a course with stops, crossings and a static obstruction

In the Basic Heat the finish lies beyond the traffic events. The car follows
the lane and stops before a stop-sign intersection. It enters when the stop
rule, right of way and observed clearance allow it. At a pedestrian crossing
the car waits outside the occupied area, then continues when clear. At a
static obstruction it takes a permitted, observed-clear path out and back
into its lane. If a clear legal movement is unavailable, the car holds or
ends with a visible reason. Fresh clearance and authorization can allow a
continuing task to proceed from its waiting state.

### Follow a route and park

The Intermediate Heat adds signals, a roundabout and parking to basic
navigation. The car waits at a signal until its assigned movement is
permitted and there is space to enter. A fresh observation that leaves
the signal aspect unclear still calls for a hold. It yields at a roundabout,
takes the assigned exit and approaches the designated parking area.
Parking succeeds when the car reaches measured standstill in the bay's
required position.
An uncertain exit or unavailable bay causes a hold or an explained early
end. A task that declares parking as its finish completes there. For the
combined course, the organizer's layout and rules determine where parking
occurs and how the run proceeds afterward if more of the course remains.

### Complete a combined course

In the Semifinal the car handles the earlier events in course order as one
task with one Arm and Start. It retains its route and progress through
holds and resumes lane following or takes the next permitted movement as
the course requires. It obeys applicable speed zones. Earlier events,
including a parking maneuver, contribute their own outcomes. The task
finishes at the declared whole-course condition. If an enforced deadline
expires first, motion permission is withdrawn and the result records
timeout and last progress. The event scoring uses progress up to timeout
with no completion bonus. [Competition rules, PDF pp. 4, 6](README.md#references-for-design-decisions)

The operator can identify each scored maneuver and any intervention in the
saved run, and find where and why a run ended early. In back-to-back
rehearsals the operator returns to a known disarmed start, checks the
configuration and starts a new run. Each run produces its own result.
Confirm the competition's turnaround procedure and permitted handling
with officials.

### Respond to moving traffic and a changed course rule

The Grand Finale adds a moving-traffic and overtaking segment to the full
circuit. The car adjusts its speed for moving traffic. It passes a slower
object only where the rule permits it and the observed gap allows a pass
and safe return. Otherwise it follows or stops behind the object. After the
segment, it continues any remaining course elements in the same run.

A practice rule can close an exit and leave another legal route. Prepare
the car for the actual surprise rule when the organizer announces it at the
start of the day. Check that the car can apply the rule during the run,
including any additional behavior the rule requires. If the system has no
legal movement available, it holds or ends with an explained reason.
[Competition rules, PDF p. 4](README.md#references-for-design-decisions)

### Handle an interrupted run

A healthy observation can show a traffic condition whose right of way is
uncertain. The car waits. Loss of a required sensor, estimate, motion request
or controller link during a drive withdraws motion permission and identifies
the fault. Restoring the signal alone leaves the car disarmed. On the vehicle,
loss of the host link triggers a local stop. The operator also has an
independent physical cutoff. Before recovery, confirm actual standstill
and any event permission to intervene or restart.

### Rehearse, investigate and confirm a fix

The operator can watch the car's position and heading relative to the
course and see its active maneuver or reason for a hold. For diagnosis the
developer can inspect the camera image, scan, detected lane, intended path,
vehicle footprint, and requested, authorized and measured motion. Label the
estimated trail and independent simulator measurement so a reviewer can
tell where the car thought it went and where it drove. The prototype's
follow-car and overhead views and camera/lane overlays are useful examples.
[Prior visual workflow](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/operation.md#inspect-data)

Use the recording to identify the first relevant change, such as a disappearing
lane observation while commands were still arriving. Replay can show how a
changed computation responds to the same observations. Rerun the scene to
see how changed decisions affect the car's motion. Record the build, settings,
environment and outcome. The earlier prototype stopped at a practice
obstacle in simulation and aborted on invalid lane data at the provisional
full-course start curve. The practice log had no measurement of clearance to
the lane boundaries. [Prior simulation evidence](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/archive/simulation-validation.md#competition-reference-and-photo-informed-vehicle-2026-11-29)

## Operating constraints and open decisions

- Physical motion depends on verified controller, installed firmware, wiring,
  feedback, calibration and independent cutoff. Once vehicle access returns,
  begin with output-disabled inspection and sensor recording. Bench and vehicle
  evidence must establish the real motion and stopping envelope before an
  autonomous course trial. [Vehicle commissioning evidence](https://github.com/jellotheman/uamc-dinoco-car/blob/89ae81230bcb4816932c719d8505b7b6361460cc/docs/development/vehicle-commissioning-checklist.md)
- As of 2026-12-09 the car has an AS5600 encoder on the rear differential
  input. Fused with the BNO055 yaw rate, it gives `odom` → `base_link` and
  `/odometry/filtered` by dead reckoning, with no absolute position. A
  rolling local costmap in `odom` is advisory only. Practice can use labeled
  simulated motion feedback. Rehearse with the expected camera, LiDAR and IMU
  inputs and document any missing capability. Physical standstill still has
  no qualified source, and the filter cannot be it. It needs a genuine
  observation with demonstrated accuracy.
- Confirm official layouts, route and bay assignments, start, time and
  intervention procedures, maneuver criteria, and the final surprise rule
  against the organizer's instructions. An assigned route and a simulated
  scene can support rehearsal before those inputs arrive.
  [Event mapping and external dependencies](README.md#event-mapping)
