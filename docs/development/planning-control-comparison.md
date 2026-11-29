# Planning and control architecture comparison

Status: the source comparison below remains valid for its snapshot. Its
planning-owned FSM is an earlier candidate, superseded by the
[code quality review](code-quality-review.md): evaluate stock Nav2 reuse first,
allow local behavior in `control`, and defer a global planning package until
the task requires one. No implementation has been changed by either review.

Research snapshot: 2026-11-06. UAMC is the current working tree on branch v1,
with source baseline `57c1b87eeb9c2976d76950a504d202ae8e2cb2cf`;
[Simon Li AD main](https://github.com/simonli357/AD/tree/cb73d5ad6a407273e125e53a8b559687431cc6f0)
resolved to `cb73d5ad6a407273e125e53a8b559687431cc6f0`, unchanged from
the previously reviewed pin. This is source inspection, not a benchmark or a
hardware test. AD uses ROS 1 and a different vehicle and simulator; its
behavior and safety assumptions are not drop-in UAMC requirements.

## Findings

**AD's active FSM is in control, not its planning package.** The active
[controller launch](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/launch/controller.launch#L102-L105)
starts `control/controller`; its
[StateMachine](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L42-L52)
owns mission behavior, and the
[entry point](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L1799-L1835)
initializes sensing and optionally a camera before running it. AD's
[planning PathPlanner](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/planning/src/PathPlanner.cpp#L109-L155)
constructs a graph shortest path and interpolates it into state/input
references; it is not the FSM. This distinction describes the source, not a
recommendation to copy its boundaries.

UAMC's [lane planner](../../ros2_ws/src/control/uamc_control/lane_planner.py)
forwards a local perceived lane as a path. Its
[path controller](../../ros2_ws/src/control/uamc_control/path_controller.py)
uses [pure-pursuit-style geometry](../../ros2_ws/src/control/uamc_control/control_math.py):
select a lookahead point, compute steering from its relative position, and
reduce speed for curvature. With default parameters it selects the finite forward point nearest 0.55 m lookahead, computes steering as atan(2 L y / (x*x + y*y)) with L = 0.232 m, clamps it to +/-0.45 rad, and requests 0.30 / (1 + 2 |tan(steering)|) m/s; startup tuning or the real profile can change these values. It does not close a speed loop on measured feedback; it is not an MPC optimizer or global route planner.
AD's moving state instead calls its
[MPC solve and command output](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L1289-L1338).
MPC predicts a model over a horizon and optimizes control against references and
constraints; pure pursuit is a simpler geometric feedback rule. The additional
model, solver, compute and tuning dependencies do not by themselves establish
better performance for this course. Porting it requires compatible acados solver
and build dependencies, horizon references, coordinate frames, state estimates,
vehicle model and tuned constraints; these are not provided by the current
local-lane path contract.

AD's [PathManager](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/include/PathManager.h#L594-L601)
directly invokes its C++ planner despite the method name suggesting a service.
The controller also [modifies a route for overtaking](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L1185-L1192),
so its practical planning and control ownership overlaps. The C++ lane-following
state [only prints](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L1426-L1429);
a separate [image-center PD utility](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Utility.cpp#L937-L961)
exists, but source inspection found no active C++ caller. Parking also uses
[other control behavior](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L1508-L1514);
do not generalize the moving-state MPC finding to every mode.

## Responsibility map

| Responsibility | UAMC current owner | AD source analogue and distinction |
| --- | --- | --- |
| Sensor interpretation | [perception](../../ros2_ws/src/perception/README.md): calibrated camera to paired-boundary local path; scan and final steering to swept-corridor obstacle assessment, with invalid/stale outputs explicit. | [camera processing](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/perception/include/Perception.hpp) and [lane detector](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/perception/include/LaneDetector.hpp) include lane and sign/object processing; the systems use different sensors and interfaces. |
| Mission / behavior | [safety gate](../../ros2_ws/src/control/uamc_control/safety_gate.py) also hosts the Round 1 action and its run lifecycle. | [control StateMachine](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L1346-L1438) handles moving, intersections, signs, lights and parking as well as control. |
| Path planning | `lane_planner.py` forwards `/perception/lane` to `/planning/path`; no route choice or behavior FSM. | [PathPlanner](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/planning/src/PathPlanner.cpp#L109-L155) and [Track](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/planning/src/map/Track.cpp#L190-L208) supply graph routes and splines. |
| Motion control | `path_controller.py` converts a local `base_link` path to requested speed/steering, stopping requests on stale/invalid paths. | [MPC solve](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L1289-L1338) follows route references; AD also contains other scripts and modes, which do not establish that every launch uses the same algorithm. |
| Safety and authority | `safety_gate.py` alone publishes `/drive/command`: health, freshness, measured standstill, arming, obstacle hold, manual deadman, limits and action authority. | AD [emergency handling](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L678-L691) is embedded in control; it is not the same independent latched UAMC safety contract. |
| State estimation | [bringup EKF](../../ros2_ws/src/bringup/config/ekf.yaml) fuses wheel linear speed and IMU yaw rate into local odometry; current planner/controller do not directly consume filtered odometry. | AD contains [localization configuration](https://github.com/simonli357/AD/tree/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/localization) and controller state/waypoint machinery; a global map and localization are additional dependencies. |
| Hardware / simulation | [I/O](../../ros2_ws/src/io/README.md) translates the gate command to explicitly configured calibrated serial or fake/disabled output; [sim](../../ros2_ws/src/sim/README.md) maps it to Twist for Gazebo. Actual health and wheel feedback must come from genuine sources. | AD's [Utility output](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Utility.cpp#L890-L932) sends speed/steering through its own communications and ROS command messages; its [embedded platform](https://github.com/simonli357/AD/tree/cb73d5ad6a407273e125e53a8b559687431cc6f0/Embedded_Platform) is different hardware, not UAMC firmware. |
| Integration / visualization | [bringup](../../ros2_ws/src/bringup/README.md), [interfaces](../../ros2_ws/src/interfaces/README.md), [dashboard](../../ros2_ws/src/dashboard/README.md) and [description](../../ros2_ws/src/description/README.md) own launch, contracts, operator view and provisional vehicle model. | AD's [control launch](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/launch/controller.launch) loads configuration and starts the controller; separate AD packages provide interfaces, GUI and localization. Compare contracts rather than folder names. |

## Stop, wait and resume

In AD, [sign-object processing](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Utility.cpp#L337-L386)
sets an emergency flag for a sentinel, with a location-based fog exception,
and sends zero speed. When enabled, its
[emergency routine](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L678-L691)
repeats stop commands while the flag persists, waits a configured duration
after clearance, checks again, then returns to the surrounding state. Its
[call site](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L1346-L1359)
is additionally gated by sign handling. This is one particular source path,
not proof of all obstacle cases or safe real-world automatic restart.

In UAMC, a detected obstacle produces an independent **latched hold**. The
current [action](../../ros2_ws/src/interfaces/action/DriveRound1.action)
finishes successfully only after obstacle hold and measured standstill, then
disarms. Reset requires its health, clear-obstacle and standstill conditions;
a fresh arm and new goal are required. This deliberate existing mission
contract is not an automatic wait-and-resume behavior. Changing it is a new
requirement and must not silently weaken the safety gate.

## Proposed Round 1 seam

A proposed planning module can own the mission action, a small behavior FSM,
and the current path and speed intent while the controller remains a
pure-pursuit-style tracking component. A candidate is:

```text
IDLE -> FOLLOW -> STOPPING -> WAITING -> FOLLOW
  |       |          |           |
  +-------+----------+-----------+--> ABORTED / COMPLETE
```

IDLE waits for a valid goal and authority; FOLLOW supplies a fresh local path
and bounded motion intent; STOPPING requests zero when a stop condition occurs;
WAITING keeps requesting zero and reports why; COMPLETE/ABORTED terminate the
goal. Today an empty path fails the gate health check, and the path controller
has no planner-supplied speed input. A future wait design needs a fresh valid
path and explicit zero-speed or hold intent consumed by the controller and
independently checked by the gate; planner silence or stale intent must stop. Exact transitions, stop durations, obstacle clearance and whether resume
is allowed are product decisions, not facts inferred from AD. The original
obstacle-finish action contract should remain unless deliberately changed.

A proposed separate uamc_safety module would own arm/fault state, watchdogs,
limits, the final command and an immediate obstacle veto. The safety gate must
continue to independently stop on obstacle, stale or
invalid inputs, loss of hardware health, manual deadman and disarm, and remain
the sole final-command publisher. A planner requesting WAITING or zero must not
itself clear a latched hold, grant an arm, or synthesize measured standstill.
For a future live obstacle hold and resume, distinguish that transient veto from
latched faults while preserving independent stopping: moving obstacle handling
into the mission FSM must never bypass the safety layer. If automatic
continuation is desired, first define how clearance, measured stop,
reset, re-arm, fresh goal/lease and operator authority interact. Existing
latched-reset semantics do not permit a planner to resume merely because the
obstacle disappeared. A missing/stale planner heartbeat or request must stop,
not authorize motion; cancel/disarm must invalidate authority promptly.

A proposed explicit planning-to-control message should carry a time-stamped,
frame-defined path and speed intent, validity and mission/authority generation;
it needs an explicit expiry and defined zero/invalid behavior so an old path
cannot continue motion. This is a design proposal, not an existing interface.

The gate is currently large because it combines independent safety arbitration
with action execution, generation/running state, feedback and goal completion.
Separating mission action orchestration is a reasonable seam, but moving code
alone is insufficient: specify ownership and preserve race-safe generation,
timeouts, status, single output authority and fail-closed behavior. Impacts
include [SafetyStatus](../../ros2_ws/src/interfaces/msg/SafetyStatus.msg),
action clients, RViz dashboard, bringup, recording and tests. Exercise cancel
and disarm races, stale zero/invalid plans, obstacle detection when the planner
fails, measured stop, reset and restart, and simulation clock pause. Simulated
passing checks do not qualify the physical car.

## Proposed file ownership

These are suggested destinations, not implemented packages or a migration plan.

| Existing file or responsibility | Proposed owner | Purpose |
| --- | --- | --- |
| `control/uamc_control/lane_planner.py` | `planning` local planner | Turn the perceived lane into the selected local path and speed intent; keep the simple lane path for Round 1. |
| Round 1 action and mission transitions inside `safety_gate.py` | `planning` mission FSM | Own start, follow, controlled wait/resume, completion, cancellation and mission feedback. |
| `control/uamc_control/path_controller.py` | `control` tracker | Follow a fresh valid plan using pure pursuit initially; an MPC implementation could later satisfy the same planning/control interface. |
| Pure-pursuit geometry in `control_math.py` | `control` tracking math | Compute geometric steering independently of mission and transport logic. |
| Arm/reset, command checks, watchdogs, fault handling and final output in `safety_gate.py` | Separate `safety` module | Retain independent permission to move, immediate obstacle veto, bounds, deadman and final command ownership; keep command validation with safety rather than depending on a particular tracker. |
| `perception/*`, `io/*`, `sim/*`, `description/*` | Their existing modules | Keep sensing, actuation transport, simulator adaptation and model geometry out of the mission FSM and tracker. |
| Action/status/plan message definitions | `interfaces` | Define mission status separately from safety status, with compatibility for existing clients considered explicitly. |
| Launch/configuration, dashboard and recording | `bringup`, `dashboard`, scripts | Wire the new owners and display/record their status; do not duplicate mission decisions in the UI. |

The AD route planner solves a broader mapped competition problem. A Round 1
planning module can begin with lane following and obstacle waiting without
copying its global road graph, parking, intersections or overtaking machinery.
