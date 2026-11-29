# Code quality and architecture review

Review date: 2026-11-06. UAMC baseline: `v1` at
`69688df79198c0b52cbe320025b729c7ee2c580e`, plus the existing working-tree
documentation comparison. This is a **codebase-wide current-state review**,
not a claim that the latest documentation commits introduced these issues.
No runtime implementation, dependency, launch, or configuration was changed.

## Verdict and priorities

**Evaluate maintained ROS 2/Nav2 components before designing new UAMC tracking
or planning interfaces.** The first candidate is stock Jazzy Controller Server
with Regulated Pure Pursuit (RPP), driven through `FollowPath` by a narrow Python
local-behavior adapter and kept upstream of UAMC's independent safety gate.
This is an integration candidate to validate, not an adoption claim. The current
tracker remains the comparison baseline until the gates below pass.

**Do not extend the present safety gate with another set of mission branches.**
The code is small and functional, but its mission, authority, configuration and
client-lifecycle seams are not ready for the requested behavior expansion.
The main remedy is to give each behavior one owner and have ROS/UI adapters
delegate to it. Splitting files without changing ownership would not solve this.

The strongest findings are below. P1 means a structural blocker for the proposed
FSM expansion; it does not assert a demonstrated physical safety incident.
P2 means a substantial maintainability problem. All six are high-confidence
source findings. Effort is relative: S is local, M spans a few collaborators,
and L changes a distributed contract. Risk describes the refactor, not a measured
failure rate.

| ID | Priority | Finding | Effort | Refactor risk |
| --- | --- | --- | --- | --- |
| F1 | P1 | Mission execution and final movement authority share one mutable ROS node | L | High |
| F2 | P1 | The planning interface cannot express a valid motion hold or own intended speed | M/L | High |
| F3 | P2 | Simulation consumers independently configure the same vehicle geometry | M | Medium |
| F4 | P2 | The vehicle ROS adapter also owns real-session policy | M | Medium |
| F5 | P2 | Validated configuration exposes mutable storage formats across modules | M | Medium |
| F6 | P2 | Dashboard presentation owns part of its ROS client's operation lifecycle | M | Medium/high |

Diagnostic collector cleanup is a lower-priority follow-on, not a prerequisite
for the mission refactor. No handwritten source file crosses 1,000 lines:
the largest is `safety_gate.py`, at 318 lines. Generated SDF worlds are not
evidence of a giant implementation class.

## Review basis

The supplied screenshot calls for flexibility through basic OO principles,
followed by maintainable, reusable design and delegation. The publisher's
[Head First Object-Oriented Analysis and Design contents](https://www.oreilly.com/library/view/head-first-object-oriented/0596008678/)
also identifies encapsulation, single responsibility, open/closed design,
one requirement in one place, substitution, delegation and composition.
This review applies that rubric to Python and ROS rather than prescribing
Java-style inheritance or a class for every function. It uses the supplied
excerpt and published principle descriptions, not a purported page-by-page
review of the entire book.

The practical tests were: can policy change in one place; can a caller use a
module without knowing its mutable internals; can production and tests use the
same domain object; and does an abstraction remove decisions from its callers?
Existing pure functions, frozen values and cohesive device workers are good
implementations of those principles.

Simon Li AD is the reference for functional module roles. Its `main` was checked
again and resolves to
[`cb73d5ad6a407273e125e53a8b559687431cc6f0`](https://github.com/simonli357/AD/tree/cb73d5ad6a407273e125e53a8b559687431cc6f0).
The [source comparison](planning-control-comparison.md) records the detailed
mapping. One conflict must stay explicit: AD's active
[FSM is in its control implementation](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/control/src/Controller.cpp#L42-L52),
while [planning builds graph/spline references](https://github.com/simonli357/AD/blob/cb73d5ad6a407273e125e53a8b559687431cc6f0/src/planning/src/PathPlanner.cpp#L109-L155).
The latest scope permits the local behavior FSM in `control`, as in AD.
A separate global-planning package is unnecessary for local Round 1 behavior.
Mission and safety responsibilities must still be distinct objects/interfaces;
separate ROS packages are not required to achieve that separation.

## Build-versus-reuse gate before custom architecture

The following assessment uses official Jazzy source pinned to
[`94d1c2a345dda6ff637e6a72c9101d927ee99f19`](https://github.com/ros-navigation/navigation2/tree/94d1c2a345dda6ff637e6a72c9101d927ee99f19).
It is source research, not installed-stack validation. Pin the actual deployed
binary/source versions and check their parameters before an integration trial.

### Tracking: try Controller Server and RPP first

[Jazzy Controller Server](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_controller/src/controller_server.cpp)
already provides `FollowPath`, controller/goal/progress plugins, local-costmap
lifecycle, odometry input and cancellation/preemption. Its
[RPP controller](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_regulated_pure_pursuit_controller/README.md)
is the maintained pure-pursuit candidate to evaluate before rewriting UAMC's
geometric tracker. A future optimization requirement can evaluate
[MPPI's Ackermann motion model](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_mppi_controller/README.md)
before introducing a custom MPC/solver stack. Model support is not evidence of
RC-car tuning, sufficient compute or physical readiness.

Adoption requires demonstrating:

- Continuously refreshed lane paths with acquisition-time transforms/odometry
  into a stable local frame, rather than treating old `base_link` coordinates as
  a current world path.
- Appropriate progress and goal checking for a rolling local horizon; bounded
  preemption/cancel latency; explicit stopped waiting without accidental action
  success or progress failure.
- Original sensor age and authority expiry enforced independently. A persistent
  `FollowPath` goal is **not** an original-sensor freshness lease. Fresh controller
  output alone must not keep a stale lane mission moving.
- Correct deployed `cmd_vel` type and a narrow request conversion if necessary:
  `delta = atan(L * omega / v)`, with explicit zero/near-zero speed, finite-value,
  turning-radius, source-expiry and achievable-steering rules. No in-place
  rotation or reverse until supported. This feeds `/drive/requested`, never
  bypasses safety to publish the final vehicle command.
- Lane compliance, obstacle response, latency and compute that meet measured
  requirements. RPP substitution can change steering/speed behavior: keep it a
  separately measured controller change, not a behavior-preserving extraction.

A static map is not inherently required for this candidate. The pinned
[Jazzy parameters](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_bringup/params/nav2_params.yaml)
include an `odom` rolling local costmap with sensor-fed voxel/inflation layers,
without a static layer in its enabled local plugin list. TF, odometry, calibrated
footprint, sensor clearing/freshness and resource limits remain prerequisites.
Do not import sample AMCL/global-map settings or sample vehicle dimensions merely
to run a controller. Full Nav2 remains an option if its task/map contracts fit;
neither wholesale adoption nor blanket rejection is justified yet.

### Obstacle handling and mission orchestration are separate reuse decisions

[Jazzy Collision Monitor/Detector](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_collision_monitor/README.md)
provides direct sensor-zone stopping/filtering or events. Evaluate it for the
obstacle subproblem before writing more bespoke detection logic. Compare its
configured zones/approach model with the required swept Ackermann corridor,
TF/sensor-loss response and timeout behavior. Its normal obstacle clearance
behavior must not silently replace UAMC's latched stop-and-finish contract.
Keep one final-command authority and an explicit ordering for any upstream
filter. It does not replace arm/reset, measured standstill, manual deadman,
hardware qualification or independent cutoff, and is not certified hard
real-time safety.

Generic obstacle stopping can use raw LiDAR occupancy without object
classification. Costmaps do not themselves detect camera-observed white paint
boundaries or classify objects; retain the lane perception/path and validate any
needed corridor constraints. Collision-free occupancy navigation alone does
not prove lane compliance. A graph route need not intrinsically use a global
costmap; route representation and collision checking are separate design choices.
Global graph routing is deferred until Round 1 actually requires it.

[BT Navigator](https://github.com/ros-navigation/navigation2/blob/94d1c2a345dda6ff637e6a72c9101d927ee99f19/nav2_bt_navigator/README.md)
provides task orchestration, distinct from path planning. Compare its stock
nodes/XML and NavigateToPose/NavigateThroughPoses tasks with the actual
`DriveRound1` contract. Initially a Python local behavior object in `control`
plus a `FollowPath` client is the narrower candidate. Select **one** mission
owner: Python FSM or a validated Nav2 BT composition. Do not run duplicate
mission decisions or invent a custom C++ navigator solely for folder parity.

UAMC already reuses `robot_localization` for local wheel/IMU odometry. AMCL is
map-relative localization, not a one-for-one replacement. No new localization,
global planning or safety package is mandatory. The screenshot's component list
is informative, not an instruction to instantiate every server. Application
logic remains Python; maintained external C++ ROS nodes are acceptable. New
custom C++ is confined to justified fixes in the existing dashboard.

If stock configuration fails a demonstrated rolling-path, frame, hold, latency
or compute requirement, document the failed gate and retain the existing pure
pursuit. Only then design the minimal custom plan/lease interface needed. Shared
safety, geometry, hardware-session and encapsulation findings below remain valid
under either branch. The official [Nav2 documentation](https://docs.nav2.org/)
provides broader integration context; pinned Jazzy files govern these claims.

## F1 — Separate mission execution from safety authority

**Evidence.** [SafetyGate](../../ros2_ws/src/control/uamc_control/safety_gate.py),
lines 46–58, stores mission and gate flags together; lines 73–75 construct the
action server; lines 214–265 accept goals, poll execution, report progress,
complete the mission and disarm. Lines 176–211 implement arm/reset, while
267–292 decide the final output. Line 284 combines action generation/running
state with command eligibility. `SafetyStatus.running` exposes mission state
through safety telemetry.

**Consequence.** A new mission completion or obstacle-wait rule requires editing
the same locked object that independently authorizes movement. Action cleanup,
goal races, health checks and final output must be reasoned about together.
Moving only `execute()` into another file would preserve this coupling.

**Remedy.** A Python local-behavior domain object in the existing `uamc_control`
package can own the mission FSM, with its ROS adapter owning `/round1/run`.
First compare this with the BT reuse gate above and choose one mission owner.
A separate `SafetyPolicy` object owns health, arming, faults, deadman, authority
and final command decisions; its ROS adapter alone publishes `/drive/command`.
Behavior requests bounded authority; it cannot arm itself, clear safety faults
or manufacture measured standstill. Define generation, expiry and cancellation
semantics before separating processes. Cohesive objects/files in the existing
package are sufficient initially; a new planning or safety package is optional,
not a prerequisite to single responsibility.

The test structure supports this diagnosis:
[test_safety_gate.py](../../ros2_ws/src/control/test/test_safety_gate.py),
lines 26–88, borrows production methods and reconstructs their fields and fake
Node methods. [test_action_execution.py](../../ros2_ws/src/control/test/test_action_execution.py),
lines 23–41, invokes unbound methods on hand-built objects. These tests exercise
real decisions and are valuable; the missing seam is the production object they
should instantiate. Extract that object and delete the shadow constructor only
after the replacement preserves the cases. Keep ROS executor/QoS integration
tests for behavior a pure object cannot establish.

**Behavior and acceptance.** First preserve arm/reset, manual deadman, source and
receipt freshness, limits, old-generation rejection, and stop-and-finish action
semantics. Characterize cancel/disarm/reset races and planner loss before the
ownership move. Automatic obstacle continuation is a separate behavioral change.

## F2 — Replace the identity relay with a validated tracking contract

**Evidence.** [lane_planner.py](../../ros2_ws/src/control/uamc_control/lane_planner.py),
lines 8–12, publishes the received lane unchanged. It adds a process and topic
without a planning decision. [path_controller.py](../../ros2_ws/src/control/uamc_control/path_controller.py),
lines 13–23, already defines a real ROS 2 node named `path_controller`; lines
32–38 choose steering and speed internally. Safety checks at `safety_gate.py`
128–131 require nonempty lane/path inputs. No current interface carries a
planner-owned speed or hold instruction.

**Consequence.** An FSM cannot express a healthy deliberate wait. Emptying the
path means invalid perception to safety; retaining it makes the controller
continue requesting its configured speed. Extra flags or separate unsynchronized
speed topics would scatter one plan across multiple contracts.

**Remedy.** Evaluate standard `FollowPath` on stock Controller Server/RPP
before adding `MotionPlan.msg` or another UAMC controller abstraction. A Python
behavior adapter can select the existing lane path, manage action updates and
cancellation, and maintain a narrowly defined original-sensor/authority lease.
The relay can disappear once its topic/display compatibility is preserved.
Validate path refresh, goal/progress semantics and hold behavior rather than
assuming a standard action supplies UAMC's lifetime contract.

Keep revocation independent of path generation. Safety independently validates
source freshness and authority and bounds/vetoes requests. Its direct lane/path
checks must not disappear before an equivalent independent contract exists.
An intentional stopped hold must not masquerade as an empty invalid path, stale
publisher, successful rolling-horizon goal or progress failure.

If stock reuse fails documented requirements, retain the existing pure-pursuit
function and introduce only the missing typed contract: source-stamped path,
frame, speed/hold, validity, expiry and authority association as required. A
custom atomic plan is a fallback, not the predetermined solution. Do not create
an abstract controller hierarchy with an unimplemented MPC subclass.

**Behavior and acceptance.** Structural extraction preserves current path/speed
behavior and stop-and-finish semantics. Stock controller adoption is separately
validated against that baseline and documented where outputs differ. Test valid
zero-speed hold, stale original data despite fresh receipt/action persistence,
invalid frame/nonfinite values, old authority generation, controller/behavior
loss, cancellation and progress/goal transitions. Adding wait/resume changes the
action contract and its tests.

## F3 — Make deployed simulation geometry one contract

**Evidence.** Wheelbase is defined independently in
[vehicle.urdf.xacro](../../ros2_ws/src/description/urdf/vehicle.urdf.xacro)
9/77, [ackermann_adapter.py](../../ros2_ws/src/sim/uamc_sim/ackermann_adapter.py)
16/38, `path_controller.py` 16 and
[obstacle_node.py](../../ros2_ws/src/perception/uamc_perception/obstacle_node.py)
25. [sim.launch.py](../../ros2_ws/src/bringup/launch/sim.launch.py) 47–59 sends
tuning to tracking/perception, but
[vehicle_sim.launch.py](../../ros2_ws/src/sim/launch/vehicle_sim.launch.py)
29/41 does not propagate that geometry to the model and adapter.
[scenario.py](../../ros2_ws/src/sim/uamc_sim/scenario.py) 44–62 validates the ROS
parameter-file shape without rejecting wheelbase overrides.

**Consequence.** Defaults agree today. Changing model dimensions, or supplying
an accepted named-node wheelbase override, can make tracking, obstacle curvature,
command conversion and simulated motion describe different vehicles. Independent
hardcoded-constant tests do not prove equality of the deployed consumers.

**Remedy.** Let description own a small canonical simulation vehicle profile and
derive the deployed model/runtime geometry from it. Wire the same validated
values into every consumer. Keep conservative safety envelopes distinguishable
from physical dimensions; do not force every limit to be identical. Keep real
measured profiles distinct from provisional simulator geometry.

**Behavior and acceptance.** Default behavior can remain identical. Rejecting
formerly accepted geometry tuning is a configuration change; alternatively,
route supported geometry changes consistently to all consumers. Test expanded
Xacro/plugin geometry against effective adapter/tracker/obstacle parameters,
including an override case. Do not silently reinterpret old tuning keys.

## F4 — Delegate real-session policy out of VehicleIO

**Evidence.** [vehicle_io.py](../../ros2_ws/src/io/uamc_io/vehicle_io.py),
lines 28–58 and 65–151, combines ROS configuration, mode switching, health,
neutral qualification, replay/clock rollback checks, deadlines, calibration and
status policy. Real-only nullable fields exist in every mode, and mode checks
recur in construction, command and timer paths. The qualification test at
[test_real_backend.py](../../ros2_ws/src/io/test/test_real_backend.py) 135–179
reconstructs the node's internal state on a `SimpleNamespace`.

**Consequence.** The real session's invariant spans several ROS callbacks and a
fixture that knows the implementation layout. Adding a transport or changing
qualification requires editing adapter plumbing and policy together.

**Remedy.** Compose `VehicleIO` with a real-session object that owns qualification,
health/deadline decisions and invalidation, using the existing serial worker.
Give it explicit commands, health samples and ROS/steady times, returning typed
status/outcomes. Select mode once. Preserve the intentionally different fake
transport semantics rather than forcing them through real-hardware policy.

This complements F1: safety owns whether driving is permitted; the hardware
session independently owns whether a command can be delivered under its link,
health and qualification contract. Those checks are not accidental duplicates.

**Behavior and acceptance.** Preserve neutral requalification, bounded writes,
no automatic reconnect, earliest source/receipt/health deadline, and the existing
in-flight-write limitations. Retain PTY and blocked-write tests; instantiate the
real session directly in policy tests instead of shadowing the ROS node.

## F5 — Encapsulate validated values instead of exposing YAML layouts

**Evidence.** [calibration.py](../../ros2_ws/src/io/uamc_io/calibration.py)
34–73 validates actuator data but returns the mutable YAML mapping. `vehicle_io.py`
125 reaches into `throttle.samples[1]`, duplicating knowledge of the minimum
moving envelope already used by calibration mapping at 98–99.
[real_config.py](../../ros2_ws/src/bringup/uamc_bringup/real_config.py) 33–90
likewise returns mutable nested data. Its local import at 58 points to
[sensor_config.py](../../ros2_ws/src/bringup/uamc_bringup/sensor_config.py),
whose line 4 imports private validators back from `real_config`. The cycle works
today because of import timing; it is an ownership smell, not a demonstrated
import crash. Launch code at `real.launch.py` 31–56 knows schema key translations
and physical-field projections.

**Consequence.** Validated and unvalidated data have the same shape/type, invariants
remain mutable, and consumers need storage-format knowledge. A schema or envelope
rule change spreads across validation, runtime policy and launch translation.

**Remedy.** Use separate immutable `ActuatorCalibration` and `HardwareProfile`
values with typed subvalues, keeping version-1 external YAML unchanged. Calibration
owns mapping and the below-moving-envelope result. Profile values own explicit
parameter projections. Remove the sibling private-helper import cycle with a
small neutral validation helper or one cohesive validator module. Follow the
existing frozen camera calibration and scenario examples. Do not create a shared
universal configuration framework or remove validation at independently usable
entry points.

**Behavior and acceptance.** Preserve strict unknown/duplicate-key rules where
currently enforced, provenance checks, finite bounds, asymmetric/reversed maps,
no extrapolation, sensor/source-block equivalence and passive validation.
Snapshot effective node parameters for representative profiles. This is a
representation change, not permission to relax physical requirements.

## F6 — Let the dashboard client own its own lifecycle

**Evidence.** [ros_client.hpp](../../ros2_ws/src/dashboard/include/uamc_dashboard/ros_client.hpp)
260–284 exposes mutable operations, timestamps, mutex, flags and handles.
[dashboard_panel.cpp](../../ros2_ws/src/dashboard/src/dashboard_panel.cpp)
53–66 checks internal outstanding-operation invariants; 75–93 copies reconciliation
flags across client replacement; 118–128 performs timeout state changes during
render refresh. Other expiry policy lives in the client at 197–213.

**Consequence.** Correct client behavior depends on the widget knowing internal
state and regularly advancing part of its lifecycle. Request, timeout and clock
reconfiguration changes require edits on both sides of the intended interface.

**Remedy.** Keep the existing C++ RViz plugin. Make its client own all operation
transitions, timeout advancement and reconfiguration. Expose command methods and
an immutable display snapshot; the panel issues commands and renders. It should
not lock a client's mutex or copy protocol flags. This is the dashboard's own
asynchronous request lifecycle, not a reason to put vehicle mission policy in C++.

**Behavior and acceptance.** Preserve late-arm disarm reconciliation, uncertain
goal handling, own-goal cancellation, timeout values, stale UNKNOWN and RViz
configuration compatibility. Extend fake-server tests for late responses and
reconfiguration. Do not rewrite the dashboard in Python to fix this interface.

## Lower-priority diagnostic cleanup

[lane.py](../../ros2_ws/src/perception/uamc_perception/lane.py) 82–86/119–130/151–155
and [obstacle.py](../../ros2_ws/src/perception/uamc_perception/obstacle.py)
11–15/41–45 defend arbitrary mutable debug collectors with broad catches.
Renderers understand an implicit partial dictionary protocol; tests even inject
broken dictionary methods. Package-owned diagnostic records would remove that
unnecessary behavior variation and document intermediate data. Keep lazy/rate
gating and rendering-failure containment. This is P3 follow-on work, not evidence
that the perception algorithms need class hierarchies.

## Conditional module and file scope

This is proposed review scope, not an implementation. Prefer the stock branch
only after its adoption gates pass; preserve the custom tracker as the baseline.
Python application logic can stay in existing packages. External stock C++ nodes
are acceptable; no new custom C++ subsystem is proposed.

| Owner | Preferred stock branch and existing impact | Conditional or deferred work |
| --- | --- | --- |
| `control`: local behavior | Add `uamc_control/behavior.py`, `behavior_node.py` and focused behavior/action tests. Compose a small `FollowPath` client in the node or a cohesive client file if warranted. Move `/round1/run` lifecycle out of the gate; retire `lane_planner.py` identity process only after compatibility is covered. | Python FSM or validated Nav2 BT is the single mission owner. No mandatory `uamc_planning` package. Global graph routing is deferred. |
| `control`: tracking | Configure stock Controller Server/RPP; add `nav2_command_adapter.py` only if required to convert its deployed Twist type into bounded Ackermann requests. Declare runtime dependencies and test conversion/cancel/expiry. Preserve installed `path_controller` executable and deliberate node/tuning compatibility through a backend selector or shim. | Keep existing `path_controller.py`/`control_math.py` as baseline/fallback. No mandatory `controller_node.py`/`pure_pursuit.py` rewrite. Evaluate stock MPPI Ackermann before custom MPC if optimization is later required. |
| `control`: independent safety | Extract `uamc_control/safety_policy.py` and direct policy tests; keep `safety_gate.py` as ROS adapter/compatibility entry point. Preserve `ros2 run uamc_control safety_gate`, `/safety/arm`, `/safety/reset`, `/safety/status` and sole `/drive/command` ownership. | A future separate safety package requires a compatibility shim for old package/executable contracts and launch/tuning consumers; no move solely for folder parity. |
| `bringup`: Nav2 integration | Proposed `config/nav2_controller.yaml` with chosen controller, progress/goal checker, mapless local-costmap and lifecycle configuration. Wire only required servers/manager, parameters and remaps in existing launches; declare/install runtime dependencies/configs in package metadata/setup. | No automatic AMCL, map server, global planner or BT Navigator launch. Full Nav2 is available if measured task/map requirements justify it. |
| `interfaces` | Prefer standard `nav2_msgs/action/FollowPath` internally; retain `DriveRound1` externally. Define any missing source-age/authority lease explicitly and migrate telemetry compatibly. Update dependencies/build generation only for justified schema changes. | `MotionPlan.msg`, `MissionStatus.msg` or typed input records only where standard contracts plus a narrow lease fail a requirement. Do not remove `SafetyStatus.running` abruptly or assume old bags rebuild themselves. |
| `description`: simulation geometry | Proposed `config/sim_vehicle.yaml` with a focused immutable profile/loader where needed; derive consistent model/adapter/tracker/obstacle values. Update `CMakeLists.txt` to install the new config and declare loader/deployment dependencies. | Keep real measured profiles separate. Stock controller geometry/footprint joins effective-parameter tests; reject or consistently propagate supported overrides. |
| `io`: hardware session | Add `uamc_io/real_session.py` and direct tests. Modify `vehicle_io.py`, calibration values and PTY tests; reuse serial transport, hardware health, manual input and camera worker. | No firmware rewrite, guessed calibration, fake readiness or forced real-session policy for fake mode. |
| `bringup`: profiles | Introduce focused typed profile/parameter projections and neutral validation helper if needed. Update `real_config.py`, `sensor_config.py`, `sensor_launch.py`, both launches and tests. Preserve launch files/arguments. | No universal configuration framework. Launch remains the composition root, not mission policy. |
| `perception` and obstacle reuse | Retain calibrated lane perception and existing obstacle implementation until Collision Monitor/Detector equivalence is established. Wire consistent geometry; optional later typed diagnostic records. | Do not infer lane paint or object semantics from occupancy; no custom collision C++ plugin unless stock configuration fails an actual requirement. |
| `sim` | Update adapter/model parameter wiring and tests; retain scenario values, supervision, locks, generators and bridge. | No new process framework or ROS 1/Gazebo Classic port. |
| Localization | Retain existing `robot_localization` and `bringup/config/ekf.yaml`; validate odometry/TF required by the controller integration. | AMCL/global map and a separate localization package are deferred until justified; do not write a custom EKF or relocate files merely for AD parity. |
| Dashboard | Encapsulate existing C++ client lifecycle and expose display snapshots. Update action/status diagnostics only as required; keep plugin/package/assets and late-response behavior compatible. | Source-folder spelling is secondary. No Python rewrite or duplicate mission logic in the UI. |
| Scripts/documentation/embedded | Preserve `sim.sh`, `real.sh`, `record.sh`, setup flow, disabled actuation and launch arguments. Record any new action/lease diagnostics; update module guides. Retain embedded provenance/commissioning evidence. | Package moves must retain installed executable contracts through shims; changed dependencies/messages have real deployment and recording impact. |

Use focused adapters and domain values, not classes for every callback. A
`Behavior`/`SafetyPolicy`/`RealVehicleSession` should remove shared mutable fields
and test shadow constructors, not wrap the same coupling in another layer.

## Conditional FSM choice and behavior scope

First decide whether stock BT orchestration fits the actual task. If the Python
local-behavior branch is selected, use the
[transitions library](https://github.com/pytransitions/transitions) composed
inside a plain Python object in `control`. Declare states/events, guarded
transitions, `auto_transitions=False` and one serialized event owner. Do not mix
`Node` and machine inheritance or block in callbacks. Inject time and advance
dwell/clearance policy from the node timer. Queuing does not make arbitrary model
mutation thread-safe; `AsyncMachine` requires an asyncio loop and is not the
recommended integration here.

Ubuntu packaging is an installation option, not the library's language or an OS
restriction. The checked Noble candidate is `python3-transitions` 0.9.0-1, not
installed. The [ROS dependency mapping](https://github.com/ros/rosdistro/blob/master/rosdep/python.yaml)
contains that Ubuntu key; declare it only if this FSM branch is selected. Do not
assume master-only features exist in that candidate. No library was installed or
integration-tested. `python-statemachine` was considered; do not add both, or add
a Python FSM beside a BT that already owns the same mission.

First model current idle/armed availability, following, obstacle stopping and
terminal success/abort, keeping authority and measured standstill independent.
A subsequent policy can add `WAITING_FOR_CLEAR` and guarded continuation. Define
fresh sustained clearance, standstill/dwell, cancel/disarm precedence, progress
checking and mission completion. Ordinary waiting differs from latched faults
and E-stop: behavior cannot clear today's safety latch just because an obstacle
disappeared. Public endpoint names can stay stable while semantics change, so
wait/resume still needs explicit product tests and operator documentation.

## Order, impact and preservation gates

1. **Complete the build-versus-reuse decision before custom architecture.** Use
   existing tracker outputs as baseline. Validate a minimal Controller Server/RPP
   integration with a Python local adapter, real frame/time contracts, required
   local costmap/lifecycle and independent safety. Evaluate BT and collision
   reuse only for the responsibilities they can actually satisfy. Record failed
   gates before selecting custom fallbacks.
2. **Characterize and extract production cores.** Preserve current ROS interfaces,
   tracking outputs, manual behavior and stop-and-finish semantics while replacing
   shadow safety/session fixtures with production domain instances. This work
   can proceed without committing to a controller backend.
3. **Define authority, freshness and hold contracts, then migrate ownership.**
   Specify clocks, expiry, original sensor age, generation/reset/cancel and any
   compatibility telemetry. Choose one mission owner in `control` or validated
   BT composition. Standard `FollowPath` persistence must not grant stale motion.
   Retire the relay only after topic/display and executable compatibility checks.
4. **Adopt the chosen tracker separately.** Validate stock controller outputs,
   rolling-horizon progress/cancel/hold and conversion limits. This can alter
   behavior; do not call it a pure refactor. If stock fails, retain current pure
   pursuit and add only justified custom contracts.
5. **Consolidate geometry/values and encapsulate clients.** F3/F5/F6 and hardware
   session extraction remain valuable under either branch; coordinate schema,
   effective parameters, metadata/config installation and telemetry dependencies.
6. **Add wait/resume deliberately.** Verify continuing-mission policy separately;
   defer global routing, optional package/folder alignment and diagnostic cleanup
   until justified. A new package is not a substitute for a clear responsibility.

Normal setup/launch commands and public endpoints can remain stable through
explicit shims/selectors, including `ros2 run uamc_control safety_gate`. New Nav2
or Python dependencies require the existing rosdep/build/deployment flow; package
moves and named-node tuning require compatibility tests. Message changes affect
dashboard and recordings; rebuilding alone does not make old bags compatible.

## Verification performed and required later

Performed on the present code, with no implementation changes:

- Existing baseline: **128 tests passed** across the three runs below; this
  does not validate Nav2 reuse or the proposed architecture.
- Control safety/action/math tests: **23 passed**, using `ROS_DOMAIN_ID=193`,
  bytecode disabled and pytest cache disabled. These tests do not drive a car.
- I/O tests: **57 passed**; perception tests: **48 passed**, in separate pytest
  processes. The reviewer used the existing ROS domain rather than explicitly
  isolating it; DDS camera/PTY test topics were remapped. Do not describe these
  runs as complete domain isolation or physical validation.
- A combined I/O/perception collection initially encountered matching
  `test_shutdown.py` import names; separate package processes succeeded, matching
  colcon's package separation. No code change was needed for that invocation.
- `apt-cache policy python3-transitions` confirmed the candidate above. Local
  `rosdep resolve` could not run because this environment lacks initialized
  rosdep state; the key was checked against the upstream dependency mapping.
  No initialization or package installation was performed.
- Source evidence, module coverage and report links were checked. Passing these
  tests does not establish the proposed architecture or hardware readiness.

From `ros2_ws`, with ROS and the current install sourced, the existing regression
commands are:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
env ROS_DOMAIN_ID=193 PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider src/control/test/test_safety_gate.py src/control/test/test_action_execution.py src/control/test/test_control_math.py
env ROS_DOMAIN_ID=193 PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider src/io/test
env ROS_DOMAIN_ID=193 PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider src/perception/test
```

The latter two commands add explicit domain selection to the original reviewer
commands; these exact isolated reruns were not performed. Choose a domain that
is separate from any live car or simulator when running ROS adapter tests.
After implementation, rebuild and run appropriate colcon package tests, including
bringup, simulator/geometry and dashboard C++ tests. Add the following behavioral
gates rather than tests that merely mirror new classes:

- Cancellation/disarm/reset invalidate old authority under callback races.
- Behavior/controller death, persistent action with stale original sensor data,
  invalid path/plan and old generation produce zero independently of cooperation.
- A valid hold stays healthy and stopped; faults and hardware qualification
  cannot be cleared by a mission request.
- Default tracking outputs and manual neutral/deadman behavior remain unchanged
  during structural phases.
- Every deployed simulation consumer uses consistent geometry, including the
  supported customization path.
- PTY neutral/deadline/blocked-write behavior survives session extraction.
- Late dashboard responses and reconfiguration preserve uncertain-outcome rules.
- Only safety publishes the final command; selected action/status/lease endpoints
  are visible and recorded through existing launch/helper entry points.
- Stock reuse gates cover rolling-path transforms, original source expiry,
  progress/goal behavior, cancel latency, near-zero Twist conversion, costmap
  freshness and footprint; no automatic restart or in-place rotation slips in.
- Public executable/node/tuning contracts, especially `ros2 run uamc_control
  safety_gate`, survive backend selection or package moves through compatibility
  adapters; installed geometry/Nav2 configs resolve in the deployed workspace.

No new Gazebo run, GUI exercise, native Pi build, physical device test, firmware
assessment or hardware commissioning was performed for this review.

## Coverage, retained strengths and rejected recommendations

Three medium-reasoning `gpt-6.1-sol` reviewers performed bounded source passes;
the main reviewer checked the evidence of each promoted finding. Coverage included
all runtime code in control, perception, I/O, bringup and sim; interface messages
and action; dashboard C++ source/headers; both URDF models; shell helpers;
package/build definitions; and relevant tests. Perception/I/O tests and control
tests were read in full. Generated worlds were assessed through generators,
metadata and tests rather than a line-by-line style review of repeated XML.
The source/config inventory counted 117 files in the selected Python/C++/shell/
YAML/XML/Xacro extensions, 76 outside test directories; CMake, generated SDF and
other assets were also reviewed by their owning reviewer. External AD was used
for source-backed architectural comparison, not subjected to a fresh exhaustive
code quality audit. No flashable local firmware exists to review.

Retain these good seams: pure perception/tracking calculations, camera capture
worker separated from ROS publication, frozen camera calibration and scenario
values, explicit managed/vendor sensor selection, hardware health independent
of serial readiness, bounded serial transport, meaningful Gazebo descendant
supervision, and dashboard UNKNOWN/own-goal semantics.

Rejected as unsupported or counterproductive: claiming the controller is not a
ROS node; calling pure pursuit a missing MPC; treating intentional obstacle
stop-and-finish as a regression; inferring safety from simulated readiness;
copying AD's entire controller or global routing/parking stack; moving camera
capture into a detector merely for folder similarity; making all clocks or
safety caps identical; adding universal validators, plugin registries or deep
inheritance trees; splitting generated worlds to satisfy a source-file limit;
requiring new planning/safety/localization packages solely for folder parity;
assuming a persistent action is a freshness lease; adopting or rejecting all of
Nav2 without validating fit; or promising migrations have no deployment costs.
