# Behaviour architecture research

Researched 2026-12-10 for Increment 3 (Intermediate Heat), with Increments 4
(Semifinal) and 5 (Grand Finale) in view. The question: how should the driving
behaviour layer, the "what am I doing now" logic, be structured given the
existing split between mission (one owner of run progress) and motion
authority (an independent gate on what may move)? Legend: [SRC] read in the
primary source cited; [MIRROR] read in a copy or third-party analysis because
the official page was unreachable; [LOCAL] checked on this machine or in this
repo; [INF] my inference, not a claim by the source; [UNVERIFIED] not opened or
not confirmed. Sources that returned 403/404 or were not opened are listed at
the end.

## 1. Summary

- The user's instinct, "the traditional spread of state machines", still fits,
  provided the machines are many small ones composed by a fixed rule, not one
  flat machine. A flat enum is what grows badly. [INF, supported by sections 3
  and 4]
- Production stacks do not use one big state machine for traffic rules. Autoware
  gives each regulatory element (crosswalk, stop line, traffic light,
  intersection) its own module and merges the results by taking the most
  restrictive speed. Apollo splits driving into scenarios made of stages. Both
  keep the continuous path and speed work separate from the discrete decisions.
- The current flat `BasicPhase` enum (10 phases, `basic_policy.cpp`) already
  mixes "which rule am I handling" with "which step of that rule". Adding signal,
  roundabout, parking and route (Increment 3), then speed zones (4), then
  following, overtaking and the surprise rule (5) as extra enum values would
  multiply cases. [LOCAL, INF]
- Recommendation: a three-part layer inside mission. (a) A small run and route
  progress machine. (b) One small "rule handler" per regulatory element or
  maneuver, each a pure C++17 class that turns evidence into a proposal (speed
  cap, hold request, reference request, done). (c) A fixed arbiter that composes
  proposals (lowest speed cap, strongest hold, one owner of the path
  reference) and feeds the existing `TaskDecision`/`HoldDirective` path.
  Motion authority is unchanged and still decides what may move.
- Do not adopt BehaviorTree.CPP, SMACC2, YASMIN or Boost.SML now. Keep the
  handler interface narrow so a handler's internals could become a behaviour
  tree later (for example a parking sequence with retries) without touching the
  rest.

## 2. Options for ROS 2 Jazzy C++

| Option | Facts | Fit here |
| --- | --- | --- |
| Hand-written hierarchical state machine (enum or `std::variant` states per handler) | No dependency. The repo already does this: `BasicPolicy` is a pure class stepped with `now_ns` and evidence, unit-tested without ROS ([LOCAL] `ros2_ws/src/uamc_mission/src/basic_policy.cpp`). The architecture doc already says "Use a small C++17 state machine for task behavior" and defers behavior trees until a task needs them ([LOCAL] `docs/design/system-architecture.md`, "Lane perception and mission" and "Later components"). | Best fit if split per handler. Cost: transition tables and logging are written by hand. |
| BehaviorTree.CPP v4 | MIT licence ([SRC] https://github.com/BehaviorTree/BehaviorTree.CPP). ROS index lists Jazzy as RELEASED, version 4.11.1, MIT ([SRC] https://index.ros.org/p/behaviortree_cpp/). On this machine apt has `ros-jazzy-behaviortree-cpp` 4.11.0, already installed, and `ros-jazzy-nav2-behavior-tree` 1.3.14 depends on it ([LOCAL] `apt-cache policy`, `apt-cache depends`). Nav2 uses "BehaviorTree CPP V4" ([SRC] https://docs.nav2.org/jazzy/getting_started/navigation_concepts/behavior_trees/). Trees are built at run time from XML; asynchronous actions are first-class; logging for replay exists ([SRC] https://www.behaviortree.dev/docs/intro). Groot2: editor free; the monitor and log visualiser is limited to 20 nodes in the free tier, PRO is 590 EUR/year ([SRC] https://www.behaviortree.dev/groot/). | Maintained and Jazzy-packaged, so the project rule about maintained packages applies, but it solves a problem (composing many long-running tasks) that the handler design below handles with plain code. See section 5 on pitfalls. Revisit per the trigger in section 6. |
| SMACC2 | Event-driven asynchronous state machine library for ROS 2 in C++; Humble and Jazzy branches; built on Boost Statechart; Apache-2.0 ([SRC] https://github.com/robosoft-ai/SMACC2). Release 3.1.0 is marked latest, 3.0.1 added Jazzy ([SRC] https://github.com/robosoft-ai/SMACC2/releases). | Heavyweight framework and ROS-client orientation. Not needed for state machines of three to six states. |
| YASMIN | C++ and Python; Jazzy is among the listed distros; Apache-2.0; packages for a viewer, editor, CLI, and ROS integration ([SRC] https://github.com/uleroboticsgroup/yasmin). Docs index lists nested machines, concurrence and a shared data store ([SRC] https://uleroboticsgroup.github.io/yasmin/). I did not read its execution model or whether a state may block. [UNVERIFIED] | Plausible, but another dependency for what the handlers do. |
| Boost.SML | "C++14 one header only State Machine Library with no dependencies"; composite machines and orthogonal regions listed; Boost licence ([SRC] https://boost-ext.github.io/sml/). The repo states "not an official Boost library" ([SRC] https://github.com/boost-ext/sml). | Reasonable if transition tables become large. Not packaged by ROS. Defer. |
| Boost.MSM | Not researched. [UNVERIFIED] | Not evaluated. |
| Hybrid: machine for modes plus tree for tasks | Nav2 itself says its design keeps logic in the tree with independent task servers that "only communicate data over the tree", and that this independence is why an HFSM navigator could be offered later ([SRC] https://docs.nav2.org/jazzy/getting_started/navigation_concepts/behavior_trees/). | Our equivalent of the "task server" is the handler plus the tracker seam. |
| Scenario or plugin manager | Autoware loads scene modules as plugins and selects them by `launch_modules` ([SRC] https://autowarefoundation.github.io/autoware_core/main/planning/behavior_velocity_planner/autoware_behavior_velocity_planner/). | The pattern the recommendation copies, without pluginlib. Plain C++ classes in one package suffice. |

On the debate itself: a survey says BTs came from games because FSMs "scaled
poorly and were hard to extend, adapt, and reuse", since transition logic is
spread across states ([SRC] https://arxiv.org/abs/2005.05842). A direct
comparison on one robot task found behaviour does not depend on the
representation, but "maintaining a BT rather than an FSM becomes easier as the
task increases in complexity" ([SRC] https://arxiv.org/abs/2405.16137). A study
of open-source ROS projects found BTs and state machines show "similar usage
patterns at model structure and at code reuse" ([SRC]
https://arxiv.org/abs/2208.04211). The Nav2 docs argue a BT "creates a more
scalable and human-understandable framework" than an FSM with "dozens of states
and hundreds of transitions", and name hierarchical FSMs as another valid option
([SRC] Nav2 page above). Plain reading [INF]: the real variable is
decomposition, not the notation.

## 3. What real stacks do

**Autoware Universe, behavior_velocity_planner.** Each traffic rule is its own
scene module; the planner "loads modules as plugins" ([SRC] link above).
Listed modules include crosswalk, intersection, stop line, traffic light,
virtual traffic light, speed bump and occlusion spot. The older Tier IV design
says a developer adds a rule by writing a class inheriting `SceneModuleInterface`,
the planner creates a module instance for each map feature ahead and removes it
once passed, and "Minimum value of all scene modules will become the final
velocity profile" ([SRC]
https://tier4.github.io/pilot-auto-ros2-iv-archive/tree/main/design/software_architecture/Planning/LaneDriving/Behavior/BehaviorVelocityPlanner).
The reason given: traffic rules vary by country, so the node must let
developers change them easily. Lesson in plain words: one small module per
rule, created when the rule's map element comes into range, each only able to
slow or stop, merged by "most restrictive wins". Modules do not need to know
about each other. The current page notes the traffic light module treats
unknown or timed-out signal as stop in the real configuration ([SRC] first
link), which matches our REQ-ROUTE-02 ("Red, unknown and blocked cases hold").

**Autoware Universe, behavior_path_planner.** A planner manager activates scene
modules by situation (for example a parked vehicle engages avoidance),
"Managing the execution order when multiple modules are running
simultaneously", and merges their paths; the goal planner "cannot be
simultaneously executed together with other modules"; collision checks run
before and during execution and an unsafe result can cancel an action. Modules
inherit `scene_module_interface.hpp`; lane following is itself one module
([SRC]
https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_planner/).
Lesson: maneuvers that change the path (lane change, avoidance, parking) need
an owner of the path and an exclusion rule, which is a different job from
speed-only rule modules. Autoware therefore has two separate planners.

**Apollo.** "Each driving use case is treated as a different driving scenario";
a scenario is made of stages and "the function of scenarios are realized
through the conversion of stages", with transitions as checks on vehicle state
such as "stopped properly" ([MIRROR]
https://daobook.github.io/apollo/docs/technical_documents/parking_scenario.html;
the official repo pages were not reachable). A Baidu patent describes nested
scenarios: a child scenario such as a stop sign can pause the active one, whose
progress is saved, and the parent resumes at the interrupted stage ([SRC]
https://patents.google.com/patent/US11673576). Tier IV's rationale document
says Autoware chose only a few high-level scenarios because "preparing
combined-scenario modules would make scenario-selector too complex to be
maintained", and treats yielding, traffic lights, crosswalks and intersections
as velocity planning inside one lane-driving scheme rather than separate
scenarios ([SRC]
https://tier4.github.io/pilot-auto-ros2-iv-archive/tree/main/design/software_architecture/Planning/DesignRationale).
Lesson: scenarios with stages and pause or resume are good for maneuvers (park,
pull over). Making every combination (traffic light plus crosswalk plus
obstacle) its own scenario makes the selector the new bottleneck.

**CARLA.** The shipped agents are parameterised hand-written rules: a
`BehaviorAgent` handles lights, signs, speed limits, pedestrians, tailgating and
intersections, with cautious, normal and aggressive presets of thresholds such
as `braking_distance` and `safety_time`; waypoints go to a local planner and a
PID controller ([SRC]
https://carla.readthedocs.io/en/latest/adv_agents/; my "parameterised rules" wording is an
inference). ScenarioRunner, which defines the traffic scenarios the agent is
tested against, encodes each scenario as a behaviour tree ([SRC, via search
summary] https://docsearch.algolia.com/mcp/docs/repo/carla-simulator/scenario_runner).
Lesson: trees were used to script the test world; the agent itself was
thresholds plus rules.

**Bosch Future Mobility Challenge (BFMC).** The 2025 winning-team write-up (VROOM)
uses a finite state machine whose default state is lane keeping and "all FSM
states either begin or end in the Lane-Keeping state". When several flags fire,
a fixed priority applies: pedestrians, then vehicles, then traffic signs and
lights, then path flags; stopping always wins. Overtaking is three phases
(change lane, pass, return) with a rear-camera check before returning; parking
uses a planned maneuver then one correction move; a detection must appear n=4
times in m=6 loops before the agent reacts ([SRC]
https://www.mdpi.com/2075-1702/13/6/514). Lessons: a lane-keeping home state,
a fixed priority order and debounced detections are what a winning small-car
team used; they reached it with an FSM, so a state machine is not a handicap at
this scale. A 2024 team blog also describes a late FSM with little test time
([UNVERIFIED], search snippet only).

## 4. Known failure modes and lessons

- **Flat machine growth.** Transition logic spread across states is what makes
  an FSM hard to extend ([SRC] https://arxiv.org/abs/2005.05842). In this repo,
  `BasicPhase` already carries pairs such as ApproachStop and StopIntersection
  for one rule, and `BasicCourse` holds the bypass candidate, lane history and
  scan history beside it ([LOCAL] `basic_policy.hpp`, `basic_course.hpp`).
  Overtaking while waiting at a crosswalk, or a speed zone active during a
  bypass, would multiply states. [INF]
- **Selector complexity.** Per-situation scenarios push the complexity into the
  selector (Tier IV rationale above). An Apollo bug analysis reports the
  unprotected stop-sign scenario is selected only while the distance to the sign
  is strictly positive, and rerouting made it fall back to lane follow and orphan
  the stop decision ([MIRROR, third-party]
  https://sites.google.com/view/adsfaultlocalization). Lesson: entry and exit
  conditions of a handler must not depend on a single flickering quantity;
  use hysteresis and an explicit "done" event.
- **Behaviour-tree reactivity.** BT.CPP is single-threaded and ticks nodes in
  order; "If any tick() method is blocking, the entire flow of execution will be
  blocked", and threads "should be avoided by default" ([SRC]
  https://www.behaviortree.dev/docs/guides/asynchronous_nodes). In reactive
  nodes, an open issue reports a previously RUNNING child is halted only after the
  newly chosen child's `onStart` runs, so two children are briefly RUNNING, which
  races for ROS action nodes that start in `onStart` and cancel in `onHalted`;
  maintainer activity is recent but the issue is open ([SRC]
  https://github.com/BehaviorTree/BehaviorTree.CPP/issues/1031). A fix for halt
  ordering in reactive nodes was made in the 3.8 line ([MIRROR, search summary]
  https://github.com/BehaviorTree/BehaviorTree.CPP/issues/810). Lesson: if a
  tree is ever used, check the exact installed version's reactive semantics
  against our stop and hold sequence, since "release the stop" and "start the
  bypass" must never overlap.
- **Debugging and observability.** BT.CPP can log every state transition and
  Groot2 replays them, but the free monitor is capped at 20 nodes ([SRC] Groot
  page above). Autoware offers `verbose: true` to inspect module transitions
  ([SRC] behavior_path_planner page). Lesson: whatever structure is chosen, it
  must publish "which handler, which state, why" every tick; we already publish
  `BasicStateV2` with decision and reason, so the same record works. [LOCAL, INF]
- **Noisy inputs.** VROOM debounces detections (n of m) before the behaviour
  layer reacts ([SRC] MDPI link). Keep perception filtering upstream, as the
  design already does (`required_observations_current`, source age in
  interface control).
- **Determinism and replay.** [INF] The existing pattern is right: pure
  `step(now_ns, evidence)` with injected time, no threads, no wall clock inside
  logic, fixed iteration order. A behaviour tree can also be deterministic, but
  only if no node blocks or uses threads, which the BT.CPP guide itself
  discourages.

## 5. Mapping to the competition

| Need | Kind | Notes |
| --- | --- | --- |
| Lane follow | Home state / default reference | Always available; handlers add to it. |
| Stop sign, red light, crosswalk yield, roundabout entry yield | Constraint handler | Produces a hold or a speed cap while its element is in range; never takes over the path. |
| Speed zones | Constraint handler | Speed cap keyed on course position. REQ-COMB-02. |
| Follow a moving car | Constraint handler | Gap-based speed cap. REQ-FINAL-01. |
| Choose route branch | Data lookup in the route cursor | Not a state: at a choice point the route names the exit. REQ-ROUTE-01 says conflicting or unavailable guidance holds or ends the run with a reason. |
| Bypass, overtake | Maneuver handler | Owns the path reference while active; reuses the existing bypass. REQ-FINAL-02. |
| Park | Maneuver handler | Stages with measured standstill and bay pose. REQ-ROUTE-04. |
| Roundabout traverse, turn at intersection | Maneuver handler (after the yield handler releases) | Follows the assigned exit. |
| Surprise rule | Rule data | A rule overlay (closed exit, allowed detour) that the route cursor and handlers read; see section 6. REQ-FINAL-03. |

## 6. Recommendation

**Structure (all inside the mission process; no new node).**

1. **Run and route progress machine.** The mission's existing owner of run
   identity and outcome, extended with a route cursor (which course element is
   next, which exit is assigned). It has few states (idle, running, holding,
   terminal) because rule-specific states live in handlers. The cursor survives
   holds, which REQ-COMB-01 requires ("route and progress across holds").
2. **Rule handlers.** One class per regulatory element or maneuver, created
   when its course element comes into range and discarded after it is passed
   (the Autoware pattern, [SRC] Tier IV page above). Common interface, as a
   sketch of intent rather than final code:
   `Proposal step(std::int64_t now_ns, const Evidence&)` where `Proposal` holds
   an optional speed cap with a reason, an optional hold request with a reason
   and a kind (wait for signal, yield, standstill dwell), an optional
   reference request (lane, bypass path, parking path), a claim flag for
   maneuver handlers, and a done event. Each handler is a small machine with
   three to six states (for example stop sign: approach, hold, dwell, release).
   Constraint handlers may only slow or hold. Only a maneuver handler may supply
   a reference, and only one may be active, so crosswalk and speed-zone
   handlers still apply during a bypass.
3. **Arbiter.** A fixed function, not a machine: speed = minimum of caps
   (Autoware's rule), hold = the highest-priority request, reference = the
   active maneuver's or the lane, reason = the winning handler. Priority is a
   written table, pedestrians then vehicles then signs and signals then route,
   as VROOM does ([SRC] MDPI link). The arbiter's output is what
   `BasicPolicy` already hands to the task layer: `TaskDirective` with
   `HoldDirective`, travel speed and steering ([LOCAL] `task_policy.hpp`), so
   standstill dwell and release logic stay where they are.

**How it fits mission versus authority.** Handlers live on the mission side and
only propose. Motion authority still independently checks live arm, run,
intent, lane, scan, assessment and feedback before issuing any bounded command
([LOCAL] `uamc_authority/README.md`). Because constraint handlers can only add
caution, a handler bug can make the car stop sooner but cannot grant motion.
A maneuver reference passes the same tracker seam and authority checks as the
bypass does today. Run identity and terminal outcomes stay with the mission
(interface control IF-RUN).

**Increment 3.** Refactor `BasicPolicy` into the handler interface with its
existing behaviours as the first handlers (stop sign, crosswalk, bypass),
behaviour-preserving and checked by the existing Basic scenario gate. Then add
signal, roundabout (yield handler plus traverse maneuver), parking maneuver,
and the route cursor. Route choice is a lookup, and a conflicting or missing
assignment becomes a hold with a reason.

**Increment 4 (Semifinal).** Add the speed-zone handler and nothing structural.
Handler lifetime tied to course position gives "carry progress and applicable
rules across transitions and holds" without new machinery. Per-event outcome
records (REQ-COMB-03) come from each handler's done event plus the winning
reason.

**Increment 5 (Grand Finale).** Add a follow handler (gap-based speed cap) and
an overtake maneuver that reuses the bypass plus a legality input from course
rules and fresh gap evidence. Surprise rule: treat the rule as data that the
route cursor and handlers read (closed exit, allowed detour, a changed limit),
so an announced rule changes a table, not a state machine. Keep the final
answer on what the organiser's rule actually requires pending the announcement
(design README, external dependencies).

**Testing.** Each handler is a pure class stepped with injected `now_ns`, so
unit tests are tables of (evidence sequence, expected proposal). The arbiter
gets its own priority-table tests, including combinations such as crosswalk
yield during a speed zone. This is how `BasicPolicy` is tested today.
Scenario gates in simulation exercise combinations. [LOCAL, INF]

**Observability.** Extend the existing per-tick state message so each tick
records: active run state, route cursor, each live handler's id and state, its
proposal, and the arbiter's winner and reason. These land in the bag, so replay
and review (REQ-COMB-03, REQ-FINAL, "trace to one run") do not need a
visualiser. A text trace is enough; a diagram tool is optional.

**Dependencies.** None added. Pi-friendly: no threads, no XML parsing, no
runtime plugin loading.

**Triggers to reconsider.** Adopt BehaviorTree.CPP for a maneuver's internals
if a handler needs retry, fallback and parallel monitoring that its small state
table can no longer express, for example parking with retries. The tree would
sit behind the same handler interface. Before doing so, check the installed
version's reactive-node halt order against the stop and release sequence
(issue 1031 above) and decide on a logging path that does not depend on a paid
Groot2 tier. Adopt Boost.SML only if transition tables become awkward to read
or test.

**Open points for the team.** (1) The priority table above is a proposal, not
a requirement; confirm it against the organiser's rules for simultaneous events.
(2) Speed-zone positions and the surprise rule's form are unknown until the
course and rules are published. (3) The handler interface should be settled
with a small written note in `docs/design/` before Increment 3 coding starts,
because interface control owns data between owners.

## Sources not reachable or not read

- Harel's original statecharts paper (hierarchy and orthogonal regions as the
  answer to state explosion) was not opened; sciencedirect returned 403. I cite
  the BT survey for the scaling claim instead. Reference for later:
  https://www.sciencedirect.com/science/article/pii/0167642387900359 [UNVERIFIED]
- Official Apollo scenario docs and the `modules/planning` README were not
  reachable; Apollo claims rest on a mirror, a Baidu patent and one third-party
  bug analysis.
- BT.CPP's `ReactiveSequence` page and its logger guide returned 404; the
  reactive-node claims rest on the asynchronous guide, issue 1031 and one search
  summary of issue 810. The ROS index lists Jazzy 4.11.1 while apt on this
  machine has 4.11.0; they may differ by a sync date.
- Boost.MSM, the Springer BFMC 2023 open-source stack paper (redirected to a
  login), and the CARLA ScenarioRunner docs (search summary only) were not read.
- YASMIN's execution model, and SMACC2 behaviour beyond its README and release
  page, were not examined.
