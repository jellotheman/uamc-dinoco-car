# 2026-12-10 Increment 3 (Intermediate Heat) decisions

Draft written on 2026-12-10 on branch `increment-3`, forked from `A6-phys` at
`96c4f69`, for the [Increment 3 plan](../development/plans/2026-12-10-increment-03-intermediate-heat.md).
On 2026-12-10 the user agreed D1–D9 as proposed and decided D10. D11 and D12
were added in the plan review passes the same day; later that day the user gave
the go-ahead for stages S and A ("go wild"), which accepts D11 and D12 as
written. Each
decision is **proposed** until the user confirms it. When one is
confirmed, changed or dropped, add a dated line under it and leave the original
text as written.

## Status on 2026-12-11 (stages S and A done in sim)

Increment 3 is partial. Stages S and A are done in simulation and replay on
`increment-3` at `f22c8a0` (not pushed; S3 waits for the Pi). Stages B (T7, T8),
C (T9–T12) and D (C1–C5) are not started. Nothing is physical evidence. ☑ means
implemented as far as stage A goes; ☐ means not implemented, or only partly,
with the note saying what remains. The [handoff](../development/handoffs/2026-12-11-increment-03-stages-s-a.md)
has the gate table and open items.

| D# | Decision (short) | Accepted | Implemented by (tickets, commits) | Done |
| --- | --- | --- | --- | --- |
| D1 | Behaviour layer: rule handlers and an arbiter inside mission | 2026-12-10 (Q1) | T4 `43f5ced`, R1 `d4f7f93`. Qualification and Basic ported. The signal, roundabout and parking handlers are T9–T11 (done in sim). | ☑ |
| D2 | One course model shared by every consumer | 2026-12-10 | S1 `dee1962` (own Dijkstra behind `RouteProvider`), T1 `a415a3a`, T2 `42a7c93`. | ☑ |
| D3 | Route-relative localization with landmark corrections and a `map` frame | 2026-12-10 | T5 `7d8256d`, R2 `3b063e4`; smoothing done (the `D3:` commit after `1be6dc7`, `map` to `odom` blends over 0.4 m of travel). Lateral measurement on the car remains: `d` and `psi` need the lane tracker on the car; no second EKF. | ☐ partial |
| D4 | Authority and stopping generalised, gate kept | 2026-12-10 | T3a `98cb3f9`, T3b `605eed7`, R1. Reverse is refused except in the sim-only parking maneuver: task `reverse_allowed` and arbiter reverse, with a rear-arc stopping assessment for negative speed only (T11 `a1f8323`). Car use needs C1. | ☑ |
| D5 | One small detector on the Pi's CPU plus an observation step | 2026-12-10 | T8a (`6792dcb` on `increment-3`): detector node, detection core, NCNN backend, smoke-tested with COCO YOLOX-nano. T8b (`6370adc`: voting, range, light state, observation node) done in sim; T8c (`5c582b6`: dataset generator, Colab notebook, offline evaluation) built and run in sim; S3 waits for the Pi. The [verified 2026-12-13 hold-out](2026-12-13-verified-detector-training.md) meets the provisional sign and light targets. **Open: closed-loop detection while the car drives the route** (the `observe` check teleports the car to fixed poses); the stage B review fixes are in `R3:` commits (see the log). | ☐ partial |
| D6 | White stop lines and crosswalks as a perception change | 2026-12-10 | T7 (`d6eb115` on `increment-3`): white detector behind `CourseMarkings`, camera landmark events, white-marked Basic variant; Basic passes 6/6 in sim on white marks. Sim half only; real paint is C3. Limits until C3: approach beyond about 25 degrees, bars wider than the 0.37 m lane, a stop line under 2 cm before a crosswalk, and the car's lane node now has no default paint (T8f-a): its profile says `white`, the sim Basic scene still says `colour`. Removal condition for the colour path: archived colour recordings are only re-scored, not recomputed (same condition as keeping the scene-JSON readers); flip the sim default to white at T12. | ☐ partial |
| D7 | Parking: geometric maneuver with closed-loop correction | 2026-12-10 (reverse by default, Q7) | T11 (`a1f8323`, review fixes `d75740d`) done in sim on `inc3-stage-c` (not merged, not pushed): reverse two-arc maneuver with bay-frame corrections and a bay-pose finish; reverse only inside parking. **Open:** forward entry not built (either bay reverses, a forward-only bay is refused; deferred per D7/Q7); C1 and C2 need the car. | ☐ partial |
| D8 | Sim world built from the course model | 2026-12-10 | S2 `2f70ae1` (feasibility), T6a `d901be7`, T6b `c35f454`. The Intermediate scene with scheduled lights exists; scene assets for T7 (white marks) and T11 (occupied bays) come with those tickets. | ☑ |
| D9 | Signals, roundabout and junction movement | 2026-12-10 | T9 (`3643b30`) and T10 (`5326a9d`, review fixes `c3e93e3`) done in sim on `inc3-stage-c` (not merged, not pushed): signal and roundabout handlers through mission, tracker, authority and recorder, `test-sim.sh signal` and `roundabout`. T12 (`23ddfa5`..`9b13204`, review fixes `fd32c1b`..`d761601`) composes them with route crosswalks in one run, `test-sim.sh intermediate`; one `YieldHandler` now serves the roundabout entry and every crosswalk. Sim only (truth observer); nothing is physical evidence. **Open:** tight junction turns and lamp visibility on the car (C4); the organiser's Wi-Fi light feed format; the real-detector run (T12 list). | ☐ partial |
| D10 | Traffic side is a course setting (keep-left) | 2026-12-10 (Q6) | T1 `a415a3a` (reverses every edge), T4 (bypass side from it). | ☑ |
| D11 | Sim truth observer, so behaviour and perception are proven separately | 2026-12-10 (go-ahead) | T6b `c35f454`, R2 `2ebd073` (`uamc_sim_guard`). Perception evidence still needs the real detectors (T8, T12). T12's Intermediate run uses the truth observer in place of a perfect detector (the user's decision); the detector swap is not verified for it. | ☑ |
| D12 | Start pose declared by the task | 2026-12-10 (go-ahead) | T5 `7d8256d` (`start_id` in the task definition), R2 `3b063e4` (start on Arm). A random start is Increment 4–5 work. | ☑ |

The evidence comes from five research pages written the same day:

- [AD reference study](../reference/ad-reference-study.md) (Simon Li's ROS 1
  BFMC stack, `cb73d5ad`);
- [Behaviour architecture research](../reference/behaviour-architecture-research.md);
- [Camera detection on the Pi 5](../reference/pi-camera-detection-research.md);
- [Route, localization and parking research](../reference/route-localization-parking-research.md);
- [Increment 3 codebase survey](2026-12-10-increment-03-codebase-survey.md)
  (the repo at `96c4f69`).

**Sim or car.** Every decision below is built and checked in simulation and
replay first. None of it is physical evidence until A6-phys Phase B and U4
close (the [pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md#status-on-2026-12-10-open-and-not-blocking-increment-3)).
The "On the car" line of each decision says what only the car can show.

## Facts found or calculated before planning

Each fact is from the page cited. The calculations are the research workers'
own and are marked as such there.

| Fact | Value | Source |
| --- | --- | --- |
| Route graph | 505 nodes, 556 directed edges, MIT licence (Bosch / BFMC organisers). Co-located junction nodes encode the legal turns, so they must not be merged. | [racetrack reference](../reference/techfest-racetrack.md#digital-route-graph), [images licence](../reference/techfest-racetrack-images/LICENSE) |
| Raw graph drivability | 13 of 604 consecutive node triples imply a radius under the car's 0.411 m. Raw nodes are not drivable, so the path needs smoothing with a curvature check. | [route research §4](../reference/route-localization-parking-research.md#4-smooth-paths-from-sparse-nodes-for-rpp) (calculated) |
| Roundabout | An open chain of nodes 333–341. Lane-centre radius is about 0.64 m (drawing) or 0.70 m (graph fit), drivable at about 18–20° of steering. | [route research §6](../reference/route-localization-parking-research.md#6-roundabout) (calculated) |
| Parking | Parallel bays only, five on each side of the bottom road, 76.5 × 35 cm. One reverse move of two full-lock arcs fits: 0.584 m of bay used, best margin 70 mm, and only if the car ends about 11 cm rear-biased. | [route research §5](../reference/route-localization-parking-research.md#5-parking) (calculated) |
| LiDAR map | Fixtures are mostly below or at the 175–210 mm scan plane, so AMCL or SLAM against a LiDAR map is unlikely to work. This is inferred from geometry and needs one real scan to confirm. | [route research §3.3](../reference/route-localization-parking-research.md#33-why-a-lidar-map-does-not-work-here) |
| Odometry drift | 0.8–4.6 % in the sim, and the encoder read 13 % short in tight hand-pushed turns. A lap can't be held by dead reckoning alone. | [A6-sim evidence](2026-12-10-a6-sim-rpp-evidence.md), [A4 on car](2026-12-09-a4-ekf-on-car.md) |
| Pi 5 detector speed (published) | YOLOX-nano at 416: 38.6 FPS; PicoDet at 320: 53.7 FPS; YOLO-Fastest v2 at 352: 78.5 FPS, all with NCNN. The table may come from an overclocked Pi. | [detection research](../reference/pi-camera-detection-research.md) |
| What blocks Increment 3 in the code today | The mission has two hard-coded branches. Authority rejects a phase going backwards and has a `basic_` boolean. Every drive needs a paired-lane observation, and the stopping assessment accepts only the `"lane_tracker"` source. There's no `map` frame. Reverse is refused end to end. The sim draws only linear chains. Course data is copied into five consumers. | [survey §9.2](2026-12-10-increment-03-codebase-survey.md#92-places-that-will-fight) |
| AD | Its behaviour is one flat 13-state enum in an 1844-line file, with blocking waits. It localises by dead reckoning plus landmark snaps after an initial fix. It parks with an open-loop three-stage S-curve and no final pose check. It has no roundabout yield. Its licence is unclear (an Apache template with no holder, GPL ALGLIB, AGPL weights). | [AD study](../reference/ad-reference-study.md) |

## D1. Behaviour layer: rule handlers and an arbiter inside mission

**Confirmed by the user on 2026-12-10** (Q1), with D2–D9 agreed as proposed.

**Proposed.** Split mission's decision logic into three parts:

1. **A run and route machine.** A small state machine for the run (armed,
   driving, holding, finishing, ended) plus a *route cursor*: which edge of the
   route the car is on and how far along it. Picking a branch is a lookup at the
   cursor, not a state.
2. **Rule handlers.** One small C++17 class for each traffic rule or maneuver:
   stop sign, crosswalk, traffic signal, roundabout entry, parking, bypass, and
   later speed zone, following and overtaking. Each is its own little state
   machine, stepped with the current time and evidence and unit-tested without
   ROS. It returns a *proposal*: a speed cap, a hold request, a reference
   request, or "done".
   - *Constraint* handlers can only slow or hold.
   - *Maneuver* handlers (bypass, roundabout traverse, parking, later overtake)
     can own the path, and only one is active at a time.
   - A handler is created when its feature on the route comes into range and
     removed once passed (Autoware's pattern).
3. **A fixed arbiter.** The lowest speed cap wins, the strongest hold wins, and
   the path comes from the active maneuver or else the lane. Its output feeds
   the existing hold and task directives. Every tick records each live handler,
   its proposal and the winning reason, so a recording shows *why* the car did
   what it did.

Motion authority stays a separate gate. A handler bug can make the car stop
sooner but cannot grant motion.

**Why.** This is the "traditional spread of state machines", but as many small
ones combined by a fixed rule rather than one big one. The current `BasicPolicy`
is one 11-phase `switch`. Adding signal, roundabout, parking and route
(Increment 3), then zones (4), then following, overtaking and the surprise rule
(5) to it would multiply cases. Autoware does it this way (one module per
regulatory element, merged by the most restrictive speed), and so did the 2025
BFMC winners (a lane-keeping home state with fixed priorities and filtered
detections). The architecture doc already says to use a small C++17 state
machine and defer behaviour trees.

**Why not BehaviorTree.CPP now** (the user asked on 2026-12-10). Coming with
Nav2 makes it cheap to install. That's not the deciding factor, and it is not
ruled out:
- Nav2 uses it to drive Nav2's own navigator, which we don't run: we host the
  RPP controller in-process.
- A behaviour tree is best at *one task at a time with fallbacks* ("try A, else
  B"). The traffic rules here act *at the same time*: a speed zone, a crosswalk
  and a red light can all constrain the car at once, and the arbiter takes the
  most cautious. In a tree that needs Parallel nodes and a blackboard, which is
  exactly where its reactive-node pitfalls are.
- Debugging: its free monitor is capped at 20 nodes.
- Where a tree fits well is *inside* one maneuver, such as parking with retries,
  or later an overtake. The handler interface leaves room to write that
  maneuver as a tree without touching the rest.

**Rejected for now.**
- *BehaviorTree.CPP* (MIT, already installed with Nav2): it solves composing
  long-running tasks, which the arbiter does in plain code. It has known
  reactive-node pitfalls, and the free monitor is capped at 20 nodes. A single
  maneuver's internals (parking with retries) can become a tree later behind
  the same handler interface.
- *SMACC2, YASMIN, Boost.SML*: extra dependencies for machines of three to six
  states.
- *AD's flat enum*: it is the structure that doesn't scale.

**Later increments.** Increment 4 adds a speed-zone handler and a route that
loops. Tying a handler's lifetime to route position carries progress and rules
across holds. Increment 5 adds a follow handler and an overtake maneuver that
reuses the bypass geometry. The surprise rule is data that the route cursor and
handlers read, for example a closed exit that blocks an edge.

**On the car.** Nothing new: it is pure logic, and the same code runs in sim
and on the car.

## D2. Course data: one course model shared by every consumer

**Proposed.** A new pure C++17 library package (name to settle; `uamc_course`
for now) that loads:

- the TechFest GraphML: nodes, edges, the `dotted` flag, keyed by node ID;
- a team-written YAML *overlay* that adds what the graph lacks: stop lines,
  signals and the movements they control, crosswalks, roundabout entries and
  yield zones, bays, and later speed zones and passing permission. Every item
  has a stable ID, a source and a revision.

It validates both, plans routes (Dijkstra over directed edge IDs, never merging
co-located nodes), and gives a single typed **course snapshot**. Mission,
authority, perception, the sim world writer, the scorers and the operator view
all read the same snapshot. Today they each get their own copy of the Basic
numbers as flattened parameters.

**Why.** The survey found course numbers copied into five consumers, and the
GraphML would multiply that. The IF-COURSE contract in
[interface control](../design/interface-control.md) already asks for stable IDs,
revisions and rules with source and scope, and nothing implements it yet.
Parsing uses Boost.Graph `read_graphml` or tinyxml2, both installed and
licence-clean, at about 300 lines.

**Nav2 Route Server** (`ros-jazzy-nav2-route` 1.3.14, available on Jazzy) does
search plus edge metadata. It uses straight segments, defaults to the `map`
frame and has its own tracking action, which overlaps what mission owns.
Proposed: a one-day spike (S1) behind a `RouteProvider` interface, not a hard
dependency.

**Later increments.** Speed zones and passing permission are new overlay fields.
A full-circuit route is a loop in the same graph. The surprise rule blocks an
edge.

**On the car.** The real arena has to be registered to the graph's frame. The
organiser hasn't confirmed the layout, so the overlay for the real course is
a labelled practice assumption until they do.

## D3. Localization: route-relative, with landmark corrections, as a real `map` frame

**Proposed.** A `course_matcher` node keeps the car's position as route edge,
distance along it (`s`), sideways offset (`d`) and heading error.

- `s` advances from odometry.
- `d` and heading are corrected by the lane tracker when it sees a lane.
- `s` is *snapped* at known landmarks (stop line, crosswalk, a sign with one
  matching landmark ahead), with a gate that rejects implausible jumps.

It publishes `map → odom`, and the existing EKF keeps `odom → base_link`
unchanged. This is the REP-105 layout, in which `map` may jump and `odom`
doesn't. Corrections are spread over 0.3–0.5 m of travel and frozen during a
maneuver (parking runs in a bay-relative frame). The run record gets the age and
size of the last correction.

**Why.** There's no positioning device: TechFest removed BFMC's, and AD used it
only for the start pose. A LiDAR map is unlikely to work on a flat painted track.
Drift of up to 4.6 % needs a correction roughly every 5 m. AD does the same
thing (dead reckoning plus sign and stop-line snaps), which supports the
approach.

**Rejected.** AMCL or `slam_toolbox` against a LiDAR map (geometry argues
against it; one real scan would settle it); pure dead reckoning.

**Later increments.** A Semifinal circuit is just more landmarks. A second
`robot_localization` instance fusing the snaps as absolute poses is a documented
upgrade if needed. This also fixes "no car pose in the operator view" (G6),
because the view can draw `map → base_link`.

**On the car.** The real correction rate, and how often a landmark is missed,
depend on perception on real paint. That's why the plan adds a supervised route
drive (C4) when the car is back.

## D4. Authority and stopping: generalise the Basic-specific checks, keep the gate

**Proposed.** Before any new behaviour, make authority task-neutral without
weakening it:

- **Task state.** Replace `BasicStateV2` and the `basic_` boolean with a generic
  task-state message: task ID, active handler and phase, an `epoch` counter,
  route edge and `s`, reason. Drop "phase may not go down" in favour of "epoch
  may not go down", so a roundabout re-yield or a retry can be expressed.
- **Required inputs per task.** A per-task table of required inputs replaces
  the boolean.
- **The lane gate** becomes "a current reference source": the lane where there
  is paint, the course reference inside a junction, roundabout or bay. The
  source is checked for freshness the same way.
- **Stopping assessment** accepts any declared reference source, not only the
  `"lane_tracker"` literal.
- **Finish rules become data:** obstacle band (Qualification), marker band
  (Basic), bay pose, route end.
- **Reverse** becomes representable: negative speed is allowed only while a
  parking maneuver is active, with a rear-facing stopping arc.

Qualification and Basic must behave exactly as before. That is the regression
gate: `test-sim.sh all` and the scorer outputs.

**Why.** The survey found each of these hard-wired to Basic or to a paired lane.
This also closes the generic task-state item (G6) the way the naming audit asked:
a new generic interface, not a rename.

**Later increments.** The Semifinal needs one task state across the whole
circuit and a per-event trace (REQ-COMB-03): the epoch and handler fields give
both. Moving traffic in the Grand Finale needs nothing new here.

**On the car.** The reverse stopping arc is the first reverse motion the car will
ever make. It waits for the U4 bench test and a separate reverse bench check (C1).

## D5. Detection: one small detector on the Pi's CPU, plus a separate observation step

**Proposed.**

- **Detector.** A C++17 composable node runs one small detector trained on our
  classes: the nine signs, the traffic-light housing, the pedestrian doll and the
  obstacle car. It uses NCNN on the Pi 5 CPU with 2 threads, on 640 × 480
  frames downscaled to about 416 × 320, at about 7 Hz on the latest frame only.
  It publishes `vision_msgs/Detection2DArray` with the image's own timestamp.
- **Model.** YOLOX-nano first (Apache-2.0); YOLO-Fastest v2 or PicoDet-S as
  backups.
- **Light state.** Read by brightness and hue inside the detected housing crop,
  plus lamp position. It is not three detector classes, which handle glare and
  auto exposure poorly.
- **Observation node.** A second node votes across frames (signs 3 of 5,
  pedestrians and cars 2 of 3), gets range from the LiDAR for pedestrians and cars
  or from known size for signs and lights, and publishes a typed team observation.
  Mission binds a confirmed sign to the next matching overlay feature on the
  route; it never uses sign range as a stop distance.
- **Training data.** Randomised Gazebo frames using the printable sign textures,
  then 100–300 real images per class from the car (C3), and a hold-out set from
  a separate session.

**Updated on 2026-12-10 after Q2 ("whatever gives us more options").**
- **Model-agnostic node.** The detector node takes any model exported to NCNN
  with a class list and input size, so YOLOX-nano, YOLO-Fastest v2, PicoDet or
  Ultralytics YOLO are configuration, not code.
- **Default model.** The default trained model is YOLOX-nano (Apache-2.0),
  because it keeps every option open. An AGPL model would force the repository
  and the weights to be published, and that can't be undone.
- **Training (Q3).** Training runs in a Google Colab notebook kept in the repo.
  The user imports it, runs it on a free GPU and brings back the NCNN files.
  The Oracle Always-Free VPS is an ARM CPU machine, which suits dataset
  generation or conversion, not training.

**Why.** Ultralytics' YOLO is AGPL-3.0, which would require publishing the whole
repo and the weights (see question Q2). The published Pi 5 speeds give headroom
at 7 Hz. Estimated CPU is 0.3–0.5 of one core, which T11 in A6-phys can confirm
against the rest of the stack. AD used YOLO-Fastest v2 on NCNN at 352 plus an
HSV light classifier, the same shape as this proposal.

**Fallbacks.**
- The Raspberry Pi AI HAT+ (Hailo-8L, from $70) if the CPU budget fails.
- Classical colour-and-shape detection plus a tiny classifier if the learned
  model fails on real props.
- The Coral USB is rejected (retired).

**Later increments.** The obstacle-car class plus LiDAR range is the
moving-traffic input the Grand Finale needs. Pedestrians are already covered.

**On the car.** All of it: the domain gap from sim to real props is the largest
Increment 3 risk (see the risk table in the plan).

## D6. White stop lines and crosswalks: a perception change, separate from the detector

**Proposed.** Replace the rehearsal-colour detection (blue, green, magenta, inside
the lane node) with white transverse-line detection on the bird's-eye lane image:
a stop line is a row of white across most of the lane width (AD uses a 75 %
threshold), and a crosswalk is a run of repeated stripes. Keep the colour
detector selectable so the old Basic courses and recordings still replay.

**Why.** It blocks Basic on the car (A6-phys D8, G7), and the same events are the
landmarks D3 snaps to. It costs far less CPU than the learned detector.

**On the car.** Real white paint, glare and seams. The same C3 capture covers it.

## D7. Parking: a geometric maneuver with closed-loop correction

**Updated on 2026-12-10 after the organiser said "forward or reverse parking,
anything is fine".** A two-arc sweep (rear-axle model, corners only, the
neighbouring bays' lines off-limits) gives:
- **Forward entry:** at best **24 mm** clear of the bay's end marks, which is
  impractical with about 100 mm of encoder error.
- **Reverse entry:** about **100 mm** clear. The research page's 70 mm used
  stricter assumptions.

So forward entry works only if the car may cross the lines of an **empty
neighbouring bay** while it parks. Proposed:
- Plan both directions with the same tool, and pick forward when the overlay
  marks the neighbouring bays as usable (it avoids reverse gear entirely).
  Otherwise pick reverse.
- Ask the organiser whether crossing an empty neighbouring bay is allowed (Q7).
- Reverse support (T11) stays, because the Semifinal's continuous circuit
  probably needs the car to leave the bay.

**Decided on 2026-12-10 (Q7): assume neighbouring bays may be occupied.**
- **Reverse is the default.** Forward entry is kept only as an overlay option
  for a course that marks neighbouring bays as free and usable.
- **Reverse gear is now required for Increment 3,** so the C1 bench check
  (reverse sequence, steering and odometry sign in reverse) becomes a
  must-have before any physical parking.
- **Occupancy checks cover three bays:** the assigned bay and both neighbours.

The sweep script was a throwaway in the session scratchpad and isn't kept.
T11 repeats the calculation with the full footprint as a test.

**Proposed.**
- **Path.** A mission-owned parking maneuver plans one reverse move of two arcs
  into the assigned bay, then makes up to two short corrections, all in a
  bay-relative frame. The tracker gets single-direction paths: RPP's
  `allow_reversing` doesn't split at direction changes.
- **Occupancy.** A bay counts as available only if the LiDAR sees it clear.
- **Finish.** The run finishes on a bay-pose check (D4): the footprint inside the
  marks, heading within tolerance, measured standstill.

**Why.** It is a known bay with a known shape, so Smac Hybrid-A* would be
overkill on a Pi. AD's open-loop S-curve has no pose check, and REQ-ROUTE-04
needs one. The worst-case encoder error on that arc is about 100 mm, which is
larger than the 70 mm margin, so the correction moves are necessary.

**On the car.** Reverse gear behaviour (many hobby ESCs need
brake, neutral, reverse), the slowest steady speed, and real overhangs. C1 and C2
measure them. The 70 mm margin is the same size as the footprint's 1.5 cm error
plus encoder error, so parking is the tightest physical item.

## D8. Simulation: build the sim world from the same course model

**Proposed.** The sim world writer draws lanes, junctions, the roundabout, bays,
stop lines, crosswalks, textured signs and traffic lights from the course
snapshot (D2), using a section of the real TechFest graph. Traffic lights change
colour on a schedule given by the scenario.

- **Scorers.** The scorers share a core that checks per-event outcomes by overlay
  ID, and `score_basic` and `score_practice` become thin users of it.
- **Old scenes.** The existing Qualification and Basic scenes stay as they are.

**Why.** The survey found the sim can only draw linear chains with no junctions,
lights, signs or bays. Drawing from the course model means the Semifinal's full
circuit and the Grand Finale's scene come almost free, and sim, mission and
scorer can't disagree about where things are. A per-event scorer is also what
REQ-COMB-03 asks for.

**Spike first (S2).** Whether headless Gazebo renders sign textures, how to
switch a light's colour on a schedule, and whether the sim camera (0.30 rad down
at 0.17 m) sees a 24 cm light at all.

**On the car.** Nothing. The sim is where these scenarios are rehearsed.

## D9. Signals, roundabout and junction movement

**Proposed.**
- **Signal handler.** Holds before the stop line unless the light's state for
  the route's movement is green *and* the junction exit is clear. Red, yellow,
  unknown and stale all mean hold (REQ-ROUTE-02).
- **Junction movement.** The reference through the junction comes from the course
  model (D2), because there is no lane paint inside a junction.
- **Roundabout handler.** Waits at the entry while the yield zone on the ring
  is occupied (LiDAR, or detector cars), then follows the fitted ring arc, then
  takes the route's exit (REQ-ROUTE-03). Use a 0.3–0.4 m lookahead on the ring.
- **Organiser signal feed.** On 2026-12-10 the organiser confirmed the car
  "can technically read traffic-light information over Wi-Fi", and that light
  timing varies, so the car must detect the change from red to green. The
  camera stays the primary source. The Wi-Fi feed has no published format yet. It would be a second source behind the same observation
  type if it ever arrives.

**On the car.** Tight junction turns with no lines, and seeing a small lamp at
distance.

## D10. Traffic side: a course setting, not code

**Decided by the user on 2026-12-10 (Q6): keep left.** The user read the
organiser's "Right hand drive" in its standard sense (steering wheel on the
right, paired with left-hand traffic, as in India). Increment 3 courses
therefore use the published graph with every edge reversed.
- **Consequences:**
  - The roundabout runs clockwise.
  - Bypass and overtaking depart to the **right**, toward the oncoming lane.
  - Stop lines, signs and bays sit on the left of each approach.
- **Existing scenes.** The Qualification and Basic scenes keep their current
  side (keep-right, bypass to the left) as an explicit setting, so the
  regression gate stays identical. New courses are keep-left.
- **Still to confirm with the organiser.** The published graph, and drawings
  copied from BFMC, are keep-right. Ask whether the physical track is mirrored
  or re-marked for keep-left; for example, the roundabout sign's arrows run
  counter-clockwise in the BFMC print file. Since the side is a setting, either
  answer costs overlay data, not code.
- **Detector training.** Don't flip images horizontally for signs with a
  direction: one-way, highway entry and exit, and the roundabout arrows.

**Found on 2026-12-10.**
- **The graph is keep-right.** The original TechFest GraphML (SHA-256
  `4e946838…`, the file the racetrack reference checked) has `y` pointing up and
  drives **on the right**. Every one of the 286 two-way road pairs checked has
  the opposite lane on the driver's left, and the roundabout nodes 333–341 run
  counter-clockwise.
- **AD's copy is mirrored.** AD's `Competition_track_graph_modified_new.graphml`
  has its `y` axis flipped. Don't mix the two files.
- **The organiser's phrase is ambiguous.** The organiser wrote "Right hand
  drive". In Indian and British usage that means the steering wheel is on the
  right, so traffic keeps **left**, the opposite of the graph. It may instead
  mean "drive on the right", matching the graph and BFMC. Q6 asks.

**Proposed.** Make the traffic side a course setting.
- **Keep-left from the same graph.** Reversing every edge of the published graph
  gives a valid keep-left graph: each lane runs the other way, the roundabout
  turns clockwise, and every legal route reverses into a legal route.
- **The overlay is per side.** Stop lines, signs and bays sit on the other side
  of each approach, so each traffic side needs its own overlay data.
- **Today's code assumes keep-right.** The Basic bypass departs to the left
  (survey §9.2, item 12). It becomes "toward the oncoming lane", taken from the
  course setting.

**Later increments.** Overtaking in the Grand Finale passes on the
oncoming-lane side, so it uses the same setting.

## D11. A sim truth observer, so behaviour and perception are proven separately

**Proposed on 2026-12-10, in the plan's first review pass; accepted with the go-ahead the same day.** A sim-only node
reads the course snapshot and the simulator's true pose (`/sim/truth`). It
publishes the same typed observations and landmark events the real detectors
will publish:
- the light state for each movement;
- the signs on the approach;
- bay and ring-zone occupancy;
- stop lines and crosswalks.

It adds stated noise, delay and dropouts.
- **Before the detectors are good:** the behaviour tickets (signal, roundabout,
  parking) and the course matcher use it, so they don't wait for the detectors
  or inherit their errors.
- **Afterwards:** the same scenarios run again with the real detectors.

**Why.** Without it, T9–T11 depend on T8, and a perception miss looks like a
behaviour bug. Autoware's planning simulator works this way. It also lets the
test suite inject exactly the cases REQ-ROUTE-02 names: red, unknown, stale and
blocked.

**Guard.** A run with the truth observer records it in `session.json`, and no
result from it counts as perception evidence. The physical launch can't start
it.

**Later increments.** Moving-traffic and overtaking scenarios in the Grand
Finale can be rehearsed with perfect observations first, then real ones.

## D12. Start pose: declared by the task

**Proposed on 2026-12-10, in the plan's first review pass; accepted with the go-ahead the same day.** Each task declares
its start as a graph node plus an offset, recorded in the course snapshot and
in `session.json`. The course matcher initialises `map → odom` from it at Arm.
The car is placed by hand at the start, as today, and a wrong placement shows up
as a rejected first snap.

**Why.** Route-relative localization needs a known starting point. The
organiser hasn't given a start pose, and the arena drawing marks a start spur.

**Later increments.** The arena drawing also flags a "random-start area". If an
event uses it, the course matcher needs a start-up mode that finds its place
from the first landmarks. This is new work, listed in the plan's
later-increments table.

## Organiser information received on 2026-12-10

Forwarded by the user (a chat screenshot):
- Light timing varies, and the car must detect the change from red to green
  (D9).
- The car can read traffic-light information over Wi-Fi (D9).
- Forward or reverse parking are both fine (D7).
- Red bus lane and fog zone rules will come the next day. These are course rules
  for the overlay (lane use, zone type). The overlay format must allow a lane-use
  rule on an edge and a zone with a type, not only speed zones.
- "Right hand drive" (D10, Q6).

## Questions for the user

Asked on 2026-12-10. Answers go here with their date.

- **Q1.** Confirm D1, the many-small-state-machines design, over one larger
  state machine or BehaviorTree.CPP.
- **Q2.** Is the repository (`jellotheman/uamc-dinoco-car`) public, or will it be?
  If everything, weights included, will be public, Ultralytics YOLO (AGPL-3.0)
  is an option. Otherwise D5 uses YOLOX-nano (Apache-2.0).
- **Q3.** Where should detector training run? The WSL machine has no GPU
  mentioned and about 5 GB RAM, which is too small to train in reasonable time.
  Options: a free cloud GPU notebook, another machine you have, or a small model
  trained on CPU overnight.
- **Q4.** Is the Pi reachable while the car is packed? Benchmarking the detector
  on the Pi (S3) needs the Pi powered, not the car.
- **Answers on 2026-12-10.**
  - **Q1:** confirmed.
  - **Q2:** "whatever gives us more options", so D5 uses a model-agnostic node
    with an Apache-2.0 default.
  - **Q3:** train in a Colab notebook the user imports later (Oracle VPS
    available).
  - **Q4:** the Pi is not powered, so S3 waits, and implementation doesn't.
  - **Q5:** see the organiser information above.
- **Q6 (answered 2026-12-10: keep left, D10).** Does "right hand drive" mean the car drives in the right lane, as the
  published graph does, or keeps left?
- **Q7 (answered 2026-12-10: assume neighbouring bays may be occupied, D7).**
  May the car cross the lines of an empty neighbouring bay while it parks? And
  are neighbouring bays ever occupied?
- **Q5.** Parking, signal and route criteria from the organiser are still missing:
  parking tolerance, start pose, whether neighbouring bays are occupied, signal
  timing. Proposed: labelled practice assumptions until they come. Do you have
  any organiser information beyond the website and the brief?

## Implementation log

- **2026-12-14, B9a crosswalk rule (sim only).** D-5 has one rule: stop at every crosswalk.
  Basic reads zones through the shared reader (`d9d2022`); crosswalk zones reach a provisional
  0.125 m past each kerb (`08bc271`); recorded-rule scoring (`cd66e21`) and route full stops
  (`4d502a0`) follow, with a kerb pedestrian case (`ef4e916`). The route release after the stop
  uses the window's whole clear view because `cw_east_road` has 0.40 coverage at its truth hold
  pose (B8a recording; logs `0210-B9-plan-crosswalk-view.log`, `0211-B9-plan-crosswalk-obs.log`,
  `0211-B9-plan-crosswalk-window2.log`). The strict clear-after-stop reading remains a user
  question; kerb width remains an officials' question. The doll remains static after clearance;
  there is no physical crosswalk-zone producer. No physical readiness is established.


Dated entries per ticket, newest last. Each cites its commit on `increment-3`.

- **2026-12-10, go-ahead.** The user approved stages S and A ("go wild") while
  away from the keyboard, so open questions are settled by the coordinator and
  recorded here, not asked. S3 stays waiting for a powered Pi.
- **2026-12-10, T3a interface set.** Added 17 messages to `uamc_interfaces`
  (existing messages untouched): `TaskState`, `NamedSourceRef`, `RouteProgress`,
  `LandmarkEvent`, `ObservationMeta`, `SignalObservation`/`SignalState`,
  `SignObservation`/`SignInstance`, `BayObservation`/`BayState`,
  `ZoneObservation`/`ZoneState`, `ObjectObservation`/`ObjectInstance`,
  `DecisionRecord`/`HandlerProposal`. `geometry_msgs` is a new dependency. No
  topic is published, so the recording list is unchanged.
  - **Choices.** `TaskState` keeps today's Basic fields as generic ones:
    `phase_id` (Basic constants) plus a `phase` name, `state` (Travel, Hold,
    Finish, Fault, so authority can revoke on Fault without knowing a task's
    phases), `epoch` counter plus `epoch_since` (today's `reference_since`),
    named `sources` (camera, scan) and `evidence_coverage` (bypass coverage).
    Runtime `reverse_allowed` and `finish_status` are in; the task definition
    (required inputs, finish rule, start pose, handlers) is configuration owned
    by T3b's task-definition type, per the seams page. One `DecisionRecord` per
    tick. Every observation shares `ObservationMeta`, so truth and camera
    publishers differ only in `source`. Per-kind observation messages (not one
    aggregate) keep each source's acquisition stamp separate for freshness.
    No `vision_msgs` dependency: the detector output stays
    `Detection2DArray` and these are the typed layer above it. Kept minimal:
    nothing only T9-T11 might need beyond the listed observations.
  - **Interface-control check.** Mismatches are listed in the new "Increment 3
    interface set" section of `docs/design/interface-control.md` (no per-rule
    revision, no deadline fields, no full state covariance, no predicted
    intervals for moving traffic). Only that section was added.
  - **Tests.** gtest `test_increment3_messages` (8 cases) pins constants,
    defaults and that the occupancy values equal the Basic coverage values.

- **2026-12-11, S1 result (Nav2 Route Server spike, no code in the workspace, no commit).**
  Ran `nav2_route` 1.3.14 for real: `apt-get download` and `dpkg -x` into a
  scratch prefix (only `backward_ros` was also missing; everything else was
  installed). GraphML (SHA-256 `4e946838…`, verified) converted by a throwaway
  script to GeoJSON: Point nodes, one-segment MultiLineString edges, edge IDs
  `1000+i`, metadata `dotted`, `lane_use`, `abs_speed_limit` (0.5 on the
  roundabout). A keep-left file reversed every edge. Evidence (scratch only):
  `/tmp/claude-1000/-home-sreer-projects-uamc-v2/8e9dd6f5-49fb-45ce-b6e5-00d57273073b/scratchpad/s1/work/` (`convert.py`, `*.geojson`, `client.py`, `batch_right.txt`,
  `block_right.txt`, `coloc_right.txt`, `left.txt`, `server_right.log`).
  - **Loads and keeps the graph intact.** 505 nodes and 556 directed edges load in
    about 9 ms. The 36 co-located junction nodes (11 groups) stay separate
    vertices, and requests are by node ID. 4484 consecutive route node pairs
    checked: every one is backed by a real directed edge. 57-to-58 (same x,y, no
    edge) returns NO_VALID_ROUTE (405): no illegal junction U-turn.
  - **Same answers as our own Dijkstra.** 200 random ID pairs per graph against a
    Python Dijkstra over directed edges: equal cost in all reachable cases,
    same unreachable set (right 193 equal and 7 unreachable, left 198 and 2).
    Roundabout routes sensible (332 to 342 through 333-334-335; 341 to 333 goes
    round via 331-332). Keep-left (every edge reversed): the roundabout runs
    clockwise, 335 to 342 now takes a long way round, 342 to 335 is direct.
  - **Metadata usable by scorers.** `SemanticScorer` (string key, here
    `lane_use`) and `PenaltyScorer` (float) read edge metadata: a 100 penalty
    on roundabout edges made 332 to 398 route round the long way. A bool such as
    `dotted` is not float-readable by `PenaltyScorer`; store numbers or strings.
    `AdjustSpeedLimit` operations only fire in `compute_and_track_route`
    (tracking needs TF); not run.
  - **Blocking.** `DynamicEdgesScorer` service
    `/route_server/DynamicEdgesScorer/adjust_edges` (`closed_edges`,
    `opened_edges`, cost adjust) works: closing one edge changed the route to
    the exact detour our Dijkstra gave, reopening restored it, closing the only
    entry gave 405. Closed IDs persist across `set_route_graph` (graph swap) and
    must be reopened by ID. Runtime `set_route_graph` works.
  - **Reporting.** `ComputeRoute` result: `route.nodes[].nodeid`,
    `route.edges[].edgeid` (uint16), `route_cost`, plus a dense `nav_msgs/Path`
    (about 5 cm spacing; ~1300 poses for a 150 m route). Plenty for a route cursor.
  - **Cost.** Extra runtime deps: `nav2_route` (584 kB deb, about 2.2 MB of
    libs) plus `backward_ros`; `nav2_core`, `costmap_2d`, `util`, `msgs` are
    already in the workspace, nanoflann/nlohmann-json are header-only. A
    separate lifecycle node: needs `configure` and `activate`; with no
    lifecycle manager it still activates and serves (bond just waits). By ID
    requests it needed no TF and no costmap (only pose requests and tracking do).
    Measured on x86: RSS 50 MB, ~1% CPU idle, planning 0.15 ms mean (0.4 ms
    max) per request, 2 to 26 ms client-side for the action round trip. Pi 5
    estimate: 3 to 5 times slower, still well under 5 ms, RSS ~50 MB.
  - **Gotchas for T1.** IDs are uint16: an edge ID of 70000 wrapped silently to
    4464. Duplicate edge IDs load with no error and no warning. Node and edge ID
    namespaces may overlap (tested). Coordinates are used as given; `frame`
    defaults to `map` and the file's `crs` is ignored. The graph is y-up and in
    metres (x 0.33 to 20.36, y 0.32 to 13.45), so keep-right and keep-left are
    one file reversed.
    Our loader must itself validate unique IDs below 65536.
  - **Recommendation (D2 default stands).** Build our own Dijkstra over directed
    edge IDs in the course library behind `RouteProvider`. Route Server gives
    the same results but adds a lifecycle node, a GeoJSON conversion step, a
    uint16 ID limit, silent load errors, and an action interface and straight
    segment geometry we would not use, while the overlay (stop lines, signals,
    bays, zones, block rules, validation by ID) has to be ours anyway. The
    search itself is about 40 lines. Keep `nav2_route` as a drop-in
    `RouteProvider` option: the converter and client in the scratch dir show
    it works, so nothing is lost. Reconsider only if we need Nav2 operations
    or costmap-aware scoring.

- **2026-12-11, T1 course model library (`uamc_course`).** New ROS-free C++17
  package, one shared library, 29 gtests. tinyxml2 (GraphML), yaml-cpp (overlay)
  and OpenSSL libcrypto (SHA-256; installed, so no hand-written hash) are linked
  privately, so no public header exposes them. `CourseSnapshot::build(graph,
  overlay)` is the single entry point and returns an immutable snapshot;
  `RouteProvider` plus `DijkstraRouteProvider` plan over directed edge IDs.
  - **Choices.** Edge IDs: the TechFest file has none, so `1000 + file position`
    (S1's scheme), integer `id` attributes honoured, all IDs checked unique and
    0..65535. Keep-left swaps `from`/`to` of every edge and sets `reversed`; IDs
    stay, so an ID names the same drawn segment, and overlay offsets run along the
    final direction. One ID namespace across the whole overlay so the T6 scorer can
    key by ID alone. Zones carry a `kind` and generic rules (type plus string
    params) for the coming bus-lane and fog rules; closures are overlay data and
    planner input. Starts (D12) are stored as node plus offset, with heading
    explicit or taken from a single outgoing edge. Errors are collected as coded
    `Issue`s in one `CourseError`.
  - **Findings.** The TechFest file writes `dotted` as Python `True`/`False`
    (capital); a strict `true`/`false` parse rejected all 167, so booleans are
    case-insensitive. Node 58 has no incoming edge in the keep-right graph, so
    57 to 58 is simply unreachable. 505 nodes, 556 edges, 480 distinct positions,
    SHA-256 `4e946838…` all verified by tests.
  - **Fixture.** Real graph plus a hand-written keep-left practice overlay
    (junction near 57-60, roundabout 333-341, two bays, bus-lane and fog zone
    examples); labelled practice data in `test/data/README.md` and the overlay
    header. MIT licence text and attribution sit beside the graph.
  - **Checks.** `./scripts/test-ros.sh --incremental --packages-select
    uamc_course`: 29 tests pass. `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: 1505 tests, 0 failures, 2 skipped.


- **2026-12-11, S2 result (headless sign/light render spike, no code in the workspace, no commit).**
  Throwaway world `world_s2.sdf` (the repo's `practice_base.sdf` plus a stop-sign
  model and a three-lamp light model) with the real car from `vehicle.urdf.xacro`
  and `profile.yaml` (camera 0.23 m forward, 0.17 m up, pitch 0.30 rad, 1.5 rad
  horizontal FOV, 640 x 480, 20 Hz), run with `gz sim -r -s --headless-rendering`
  on ROS domain 61. Files are in the scratch dir
  `/tmp/claude-1000/-home-sreer-projects-uamc-v2/8e9dd6f5-49fb-45ce-b6e5-00d57273073b/scratchpad/s2/`
  (`world_s2.sdf`, `car.urdf`, `mktex.py`, `gzs.sh`, `grab.py`, `frames/`). Sample
  frames: [montage, red and green at 0.5/1.0/1.5/2.0 m](assets/s2-montage-red-green-0.5-2.0m.png),
  [0.5 m red](assets/s2-d0.5m-red.png), [1.0 m green](assets/s2-d1.0m-green.png),
  [1.5 m yellow](assets/s2-d1.5m-yellow.png), [2.0 m red](assets/s2-d2.0m-red.png).
  - **Assumptions.** Sign face 6 cm square, centre 20 cm up (racetrack page);
    light housing 24 cm tall, 4.5 cm lamps at 4, 12 and 20 cm, standing on the
    floor (mounting height is not given); sign 0.25 m right and light 0.25 m left
    of the car's line. Range is measured from the camera lens along the car's
    heading. Sim camera is about 0.22 m above the floor.
  - **Textured sign: works headless.** An original 256 x 256 PIL-drawn stop-sign PNG on a
    2 mm box through `<pbr><metal><albedo_map>` renders, reads the right way round
    (not mirrored) and keeps its detail. Its shade depends on the sun: a face
    pointing away from the sun's horizontal direction is lit by ambient only, so
    the plate is grey (about 106-115) and the red about (90, 4, 6). T8 must randomise
    sun direction and ambient, or the detector learns one shade.
  - **Light colour change: works headless, by `visual_config`.** The service
    `/world/practice/visual_config` (`gz.msgs.Visual`, handled by UserCommands,
    already in the base world) changes a lamp's ambient/diffuse/emissive. A call
    returns in about 0.27 s of wall time and shows in the next camera frame (0.8 s
    waits were enough). Lit lamps render as pure saturated colour,
    about (249,1,1), (249,249,1) and (1,249,1); unlit lamps at diffuse 0.03 are dark.
    **Gotcha:** addressing the visual by `name` and `parent_name` returns `data: true`
    but changed the wrong visual (the sign face turned red). Address it by entity
    `id`, read from the `/world/<w>/scene/info` service after the world is up.
    Not tried: remove/create model swapping (it needs no id lookup but allocates
    entities), and a custom system plugin (more code, no gain).
  - **Pixel sizes** at 640 x 480 (focal length 343 px), measured on the frames:

    | Range | Sign plate (6 cm) | Red octagon | Lit lamp (4.5 cm) |
    | --- | --- | --- | --- |
    | 0.5 m | 48 x 45 px | 35 px | 36 x 38 px |
    | 1.0 m | 23 x 22 px | 17 px | 17 x 18 px |
    | 1.5 m | 15 x 15 px | 11 px | 12 x 13 px |
    | 2.0 m | 12 x 12 px | 8 px | 9 x 9 px |

    (Plate numbers include the edge and antialiasing; the pinhole figure is
    41, 21, 14 and 10 px.) A 24 cm housing is about 90, 45, 30 and 22 px tall.
    The detector downscale to 416 x 320 shrinks all of this by 0.65, so a sign is
    about 8 px at 2 m and a lamp about 6 px: signs are usable to roughly 1.5 m
    and the lamp colour test to about 2 m on the crop. Treat these as limits for
    T8's dataset and for D5's "known size" range.
  - **Framing.** Horizontal FOV is 86 degrees and vertical about 70. With the
    0.30 rad pitch the horizon sits near row 145, the top of the image is 18
    degrees above the horizon, and both objects stayed in view from 0.5 to 2.0 m.
    The sign at 0.2 m high is just above the horizon, in the upper third. A sign
    0.25 m to the side leaves the field of view inside about 0.27 m. The
    cutoff at the bottom of every frame is a blue bar from the car model (not
    investigated; a visual of the car, not of the world).
  - **Cost.** One `gz sim` server with this world, the car's camera and 960-sample
    LiDAR: about 150 % CPU (1.5 of 24 logical cores), 450 MB RSS, real-time factor
    0.99. Frames reached ROS at about 7-10 Hz, not the configured 20 Hz (no baseline
    without the props was measured, so it is unknown whether the props cost
    anything). Memory available stayed above 3.3 GB.
  - **Recommendation for T6.** Switch lights with a small ROS node that, at start,
    reads `scene/info` for lamp visual ids and calls `visual_config` on the
    scenario schedule (lit lamp: diffuse and emissive set, others about 0.03). It
    needs no plugin, works headless, and makes the schedule explicit data in the
    scenario. The world writer should name every lamp visual predictably
    (`<light>_<movement>_<colour>`). T11's truth observer reads the same schedule,
    not the render.
  - **Camera pitch and FOV.** No change recommended on this evidence. Leave
    0.30 rad and 1.5 rad as provisional until A6-phys measures the real camera.
    If the real FOV is narrower than 86 degrees, side-placed signs will be lost
    closer in, and if the real pitch is nearer 30 degrees the sky margin shrinks.
    Rerun this spike's frames then.
  - **T6/T8 must.** T6: use entity ids, write signs with a face yaw per
    approach, and give lamps unique names. T8: randomise sun, ambient, light
    brightness and lamp bloom (real LEDs wash out to white, these do not), sign
    distance beyond 2 m and lateral offset, and keep real photos in the mix
    because the sim lamps are cleaner than real ones. The domain gap stays
    the main risk. Everything here is sim-only.

- **2026-12-11, T3b task-neutral authority and stopping.** Commit: `605eed7` on `increment-3`.
  - **Task definition.** New ROS-free package `uamc_task`: one `TaskDefinition`
    type and registry (`find_task`) holding per task the ID, required inputs
    with a freshness class, reference sources, the `TaskState` sources to join,
    the finish rule (kind, default band, overriding session parameters) and
    the reverse flag. Qualification (`obstacle_stop`) and Basic (`basic_heat`)
    are compiled-in constants; band values stay session parameters. Chosen over
    `uamc_assessment` (stopping geometry, wrong subject) so mission, authority
    and perception depend on it without a cycle. T4 adds the handler list here,
    T5 the start pose; neither adds a second registry. The task ID stays the
    action goal string, so Qualification is `obstacle_stop` (the `TaskState.msg`
    comment said `qualification`).
  - **Authority.** The `basic_` boolean is gone. Required inputs come from the
    definition; `/mission/task_state` replaces `/mission/basic_state` and is
    ordered by `epoch` (`order_task_state`: same epoch keeps handler, phase and
    hold, progress only rises; a higher epoch may revisit any phase but must
    begin after the previous state; an epoch never goes down). The lane gate is
    "at least one declared reference source current", and a request is bound to
    the source it names (`lane_source` is that stamp for any source; the field
    name predates it). `finish_awaited` uses `TaskState.finish_status`, not the
    Basic phase number. The finish check follows the definition's rule kind.
    A negative request is refused unless definition and live state both allow
    reverse; even then it is held neutral until T11 adds a rear stopping arc.
  - **Stopping assessment.** Answers requests from any source the task declares.
  - **Mission.** Basic publishes `TaskState` (`phase_id` = old phase, `epoch`
    counts old `reference_since` changes, sources `camera` and `scan`,
    `finish_status` IN_BAND while stop-at-finish holds, `state` FAULT in the
    fault phase); `static_assert`s pin phase numbers to `BasicStateV2` (also
    closes the survey's missing-assert note). Qualification publishes an
    informational `TaskState` that authority does not join, so its behaviour
    is unchanged.
  - **Recording, replay, scorer.** `/mission/task_state` is recorded for both
    tasks (sim and physical launch) and replayed; `/mission/basic_state` stays in
    replay only for archived recordings. `score_basic` reads either topic
    (`BasicStateView` adapts `TaskState`).
  - **Inherited dwell gap.** Already closed: authority's finish dwell
    (`finish_dwell_since`) is continuous and reset by motion, stale or lost
    evidence, and the existing terminal-continuity tests cover it. Nothing added.
  - **Tests.** `uamc_task` 6; `test_authority_rules` 9 (epoch accept/reject
    incl. revisit, reverse gate, reference-source gate with two sources); five
    node cases (revisit at a higher epoch, epoch going down, phase change in
    one epoch, undeclared source, reverse). Existing authority, mission and
    contract tests ported. Written alongside the refactor, not red first.
  - **Checks.** `test-ros.sh --incremental` (authority/task, then
    perception/mission/bringup: 1352 tests, 0 failures, 2 skipped).
    `test-sim.sh all` on one install: baseline (2f70ae1 code) 9 of 10, with
    `basic stale` failing in the scorer's receipt-timing check (0.204 s against
    0.20 s, a flake). After the change all 4 Qualification cases passed in the
    run; the six Basic recordings first failed to score because `BasicStateView`
    broke the scorer's receipt lookup (fixed), and rescoring those same
    recordings offline passes all six, `stale` included. Verdicts match the
    baseline; metrics differ only by run-to-run timing. `test-replay.sh` passes
    for a Qualification and a Basic (new `task_state`) recording;
    `test-scorer-compat.sh` matches 13 of 13 against a baseline captured with
    the pre-change scorers. Evidence: `increment-03-evidence/T3b/`. The scorer
    fix was made after the sim run, so a final clean `test-sim.sh all` belongs
    to the stage-end gate.

- **2026-12-11, T4 behaviour layer and task registry.** Commit: `43f5ced` on `increment-3`. One ticket (not split): handler interface, arbiter,
  decision record, registry extension and the Qualification and Basic port.
  - **Handlers (mission, ROS-free).** `RuleHandler<Evidence>` with `propose`
    (returns a `Proposal`), `settle` (sees the hold engine's outcome of the same
    tick) and `done`; `HandlerStack` keeps the live ones. Two kinds, constraint
    and maneuver. The hold engine (`TaskPolicy`, dwell and fault latching) stays
    as it was beneath the arbiter, so motion authority and the dwell logic are
    unchanged. The Basic 11-phase `switch` became four handlers over the same
    phases (`stop_sign`, `crosswalk`, `bypass` (the maneuver), `finish_marker`);
    Qualification is one (`obstacle_stop`). The code was moved, not rewritten:
    the 10 existing `BasicPolicy` and the `QualificationPolicy` tests pass
    unchanged apart from the constructor now taking the handler list. New tests:
    arbiter and handler stack 15, run and route machine 6, Basic handlers 20 (one
    or more per handler, with injected time), obstacle-stop handler 7, course
    context and decision record 3, `BasicPolicy` 4 added (recorded arbitration,
    stable handler per phase, unknown kind, out-of-order list), bypass mirror 2,
    registry C++ 4 and Python 4.
  - **Arbiter.** Lowest speed cap; strongest hold in the order none < finish <
    wait < fault-when-stopped < obstacle-lost < required-evidence-lost (a finish
    is the weakest hold on purpose: the run finishes only when no other handler
    asks the car to wait); exactly one path owner, else the lane; ties go to the
    earlier handler. Two maneuvers asking for the path, or a constraint handler
    asking, makes the tick a fault. Steering for a hold is the hold owner's, else
    the path owner's, else the narrator's, else the lane's. 15 arbiter tests.
  - **Run and route machine.** `RunMachine` (Idle, Driving, Holding, Finishing,
    Faulted, Ended) follows the task decisions; admission and terminal requests
    stay with the action server and `TerminalDriver`. `RouteCursorTracker`
    consumes (edge, s) against the planned edge list, forward only; without a
    route it carries rear-axle travel. T5 supplies `RouteProgress` and the edge
    list; nothing is estimated in mission.
  - **Decision record.** `/mission/decision_record`, one per active tick for
    both tasks, with `epoch` equal to the `TaskState` epoch. Recorded in the
    sim and physical launches and replayed. `replay_smoke.py` now asserts that a
    recording carrying it replays it (count and run identity). `TaskState.handler`
    is now the handler that owns the phase (not the narrator), so an epoch never
    changes handler (authority rejects that); the fault phase is `run`.
  - **Task registry.** `uamc_task` definition gained `handlers` (kind IDs, in
    activation order), `aliases`, `practice_title`, `setup_summary`,
    `course_marks` and `physical`; no second registry. Mission, the operator view
    and the launch layer read them. The Python launch layer reads
    `share/uamc_task/tasks.json`, which the build writes from the C++ definitions
    (`dump_registry`); `uamc_sim.tasks` wraps it. Task-name comparisons removed
    from mission, `BasicCourse`, the operator view, `practice.launch.py`,
    `replay.launch.py`, `practice_sim.launch.py`, `effective_session.py` and
    `physical_practice.py`. What is left in production code: parameter defaults
    (`"obstacle_stop"`) and `score_basic`, which is the Basic scorer and moves to
    the T6 core. Tests and smoke drivers name their task.
  - **Bypass side (D10).** `BypassGeometry::side` (left or right, mirrored
    geometry, unit-tested as an exact mirror) is chosen by
    `CourseContext::bypass_side()` from the course snapshot's traffic side:
    keep-right gives left (today), keep-left right. Mission takes a `CourseContext`
    argument (`make_practice_mission(options, course = {})`), not a parameter. I
    took the real `uamc_course` dependency (header-only use of the snapshot; the
    parsers stay private to that library) because it is cheap and avoids a
    throwaway pass-through. The existing scenes have no course file, so the
    default is keep-right and nothing changes; no sim scene exercises a right-hand
    bypass yet. `CourseContext::revision()` fills `course_revision` in `TaskState`
    and the record (empty today).
  - **G6 yaw helpers.** The two copies in `practice_mission.cpp` are one
    `yaw_of`. A third, `yaw_from_quaternion` in `uamc_bringup`, is untouched (a
    different package); T5 can fold it into a shared helper when it touches the
    odometry code.
  - **`TaskState.msg`.** The comment now says `obstacle_stop`; the type hash is
    unchanged (compared before and after in the generated `TaskState.json`).
  - **Visible change.** The operator window title for Qualification is now
    "UAMC Qualification practice" (it was lower-case `qualification`); it comes
    from the definition.
  - **Not done on purpose.** No signal, roundabout, parking or speed-zone handler
    (T9-T11); the interface carries `route` in `HandlerInput` and `feature_id`
    in the record for them. Basic runs one handler at a time because the course
    is a script, so the arbiter's combining is covered by unit tests, not by a
    live case. A handler that is done is removed and the next kind of the
    definition is created on the next tick; creation by route range arrives with
    T5.
  - **Checks.** `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: 1599
    tests, 2 failures, both the same `test_actuator_sweep`
    `PacedRun.QEndsTheRunCleanlyAtAPause` (a pty timing test in the physical
    actuator sweep tool, which this ticket does not touch); the `uamc_bringup`
    package rerun alone passed (1255 tests, 0 failures, 2 skipped). One
    `mission_nav2_host_test` timeout in an earlier package run did not recur in
    three reruns. `./scripts/test-sim.sh all --incremental`: all 10 cases PASS on
    the first run (qual nominal, operator_stop, adjacent, input_loss; basic
    nominal, uncertain, withheld, prohibited, blocked, stale), no rerun needed.
    `./scripts/test-replay.sh --install-base <same install>` for a Qualification
    and a Basic recording: pass, 671 of 671 and 1696 of 1696 decision records
    replayed. In the Basic recording the path owner is `bypass` for 876 ticks
    and `lane` otherwise. After the last small edit (the `yaw_of` consolidation) the mission, task and
    operator packages passed again (229 tests) and `test-sim.sh quick` passed
    (qual nominal, basic nominal). Evidence: `increment-03-evidence/T4/`.

- **2026-12-11, T2 reference builder (`uamc_course/reference.hpp`).** Commit: `42a7c93` on `increment-3`. ROS-free `build_reference(course, route_edges,
  config)` returns an `ArcLengthPath` or named refusals; `ReferenceAdapter::adapt_course`
  in `uamc_mission` is the output through the existing adapter. No message changed
  and no launch file touched, so no T3a-rule commit part was needed.
  - **Placement.** Inside `uamc_course` as a `reference` module, not a sibling
    package: it needs only the snapshot, T5 needs the same type, and a second
    package would add a dependency edge for no isolation gain. Only T1's code
    parses course files; this module takes the snapshot.
  - **Method.** Corner blending by circular fillets (line-arc-line, the geometry of
    Dubins paths), chosen over a Catmull-Rom spline because curvature is exact and
    bounded by construction, so the check is a proof rather than a sampled test
    (the research page offered both). Each corner gets a tangent length of at least
    `r_min * tan(turn/2)`; where two corners share an edge the demands are scaled
    by one factor (best possible for the smaller radius); if the radius falls under
    the minimum the build is refused. When feasible, corners then grow toward
    rounding at edge midpoints, so curvature stays gentle (a 0.70 m roundabout is
    not turned into 0.411 m arcs). Curvature steps from 0 to 1/R at arc joins; a
    clothoid transition would remove them and is not needed for RPP.
  - **Parameterisation.** `ArcLengthPath` is the single `s` definition (T5 reuses
    it: `project` returns `(s, d, psi)`, with an `s` window for loops;
    `spans`, `s_of_edge_offset`, `edge_offset_of_s` map a route cursor). Points carry
    `s`, pose, signed curvature, source edge, `dotted`, optional speed hint and
    motion (`Forward` only until T11). Speed hint: lowest of overlay `speed_hints`
    and zone `speed_limit` rules (`speed_mps` parameter) over the edge.
  - **Findings (course geometry).** With every movement in context (one edge before
    and after, 715 routes each side), 699 build and the rest refuse. Refused
    movements, with the best radius the edge lengths allow (needed 0.411 m).
    Keep right: 1209-1210 at node 186 (0.17), 1210-1238 at 210 (0.12), 1223-1224 at
    199 and 1224-1225 at 200 (0.39), 1231-1232 at 206 (0.35), 1232-1233 at 207
    (0.30), 1233-1235 at 208 (0.34), 1238-1211 at 187 (0.24), 1289-1290 at 262 and
    1290-1273 at 245 (0.25), 1297-1298 at 270 and 1298-1270 at 242 (0.24),
    1516-1517 at 482 and 1517-1436 at 402 (0.33). Keep left (the reverse of the
    same drawn segments): 13 movements at the same nodes (186, 187, 199, 200, 207,
    208, 210, 242, 245, 262, 270, 402, 482), radius 0.12 to 0.39. They cluster at
    a few nodes, as the 13 raw triples under 0.411 m predicted. The roundabout
    (333-341) and the junction near 57-60 build. The check is stricter than a
    circumradius (a fillet may only use the edge length its neighbours leave), so
    some refusals are marginal (0.39 m); T5/T6 should treat these nodes as places
    where the path needs a hand-written arc or more nodes, not as sim failures.
    A U-turn at one node is refused with a radius near zero.
  - **Choices.** Radius is `ReferenceConfig::min_radius_m` (default 0.411, provisional);
    spacing 5 cm. Route `s` is for the smoothed path (shorter than the drawn route
    by the corner cuts). A route that uses an edge twice has two spans;
    `s_of_edge_offset` returns the first.
  - **Checks.** `./scripts/test-ros.sh --incremental --packages-select uamc_course
    uamc_mission`: 260 tests pass (18 new reference tests incl. both traffic sides
    over every movement, 4 new adapter tests). `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: 1622 tests, 0 failures, 2 skipped. No launch or live code touched, so test-sim was not run.

- **2026-12-11, Review half 1 fixes (R1).** Commits on `increment-3` after `42a7c93`
  (see the `R1:` commits). Fixes for the
  [stage A review, half 1](../development/reviews/2026-12-11-increment-03-stage-a-review-half-1.md#fixes-applied).
  The guiding rule was fewer, clearer concepts and no speculative generality.
  - **Fixed.** P1 (progress may not fall in any epoch; a future reset needs an explicit
    `TaskState` flag, not an epoch bump; the old `phase_id` upper bound is dropped on
    purpose because the range is the task's, noted in the rule). S1 (`tasks.py` now
    `uamc_task.tasks`; the car launch no longer imports `uamc_sim`). S2/P4 (`RunMachine`,
    `RouteCursorTracker` deleted; only `RouteCursor` remains as the T5 hook). S3 (one
    handler style: handlers own phase and state; `BasicPolicy::activate_next` is the single
    sequencer driven by the definition's list; `BasicRunState` is limits plus conflict
    handover). S4 (one `TaskStatePublisher`). S5 (one narration path,
    `apply_settlements`; Qualification reads the arbiter's narrative). S6 (Qualification
    handlers from the definition). S7/P5 (unread definition fields deleted). S8 (typed
    `Source`). P2 (records on hold ticks). P3 (`task` for every node; unknown task fails
    loudly). P6 (`finish_status`). P7 (G6 ticked in the pre-Increment 3 plan with a dated
    note). S9, S10, S11, S13, P8, P11. Yaw and angle-wrap helpers consolidated in
    `uamc_assessment/angle.hpp` (no dependency cycle: `uamc_assessment` has no
    dependencies).
  - **Skipped or accepted.** `lane_source` message field not renamed: archived bags and the
    frozen scorers decode it by name, so a rename needs V3 messages; the `.msg` comments
    say what it means. S12: `title` stays (authority prints it); removed from `tasks.json`
    only. S14: enum order is deterministic with one source. P9: moot after S1. P10:
    accepted, the window is titled "UAMC Qualification practice". `nav2_controller_tracker`
    yaw-to-quaternion lines remain (listed on the plan).
  - **Tests.** Added for P1 (red confirmed by a temporary revert), P2, P3, P6, S3
    sequencing, the factories and `apply_settlements`. Honest note: apart from P1 these were
    written with or just before the fix, not witnessed red, and T3b and T4 were likewise
    not red-first.
  - **Checks.** `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: 1617 tests, the only
    failure the known `mission_nav2_host_test` timeout flake (hung in
    `DoesNotHoldOnAStaleLane`, no result file); it passed 3 of 3 standalone and with
    `--packages-select uamc_mission` (214 tests, 0 failures). Sim and replay results are in
    the commit message and the final report.

- **2026-12-11, T6a course-driven sim world, Intermediate scene and light scheduler.** Part a of T6 (b: truth observer, c: shared scorer core). Commit: the `T6a:` commit on `increment-3`.
  - **Built.** `uamc_course`: `snapshot_to_json` plus a `course_export` tool, so the Python writer never parses GraphML or YAML (only T1 does); the graph, licence and practice overlay are installed under `share/uamc_course/data`. `uamc_sim`: `course_world.write_course_world` (lane lines for every section edge with dashes on the oncoming side, no paint inside a junction box, gaps in the ring's outer line at ports, stop bars, zebra crosswalks, bay outlines, textured signs, three-lamp heads), original sign textures drawn by `sign_art.py` (committed PNGs), `light_schedule.py` (pure timing and `SignalBank`), `light_scheduler.py` (node) and `config/course_intermediate.json` (section, start, light timing). Launch: `practice_sim.launch.py course:=intermediate` (default empty = old scene, byte-for-byte the same path). `test-sim.sh course` runs `uamc_sim/test/course_smoke.py`.
  - **Choices.** (1) World frame equals course frame. (2) The section is a union of boxes in the manifest and the writer refuses any section that uses a T2-refused node; it is three disjoint pieces (the road into the junction, junction plus road to roundabout, the bottom road with the bays), not a closed circuit, because the real graph's corners at 199/200 and 242/262 are refused. (3) Light timing lives in the scene manifest keyed by overlay signal ID, not in the overlay, so T1's types did not change. (4) One physical head per signal; its movements share the state, and the truth topic reports every movement. (5) Truth is the state **applied** to the lamps (a `visual_config` call takes about 0.3 s), `UNKNOWN` before the first change, with `state_since` in sim time; schedule clock starts when the lamp entities are found. (6) Lamps are switched with the `gz.transport13` Python bindings in the ROS vendor packages (no subprocess), by entity id as S2 required. (7) `/sim/signal_truth` is `uamc_interfaces/SignalObservation` with `SOURCE_TRUTH`, so T6b can degrade a copy. It was added to the combined launch `RECORD_TOPICS` as an optional topic.
  - **Overlay edits (practice data).** The stop line moved to edge 1069 offset 0.12 and the crosswalk to edge 1073 offset 0.12 (the old offsets sat inside the junction box, which reaches 0.4 m from the centre); bay y 0.40 to 0.54 so the bays touch the lane line; `bay_s2` moved to edge 1257 (its x is on that edge); added `start_bays` (node 235) and `sign_roundabout_343`.
  - **Findings.** The graph models one lane per edge, so each edge's lane gets lines both sides and an opposite lane is not drawn. Keep-left puts the centre line on the right of travel. The graph's junction (57-60) and ring need clear zones or the lines of crossing movements overlap. Camera 16.7 Hz in the scene.
  - **Checks.** `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: full run 1665 tests (bringup re-run after a test fix: 1263, 0 failures); `test-sim.sh quick --incremental` qual and basic nominal PASS; `test-sim.sh course --incremental` passed (red 220 px and green 191 px lamp pixels in the respective frames); new tests: 2 gtests (JSON), 11 writer, 16 timing, 2 real-graph export tests, 2 bag-free launch tests. Smoke evidence (frames, `check.json`) in `increment-03-evidence/T6a/`.

- **2026-12-11, T6b sim truth observer, connected route and the course in the combined session.** Part b of T6 (a: world and scheduler, c: shared scorer core). Commit: the `T6b:` commit on `increment-3`.
  - **Built.** `uamc_sim` gained a C++ node `truth_observer` (ROS-free core `truth_observer.hpp/.cpp`, `session_guard`, plus `truth_config.py` for the launch). From `/sim/truth` and the world index it publishes `/perception/signs`, `/perception/signals`, `/perception/bays`, `/perception/zones` (all every tick, empty when nothing is in view) and `/perception/landmarks` (events), each with `meta.source = SOURCE_TRUTH`, `source_id = truth_observer`. Camera field of view and mount are read from `profile.yaml` (the sim model's own); signal states are the scheduler's `/sim/signal_truth` copied for each head in view and range. Along-route positions come from T2's `ArcLengthPath` (`s_of_edge_offset`, bays by projection onto their route edge): the node plans the manifest's route with `DijkstraRouteProvider` and `build_reference` at start. Noise, dropout, latency and the seed are parameters with the defaults in the uamc_sim README table and pinned in both languages. Topic names were not set by T3a, so I chose the `/perception/` names above; they are now in `interface-control.md`.
  - **Guard (D11).** The node reads `session_file` first and refuses (exit 1) unless `environment` is `Simulation`; it also needs `use_sim_time`. Only `practice_sim.launch.py` starts it, which ends the session if it exits; `practice.launch.py environment:=physical` refuses `course:=`. The combined `session.json` gets a `truth_observer` block (parameters, topics, "nothing recorded from it is perception evidence") and `scene.course`; the standalone simulator writes the same block to a small session file. Old Qualification and Basic sessions have neither.
  - **Connected route.** Starting node 261 (new overlay start `start_route`, 1.5 m before the junction stop line, yaw derived 1.597 rad), through the junction, into the ring at node 318, out at node 333 (new exit `rb1_exit_332`), back past the junction and west along the bottom road to node 227 beside both bays: 77 edges, about 31 m, in `course_intermediate.json` under `route` (`via` 318 and 333, `to` 227). **Finding:** the bottom road (and so the bays) can only be reached through nodes 242 and 245; without them only 7 nodes lead to the bays. T2 refuses only the *turning* movements there (to the side branches 262 and 270), so the section passes them straight and contains neither branch (new section boxes), which differs from the instruction's node list: 242 and 245 are in the section, the other twelve refused nodes are not. `Route.EveryMovementInsideTheSectionBuilds` builds every movement of the section with T2's builder and expects none refused, and the route itself builds. Overlay additions (practice data): `start_route`, yield line `sl_ring_318`, signs `sign_roundabout_318` and `sign_parking_bays`, exit `rb1_exit_332`. The standalone scene now spawns at `start_route` (it was `start_bays`).
  - **Combined session.** `practice.launch.py course:=intermediate obstacle:=absent` (Qualification task; Basic and physical refuse it). `effective_session.load` takes a `course_scene` with no lane segments or obstacle placements, so the scorers (`score_practice`, `score_basic`) do not read a course session: that is T6c. The included simulator launch inherits the parent's `course` argument; the session snapshot now wins over it. `COURSE_TOPICS` (`/sim/signal_truth` and the five observation topics) are recorded in a course session, optional for the session monitor, and replayed when the bag has them (`replay.launch.py`, `replay_smoke.py` checks they arrive and are still truth). `test-replay.sh` gained `--expect N` (default 1) so a recording of another outcome can be replayed.
  - **Choices.** (1) C++ node (not Python) so the route and projection reuse T2's `ArcLengthPath`; it reads the world index JSON with yaml-cpp (JSON is YAML), so no JSON library was added. (2) Signs and landmarks are reported by the same visibility rules (range, field of view, facing, aligned with the direction of travel); `EVENT_CROSSED` is the rear axle reaching the landmark with the footprint over it, and re-arms 0.15 m past it. (3) One along-track draw shifts a landmark's `ahead_m` and `s_m` together; event dropout defaults to 0 because a lost crossing is a harsh failure, item dropout to 0.02. (4) Landmarks of other movements that the car passes are reported with `along_route_valid` false. (5) The replay evidence recording is the Qualification `operator_stop` scenario on the course (no obstacle, so no outcome 1).
  - **Not done on purpose.** No autonomous drive on the route (T5, T9+), no occupied bays or zones (the `occupied_bays` and `occupied_zones` parameters are the hook), no ObjectObservation, no camera-based truth for stop lines (a stop line is "seen" geometrically).
  - **Tests.** 24 gtest cases (visibility, range, facing, vertical field, noise and dropout statistics under fixed seeds, crossing detection including jitter, re-arming and a coarse teleport step, the guard, the real-graph route, every movement in the section, along-route order), 4 pytest (defaults and arguments), 3 new bringup launch tests (combined course session, refusals, physical refusal), the course smoke now drives the route.
  - **Checks.** `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: 1704 tests, two distinct failures: my own new launch test (a list-of-substitutions bug in the test, fixed, passes) and `test_sustained_basic_bypass_past_freshness_window` in `mission_authority_contract_test` (a timing test that passed 3 of 3 alone; not touched by this ticket). `test-sim.sh quick --incremental` (qual and basic nominal PASS), `test-sim.sh course --incremental` (route drive: 363 observations per topic, crossings `sl_junction_south`, `sign_roundabout_318`, `sl_ring_318`, `sign_parking_bays`, `bay_s2`, `bay_s1` in route order, median latency 0.104 s), `test-replay.sh --install-base <same>` for the default Qualification recording and for the course recording with `--expect 2` (both pass). Evidence: `increment-03-evidence/T6b/`.

- **2026-12-11, T6c shared scorer core.** Part c of T6 (a: world and scheduler, b: truth observer). Commit: the `T6c:` commit on `increment-3`.
  - **Built.** `uamc_bringup.scorer_core` (Python, plain functions and one `Ledger` class): the recording reader (`open_recording`, a course session also decodes `/sim/signal_truth`, the five `/perception/` topics, `/mission/task_state`, `/mission/decision_record`), all truth geometry moved out of `score_practice`, the sampled-interval helpers moved out of `score_basic`, and one result format: `Ledger.verdict()` = `{pass, events: {id: {kind, pass, checks, metrics}}}`. `score_practice` and `score_basic` no longer load each other with `run_path`; both import the core and write their checks into a flat ledger under event names (Qualification: `run`, `lane_containment`, `obstacle_clearance`, `finish_stop`; Basic: `run`, `stop_line`, `crosswalk`, `bypass_zone`, `finish_band`, `course_containment`). Their default reports are the original ones built from the ledger; `--events` prints the shared format. New `score_course` plus one evaluator, `landmark_passed` (overlay landmark crossed, on the route, after the previous one), fed by `scored_landmarks` in `course_intermediate.json`. The course smoke now records its route drive (bag plus a `session.json` with `scene.course`) and requires `score_course` to pass all six events. Adding an evaluator is documented in the uamc_bringup README ("Scorer core").
  - **Task names.** `score_basic` has no task string: `uamc_task.tasks.canonical` and `course_marks` decide whether the session's scene is the Basic one, and the result and recorded Start are compared with the session's own task ID.
  - **Choices.** (1) Python, since the scorers were Python. (2) Fixed scenes have no overlay, so their event IDs are scene names; course events use overlay IDs. (3) Reports unchanged by default because the archived comparison pins the full JSON. (4) `score_practice` now evaluates its geometry conjunction eagerly (as named checks), so a session missing a `limits` key raises where it used to short-circuit; one fixture was completed. (5) Event list lives in the scene manifest next to the route, not in the overlay.
  - **Findings.** The first course smoke run failed because my recorder start slept without spinning the probe, so its signal-truth log missed messages; it now spins. A recording of the T6b `operator_stop` run (car never moves) scores 0 of 6 events, as it should.
  - **Not done on purpose.** No signal, roundabout, parking or decision-record evaluators (T9-T11); the evaluators do not check that manifest IDs exist in the overlay (a wrong ID fails its `crossed` check).
  - **Checks.** Equivalence: the pre-change scorers (`c35f454`) and the new ones on 52 recordings from earlier evidence (Qualification and Basic, including replays), complete JSON equal in all 52. `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: 1728 tests, 0 failures. `test-scorer-compat.sh`: 13 of 13 matched. `test-sim.sh all --incremental`: 10/10, no rerun needed. `test-sim.sh course --incremental`: passed on the second run (the first failed on the smoke bug above), six events passed. `test-replay.sh --install-base <same>`: passed. Evidence: `increment-03-evidence/T6c/`.

- **2026-12-11, T5 course matcher (route-relative localization).** Last Stage A ticket. Commits: the `T5:` commits on `increment-3`.
  - **Built.** New package `uamc_localization`: ROS-free `RouteLocalizer` (state `s`, `d`, `psi` on T2's one `ArcLengthPath`; odometry prediction; Kalman snaps from `LandmarkEvent` at the event stamp via an odometry history; jump gate; correction age; status ACQUIRING, LOCALISED, DEAD_RECKONING, LOST) and node `course_matcher` (odometry and `/perception/landmarks` in; `/localization/route_progress` and `map` to `odom` out). `RouteProgress` gained `route_s_m`, `snaps_accepted`, `snaps_rejected`. `uamc_task` definition gained one field, `start_id` (D12; empty for Qualification and Basic; no second registry). `uamc_course` gained `plan_route_reference`, which the truth observer and matcher share. `uamc_mission` gained `route_cursor_from_progress` (the T4 hook) and the sim-only `sim_route_driver`. `uamc_sim` truth observer publishes `/sim/route_truth`. Scorer core gained the `localization_error` evaluator; `test-sim.sh localize` is the new mode.
  - **Choices (picked without asking; user away).** (1) Own package, so `uamc_course` stays data and planning. (2) Landmark route positions come from the overlay, never the event's `s_m`, so a camera detector snaps the same way. (3) With no valid lateral state `ds` is the travelled distance; `d` and `psi` are propagated only for 1 m after a line landmark or the declared start. (4) A sign or bay snap adds 0.25 m to its range sigma (`beside_lane_sigma_m`): a first run showed a sign snap leaving 0.31 m of error. (5) A wrong start is a rejected first snap plus status LOST with a reason; it is not sticky (an accepted snap clears it). (6) D3's spread of a correction over 0.3 to 0.5 m is **not** implemented (the tracker does not read `s`); `map` to `odom` jumps at a snap, which REP-105 allows for `map`. Open for T9. (7) The sim driver steers from `/sim/truth`, writes `/sim/cmd_vel`, has no authority or mission (they need a route task, T9 onward), refuses to start unless the session says Simulation. Combined session: the matcher also runs there (car does not move).
  - **Findings.** (a) With the driver on pure pursuit (0.35 and 0.5 m lookahead) the car swung up to 0.6 m off the route and 0.9 rad off heading after the junction corner (s 18 to 24 m) because the route's smallest fillet (0.411 m) is under the sim's steering radius (0.425 m). The wobble made the travelled distance 10 to 20 % longer than the progress, so a matcher that assumes the car is in its lane read 1.0 m (`car_like`) and 2.0 m (no error, with a lost status) too far. This is a driver fault the matcher cannot see without a lateral measurement; lane tracking on the car will need to supply `d` and `psi` (open). (b) Nav2 RPP (regulated, slows in curves) holds the route and is the default of `localize`; pure pursuit stays selectable with `--tracker lane_steering`. (c) The 19 m gap in the middle of the route has no overlay landmark; with RPP and `car_like` the error stays under 0.16 m anyway. Landmark density is still a C4 question. (d) The driver stops 0.1 m before the route end, short of `bay_s1`, so the `landmark_passed` event for it fails in this mode; the mode scores the matcher only and lists the others. (e) `route_driver_test` bound is 12 cm: an ideal kinematic car at 0.5 m lookahead cuts the 0.41 m fillets by up to 10 cm.
  - **Measured (provisional bounds 0.15 m after a snap, 0.30 m between).** `test-sim.sh localize --odom-error car_like`, RPP: 10 snaps accepted, 0 rejected; error right after a snap: max 0.111 m, p95 0.109 m; between snaps: max 0.154 m, p95 0.107 m (5988 samples at 33 Hz of truth). Wrong declared start (`start_junction`, car at `start_route`): the first snap, `sl_junction_south`, is rejected (-1.53 m against a 0.33 m gate), status LOST with the reason, no correction applied. Pure pursuit, `car_like`: after snap 0.11 m, between 1.02 m (fails). Pure pursuit, no error: lost, between 2.05 m.
  - **Tests.** 19 `route_localizer_test` cases (synthetic course: drifting and scaled odometry, curvature shortfall, noise, latency, 30 % dropout, gate, wrong start, lost and recovery, an edge driven twice, `d` and `psi` from a line, correction age), 3 `course_matcher_node_test` (domain 82), `route_progress_cursor_test`, `route_driver_test` (real route, kinematic), a `task_definition` test, and 6 scorer tests.

- **2026-12-11, O1 operator view for course sessions.** Operator ticket (T12 groundwork). Commit: the `O1:` commit on `increment-3`.
  - **Built.** The operator (`uamc_operator`) now draws a `course:=intermediate` session and shows the Increment 3 topics. Pure logic, tested without a display: `course_model` (the drawing model from `course_view.json`, and the pose on the planned route from `route_s_m`, `d`, `psi`) and `task_display` (panel texts, per-head signal states, a bounded landmark-pass log). Widgets: `CourseView` has a course branch (lane edges with paint, ring, junction, stop lines coloured by their signal head, crosswalks, bays, signs, heads, the planned route in amber, the sim-truth car solid and the matcher's `map` pose as a dashed outline); `practice_view` adds Task, Decision, Route progress, Signals and Landmark panels, only when the session's scene has a `course` entry. Old scenes: their window, layout and drawing code path are untouched (the launch test checks none of the new topics is subscribed in an old scene).
  - **Data path (T1 seam kept).** Only T1's `course_export` reads course files. It gained `--route-start/--route-via/--route-to`, which adds a top-level `planned_route` (edges and the `plan_route_reference` path as `[x, y, yaw, s]` about every 5 cm) to the snapshot JSON, so the operator, the truth observer and the matcher share one route. The practice launch writes `course_view.json` beside `session.json` (the section of the snapshot, the world index from `write_course_world` into a scratch file, the route) and records its name in the session's `course_view` entry, so a replay draws the same course. No new message.
  - **Choices.** (1) Panels for the new topics exist only in course sessions (Qualification and Basic windows unchanged; the task panel for them is T12 or later). (2) The matcher's pose is drawn only while its status is localised or dead reckoning, put on the route from `route_s_m` (plus `d` and `psi` when valid); no TF lookup, so the operator has no tf2 dependency. (3) New topics have one type each, so there is no legacy selection for them: an old recording simply has no publisher and the panel says "no data"; a stale message is shown as "(stale)" with its last content. (4) `QT_NO_KEYWORDS` for the package, because `SignalObservation.signals` collides with Qt's `signals` macro. (5) Test hook: `screenshot_path` and `screenshot_after_s` parameters (or `UAMC_OPERATOR_SCREENSHOT[_AFTER_S]` environment variables) save the window as PNG, write the panel texts to `<png>.json` and close; empty by default. (6) A recording of a course session made before this ticket has no `course_view.json`; it shows "the course is not drawn" and the other panels work (tested).
  - **Findings.** (a) Headless runs (`headless:=true`, which `test-sim.sh` and the smokes use) do not start the view at all, so the gates do not exercise it; the launch test and the `--visual` offscreen runs below do. (b) A live course session shows the matcher localised at the declared start (snap to `sl_junction_south` 0.01 m), the truth observer's red light at 1.5 s, and the mission's task and decision once a run is on (stale after it ends). (c) `Qualification` mission publishes `task_state` and `decision_record` only during a run, so before Start the panels read "no data". (d) `replay_smoke.py` failed once on a fresh course recording with "Replay did not carry the recorded /perception/landmarks (2 messages)" and passed on the identical rerun: it leaves its loop as soon as clock, lane, command and result are seen, so a landmark message published early can be missed. A pre-existing race in the smoke, not in the viewer; left open.
  - **Checks.** New: 6 `course_model` and 8 `task_display` gtests, 4 `view_launch_test` pytest cases (course session subscribes to all six topics and draws route, matcher pose and red head by pixel count; course replay without the new topics says "no data"; missing course view file; old scene has no task panel and subscribes only `/sim/truth`), 1 `snapshot_json` gtest (planned route), the course-view assertions in `effective_session_test`. `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: 1787 tests, 0 failures. `test-sim.sh quick --incremental`: qual and basic nominal PASS. Live `--visual` offscreen runs on `course:=intermediate`, Qualification and Basic nominal: screenshots in `increment-03-evidence/O1/screenshots/` (Basic and Qualification old scenes unchanged in layout and content). `test-replay.sh --install-base <same>`: default recording passed; course recording with `--expect 2` passed (second run, see finding d). `replay.launch.py headless:=false` on that course recording under offscreen Qt drew the course and filled every panel. One Gazebo at a time, no domain 97 outside replay, no processes left. Docs screenshot: `docs/wiki/assets/o1-operator-course-view.png`.

- **2026-12-11, Review half 2 fixes (R2).** Fixes for [the review](../development/reviews/2026-12-11-increment-03-stage-a-review-half-2.md) (baseline `9cf7a81`). Commits: the `R2:` commits on `increment-3`. The table of findings and nits is in the review's "Fixes applied".
  - **One owner per idea.** (1) `uamc_course` computes landmark poses, junctions and ring circles (Kasa fit) and exports them in the snapshot JSON; the Python writer only filters junctions to its section; the operator reads them. (2) `ArcLengthPath::s_of_edge_offset` returns every pass; `nearest_pass` picks one; the localizer and the truth observer both use them; the observer tracks its own route position to pick the pass. Bays now use their offset along the edge, not a projection (a tiny change). (3) New package `uamc_sim_guard` holds the D11 guard in C++ and Python; the light scheduler now has it. (4) `course_world.manifest_path`/`load_manifest` are the one manifest reader (launch argument `course` for `localize_sim`). (5) The scorer uses `RouteProgress` constants.
  - **Matcher.** `map` to `odom` is stored and changes only at an accepted snap and at the run start; D3 smoothing is still not done (REP-105 allows a step in `map`; the tracker does not read it). The run starts on a new armed `arm_id` from `/authority/status` (D12); `start_on_arm:=false` starts at the first odometry for `localize_sim`, which has no authority.
  - **Scorer.** Landmark crossings come from `/sim/route_truth` against `planned_route.landmarks` s in the recorded snapshot, so a detector cannot change a driving verdict. `course_view.json` now embeds `scene_manifest`; the course smoke and localize smoke write it too; old recordings fall back to the installed scene with a warning.
  - **Operator.** The matcher's pose is the `map` to `base_link` transform (tf2); with no transform nothing is drawn. The test fixture `course_view_intermediate.json` was regenerated.
  - **Replay.** `replay_smoke.py` waits for every recorded topic and the decision records, or its timeout. `test-replay.sh --course` generates a course recording (Intermediate, operator stop) and replays it; the course smoke and localize recordings are not replayable by it (they have no mission topics).
  - **Choices (picked without asking; user away).** D3 smoothing not implemented; N5 (driver move) skipped; recording the manifest in `course_view.json` (not `session.json`, which is validated); `RouteCursor` carries the status as well as `route_s_m`.
  - **New localization numbers** (`test-sim.sh localize --odom-error car_like`, RPP, 10 snaps accepted, 0 rejected): error right after a snap max 0.080 m, p95 0.078 m (was 0.111 and 0.109); between snaps max 0.153 m, p95 0.108 m (was 0.154 and 0.107). The wrong-start case still rejects the first snap and reports LOST. Evidence: `increment-03-evidence/R2/`.
  - **Honesty about process.** The new tests were written alongside the API changes, so several could not compile before the change; the red step was partial for those (the matcher, loop and scorer tests were red on behaviour).
  - **Flaky timing tests (bounded, separate commit).** `PacedRun.QEndsTheRunCleanlyAtAPause` reproduced under 24 busy loops on 24 cores: the 20 s wait for the second pause prompt timed out (the sweep paces itself in wall-clock time); the bound is now 60 s. No failure at 12 busy loops, in 8 runs. `mission_nav2_host_test DoesNotHoldOnAStaleLane` did not fail in 8 runs under load or in the full run; it pumps with wall-clock windows (180 ms and 230 ms against a 310 ms lane limit), so a stalled pump can cross the limit; not changed. `test_sustained_basic_bypass_past_freshness_window` advances sim time in 20 ms wall steps and needs a non-zero authorised speed after the 0.35 s window; not reproduced, not changed.
  - **Checks.** `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: 1806 tests, the two failures were my own new tests (a landmark-reach test with the wrong cut-off and a pixel-count threshold that counted text fringes); both fixed. `test-sim.sh localize --odom-error car_like --incremental` passed. `test-replay.sh --course` passed. The final clean gate is in `increment-03-evidence/final-gate/summary.md`.

- **2026-12-11, D3 correction smoothing (follow-up to T5 and R2, requested by the user).** Baseline `1be6dc7`. Commit: the `D3:` commit on `increment-3`.
  - **Built.** At an accepted snap the published `map` to `odom` no longer steps: it blends from its current value to the new target over `correction_blend_m` (parameter, default 0.4 m; D3 says 0.3 to 0.5 m) of **odometry travel**, so a stopped car keeps the blend paused. x and y blend linearly, yaw along the short way (`wrap_angle`). A snap during a blend restarts it from the current blended value, so corrections never stack; a rejected snap changes nothing; the re-initialisation at Arm resets the blend. `RouteProgress` (`s`, `d`, `psi`) still takes the correction at once, so holds and stop lines use the best estimate, and no field was added to the T3a-owned message. The blend lives in the ROS-free `RouteLocalizer` (`map_from_odom()` is the published value, `target_map_from_odom()` the destination); the node publishes what the core gives and only declares the parameter. `correction_blend_m:=0` is the old step.
  - **Tests (7 new, `BlendTest`, plus one existing test adjusted to read the target).** Spread over the distance (value after each 5 cm tick against the linear share, no overshoot, largest tick step bounded); paused when stationary (100 ticks at one pose, then resumes); restart mid-blend (continuous at the second snap, reaches the new target one blend distance later); no snap and rejected snap unchanged, a rejection mid-blend neither restarts nor stalls it; re-init at Arm resets; `s` jumps to the line at once while the frame has moved 25 % after 0.1 m; zero distance steps. Red: the first build failed to compile (`target_map_from_odom` and `correction_blend_m` did not exist), so the red step is a compile failure, not a behavioural failure. My first implementation then failed the existing hold test and one new test (the blend started from a zero-initialised origin, and one new test used an out-of-gate report); both fixed.
  - **Sim measurement (`test-sim.sh localize --odom-error car_like`, RPP, 10 snaps accepted, 0 rejected).** Along-route error right after a snap max 0.104 m (p95 0.103), between snaps max 0.159 m (p95 0.109); the final gate had 0.093 and 0.154 m. The route estimate is unchanged by this commit, so the difference is run-to-run variation in the simulator, not an effect of smoothing. **Largest per-tick step of `map` to `odom`** in the recorded `/tf`: before (final-gate recording) 2.84 m and 0.535 rad, ten ticks moved by more than 1 mm; after 0.039 m and 0.007 rad over 292 moving ticks. (The step in `map` to `odom` is amplified by the lever arm to the odometry origin, so it is much larger than the correction at the car; the check is the ratio, not the absolute value.) Sim only: the 0.4 m is not measured on the car.
  - **Checks.** `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental`: 1813 tests, one failure, `SweepRun.EnterDuringMotionSendsNeutralAtOnce` in `uamc_bringup` (a wall-clock timing test, the class of flake noted under R2; it passed 3 of 3 alone). After that run only the one-line parameter declaration in the node changed; `uamc_localization` was re-run (27 and 6 tests pass). `test-replay.sh --install-base <same install> --course`: passed. Evidence: `D3-smoothing/` in the delivery evidence directory.
  - **Choices (picked without asking).** The blend distance is odometry travel including reversing (absolute distance); `d` and `psi` are not smoothed. D3 stays partly open: lateral `d` and `psi` from the lane tracker on the car (C4).

- **2026-12-11, T7 white stop lines and crosswalks (D6).** Baseline `0c2bc61`. Commit: `d6eb115` on `increment-3`.
  - **Built.** (1) `observe_course_markings(bgr, projection, MarkOptions)` in `uamc_perception` (`course_observations.cpp`): `MarkPaint::Colour` (default, code path untouched) or `MarkPaint::White`; one `CourseMarkings` output, one `/perception/course_features`, one lane node, chosen by the lane node's `course_mark_paint` parameter. The white detector samples the same 1 cm ground grid through the shared `GroundProjection` (forward 0.40 to 1.50 m), a sample is white at `lane_min_brightness` (145) with channel spread at most 50; a row is wide when its white, ignoring runs under 5 cm, spans 75 % of the 0.35 m lane (at most 0.34 m, at least 20 % filled); wide rows make a band 2 to 10 cm deep; an isolated band is the stop line, two or more regular bands (2 to 12 cm gaps, pitch ratio at most 1.4) are the crosswalk; the near edge is fitted by the colour code's own `fit_edge` (so glare blobs fail on curvature). The finish stays the magenta colour mark in both paints. (2) `landmark_events.{hpp,cpp}` (`uamc_perception`): `landmark_events()` makes one OBSERVED `LandmarkEvent` per mark (`source` camera, `source_id` `lane_perception`, geometry in the image's `base_link`); `LandmarkBinder` names the overlay landmark from the `uamc_course` snapshot and the planned route (`s_of_edge_offset`/`nearest_pass`, tolerance 0.75 m around `route_s + ahead_m`), never a table. The lane node wires it behind `publish_landmarks` (default false) with the matcher's route progress. (3) White Basic variant: `basic.marks` (`colour` default) and `basic.white_crosswalk` in `basic_practice.json`; `write_world` draws one variant from one manifest (white stop bar in lane-paint colour, three 5 cm stripes at 11 cm pitch from x = 2.30 m, magenta finish); `practice.launch.py marks:=colour|white`, `test-sim.sh basic --marks white` (rejected with other modes: the Qualification scene has no marks). White sessions record `/perception/landmarks`. (4) `replay.launch.py` passes the recorded `course_mark_paint` to the recompute node (default colour for old sessions). (5) `replay_smoke.py`: the truth-only assertion is now per topic: a message's source must be one a producer of that topic can state, agree with its source id, truth needs a session that records a truth observer, and a camera event must have a kind and body-relative geometry.
  - **Tests.** 17 `WhiteMarkings` gtests on synthetic images (stop line at its near edge and offset, crosswalk stripes with the nearest edge, stop line plus crosswalk together, two regular stripes, stripes with a hole where an occupant stands, uneven stripes, bar beside other chunky white, lane lines and a dashed centre line, partial-width white at 0.20, 0.14 and one-sided, glare ellipse, deep white area, lone bar at the far edge undecided, mark under the near edge, tilted line, finish still magenta, colour mode blind to white and unchanged, white level option); 5 `landmark_events_test` (event geometry and source, nothing when unobserved, binder by kind and position, nothing when none is near, IDs filled from a binder and route position); 3 lane node tests (white stop line gives features and a camera landmark event, colour ignores white and publishes no landmarks, landmarks are opt-in); 7 bringup session tests (marks default, white selection and rendering, unknown marks, marks only for Basic, white crosswalk must fit its region).
  - **Findings.** The first live white run failed 4 of 6 cases. (a) The occupied crossing's occupant hides the middle of the stripes behind it and the 640 x 480 camera resolves a 5 cm stripe at 1.2 to 1.4 m in only about 2 px: three full-width stripes could not be seen before the mission's 1.24 m search limit. Fixes: the grid reaches 1.50 m, two stripes are enough, and a stripe may be mostly hidden (20 % fill). (b) With the occupant hiding stripe 2, stripe 3 stood alone and was reported as a stop line for one frame; the mission's `prior_conflict_denied` flag is sticky, so it held "Intersection clearance lost before entry" for ever. Fix: a lone band is a stop line only if no other chunky white lies 4 to 15 cm either side (a unit test pins it). Lesson: a one-frame spurious stop line stops a Basic run, so the white detector prefers no report to an ambiguous one.
  - **Choices (picked without asking; user away).** Default paint stays colour, so Qualification and Basic are unchanged; the finish stays magenta (the organiser's finish marking is unknown); the crosswalk is repeated transverse stripes (D6 and the reference's 35 cm span stripes), unlike the course scene's longitudinal zebra, which this detector does not read (T12 reconciles the Intermediate scene with the camera detector); the camera landmark publisher is opt-in (`publish_landmarks`) and the white Basic variant is the only session that turns it on, so a course session's matcher still has the truth observer as its only publisher and stage A results cannot change; Basic has no course snapshot, so its events carry an empty landmark ID (T3a: "could not be associated"), and binding is implemented and unit-tested for a course but not wired into a launch (T12); the binder treats the overlay landmark position as the mark's near edge (a 2 cm centre-versus-edge difference in the Intermediate scene, inside the matcher's sigma).
  - **Checks.** `MAKEFLAGS=-j2 ./scripts/test-ros.sh --incremental --ctest-jobs 2`: 1850 tests, 0 failures. `test-sim.sh basic --marks white --incremental --domain 31`: 6 of 6 pass (nominal, uncertain, withheld, prohibited, blocked, stale). Colour (default) paint: `test-sim.sh qual` 4 of 4 and `test-sim.sh basic` 6 of 6 pass. `test-sim.sh all` as one 10-case run flaked in four runs in a row (1, 2, 3 and 2 failures: `Recorder missing, stale or blocked` before the start, `Lane observation ... stale`, `source/record time differs by 0.26 s`, `Recorded result does not match the accepted run`; a different case each time, `stale` in all four, and each failed case passes alone). The unmodified baseline `0c2bc61`, built the same way and run the same way on the same machine, also failed 1 of 10 (`basic:uncertain`), so this is load-related recorder and timing flakiness on this machine today, not the T7 change; the colour code path is untouched. A clean 10 of 10 `all` run was not obtained in this session and should be repeated on an idle machine at the final gate. `test-replay.sh` and `test-replay.sh --course` pass; `test-replay.sh --record <white nominal> --expect 1` passes with 550 recorded and 524 replayed camera landmark events and the new source assertion; the same for a colour Basic nominal recording. Evidence: `increment-03-evidence/T7/`.
  - **Open.** Real paint, glare, seams and the camera's range on the car (C3); the stripe range at 1280 x 720; wide marks that touch the lane lines are ignored (run wider than 0.34 m); the stop line is not reported nearer than 0.41 m or farther than about 1.35 m; IDs for a course session (T12).

- **2026-12-11, T8a NCNN detector node (first third of T8, D5).** Baseline `d6eb115`. Commit: `6792dcb` on `increment-3`.
  - **Done.** In `uamc_perception`: `detection_core` (static library, OpenCV only: letterbox with grey 114 padding right and bottom, YOLOX head decode by grid and stride with objectness times best class score, class-wise NMS, map back to source pixels, class-list parser), the `InferenceBackend` seam with `YoloxDetector` over it, `NcnnBackend` (built only when NCNN is found), `DetectorNode` (composable component `uamc::detection::DetectorNode`, also the executable `object_detector`) and the `detect_image` CLI. Topic `/perception/detections` (`vision_msgs/Detection2DArray`, the source image's stamp and frame, class names from the list, pixel boxes), documented in `interface-control.md` under IF-OBSERVATIONS. Opt-in `detector:=true [detector_params:=FILE]` on `practice.launch.py` (sim only; `environment:=physical` refuses it); the topic is recorded only then (optional for the session monitor), `session.json` gets a `detector` block, `replay.launch.py` plays it and `replay_smoke.py` checks it is well formed. Config: `config/detector.yaml`, `config/uamc_classes.txt` (nine sign names from the organiser's list in the overlay's `type` style, then `traffic_light`, `pedestrian`, `obstacle_car`).
  - **Sim proves this.** The decode, letterbox and NMS arithmetic on synthetic tensors; latest-frame-only (frames replaced before they are taken are dropped and counted), rate pacing, the image's own stamp, an idle node with no model or a failing loader, and no crash on a model of the wrong shape; the launch, recording and replay plumbing; that Qualification nominal still completes with the detector running beside it (about 7 processed frames per second out of about 19 camera frames per second, `detect()` 22-25 ms mean while Gazebo ran). **Needs the car.** Everything about accuracy on real props and the real camera (C3, T8c's offline table), the Pi's speed and CPU share (S3, C5), and the 416 x 320 input (the only YOLOX-nano ONNX available is fixed at 416 x 416, so the smoke ran at that size).
  - **NCNN status.** Not installed here and no sudo, so built from the pinned upstream tag `20260526` (tarball sha256 `da1ade82...bc04`, BSD-3) into `~/.local/opt/ncnn` (`-DNCNN_VULKAN=OFF`, tools, examples and tests off, static, OpenMP, about 15 minutes at `-j2`). `find_package(ncnn)` honours `ncnn_DIR`, and `UAMC_NCNN_PREFIX` (new, passed through `scripts/test-ros.sh`'s clean environment). Without NCNN the package builds and passes (verified in a separate build with a clean environment: status line `NCNN not found; ...`, 81 perception tests, 0 failures, node idles with "this build has no NCNN backend"). CI has no NCNN, so it runs that case. WSL and Pi instructions are in the perception README (Pi untested).
  - **Smoke model (local only, not committed).** Official Apache-2.0 `yolox_nano.onnx` (Megvii release `0.1.1rc0`, sha256 `c789161e...7d`), converted with prebuilt `pnnx` 20261020 (`inputshape=[1,3,416,416] fp16=0`). pnnx emits the Focus stem as `Tensor.slice` layers NCNN cannot load; the param was hand-edited to one `YoloV5Focus` line, and `NcnnBackend` registers that layer (tested against a hand-computed 4 x 4 case). A COCO stop sign scored 0.97 through `detect_image` and 0.96 through the node with stamp and frame preserved. BGR 0-255 without normalisation is right for this export; ImageNet-normalised RGB finds nothing. Inference on this WSL CPU (x86-64, 2 threads, 416 x 416, whole `detect()`): about 17 ms per frame idle, 22-25 ms with the simulator running. Not a Pi number (S3).
  - **Choices.** (1) Inside `uamc_perception`, not a new package: it keeps the package count and shares the OpenCV and camera dependencies; `detection_core` is a separate library so T8c can link it. (2) Class names are one text file in the model's order, so a new model is configuration; the sim draws `yield` where the list has `priority` (T8c decides rename or alias). (3) Letterbox at the top left with grey 114, as YOLOX trains. (4) The worker paces itself by `rate_hz` then takes the newest frame, so a slow frame never leaves an older one queued. (5) The detector is refused for `environment:=physical` until the car work (C5/T12) wires it.
  - **Findings.** The first real model failed to load for two reasons that unit tests with a synthetic network could not show: the pnnx Focus layers (above) and the blob layout, both now covered. A node component library linking a static library needs `-fPIC`. The gate's `env -i` hides any user-prefix install, hence `UAMC_NCNN_PREFIX`.
  - **Seams left.** T8b subscribes to `/perception/detections` and reads `class_id`, `score`, `bbox` (source-image pixels) and the image stamp; the housing crop for light state comes from the same image and box. T8c links `detection_core` and `YoloxDetector` (one preprocessing and decode) behind `detect_image` or its own tool; the class list and `detector.yaml` are the model contract. `obstacle_car` boxes plus a LiDAR range are the camera option for G1 and the Finale's moving traffic.
  - **Checks.** `MAKEFLAGS=-j2 UAMC_NCNN_PREFIX=~/.local/opt/ncnn ./scripts/test-ros.sh --incremental --ctest-jobs 2`: 1887 tests, 0 failures, 2 skipped (new: `detection_core_test` 17, `detector_node_test` 8, `ncnn_backend_test` 8, one launch test). `test-sim.sh quick --install-base <same install>`: 2 of 2 pass (default off, behaviour unchanged). `test-replay.sh` and `test-replay.sh --course` pass. A Qualification nominal run with `detector:=true` (COCO model, threshold 0.05) completed; its recording holds 145 detection messages, and `test-replay.sh --record <it> --expect 1` replays 141 of them well formed. Evidence: `increment-03-evidence/T8a/`.
  - **Open.** Our own trained model and the 416 x 320 export (T8c); Pi build and speed (S3, C5); wiring the detector into the car launch and a course session (T12); a CI job with NCNN if wanted.
- **2026-12-11, T8b camera observation node (second third of T8, D5).** Baseline `6792dcb`. Commit: `6370adc` on `increment-3`.
  - **Done.** In `uamc_perception`, pure cores in `observation_core`: `FrameVoter` (3 of 5 signs and lights, 2 of 3 pedestrians and obstacle cars), `place_by_known_size` (6 cm face, 24 cm housing, through the shared `read_camera_calibration` model and the TF) and `place_by_lidar` (the box's bearing span, nearest cluster of returns), `read_light_state` (three bands red/yellow/green, brightness peak and contrast, hue must agree with lamp position or the answer is Unknown, a lamp washed to white falls back to position at lower confidence) and `ObservationPipeline`. `ObservationNode` (component `uamc::observation::ObservationNode`, exe `observation_node`) reads `/perception/detections`, the same-stamp image, camera_info, TF, `/scan` and route progress and publishes `/perception/signs`, `/perception/signals`, `/perception/objects` (T3a types, source camera, image stamp). `LandmarkBinder` gained `bind_next_sign` (next overlay sign of that type on the route) and `bind_next_signal` (next signal ahead, all movements); range is never used as a stop distance. Opt-in `practice.launch.py detector:=true observation:=true`; `test-sim.sh --detector PARAMS --observation` (the pass-through T8a lacked), `test-sim.sh observe`, `test-replay.sh --camera-observations PARAMS`. New topics (`/perception/objects`, and in a course session `/sim/truth_signs`, `/sim/truth_signals`) are recorded, optional for the session monitor, replayed, and the replay check asserts source per topic and well-formed camera messages.
  - **Sign name.** The organiser's site says "Priority sign"; never give way or yield. The sim texture was `yield.png`; renamed to `priority.png` (`sign_art.py` key) so the overlay type, texture and class list all say `priority`. One place, a uamc_sim test pins that every texture name is a detector class; no alias table. (Stop-line kind `yield` is a different thing and stays.) The canonical list is still `uamc_classes.txt` in uamc_perception; the overlay's `type` is free-form.
  - **Sim proves.** Voting, range, light-state and binding logic on synthetic and rendered inputs; node typing, stamps and no-detections-no-output; launch, recording and replay plumbing (course recording with detector and node: 21 messages each of signs, signals, objects, detections recorded, 13 replayed, all well formed, sources asserted). Sim run `test-sim.sh observe` (Intermediate scene, car placed 0.5 to 2.0 m from each sign and the junction light, whole light schedule per distance): with oracle boxes light state was correct in 492 of 492 scored frames at 0.6, 1.0, 1.5 and 2.0 m (red, yellow and green all present), and sign range from the 6 cm face was 7.7 cm short at 2.0 m, 5.4 cm at 1.5 m, 1.4 cm at 0.6 m (a systematic few-percent bias from box edges, within the 1.5 px variance model); every sign confirmed in 100 % of frames. With the COCO smoke model: the traffic light housing was found in 100 % of frames at every distance (state correct in 529 of 529 scored frames), the stop sign in 100 % at 0.5 to 1.2 m and 0 % at 1.5 and 2.0 m, roundabout and parking signs never (the model has no such class). Its stop-sign box gave range errors of 0.54 m at 1.0 and 1.2 m (box taller than the face, probably including the pole) and 0.03 m at 0.8 m and nearer, so T8c must label the face only. No hold-out claim: the oracle numbers are the observation step alone, the model numbers are a COCO smoke test, not our classes. **Needs the car:** real LED lamps (washed white, glare, auto exposure), real printed signs and the real camera (C3), the Pi's speed, the LiDAR on a real doll or car (no pedestrian or second car exists in the sim until T11, so the object path is unit- and node-tested only), and all thresholds (provisional).
  - **Choices.** (1) The camera node publishes on `/perception/signs` and `/perception/signals`; when it runs in a course session the truth observer's copies move to `/sim/truth_signs` and `/sim/truth_signals` (observer parameters), rather than two sources sharing a topic. Truth stays the default. (2) A confirmed item is published only while in the current frame. (3) A housing in view with no confirmed state is `UNKNOWN`, explicit. (4) Objects with no LiDAR range are not published (logged). (5) Class names come from the model's list; every non-light, non-pedestrian, non-car class is a sign, and the COCO run maps names by parameter (`person`, `car`), with `stop_sign` unaliased (the smoke script only compares it with `stop`). (6) One instance per class: two same-class signs in view are voted as one (seen in the sim as range outliers when two roundabout signs share a view); the Grand Finale needs tracking. (7) Detector frames are the voting clock, so the window is about 0.7 s at 7 Hz.
  - **Findings.** The oracle run first looked all Unknown for the light: the fault was my oracle box (a 5 cm vertical offset), not the node; diagnosed by cutting the crop from the recording. Replay smoke requires a moving command, so a stationary observe recording cannot be replayed; the replay check uses a driven course session instead (`test-replay.sh --course --camera-observations`).
  - **Checks.** `MAKEFLAGS=-j2 UAMC_NCNN_PREFIX=~/.local/opt/ncnn ./scripts/test-ros.sh --incremental --ctest-jobs 2`: 1955 tests, 2 skipped, one failure (an old launch-test regex for the detector refusal message, fixed; the bringup package re-run: 0 failures). New: `frame_voter_test` 9, `light_state_test` 11, `range_estimation_test` 15, `observation_pipeline_test` 14, `observation_node_test` 4, 3 binder cases, `sign_art_test` 2, 3 launch tests. `test-sim.sh quick` 2 of 2, `basic` 6 of 6, `test-sim.sh observe` ran (oracle and model runs). `test-replay.sh` and `--course` pass; `--course --camera-observations` passes. Evidence: `increment-03-evidence/T8b/`.
  - **Open.** T8c: dataset labels on the face only, training, the hold-out table; wiring the node into the car launch and a course session (T12); tracking for several same-class objects; LiDAR object path in sim with T11's props; clean (non-incremental) test-ros not run.
- **2026-12-11, T8c dataset generator, Colab notebook and offline evaluation (last third of T8, D5).** Baseline `6370adc`. Commit: `5c582b6` on `increment-3`. Domain 34 (sim).
  - **Done.** *Generator* (`uamc_sim`, `ros2 run uamc_sim generate_dataset`, `scripts/dataset.sh generate`): one Gazebo on the Intermediate scene with the new `light_scheduler:=false` launch argument (default true, so every other scene is unchanged); random car poses by `set_pose` at 0.5 to 2 m (one frame in ten at 2 to 3.5 m), bearing within 20 degrees, approach within 29 degrees of a random sign type, or one frame in four the signal head; sun direction, strength and tint and a fill light (standing in for ambient) per session through `light_config`; exposure, bloom and noise applied to the saved frame (`camera_effects`); one lamp state per batch of 12 frames through the scheduler's own `GzLamps`, red, yellow and green equally often. Labels: `dataset_labels` (pure, tested against hand-worked pinhole numbers) from `course_world.course_view_for(...)['index']`, the same list the truth observer's world index gives, the car's true pose and the camera's own TF; sign boxes are the 6 cm FACE only, the head's box the whole housing (`HOUSING_SIZE_M` is now a `course_world` constant, and `_sign_model` is the one function that writes a sign, used by the world writer and by the extra signs). Types the scene does not place (today `priority`, whose texture was drawn in T8b) are spawned beside real signs and labelled from the poses spawned. Whole sessions go to train, val or hold-out (`assign_splits`, 15 % and 20 %). Output (not committed; `/datasets/` and `/uamc_dataset*` are ignored): YOLO txt, COCO json (category id = class index), `objects.tsv` with true range, bearing and lamp state, `camera.json`, `sessions.json`. *Notebook* (`uamc_sim/training/uamc_yolox_nano.ipynb`, built by `build_notebook.py`, steps in `training/README.md`): the no-GPU dataset check (`dataset_check`, tested), YOLOX 0.3.0 and the COCO-pretrained nano, the experiment file at 416 x 320, training, ONNX export without `--decode_in_inference`, pnnx to NCNN, the Focus patch (`ncnn_focus_patch`, tested against the real pnnx output and the hand edit T8a verified), and a zip of `model.param`, `model.bin`, `uamc_classes.txt` and a `detector_params.yaml`; an Ultralytics (AGPL) cell, off, with the licence warning and the note that its output layout is not the one the detector decodes. *Evaluation* (`uamc_perception` `evaluation_core` and `evaluate_detector`; `uamc_sim.accuracy_table`; `scripts/dataset.sh evaluate`): `YoloxDetector` for detections (or the labelled boxes, `--mode oracle`), `ObservationPipeline` for range and light state (one frame, no voting), IoU 0.5 matching, bands 0.5, 1.0, 1.5, 2.0 m; the detector options come from the node's own parameter file (`eval_args`).
  - **Sim proves.** The labels, the split, the formats and the evaluation chain work end to end on 600 generated frames (6 train, 2 val, 2 hold-out sessions; 120 hold-out frames with 155 signs and 30 housings; the dataset check passes). With oracle boxes on the hold-out: light state 30 of 30, known-size range 2 cm short at 0.5 m to 8 cm short at 2.0 m (T8b's bias again). With the COCO smoke model: parking, priority and roundabout 0 % (no such class), stop 100 % at 0.5 m, 54 % at 1.0 m and 0 % at 1.5 and 2.0 m (37 % over 0.5 to 1.5 m, 41 % at IoU 0.25), housing found in 100 % at 1.0 to 2.0 m with light state 30 of 30, 68 false traffic-light detections (on signs and track markings). **The plan's hold-out targets are not met** for signs (and cannot be without a trained model: no GPU here, none run); the light-state target reads as met only on idealised rendered lamps and has no samples at 0.5 m, where the 24 cm housing no longer fits in the picture. Tables: [wiki page](2026-12-11-t8c-offline-accuracy-sample.md). **Needs the car or the user's Colab run:** any accuracy of a model trained on our classes; real printed signs and LEDs, glare, motion blur, the real camera and the sim-to-real gap (C3); sign classes with no artwork (`crosswalk`, `highway_entrance`, `highway_exit`, `one_way`, `no_entry`) and the doll and obstacle car (T11, C3), which have no examples in the dataset; the Pi's speed (S3, C5).
  - **Choices.** (1) Ambient: Gazebo Harmonic has no run-time service for the scene's ambient colour, so a second directional "fill" light stands in for it and the base ambient stays fixed; documented, not hidden. (2) Exposure, bloom and noise are image-space effects on the saved frame, because Gazebo's camera sensor has none; documented as an approximation. (3) `light_scheduler:=false` is a launch argument so the generator, not a second writer, owns the lamps while it runs; the label is the state it applied (and the rendering was checked by the light-state reader reading it back correctly). (4) A found object needs a same-class detection at IoU 0.5; false positives are binned by the distance the frame was set up for; `accuracy_table --oracle` refuses to judge detection for oracle runs, so an oracle table cannot read as "all targets met". (5) Evaluation reads `objects.tsv` and `camera.json` written by one Python writer; the C++ side checks the header against the documented columns. (6) The notebook is generated from `build_notebook.py` so the two helpers it embeds are the tested source files; a test fails if the committed notebook is stale. (7) COCO category id equals the class index and the notebook asserts it. (8) There is no light-state sample at 0.5 m: the label rule (at least 70 % of the box in view) leaves no housing labelled there, and it is not hidden or relaxed to fill the band.
  - **Findings.** The sign boxes are tight (checked on twelve frames by eye). The COCO model finds our housing from 1.0 m but never a 6 cm sign face beyond 1.0 m. Roughly 5 minutes per 600 frames at one Gazebo. Python helpers that run in a plain Colab runtime must not import ROS: `dataset_check` and `ncnn_focus_patch` are standard-library only on purpose. The Colab commands (git tag 0.3.0, requirements, `pnnx` from pip) follow the YOLOX and pnnx documentation and could not be run here: they may need a numpy pin or a downloaded `pnnx` binary; the notebook says so.
  - **Checks.** `MAKEFLAGS=-j2 UAMC_NCNN_PREFIX=~/.local/opt/ncnn ./scripts/test-ros.sh --incremental --ctest-jobs 2`: 2014 tests, 2 skipped; the first run had 3 failures, all in `mission_authority_contract_test` ("Required motion feedback lost", a timing fault; the file passed alone on the same install and a full re-run gave 0 failures, so load-related, like the flaky timing tests recorded for T7 and T8b, and not in anything this ticket touched). New: `dataset_labels_test` 10, `dataset_tools_test` 11, `accuracy_table_test` 9, `eval_args_test` 4, `training_tools_test` 12, `evaluation_core_test` 12. `test-sim.sh course` passes (scheduler default on), `test-sim.sh quick` 2 of 2, `test-replay.sh` default passes. Nothing recorded was touched, so no replay check was added. Evidence: `increment-03-evidence/T8c/`.
  - **Open.** The user's Colab run and the first trained-model table; artwork for five sign classes; doll and obstacle car in the dataset (T11); real photographs (C3); a light-state check at 0.5 m (the camera cannot see a whole housing there); occlusion is not labelled; the plan's T8 stays ☐ until a trained model meets the table.
- **2026-12-11, Review fixes (R3) for stage B (T7, T8a to T8c).** Baseline `714a18b`; commits `35e5137` to `627a0f8` on `increment-3`, domain 35. The per-finding table is in the [stage B review](../development/reviews/2026-12-11-increment-03-stage-b-review.md#fixes-applied).
  - **Done.** Light state never reads green from position alone; boxes cut by the image edge get no range and no light read; the white detector reads angled bars (turned readings), bars touching the lane lines (lane-line columns masked) and a stop line before a crosswalk, and white marks are confirmed 3 of 5 through `FrameVoter` (`MarkConfirmation`); the image buffer is by time; `pipeline_config_from` gives the node and `evaluate_detector` the same `observation.yaml` values; the oracle observe run keeps no bag and is marked `oracle`; a course session refuses `observation:=true` with a model-less detector; one `RouteBinding`; labels use the truth observer's lens-based facing rule; `test-replay.sh --marks white` and a `--camera-observations` that fails when nothing was replayed.
  - **Found by the gate, not the review.** The first white Basic gate failed 3 to 5 of 6 cases with "Intersection clearance lost before entry". Cause (diagnosed from the recording's course features and a recorded frame): the turned readings were all consulted after the straight one, and a turned reading of the crosswalk behind the occupant took one stripe for a lone bar, a stop line at the crosswalk's own distance, which sends the mission back to "intersection". Fix: the smallest turn that finds any mark wins; regression test on the recorded frame (`test/data`). A first guess (the lead-band split) was too eager as well and is now 3 cm depth only.
  - **Checks.** Evidence in `increment-03-evidence/R3/`. `test-ros.sh --incremental`: 2045 tests, 0 failures before the last detector fix and 2048 tests, 0 failures, 2 skipped after it. `test-sim.sh quick`: 2/2. `basic --marks white`: 6/6 after the fix. `basic` (colour): 6/6 in the last run; three earlier runs failed 1, 1 and 2 cases, a different one each time ("source/record time differs", "Recorder missing, stale or blocked", "Lane observation stale"), the same flake family as T7's baseline (`0c2bc61` failed 1 of 10); colour code paths are unchanged. `observe`: oracle lights 100 % correct at 0.6 to 2.0 m, oracle recording discarded and marked; model run as before. `test-replay.sh` default, `--course`, `--marks white` (460 camera landmark events replayed) and `--course --camera-observations` (COCO smoke model): pass; a model-less detector is refused.
  - **Open.** S6 (bind a head only to a head near the detected position) for T10/T12; an archived pre-`0c2bc61` recording replay (S12); real paint, glare and the car's white-paint switch (C3); clean (non-incremental) `test-ros` and `test-sim all` at the stage gate.
- **2026-12-11, T8f part a: small and medium redundancies (redundancy audit findings 3, 4, 7, 8, 9, 10, 12, 15).** Branch `inc3-t8f`, domain 43, commits `T8f-a:`. Evidence in `increment-03-evidence/T8f-a/`.
  - **Done.** *3 and 10:* one route setup (`uamc_course` `course_route.hpp`: `declare_route_setup`, `build_course_route`) used by the matcher, the truth observer, `RouteBinding` and the sim route driver; `route_min_radius_m` has no default, so a launch that omits it fails at startup; the value is `uamc_course/config/reference.yaml` (0.411 m), pinned to the physical profile's `min_turn_radius_m` by a bringup test; `course_export` needs `--min-radius`; `plan_route_reference` and `snapshot_to_json(route)` require a `ReferenceConfig`. Wheelbase, `max_steering` and the footprint have no code default in mission, stopping assessment, authority, `sim_adapter`, the physical adapter and the route driver. *4:* with camera landmarks on, the truth observer's landmark events go to `/sim/truth_landmarks` (launch decides, the node refuses a clash). *7:* `speed_hints` removed; a speed limit is a zone `speed_limit` rule, polygons resolve to edges by midpoint, a malformed or empty speed zone and a `penalty: closed` zone rule are build errors. *8:* `uamc_bringup/topics.py` holds the course, Basic-diagnostics and scorer topic groups used by both launches and the scorer; a test pins the groups. *9:* `project_to_pixel` and `pixel_ray` in `camera_model` are the one lens model (lane projection, observation range). *12:* `course_mark_paint` has no default in the lane node; the car profile says `white`. *15:* the one Python yaw in `scorer_core` for the two bringup copies; one `parse_edge_id` in `uamc_course`.
  - **Choices.** The route radius is the car's 0.411 m in the sim too (as before), not the sim's 0.425. The reference file is a second copy of the car's radius, pinned by a test, because sim launches in `uamc_sim` cannot read the bringup profile (dependency direction). Zone polygon coverage uses edge midpoints. Replay of an old recording keeps its explicit `colour` fallback.
  - **Not done (left for the owners).** Sign-type validation against the class list (the class list lives in perception, which depends on course); `dataset_generator`'s yaw copy and `course_smoke`'s `gz service` teleport (T8d's files); `evaluate_detector_main`'s separate camera-file reader; the record-versus-replay topic lists stay separate on purpose.
- **2026-12-11, T8e automated detector training from the command line (Kaggle), D5.** Baseline `f5c268a` on `inc3-t8e`. Domain 42.
  - **Done.** One recipe, `uamc_sim/detector_recipe.py` (standard library only): pinned YOLOX 0.3.0 install, experiment file (nano, 416 x 320), train, ONNX of the raw head, pnnx, Focus verify and patch, package. The Colab notebook (`build_notebook.py` embeds the file) and the Kaggle script kernel (`kaggle_train.kernel_script_source` embeds the same text) both run it; tests pin that both embed it verbatim. `scripts/train.sh DATASET [--smoke|--epochs N] [--dry-run] [--retrain] [INSTALL]`: zip the dataset (deterministic, hashed) -> private Kaggle dataset (create, or new version when the content changed) -> private GPU script kernel `<user>/uamc-yolox-nano-<hash of dataset+recipe+settings>` -> poll every 90 s -> download -> unpack into `~/.local/share/uamc/models/uamc_yolox_nano/` (paths in `detector_params.yaml` filled in, class list checked) -> with INSTALL, the offline evaluation on the hold-out and `eval-holdout/table.md`. Resumable by construction (state file; same inputs re-attach or only download). `kaggle==2.2.5` and `six==1.17.0` in their own virtualenv; only the existence of a token is checked, never its content. `train.sh export-check [DATASET] [INSTALL]`: the export half on an untrained model on the CPU, optionally one YOLOX training step on the dataset and a load with the car's detector.
  - **Sim proves.** Packaging, metadata, status parsing, polling, resume, failure reporting and unpacking (56 tests with a faked kaggle CLI); the recipe's command sequence (fake runner); on this PC's CPU with real packages (torch 2.15): the pinned install, YOLOX build, ONNX export (1 x 2730 x 17), pnnx, Focus verify and patch, the NCNN files load in the car's `detect_image` (12.6 ms, no shape error); YOLOX's own COCO loader reads our dataset (mosaic on), one training step and one eval forward run, the COCO-pretrained nano loads into the 12-class head; `train.py`'s flags parse; the unpacked model runs through `dataset.sh evaluate` (plumbing only: an untrained model scores 0 %).
  - **Needs the car / the user.** A real Kaggle run (no token existed here: no upload, no GPU run, no quota figure, no accuracy), Kaggle's own image (its Python, torch, CUDA, whether `pip install -e` builds there), whether `kaggle kernels status` text matches the parser on the real service, accuracy on the car's camera (C3).
  - **Findings (each would have failed the first real run).** (1) YOLOX 0.3.0 `tools/export_onnx.py` calls `torch.onnx._export`, removed in current PyTorch, and exits 0 after logging the error: the recipe has its own export script and refuses a missing ONNX. (2) A fresh export gives a different Focus stem (rows, then columns; three two-way splits, six slices) than the official ONNX; the patch now knows both, and `verify_focus_order` proves the order from pnnx's `.pnnx.param` because the NCNN text drops the slice attributes. (3) `kaggle` 2.2.5 imports `six` without declaring it: pinned. (4) YOLOX's `requirements.txt` plus NumPy 1 makes pip backtrack through OpenCV wheels for minutes: explicit pins instead. (5) The class file has comments: names must be read by the detector's rule (`class_list`), a plain split gave 133 classes. (6) A stock WSL Ubuntu has no `ensurepip`: `train.sh` bootstraps pip with `get-pip.py` (pinned pip).
  - **Choices.** Kaggle over Colab (research Part B); kernel name from a content hash so a finished run is never confused with a new one; Ultralytics (AGPL) is not in the Kaggle path at all; the Kaggle quota (about 30 GPU h per week) is Kaggle's figure, not verified here.
  - **Checks.** `test-ros.sh --incremental`: 2093 tests, first run 2093 tests, 4 failures (two xunit/ctest pairs: `test_actuator_sweep` and `test_actuator_sweep_cli` in `uamc_bringup`, untouched, run while other workers loaded the machine); rerun of `uamc_bringup` and `uamc_sim` alone with `--ctest-jobs 1`: 1506 tests, 0 failures, 2 skipped (`kaggle_train_test` 33, `training_tools_test` 23); evidence in `increment-03-evidence/T8e/`.
  - **Open.** The user's one-time Kaggle setup and a `--smoke` run, then a full run; measured run time and quota; a Modal fallback if Kaggle's image or quota is a problem.
  - **Real Kaggle smoke run (2026-12-12).** `train.sh DATASET --smoke` on `t8d-sample` (144 frames, 12 classes) with the user's token: upload, private kernel on a T4, polling, download, unpack, class check, load in the NCNN detector and `dataset.sh evaluate --mode model` on the hold-out (24 frames) all work; the untrained-in-practice 2-epoch model scores 0 % recall (plumbing only, COCO AP 0.097 on its validation split). Kernel wall time 183 s; about 11 minutes of session time over three attempts, well under 0.1 GPU hour for the successful one. Two bugs only the real service showed: (1) the kernel script wrote its settings with `json.dumps` (`true` is not Python; fixed with `repr`, test executes the generated script); (2) Kaggle's image is Python 3.13, where NumPy 1.26 and scikit-image 0.24 have no wheels and the install died building scikit-image: package pins now depend on the Python version (NumPy 2 on 3.13; YOLOX 0.3.0 runs on it, only its unused VOC evaluator uses a removed alias). One status poll returned an unparseable answer and was tolerated (five in a row would stop the run). The full run was deliberately not started: the Intermediate scene paint is wrong until T8g, so the dataset is not worth training on; it runs after T8g on a regenerated dataset.
- **2026-12-12, T8f part b: one stop decider and one run-progress number (redundancy audit findings 2 and 11).** Branch `inc3-t8f`, domain 43, commits `T8f-b:`. Evidence in `increment-03-evidence/T8f-b/`.
  - **Done.** *Rule:* a stop line's `kind` (stop, yield, signal) is the one encoding of the rule of an approach; `CourseSnapshot::build` refuses (`overlay.rule_conflict`) a signal on a non-signal line, a signal line with no signal, a stop or yield sign whose type differs from the kind of the line it names (`signs[].stop_line`, new, required for those two types, forbidden on others), and a line on a roundabout entry edge that is not `yield`. *Position:* `StopSignHandler` is now `StopLineHandler` (kind ID `stop_line`; it never read a sign). `decide_stop_target` (`uamc_mission/stop_target.hpp`) is the one place that says where the line is: the camera line when there is no course (Basic) or when it is within 0.30 m of the route's expectation; otherwise the overlay line's route position (`expected_stop_ahead`, `ArcLengthPath`) minus the car's route position, plus a 0.15 m margin, only while the matcher is LOCALISED. *Sign:* `check_sign` compares a confirmed sign's type with the overlay rule; a mismatch holds the car (reason "A confirmed sign disagrees with the course's rule for this stop line", in the decision record) and never changes the distance. *Position number (finding 11):* `HandlerInput::along_track_m` is the one position handlers read (route `s` with a route cursor, else odometry progress; `along_track()` is the one place that chooses); every Basic handler's phase start, travel and conflict exit use it.
  - **Choices.** (1) The test overlay's ring entry 342 said yield three ways (line kind, roundabout entry, ring zone) and stop once (a stop sign 5 cm later). The organiser's pages put a roundabout sign at every roundabout entry and give no stop rule for one, so the sign became `sign_roundabout_342` (type roundabout); the yield stays. Scene, smoke test and fixtures follow the new ID; the sim scene no longer places a stop sign (the dataset generator draws any type the scene lacks as an extra). (2) `kind` stays the encoding rather than being derived from signs, because Basic and the matcher read lines with no sign. (3) A "stop" or "yield" sign must name its line; signs of other types may not. (4) Margin and agreement distance are sim values, provisional until the car's camera and matcher are measured. (5) The sign cross-check holds with `Wait` rather than faulting: it can only stop the car sooner. (6) The recorded `TaskState.handler` string changes from `stop_sign` to `stop_line` for new recordings; scorers key on `phase_id`; old recordings replay as strings.
  - **Sim proves.** The decider's three cases and the sign check as pure logic and through the handler (`stop_target_test`, `basic_handlers_test`, `basic_policy_test`), the build-time contradictions (`course_test`), and that Basic and Qualification behave as before (test-sim all 10/10; Basic on white marks 6/6). **Needs the car:** whether the camera line and the route position agree within 0.30 m on a real arena (matcher error on the car, C-stage), the right margin, and real sign confirmations. **Not wired:** no running node supplies the expected stop, a route cursor or a confirmed sign to the Basic mission yet (T9 does); Basic's own run is unchanged by construction.
  - **Checks.** `test-ros.sh --incremental`: 2102 tests; the first run had 35 failures in two test overlays (`test_route_localizer`, `test_landmark_events`) that listed a stop sign with no line, fixed; those two packages then pass (311 tests in the re-run of both with the rest of their dependants). `test-sim.sh all`: 10/10. `basic --marks white`: failed 1 case, then 3 cases ("Lane observation missing, invalid or stale", "Required crossing occupancy observation lost"), a different case each time, while another worker's Gazebo ran next to it (157 transport messages lost); the third run, with the machine quiet, passed 6/6 (same known load flake family as R3). `course` pass, `localize --odom-error car_like` pass, `test-replay.sh` and `--course` pass (`--install-base`), `test-scorer-compat.sh` 13 cases matched checkpoint 2a07cd1.
  - **Open.** Wire the expected stop, the route cursor and confirmed signs into mission with T9 (signal) and T10 (roundabout yield); the Crosswalk handler still reads the stop line's camera distance, only as "the intersection mark is in view"; the sim has no stop sign now (a stop sign in a scene needs a stop-kind line).

- **2026-12-12, T8f part c: one task runner, one conflict-area message, one source for the Basic numbers (redundancy audit findings 5, 6 and part of 1).** Branch `inc3-t8f`, domain 43, commits `cf2802b` (5), `52baf37` (6), `bae01bc` (1, parameters). Evidence in `increment-03-evidence/T8f-c/`.
  - **Done.** *5:* `TaskRunner<Evidence>` (`uamc_mission/task_runner.hpp`) is the one tick loop (propose, arbitrate, standstill restart, hold engine, settle, sequence the task's handler list, latch the first fault); `QualificationPolicy` and `BasicPolicy` only shape their evidence, and a route task adds an evidence type and a factory. `TaskPolicy::step_continuing` and `ContinuingEvidence` had no caller and are gone (the hold-engine tests drive `step`). *6:* `ZoneObservation` on `/perception/zones` is the one "is the conflict area clear?" message: `stopping_assessment`'s LiDAR region check publishes the Basic intersection and crosswalk as zones (`source = lidar`, `meta.inputs` = image then scan, an unobserved area absent) under the IDs the Basic scene names (`basic.conflict_zones`, new; parameters `course_intersection_zone_id` / `course_crosswalk_zone_id`, no default); mission reads them by ID; mission's own `CourseCondition` is gone, `uamc_assessment::Coverage` is the one unknown/clear/occupied definition (pinned against `ZoneState`, `TaskState` and `StoppingAssessmentV2`). `CrossingOccupancy` is archived (comment and docs; its type hash is unchanged, so archives still validate): `score_basic` reads the zones of a new recording through a `CrossingView` and an archived recording's `CrossingOccupancy` as before; replay plays both. *1 (parameters row only):* every Basic number in mission and `stopping_assessment` is a required parameter with no code default, `BasicLimits` has no default values, and mission reads the finish band under the names `TaskDefinition::finish` gives (the names authority reads); the session's Basic scene is the one source; tests use one fixture header each.
  - **Choices.** (1) The runner owns fault latching for every task; Qualification never produced a latched fault, so nothing changes for it. (2) The exhausted-list reason keeps its text ("The Basic handler list ended before the finish") by naming the task. (3) Zone IDs live in the Basic scene, not in code, so they become overlay IDs when Basic moves onto an overlay. (4) The truth observer and the LiDAR check never publish zones together: a course scene runs Qualification only and the launch refuses Basic on a course scene. (5) Authority keeps its `TaskDefinition` band fallback (its own deliberate check).
  - **Finding 1, not done (too large to finish safely in this part; plan in the state file):** Qualification and Basic still run on the scene-JSON path (scene.py world writer, score_basic/score_practice, the operator's segment drawing, effective_session's validation). Order: a `finish_lines` overlay item and two small practice courses in uamc_course; Basic mark styles, props and base ground in course_world; switch the sim launch to course_world without turning on course-session behaviours; derive the session scene from the snapshot and keep a read-only archived-scene reader; port the score_basic and score_practice verdicts to scorer_core evaluators keyed by overlay ID; operator draws from course_model; geometric checks move to CourseSnapshot.
  - **Checks.** `test-ros.sh --incremental`: 2109 tests. The first full run had 5 failures: BasicLimits fixtures, and the recorder's required topics for `/perception/zones`. Both were fixed; the reruns of uamc_mission plus uamc_bringup gave 1531 tests and 0 failures. `test-sim all`: 9/10 at first, because basic stale read the old `valid` field in basic_smoke; after the fix it gave 10/10, with the same progress figures as before. `basic --marks white` 6/6, `course` pass, `localize --odom-error car_like` pass. `test-replay`: default and `--course` pass. `--marks white` failed at first because replay's producer table did not know the LiDAR zones; it passed after the fix. `test-scorer-compat` 13/13 matched 2a07cd1. No world, scene geometry or scorer verdict changed, so no top-down render comparison was needed.
- **2026-12-12, T8d sim realism for the detector dataset (D5).** Baseline `f5c268a`; commit: the `T8d:` commit on `inc3-t8d` (not merged, not pushed). Domain 41.
  - **Done.** *Signs:* all nine organiser faces. `sign_sheet.py` renders the organiser's `TrafficSign.pdf` (copied to `uamc_sim/assets/organiser/`; its repository is MIT-licensed, recorded beside the file), finds the 3 x 3 grid by ink projection, names each face by grid position, cuts its own bounding box and scales the longest side to the 6 x 6 cm square (aspect kept; highway faces are portrait). Seven textures come from it (`priority` is now the yellow diamond, `roundabout` the organiser's two-arrow disc); `stop` and `parking` stay the sim's own drawings, which already match. A test regenerates the PNGs from the PDF and compares (skipped where `pypdfium2` is absent, as in the isolated gate). *Sky:* `equirect2dds.py` (brought in from the research tool, with tests and the measured axis convention), `backdrop.make_sky_media` (per-session copy of the renderer's `ogre2/media` with `skybox.dds` replaced; `GZ_RENDERING_RESOURCE_PATH` for that Gazebo only), launch argument `sky:=<Poly Haven id>`. *Ground:* `ground:=default|asphalt|slate`, a tiled-UV two-triangle mesh with CC0 PBR maps (`asphalt_01`; `slate_floor_03` darkened to 0.6 in the session copy), collision and white paint unchanged. `sim_assets.py` fetches into `~/.cache/uamc` (never the repo) with a manifest of source, URLs, SHA-256 and CC0 licence. *Generator:* `--grounds`, `--skies`, restart per backdrop, `sessions.json` records ground, sky and asset provenance; extras are now every sign type the scene does not place (six of nine), spread along the road, the type list read from the class list.
  - **Choices.** (1) The `priority` extra stays, generalised: the Intermediate overlay places only stop, roundabout and parking, so six types must be extras; the data-driven list replaces the special case. (2) Defaults unchanged: `ground:=default`, no `sky`, generator `--grounds default --skies none`; a test pins the default world byte-identical. (3) Sky restarts the simulator because Gazebo reads the skybox once; sessions are not reused across backdrops. (4) Poly Haven `asphalt_02` named in the research no longer exists; `asphalt_01` used. (5) The sky is background only, not lighting.
  - **Findings.** The installed module's `parents[1]` is not the package share: the first gate caught the PDF path test (now resolved through the share directory). A skybox colour test needs a wide marker (bilinear remap blurs a 2 px one). Restarting the simulator under one rig spammed `TF_OLD_DATA`; the rig now clears its TF buffer on restart (still some warnings). CMake cached `ncnn_DIR-NOTFOUND` from a first build without `UAMC_NCNN_PREFIX`: deleting that package's `CMakeCache.txt` fixed it (a gotcha of `--incremental`).
  - **Sim proves / needs the car.** Sim proves: the nine faces render, are labelled by the one R3 rule and are distinguishable; textured grounds and skies load headless and the generator, check and evaluation work with them (dataset check passes, all nine classes have examples); the COCO smoke model still finds none of our sign classes. Needs the car: whether printed faces, the venue surface and room background look like this (C3), real detection accuracy (trained model), anything about lighting from the sky. Accuracy section: [T8c accuracy page, T8d update](2026-12-11-t8c-offline-accuracy-sample.md#t8d-update-2026-12-12-all-nine-sign-faces-varied-ground-and-sky).
  - **Checks.** `MAKEFLAGS=-j2 UAMC_NCNN_PREFIX=~/.local/opt/ncnn ./scripts/test-ros.sh --incremental --ctest-jobs 2`: 2080 tests, 4 skipped, one failure (`mission_authority_contract_test`, the known load flake; passes alone, rc 0); earlier runs had two other known flakes (`SweepRun` handshake, `ekf_synthetic` standstill) that passed in the last run. `test-sim.sh quick`: the first run failed both cases (`score_basic` source/record time differs by 0.2 s; qualification lane margin; the known load-flake family, the default world is untouched), re-run 2/2. `test-sim.sh course`: pass. `dataset.sh check`: pass. Evidence `increment-03-evidence/T8d/`.
  - **Open.** Trained model (user's Colab run); real photos (C3); a hold-out of more than one session; pedestrian and obstacle car (T11); occlusion labels; slate tint is a choice, not a measured match to the organiser's roll; Poly Haven's terms ask for a "Powered by" credit only when using its live API, which this does not do (downloads of single files).
- **2026-12-12, T8g Intermediate floor painted from the organiser's drawing (D8).** Baseline `f1510eb` (T8d); commit: the `T8g:` commit on `inc3-t8d` (not merged, not pushed). Domain 41. Evidence `increment-03-evidence/T8g/`.
  - **What was wrong.** The world writer drew lane lines as boxes between GraphML nodes: a ten-sided roundabout with stubs, faceted curves, gaps at every junction, fragments of junction marks, bays and a crosswalk in places the drawing has none. Measured against the drawing in the same top-down render, 71 % of the painted pixels were drawn paint and 21 % of the drawn paint was painted.
  - **Why the checks missed it.** Every check tested the paint against the code that made it (a box is where `lane_segments` put it), and the course smoke only looked at the camera, lamps and observations. No check compared the floor with the organiser's drawing, and no one looked at a top-down picture.
  - **Done.** The floor is the organiser's `Track.svg` (MIT; vendored), rasterised once with CairoSVG 2.9.1 (an offline tool in its own venv; the build does not need it) into committed 2 mm/px RGBA tiles (188 tiles, 1.8 MB), composited at world-write time over the default, asphalt or slate ground into one textured quad per 1.024 m tile (8 px borders against wrap-around seams; brightness calibrated in Gazebo). The box painting is removed. Frame: identity (course y up from the drawing's lower-left), pinned by `test_track_paint.py`: lane-centre nodes median −1.5 mm, RMS 2.1 cm, p95 4.7 cm, worst 7.6 cm from the painted lane centre; island 0.46 m radius; a similarity fit is negligible. Overlay r2 moves the junction stop line onto the drawn bar, the junction crosswalk onto the drawn one, the bays into drawn bays and the parking sign out of a bay, and adds the two drawn crosswalks on the route and the signs the organiser's placement rules require (parking start and end, roundabout at every entry in the section, crosswalk at every crosswalk). `uamc_course` lets a crosswalk run past its edge's end. Signs use the organiser's pole and base STL, face centre 175 mm (truth observer and labels follow). Permanent checks: the generated world rendered top-down from its SDF against the drawing (> 99 % both ways, 3 cm shift fails), every overlay mark and sign against the paint, and the course smoke's downward Gazebo camera at four places (> 97 %).
  - **Findings.** The GraphML and the drawing disagree by up to 7.6 cm (top road 6 cm; ring nodes not concentric with the island, centre 6.7 cm off). The drawing's stop and yield bars are for keep-right traffic: in keep-left (D10) the junction bar is beyond the crosswalk and the ring arms' bars are on the exit halves, so `sl_ring_318` and `sl_ring_342` have no paint. The route ends at node 227, inside the bottom road's crosswalk. Gazebo renders a texture at at most 0.855 of its value, so paint is about 218 grey against 231 for the old boxes. The real paint exposed three faults the box paint hid, all fixed: (1) the detector dataset's extra signs were placed across the road, on paint (`extra_signs` compared the index's `keep_left` with `left`, a T8d bug); (2) the course matcher used landmarks seen ahead round a bend: from inside the junction the new east-road crosswalk was 1.59 m away in a straight line but 2.06 m along the route, and the estimate jumped 0.49 m (then 0.26 m from the crosswalk sign once lines alone were filtered), failing the localize gate; a sighting is now ignored with a reason when the route turns more than 0.35 rad between the estimate and the landmark (`max_sighting_turn_rad`), and the crossing or a sighting from the straight fixes the position (counting such sightings as coarse was not enough: after 10 m without a correction the gain stayed 0.88); (3) the course smoke counted the drawn red bus lane behind the junction head as a lit red lamp; it now counts only round, compact blobs (differencing the two frames does not work: the car creeps between them). A fourth, in the smoke itself: the new floor check delays the drive, so a signals message stamped before the truth log was cleared could arrive after it and have no truth to compare with (run 4 failed once with an empty truth set, run 5 passed); such messages are now skipped by stamp. Also `dataset_check` allowed a rounding step past the right and bottom image edges but not the left and top. The first top-down renders showed short strokes not in the drawing: the 6 cm sign faces seen from above (145 to 205 mm up), not paint; the renderer now draws only what lies within 1 cm of the floor (a stray paint box still shows and fails the check).
  - **Sim proves / needs the car.** Sim proves: the sim floor is the organiser's drawing to the pixel, and the overlay's marks, bays and signs sit on it. Needs the car: whether the real arena is laid as drawn, the real paint's width, colour, sheen and wear, and the real GraphML's fit to the arena (C3).
- **2026-12-12, Merge of T8f, T8d/T8g and T8e into `increment-3`: floor textures grouped into blocks.** Evidence in `increment-03-evidence/merge/`.
  - **Found by the merge gate.** `test-replay.sh --course` (the only gate that runs the mission on the Intermediate course) failed twice on the merged tree and on `inc3-t8d` alone, passed on `inc3-t8f`: authority said "Scan missing, invalid or stale" for the whole run although the scans were in the recording. Cause: T8g's floor was 196 textured quads, one texture each; the renderer's cost grows with the number of distinct textures, and the Intermediate world ran at about a quarter of real time (about 2 s of simulation per 8 s). The authority's sensor timeout (0.35 s) is wall-clock as well as simulation-clock (`uamc::Sample::current`), so a 10 Hz scan every 0.4 s of wall time is always stale. Measured by sampling `/stats` of the live Gazebo while varying the world: all tiles at 128 px, no shadow casting: unchanged (0.24 to 0.27); flat colour: about 1.0; PBR but one shared texture: about 1.0. T8g's gates never ran the mission on the course (smoke, localize and quick only).
  - **Fix.** The floor is `GROUP` x `GROUP` (4 x 4) paint tiles per quad and texture (4.096 m blocks, 2064 px at full resolution, 516 px coarse), about 35 textures; the paint, gutter, frame and brightness are unchanged, the top-down check still passes. `replay --course` passes again at full speed.
  - **Merge notes.** Conflicts: this log (all entries kept, T8e's placed by date), `test_effective_session`, `test_course_export` (the sign is `sign_roundabout_342` from T8f-b; the floor-tile assertion from T8g), `practice_sim.launch.py` and `course_world.py` (both import lists), the `uamc_sim` README test line. Semantic: `stop_target_test` expected the junction stop line at 1.27 m on the route; overlay r2 moved it to offset 0.26 (1.41 m); overlay r2 has no stop sign, only the yield and signal lines T8f-b's rule accepts. Basic and Qualification gates failed one to three cases per run with a different case each time (`source/record time differs`, `Lane observation stale`, a Nav2 costmap crash at start), the known load flake; the same flake appeared on the `inc3-t8f` tip in an A/B run.
- **2026-12-12, Stage B close (T7, T8) on `increment-3`.** Evidence in `increment-03-evidence/stage-b-close/`. Local only, not pushed.
  - **Gate.** Clean `test-ros.sh`: 2039 tests, 0 failures, 5 skipped (car tests are skipped by default). Run alone on the incremental install: `test-sim.sh basic --cases stale,prohibited` both pass (the `prohibited` shutdown crash of the earlier gate did not recur; recorded as a known sim teardown crash under load, not fixed); `observe` exit 0 (its numbers were taken beside a clean build, so they are not evidence); `test-replay.sh` default, `--course` and `--marks white` pass; the scorer-compat baseline was recaptured at `67fca6c` because `1a8d2c1` added the `resumed_backlog_late_s` limit to the reports, and 13 of 13 archived cases match under the current scorers. `test-sim.sh all` and `basic --marks white` were not rerun whole on the final tree.
  - **Fixes.** `d83ac09` `score_basic`: the Basic stale case attributes the fault reason "Required crossing occupancy observation lost" like "course scan evidence" (which freshness check fires first is a race); the 0.2 s receipt limit is unchanged. `4183420` `test-sim.sh --cases` runs only the named scenarios of `quick`, `basic`, `qual` or `all`. `ae4fc90` a flat far-ground plane under the course floor so the floor's edge does not show at the horizon of dataset frames. `7836dd2` the operator's course view reads the signal colours from `SignalState`, not a copy.
  - **Review (Sonnet, `714a18b..HEAD`).** No hard standards violations in the sampled files. Spec findings: (1) the T8 light check is `accuracy_of_found` pooled over all distance bands, not 0.5 to 1.5 m, and does not count missed lamps; decided 2026-12-12: the evaluation reports both `accuracy_of_found` and `accuracy_of_all`, and the verdict says which was met; the code is unchanged. (2) T8's closed-loop (the detector driving the mission) is not done; it arrives with T12. (3) T7's "old recordings replay" (S12, a pre-`0c2bc61` archived recording) is still open, so T7 stays unticked although its sim half is built and gated.
  - **Scope, stated plainly.** Stage B took about a day. Beyond T7 and T8 it carried the R3 review fixes, T8d (signs, skies, grounds), T8e (Kaggle training), T8f a-d (the [redundancy audit](2026-12-12-increment-03-redundancy-audit.md): Qualification and Basic worlds, scenes and verdicts now come from the course model; `scene.py` deleted), T8g (the floor painted from `Track.svg`), the test-speed work (ccache, `UAMC_BUILD_JOBS`, GPU rendering through d3d12 with `UAMC_SIM_RENDER=cpu` to opt out, parallel ctest with one serial retry, car-labelled tests skipped unless `--with-car`) and the scorer stale fix. The last four have no plan row; they were justified by the decisions entries above and by flaky or slow gates. Qualification and Basic behaviour is unchanged as far as the unchanged gates show.
  - **Carried, not done.** A second `yaw` helper in `scorer_core.py` and `dataset_generator.py`; `PI` and angle wrapping in `course_view.cpp` and `odom_error.cpp` beside `uamc_assessment/angle.hpp`; the model directory default written in `kaggle_train.py`, `train.sh` and `detector_recipe.py`; poses as bare tuples; `dataset_generator.py` finds the non-sign classes by a sentinel class name; `uamc_sim/README.md` is 500 lines; no glossary (terms such as overlay ID, snapshot, landmark and mark drift). Stop signs are not placed in the overlay: the organiser's pages give no sign coordinates, only "a pole at each relevant feature", so a placement rule is the user's decision. S6 still needs a second signal head; the pedestrian and obstacle car arrive at T11.

- **2026-12-12, T9 Signalized junction in sim (D9).** Baseline `2b84e66`; commit `3643b30` on `inc3-stage-c` (not merged, not pushed). Evidence `increment-03-evidence/T9/close/`. Sim only.
  - **Built.** `signal_junction` task through mission, tracker, authority and recorder: holds on red, yellow, unknown, stale and blocked exit; goes on a fresh green with a fully observed clear exit; finishes at route end with a measured standstill. `test-sim.sh signal` (7 cases), `score_signal`. The signal head moved 1.27 m forward so it stays in camera view at the hold (0.35 m lost view; 0.70 m put the pole on paint). The shared stop target now subtracts its route margin (stops short of a map-only line); Basic has no course expectation, so its behaviour is unchanged. The mission executor has a TransformListener only for route tasks.
  - **Gate.** `test-ros.sh --incremental` 2076 tests, 0 failures; signal 7/7; `test-sim.sh all` 9/10: basic `prohibited` "source/record time differs by -0.086 s", PASS alone (the known receipt-timing flake).
- **2026-12-12, T10 Roundabout in sim, with review fixes (D9).** Commits `5326a9d` (T10) and `c3e93e3` (review fixes) on `inc3-stage-c` (not merged, not pushed). Evidence `increment-03-evidence/T10/`, `T10/review-fix/`. Sim only.
  - **Built.** `roundabout` task, start `start_ring_318` (node 321, 1.25 m before yield line `sl_ring_318`). `RoundaboutHandler` holds before the yield line while the ring zone is occupied, unknown, stale or not fully seen, and never holds once past it. The truth observer holds zones occupied until a sim time; routes per exit come from the snapshot (exits from entry 318: edge 1439, 1430, 1400 are first, second, third). `test-sim.sh roundabout` (empty, wait, exit1-3), `score_roundabout`. T9's `SignalEvidence` became `RouteEvidence` and `drive_signal` became `drive_route`. `z_rb1_ring` shrank to a 0.7 x 0.9 m patch upstream of entry 318 because the 2.2 m box was never fully in camera view (practice data choice).
  - **Review (Opus) and fixes.** A route-invalid wait is labelled `waiting_route`; scorer check `held_at_line` (front clearance at the hold at most 0.72 m); one tracker-state helper `track_path()` so route tasks honour `sensor_distrust`; overlay comment; the authority's route-end tolerance uses `>=`. Qualification and Basic confirmed unchanged by the review.
  - **Gate.** T10: `test-ros.sh` 2098 tests, 0 failures; roundabout 5/5; signal 6/7 with a stale "hold did not remain at measured standstill" (hold at 1.69 s, a startup route wait mislabelled, fixed by `waiting_route`), PASS alone. After fixes: 2104 tests, 0 failures, 5 skipped; signal 7/7; roundabout `wait` PASS.
  - **Carried, not done.** The roundabout handler latches "entered" on position alone, so a forward route correction of about 0.37 m while held could commit entry into an occupied ring (a car question, C4); `z_rb1_ring` serves entry 318 only; the shared route types live in the signal files (tidy later); tight junction turns and lamp visibility on the car; the organiser's Wi-Fi light feed format.
- **2026-12-12, T11 Reverse and parking in sim, with review fixes (D7, D4).** Commits `a1f8323` (T11) and `d75740d` (review fixes) on `inc3-stage-c` (not merged, not pushed). Evidence `increment-03-evidence/T11/` (`corr-*`), `T11/review-fix/`. Sim only; nothing is physical evidence, and reverse on the car needs check C1 first.
  - **Built.** `parking` task: route to the bay, bay occupancy from the truth observer's `/perception/bays` (stand-in for LiDAR); refuses with a reason on an occupied, unknown, stale or partly seen bay. The maneuver is planned in the bay frame (two arcs of radius 0.60 m, reverse speed 0.06 m/s), then up to two bay-frame correction moves, then a bay-pose finish. Reverse is gated to the parking maneuver (task `reverse_allowed` plus arbiter reverse; the rear-arc stopping assessment runs only for negative speed). Third bay `bay_s3` added to the overlay, parked-car props in the neighbours. `test-sim.sh parking` (`free`, `occupied`, `uncertain`), `score_parking`.
  - **Finish criteria relaxed by the user** to at least 1 cm to every line, heading within 8 degrees, measured standstill (was 2 cm and 5 degrees). Provisional until the organiser gives tolerances; owned once by `FinishRule` in `uamc_task`.
  - **History.** The first worker's `free` case failed 7 runs: the sim's yaw response is about 0.82 gain with about 0.7 s lag, and later tuning hit a parked car. The second worker restored the run-4 settings, added corrections and a 1.5 cm / 1 degree aim margin; `free` passed on its second of three allowed runs (1.63 cm, 2.5 degrees).
  - **Review (Opus) and fixes.** The parking tracker's 0.25 m lookahead exceeded the plan's end, so it steered at the last point; the tracker reference is now padded past the plan's end along the final heading. A proposed re-check of the bay at the reversing handover was dropped: the forward camera cannot see the bay from the reversing point, so it always refused. README: reverse speed 0.06, forward entry not built.
  - **Gate.** First run: `test-ros.sh` 2169 tests, 0 failures (the contract test flaked in the parallel pass and passed serial); `parking` occupied and uncertain pass; signal 7/7; roundabout 5/5; `test-sim.sh all` 10/10. After fixes: 2171 tests, 0 failures; `free` 3/3 (18.7 mm / 2.88 degrees, 20.0 mm / 2.79 degrees, 19.4 mm / 2.85 degrees); occupied and uncertain pass.
  - **Carried, not done.** Forward entry; the bay's free state is remembered once seen, so a rear re-check (LiDAR on the car) is open; no sim run has exercised a correction move; the scorer's geometry partly repeats `scorer_core` (tidy later); authority does not block forward-after-reverse while still moving (the handler covers it); C1 and C2 on the car.
- **2026-12-13, T12 Intermediate task end to end in sim, with review fixes (REQ-ROUTE-05, D9).** Commits `23ddfa5`, `fcd2e76`, `f6843bd`, `f5ee65b`, `7305933`, `268c199`, `9b13204` (T12) and `fd32c1b`, `d2e0125`, `6f37be4`, `d761601` (review fixes) on `inc3-stage-c` (not merged, not pushed). Evidence `increment-03-evidence/T12/` and `T12/review-fix/`. Sim only, with the truth observer standing in for a perfect detector (the user's decision); nothing is physical evidence. **T12 is partly done: open items below.**
  - **Built.** Sim-only `intermediate` task from `start_route` via the junction, ring and bays: route crosswalks, signal, roundabout and parking (`bay_s2`), composed in route order. `test-sim.sh intermediate` has three cases (`nominal`; `crosswalk`, occupied then clears; `red_green`); `score_intermediate` reuses the signal, roundabout and parking evaluators and adds `route_crosswalk`.
  - **One yield rule.** `YieldHandler` serves the roundabout entry (no release window, so it decides afresh each tick, as in T10) and every crosswalk (replaces `RoundaboutHandler`). A crosswalk releases on a fresh, fully seen clear view within 1.5 m before the hold point; the release expires (about 13 s with current values) and a fresh occupied view holds again. Zone observations: Occupied at any coverage above 0, Clear needs full coverage. The overlay names each crosswalk's zone; the zones cover the car's own lane only. `cw_bottom_road` lies beyond the bay and is dropped.
  - **Shared changes.** A new task-state epoch when the handler changes (authority refuses a handler change within an epoch; a crosswalk-to-signal handover faulted the run). The matcher measures a line's heading against the route, not the line (`sl_junction_south` is 0.054 rad off the route and tilted `map` to `odom` at each snap; the car was 0.37 m off the route at the ring entry). The matcher's dead-reckoning gap is 13 m for the intermediate task only (the longest stretch without a landmark is 12.2 m). `score_basic` matches result times in whole nanoseconds (22.952 against 22.951999999999998 failed Basic `prohibited` and `blocked` while their recorded traces were identical). Authority join: the gate keeps the last intent that matched a task state, at the lower of the two speed caps, and a newer hold applies at once, so a one-tick neutral should no longer occur when the intent arrives before its state. No before and after blip count was measured: this is expected to remove the blip, not shown to.
  - **Earlier detector hold-out (superseded).** This run trained on the older 96/24/24-frame dataset. See the [verified full-dataset result](2026-12-13-verified-detector-training.md). Kaggle run `sreerambiju/uamc-yolox-nano-81789ede01`: 80 epochs, validation AP 0.576, AP50 0.827. It waited about 6 h in the GPU queue (the account allows 2 concurrent batch GPU sessions) and then ran. Table `increment-03-evidence/T12/holdout-table.md`. Light state correct on 96 % of found housings (target 95 % met; 90 % counting misses). Signs at 0.5 to 1.5 m are all below the 90 % target: roundabout 80, no_entry 71, priority 70, highway_entrance 68, crosswalk 55, stop 34, parking 21, highway_exit 20, one_way 20 (%). Model in `~/.local/share/uamc/models/uamc_yolox_nano/`; the evaluation needs `UAMC_NCNN_PREFIX=~/.local/opt/ncnn` on the incremental build.
  - **Gate.** T12: `test-ros.sh` 2219 tests, 0 failures; `intermediate` 3/3 (`crosswalk` failed once on the authority blip before the release window); basic 6/6; signal 7/7; roundabout 5/5; replay passed on a short Intermediate recording. After review fixes: 2228 tests, 0 failures; `intermediate` 3/3; roundabout 5/5; `test-sim.sh all` 10/10.
  - **Open.** (1) REQ-ROUTE-05 wants stop-sign and static-obstruction events in the same run: the route has no stop sign (the overlay places none; the user must give a placement rule) and a static obstruction needs the Basic bypass on route tasks. (2) A model now meets the simulated sign targets; the detector-driven run and `--detector` remain unverified for this task (see the [verified result](2026-12-13-verified-detector-training.md)). (3) At red the car stops 4 to 7 cm onto `cw_junction_south`; not an infraction under current rules; the minimal fix is the signal holding short of a crosswalk just before its line. (4) The replay script's 75 s limit is too short for full Intermediate recordings. (5) Crosswalk zones cover the own lane only. (6) No sim run exercised a parking correction move.

- **2026-12-13, T7 archived Basic replay.** At worktree checkpoint `6ae8d78`, replayed the pre-`0c2bc61` T4 Basic nominal recording `20261211T030449Z-914131f4` with `test-replay.sh --record` using the existing incremental install. Isolated replay passed on domain 97 alongside the disarmed live domain 108. The check recorded 713 valid recomputed lane messages, 1,697 replayed decision records and the successful Basic outcome. Evidence is in `increment-03-evidence/T7-pre-t7-replay/replay/check.json`; the source bag is in `increment-03-evidence/T4/sim-quick-final/basic/nominal/20261211T030449Z-914131f4/`. This closes T7's archived replay criterion (S12). Physical paint and camera evidence remain under C3. The build was reused from the worktree's existing incremental install, whose exact source revision was not independently verified for this replay.
- **2026-12-13, T12 stop sign and static obstruction (supersedes Open item 1 above).** At `54bf2dc` on `inc3-stage-c`: the route has stop lines (`kind: stop` with a `zone`, mirrored for keep-left, D10) and a static obstruction on the bottom road handled by `RouteBypassHandler`; the bus lane is never planned, bypassed into or driven on; a sign or bay snap corrects the route position only (`2e775f0`). One `intermediate --cases nominal` run passed (sim only). The close gate was reduced by the user's decision; see the [stage C close note](../development/handoffs/2026-12-13-increment-03-stage-c-close.md).
- **2026-12-13, user answers to the post-T12 questions (Q-1, Q-2, Q-10).** Recorded at `4f9aa0d` on `inc3-stage-c`; see the [post-T12 plan update](../development/plans/2026-12-13-post-t12-task-architecture.md#update-2026-12-13-reconciliation-and-refined-groups-draft-for-discussion). (1) **Event dates:** the user confirmed 16–18 December 2026. (2) **Signal permission loss (Q-2):** once the car passes its stop point short of the crosswalk with green and a clear exit, it commits to entry and does not stop on the crossing. The trade-off is that a light changing in that stretch is crossed on amber or red. Not built yet (plan group G1). (3) **Crosswalk rule (Q-1):** the user chose "whatever the problem statement suggests". The Brief scores "Correct pedestrian-crossing stop" (20 points) and penalises "Failure to stop for pedestrian" (10) (p. 6, read from `UAMC_Problem_Statement_compressed.pdf`, SHA-256 `1ff32a4d…fe11a5`). The organiser's docs site says "One pedestrian waits at a designated crosswalk during the run", and another may cross elsewhere ([other elements](https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html)). Reading: the scored behaviour is a stop at the crossing, so every task stops at a crosswalk and goes on a fresh clear view stamped after the stop. This is Basic's rule and the route stop line's `full_stop` rule (`yield_handler.cpp:40-50`). Not built yet. **New open item:** a pedestrian *waiting* at the kerb may lie outside our crosswalk zone polygons, so the zone would read Clear while the pedestrian waits. Whether the car must wait for a pedestrian standing beside the crossing is not stated anywhere; ask the officials at the 16 December practice slot.
- **2026-12-13, user answers to the post-T12 questions (second set).** Recorded at `42aead1` on `increment-3`; see the [post-T12 plan](../development/plans/2026-12-13-post-t12-task-architecture.md#answers-recorded-2026-12-13-second-set). Confirmed: lane tracking on route tasks is required (group GL, D4's lane-where-painted rule, Q-8); route tasks read the local costmap (group GC, Q-9), with authority's scan check kept as the independent gate (a refinement awaiting the user's confirmation); one return tolerance of 0.06 m with the scorer judging "wheels fully out" as the Brief does (Q-6); crosswalk zones widened to cover a waiting pedestrian, with the officials asked on 16 December; a tag for the car's commit; Arm and Start from a command-line tool on the Pi. Q-3, Q-4 and Q-7 stay open pending plain explanations. New fact: no code reads the detector's pedestrian output (`/perception/objects`), so route crosswalk occupancy has no producer on the car.
- **2026-12-13, B7 the costmap on route tasks (GC, S-16, S-29, S-37).** Commits `5b26a71` (T1, with the follow-up test fix `9cb4e7f`), `a013429`, `8159590`, `37af0cf`, `e48ef23` and `1fc3556` on `b7-steering-seam-costmap`.
  - The route bypass reads its clearance from `/local_costmap`.
  - RPP lane trackers of route tasks check collisions against a mirror of it.
  - Authority keeps its own scan check.
  - The shared costmap window is 6 m (profile `physical-2026-12-13-11`; not re-checked on the car).
  - Sim route tasks record the costmap.
  - Tasks with a route bypass hold with a reason for an obstacle outside a bypass stretch (S-16).
  - The S-29 guard is built but off until B10.
  - A new sim case, `intermediate bypass_blocked`.

  Sim only; see the [B7b plan](../development/plans/2026-12-13-b7b-costmap.md).

- **2026-12-14, B9c authority bay finish.** `fd252d0` adds authority's own
  footprint rule; `7a8dad9` requires a current, post-epoch localisation pose
  inside the session's named bay before a bay finish. D-8 is closed in sim;
  the pose source remains the localisation shared with the mission, and an
  independent bay observation remains open for the car. This is not physical
  evidence.


- **2026-12-14, B9b speed zones (sim only).** Commits `3e802de`, `19048a7`, `1b5826f`,
  `a8cb20d`, `ade121c`. D-1 extends the runner with standing constraints that cap without
  narrating across a task's sequence. The bottom-road 0.12 m/s practice zone is provisional;
  the arena's zone and limit must replace it. The scorer uses a provisional 0.03 m/s tolerance;
  the officials' tolerance remains open. By user decision authority enforces only the global `max_speed`, not individual zones.
  No physical readiness is implied.

- **2026-12-14, B9 merged simulation closeout.** B9a `e495a08`, B9c `460a6e0` and B9b `8609f05` passed their targeted after-merge simulations, including authority bay finishes and the speed cap across a hold and bypass. See the [B9 closeout](../development/plans/2026-12-13-post-t12-task-architecture.md#b9-g7-rules-crosswalk-stop-first-speed-zones-authority-bay-finish-done-2026-12-14) for evidence and open limits. No physical readiness is implied.

- **2026-12-14, B10 run limits and readiness (sim only).** At `0e5ac49`,
  user approved B10-C/P/F/D/H/S: raw route camera frames (0.50 s acquisition
  and advancing receipt), launch-selected qualified providers, unknown-rule
  refusal with informational visibility, optional steady deadline from accepted
  registration (0 off, max 3600), and selected route-rule wait give-up (75 ROS
  seconds, 0 off, max 3600). Both expiries fault rather than finish; restore
  inputs, reset and re-arm. Truth is permitted only for simulation; no detector
  accuracy, physical latency or car readiness is established.
  - Activation/revert: route launch records the effective settings. Disable the
    deadline with `run_deadline_s:=0`, give-up with `route_hold_give_up_s:=0`;
    reverting a runtime ticket after launch wiring also requires removing its
    wiring and probe assertions. With the deadline disabled, a declared timed
    event needs a separate approved timekeeper and Stop, not a claim of enforcement.
  - S-33: no start-lamp behavior until the officials' 16 December answer; if
    required, plan a separate data-gated binding and provider. S-29 supersedes
    B7b's “off until B10”: the car-class bypass guard remains off; B11 must
    qualify a real writer, provenance and route integration before enabling it,
    and B12 must not ship routed bypass on the car without that evidence.
  - The increment-03 physical fitness, fog rule and official time/intervention
    semantics remain unresolved. B11 detector-in-loop with truth off and B12
    physical commissioning remain required. See the [B10 plan](../development/plans/2026-12-14-b10-run-limits-and-readiness.md).


- **2026-12-14, B11a route landmark ownership and bootstrap (sim-only evidence).**
  At `05046d7` and `67db577` on `b11a-route-landmarks`, approved A1–A3 are built:
  one opt-in `observation_node` owns camera route landmarks, ACQUIRING progress
  is a post-Arm search prior rather than a range measurement, and bays require
  fitted paint rather than a relabelled `parking` sign. Camera sign/bay snaps
  use acquisition-time geometry and history; ambiguous, stale or replayed
  measurements cannot bootstrap the matcher. Signs and bays correct longitudinal
  progress only. Truth and Basic-white remain separate alternatives; no launch,
  occupancy, readiness or finish policy changes here.
  - The floor is `z = -rear_axle_height` in `base_link` (rear axle centre), not
    body `z = 0`. B11b T4 must pass `effective.profile['rear_axle_height']` and
    B12 must pass `perception['rear_axle_height']` (0.042 m); B11a tests sim's
    0.052 m and the distinct 0.042 m height with synthetic paint.
  - The static start projection puts `sign_crosswalk_junction_south` fully in
    frame (about 30 × 28 px); the tightest projected continuity margin is 0.30 m
    (12.70 m between latest sightings against a 13 m limit). This is not live
    evidence: B11b must qualify ownership and continuity with detector input
    and truth off. B12 still needs C3 real props/paint and camera calibration
    and C5 camera/detector latency and CPU measurements. No physical readiness
    is implied. See the [B11a plan](../development/plans/2026-12-14-b11a-route-landmarks.md)
    for the targeted checks and incremental ROS gate.

- **2026-12-14, B11b route occupancy and truth-off Intermediate (sim only).**
  `6aa7f85`, `0fab5e1`, `0dc8554`, `9d54a34` implement observation ownership,
  the measured rear bay re-check, independent scoring route truth and opt-in
  assembly. Amendment 1 qualifies the verified offline sign/signal NCNN artifact
  for the rehearsal, not people or cars. A whole LiDAR-proven rectangle may be
  Clear without a camera object model; partial/occluded no-contact evidence is
  Unknown, and contacts and overlapping camera objects still veto. S-29 remains
  off; physical routed bypass needs separate qualified evidence. The B11a
  rear-axle height is now passed from the simulation profile (0.052 m).
  - Focused checks passed. The single package-above gate encountered a truncated
    installed lane executable left by the interrupted build; the failed lane
    shard passed after reinstall. All 22 archived B1 scores matched B10/before
    byte-for-byte. These are bag-free/offline checks, not a driven route result.
  - After merge: run the unscored LiDAR kerb doll hold/Stop and scored nominal
    truth-off Intermediate. Record actual landmark continuity, sensor ages and
    coverage/parking margins before claiming live qualification. B12 still needs
    C3/C5 physical props, lens/mount and LiDAR coverage and Pi latency; B15 needs
    real car-class and motion/gap evidence. No speed, scorer or car tag changed.
    See the [B11b plan](../development/plans/2026-12-14-b11b-route-occupancy.md).
