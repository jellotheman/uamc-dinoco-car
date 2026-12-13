# Competition run walkthrough: what "launch it and do nothing" means

Written 2026-12-13, read-only, on `inc3-stage-c` at `b007b1f`. Nothing was
built or run. It answers one question: what happens on competition day, step
by step, and how our software fits each step.

Every claim carries one of these source labels:

- **[Brief]**: the organiser's problem statement,
  `UAMC_Problem_Statement_compressed.pdf` (8 pages). The copy I read is in the
  Windows Downloads folder. Its SHA-256 `1ff32a4d…fe11a5` matches the one
  [design/README.md](../../design/README.md#references-for-design-decisions)
  cites. Page numbers follow the PDF.
- **[Organiser chat]**: the messages the user forwarded on 2026-12-10, recorded in the
  [decisions page](../../wiki/2026-12-10-increment-03-decisions.md#organiser-information-received-on-2026-12-10).
- **[Our docs]**: our design documents, READMEs, plans and handoffs.
- **[BFMC]**: Bosch Future Mobility Challenge material. UAMC is "inspired by"
  BFMC ([Brief] p. 1), but BFMC rules do not govern UAMC. The only BFMC
  practice we have is
  [one team's stack](../../wiki/2026-12-13-bfmc-reference-comparison.md).
  The ECC-BFMC Documentation repository has no rules, heats or scoring (same page, §4).
- **Unconfirmed**: nobody has told us. I state no rule that the sources do not give.

A web search on 2026-12-13 found only third-party listings, such as
[Internshala](https://internshala.com/competitions/urban-autonomous-mobility-challenge-2026/).
They add nothing to the Brief, so the Brief is the only rule source.

## 1. The competition, as the Brief defines it

**It is UAMC at Techfest, IIT Bombay, not BFMC itself.** It uses a 1:10
smart-city arena: lanes, intersections, traffic lights, crossings and parking
bays ([Brief] p. 1). Every run is on one combined arena, and the task grows
from round to round (p. 2).

| Round | When ([Brief] pp. 4–5) | What the car must do in one run | Who advances |
| --- | --- | --- | --- |
| 1 Qualification (online) | Video and TDD due 10 Nov | Video (3–5 min) of lane keeping and a controlled stop at an obstacle on our own track, with no visible remote control. Also a 1–2 page technical design document (TDD). The team leader submits both. | Top 25 go on site |
| Day 1 | 16 Dec (listed as Round 2, 16–17 Dec) | Check-in, **technical inspection** and a **fixed practice slot on the real arena**. No scored run. | n/a |
| Basic Navigation Heat | Day 2 | Lane keeping, **one** stop-sign intersection, **one** pedestrian crossing, **one** static obstacle | Top 60 % |
| Intermediate Navigation Heat | Day 2 | Basic plus a traffic-light intersection, a roundabout and autonomous parking | Top 8–10 |
| Semifinal | Day 3 (18 Dec) | The full urban circuit with every earlier element. Runs are "back-to-back and ranked by score". | Top 4–6 |
| Grand Finale | Day 3 | Full circuit plus a moving obstacle or overtaking segment, and a **randomised surprise rule** (e.g. a mid-run detour) announced **only at the start of the day** | Winner the same evening |

**Date warning (Unconfirmed).** The Brief gives no year. If 16–18 December is
this year, the event is **3–5 days after this note**. The Brief also says the
final arena layout comes out on 24 Nov (or 31 Nov) (p. 5). Our docs record no
official layout. They still list "the course revision and the route
assignment" as practice assumptions
([Inc 3 plan](../plans/2026-12-10-increment-03-intermediate-heat.md#open-organiser-inputs)).
The user should check both today.

**Scoring ([Brief] p. 6).**

Points:

| Item | Points |
| --- | --- |
| Lane keeping, per road segment | 10 |
| Stop sign | 15 |
| Traffic light | 20 |
| Pedestrian crossing | 20 |
| Roundabout | 15 |
| Static obstacle avoidance | 15 |
| Speed zone | 10 |
| Overtake (Finals only) | 25 |
| **Full circuit with no human intervention** | **+30** |

Penalties:

| Violation | Penalty |
| --- | --- |
| Lane departure (wheels fully out) | −5 each time |
| Stop sign run | −5 |
| Red light run | −10 |
| Failure to stop for a pedestrian | −10 |
| Collision with a static object | −10 |
| Collision with a moving object | −15 |
| Illegal overtake | −20 |
| Parking outside the lines | −5, with partial credit |
| **Touching the vehicle** | **−5 per touch; the run may end at the 3rd touch** |

Two further rules:

- **Over the time limit:** the run is scored on progress so far, with no
  completion bonus.
- **Spec violation found after the run:** disqualified from that round.

Tiebreakers, in order: points, fewer interventions, faster time, then a
sudden-death run in the Finals (p. 7). The p. 3 weighting is Autonomy 30,
Reliability 25, Engineering 20, Safety 15 and Scalability 10. It is unclear how
that weighting combines with heat points (Unconfirmed).

Parking earns no positive points in the table. It appears only as a penalty.

**Hard rules ([Brief] pp. 2, 5, 7):**

- No live remote control or teleoperation during a timed run. Breaking this
  disqualifies the team from that round.
- A working, demonstrable emergency stop is mandatory. Without one the car is
  excluded from the run.
- The battery output must be fused or current-limited. No exposed sharp edges
  or unshielded high-torque parts.
- Mentors may not be present at, or help during, a timed run.
- No rule changes once Day 1 inspection begins. Clarifications posted before
  that are binding.

**What the organiser supplies.**

- **Layout:** in advance ([Brief] p. 1).
- **Graph:** the TechFest site publishes the BFMC-derived route graph
  (505 nodes) and the arena drawings
  ([racetrack reference](../../reference/techfest-racetrack.md#digital-route-graph)).
- **Signs and lights:** the site describes 9 sign types and 5 traffic lights,
  one at the start and four at the junction. It also describes pedestrian
  dolls, static and moving obstacle cars, a ramp and a tunnel (same page,
  "Other elements").
- **Localisation:** the site's source history records that the **BFMC
  localisation device was removed** (same page, intro). BFMC teams get
  organiser UWB "GPS" ([BFMC]); we should assume we do not (Unconfirmed).
- **Organiser chat (2026-12-10):**
  - Light timing varies, so the car must detect red to green.
  - A Wi-Fi light feed exists, with no format given.
  - Forward or reverse parking are both fine.
  - "Right hand drive", which we read as keep-left (D10).
  - Bus-lane and fog rules are promised but never arrived.

**Unknowns, with the place we record each.**

- **Time limit per run and who times it:** Unconfirmed.
  [REQ-RUN-08](../../design/system-requirements.md#run-setup-and-outcome) says
  "confirm the timer source with the organizer".
- **Number of attempts per heat; restart and retry procedure:** Unconfirmed.
  [ConOps](../../design/concept-of-operations.md#complete-a-combined-course)
  says "confirm the turnaround procedure".
- **Start procedure:** Unconfirmed. Do we start on the start light? Who presses
  Start, and from where? Is a laptop with a Start button allowed at the
  trackside? The ban is on *live remote control*, and BFMC teams press a GUI
  Start ([BFMC]), but nobody has confirmed this for UAMC.
- **Whether a route is assigned, how it is given, and whether a heat uses only
  part of the arena:** Unconfirmed (see §3).
- **What counts as an "intervention":** the Brief only says "touching vehicle".
  Is pressing Stop or the cutoff a touch? Unconfirmed.
- **Speed-zone locations and limits; bus-lane and fog rules:** Unconfirmed
  (decisions page; [IF-COURSE](../../design/interface-control.md#if-course)).
- **Parking tolerance and stop-line criteria:** Unconfirmed. Ours are
  provisional: 1 cm and 8°
  ([mission README](../../../ros2_ws/src/uamc_mission/README.md#parking-sim-only-t11)).
- **Start pose:** fixed, or the random-start area on the drawing? Unconfirmed
  ([racetrack ref](../../reference/techfest-racetrack.md#arena-and-layouts)).
- **Keep-left:** is the arena re-marked or mirrored? Unconfirmed (D10).
- **Wi-Fi light feed:** format unknown.
- **Venue lighting:** unknown.

## 2. One run, from power-on to score

"Launch and do nothing" means this. One command starts the whole driving
program on the car's Raspberry Pi, and everything the run needs is fixed at
that moment. A person presses **Arm**, then **Start**. From then on the car
drives the whole course on its own: lane following, stop, wait, go, the
bypass, parking and the finish. The team keeps its hands off. The only allowed
inputs are the software **Stop** and the red physical **cutoff**, and either
probably costs points (an intervention) or ends the run.

### Before the run (pits, Day 1 practice slot, between heats)

| Step | Who | Our software or runbook | Status |
| --- | --- | --- | --- |
| Charge the drive battery and power the Pi. Cutoff pressed. | Technician | [Car commissioning](../../guides/car-commissioning.md), safety rules and T7 | The T8 attempt was blocked by a flat drive battery (2026-12-10) |
| Deploy the code: push from WSL, `git pull` on the Pi, ROS in the `uamc-jazzy` container, `./scripts/pi-setup.sh` | Developer | [Pi scripts](../../../ros2_ws/src/uamc_bringup/README.md#pi-scripts) | Exists |
| Firmware check: Serial Monitor shows `READY,UAMC,2,DRIVE`; watchdog goes to neutral 300 ms after the last command | Technician | [Commissioning T7](../../guides/car-commissioning.md#t7--pi-setup-car-on-drive-power-isolated) | Exists |
| Calibrations present: camera and actuators. The launch refuses to start without them. | Developer | [Physical launch refusals](../../../ros2_ws/src/uamc_bringup/README.md#physical-practice-launch) | **Not yet measured** (T9 started; T10 open) |
| Bench safety test (U4): cutoff, steering sign, neutral on expiry | Technician | [Commissioning T8](../../guides/car-commissioning.md#t8--u4-restrained-bench-test-wheels-lifted) | **Open** |
| Inspection items: fuse or current limit, shielding, a demonstrable E-stop | Technician | [REQ-EVENT-02/03](../../design/system-requirements.md#competition-acceptance), REQ-SAFE-09 | Not inspected |
| Choose the task, course and route, and write them into the configuration | Developer | §3 below | Physical launch accepts only `task:=qualification` |
| Health probe: `car_probe --strict` (IMU about 50 Hz, wheel about 100 Hz, scan about 10 Hz, camera, diagnostics) | Developer | [Car probe](../../../ros2_ws/src/uamc_bringup/README.md#car-probe) | Exists |
| Surprise rule, Finale morning: turn it into overlay data (for example a closure) and relaunch | Developer | [Inc 3 plan, later increments](../plans/2026-12-10-increment-03-intermediate-heat.md#what-this-sets-up-for-increments-4-and-5) | Data format exists. No mid-run replanning. |

### At the start line

1. **Place the car** at the official start pose, cutoff pressed. Our route
   tasks assume a declared start (`start_id`, D12). The course matcher sets the
   car's route position from that start **when you press Arm**, so the car must
   sit where the configuration says it starts
   ([IF-STATE](../../design/interface-control.md#if-state)).
2. **Launch:**
   `ros2 launch uamc_bringup practice.launch.py environment:=physical task:=…`.
   - It checks the profile and calibrations.
   - It writes `session.json` (setup, calibration hashes, revision).
   - It starts the recorder, the sensors, perception, mission, motion
     authority, `vehicle_link` and the operator view.
   - It stays **disarmed**
     ([bringup](../../../ros2_ws/src/uamc_bringup/README.md#physical-practice-launch)).
3. **Check the setup and wait for Ready.** The operator view shows the task,
   course, start and route, and names any missing input that blocks Ready
   (REQ-RUN-01/02). *Ready* means every required input is present and fresh.
4. **Release the cutoff.** Nothing moves yet, because nothing is armed.
5. **Arm** (operator view button). Motion authority issues a new *arm
   identity*. Arm alone never moves the car (REQ-RUN-03).
6. **Start** (button). Mission reserves this arm, registers the run with
   authority and becomes active
   ([IF-RUN](../../design/interface-control.md#if-run),
   [mission README](../../../ros2_ws/src/uamc_mission/README.md)).
   Unconfirmed: whether Start must wait for an official's signal or the start
   light.

### During the run: what the car decides alone

Each traffic rule is a small *handler*: stop line, crosswalk, signal,
roundabout yield, bypass, parking and finish. Each one *proposes* a speed cap,
a hold or a path. A fixed *arbiter* picks the most cautious proposal.
**Motion authority**, a separate process, then checks every command again for:

- fresh inputs;
- a valid arm and run;
- a clear stopping corridor;
- whether reverse is allowed.

A handler can only make the car stop sooner, never override authority
([mission README, behaviour layer](../../../ros2_ws/src/uamc_mission/README.md#behaviour-layer-handlers-arbiter-decision-record)).

The run can be in one of these states:

- **Waiting (hold):** at a red light, an occupied crossing, the roundabout
  entry or a stop line. The run stays active, with its route and progress
  kept, and resumes on its own when fresh observations show the way is clear
  (REQ-BASIC-04). **Do nothing.** A hold is correct behaviour and earns
  points. The operator view shows the active handler and the reason.
- **Fault:** a required input is lost or stale (camera, scan, odometry, the
  ESP32 link). Authority withdraws motion and the car stops. The run ends as a
  fault and **does not restart itself** (REQ-SAFE-04, REQ-RUN-06). Recovery
  needs a Reset, a new Arm and a new Start. That means a new run, and the
  official rules for restarts are Unconfirmed.
- **Timeout:** **not implemented.** No deadline field exists
  ([T3a review](../../design/interface-control.md#increment-3-interface-set-t3a)).
  The car would keep going after an official time limit, so the officials or
  the team would have to stop it.
- **Unsafe:** press **Stop**, which goes directly to authority, or press the
  **physical cutoff** if software or Wi-Fi is suspect. If the Pi to ESP32
  serial link fails, the ESP32 watchdog goes to neutral by itself.

**What the operator watches** in the
[operator view](../../../ros2_ws/src/uamc_operator/README.md):

- readiness and permission;
- the task panel: handler, phase and the reason for any hold;
- the decision panel;
- route progress and localisation status;
- signals and landmark passes.

The course panels are **sim-only** today: physical sessions refuse `course:=`.
On the car the matcher pose is the only car pose. How the Pi's Qt view
reaches a laptop at the trackside (display, Wi-Fi) is **not documented**.

**Forbidden during the run:**

- any steering or throttle input from a person;
- touching the car (−5 per touch);
- editing parameters on the live run.

### After the run

1. **Finish.** The car stops at the declared finish, such as the bay pose with
   measured standstill. Mission publishes **one** terminal result: completed,
   cancelled or fault (REQ-RUN-09). The car is now disarmed. Press the cutoff
   before picking it up.
2. **Recording.** The session directory holds `session.json`, the calibrations
   and the bag. The bag includes the task state, decision record, camera, scan
   and odometry. Replay works on physical sessions
   ([bringup](../../../ros2_ws/src/uamc_bringup/README.md#isolated-replay)).
3. **Scoring.** Officials score by eye, using the [Brief] table.
   - Our scorers (`score_practice`, `score_basic`, `score_intermediate`, …)
     need simulator ground truth (`/sim/truth`).
   - They **refuse physical sessions** ("Physical session is not scored").
   - Our own score of a car run is therefore the recording plus tape-measure
     notes.
4. **Next run:** relaunch or return to a disarmed start, then a new Arm and
   Start (REQ-RUN-06). For the Semifinal's back-to-back runs, rehearse a quick
   turnaround (ConOps, combined course).

## 3. How the route reaches the car

**In our design ([Our docs]),** everything is fixed at launch:

| Fixed at launch | Where it is set |
| --- | --- |
| Course: GraphML plus the team overlay of stop lines, crosswalks, signals, bays and zones | `uamc_course`; overlay `practice_intermediate_section_overlay.yaml` (**team practice data, not organiser data**) |
| Task: which handlers run, the finish rule and whether reverse is allowed | Compiled-in registry `uamc_task` |
| Start | Task's `start_id`, e.g. `start_route` |
| Route as start, `via` nodes and destination node | Scene manifest, e.g. `uamc_sim/config/course_intermediate.json` route `via: ["318","333"], to: "227"`, through `route_parameters` ([course README, one route setup](../../../ros2_ws/src/uamc_course/README.md#one-route-setup)) |
| Closures and the bus lane | Overlay. The planner routes around them **at setup**. |

**Decided on the run:**

- whether to hold or go at each rule;
- which bay is free (occupied means refuse);
- the bypass of a static obstruction;
- small parking corrections.

The route itself is **not replanned mid-run**. IF-COURSE allows switching to a
permitted alternative, but nothing builds it yet. Replanning for the surprise
rule is planned later work.

**From the real competition:** the Brief says layouts are released in advance
and that the Finale has a "mid-run detour". It says **nothing** about an
assigned route, node IDs, or whether each heat uses part of the arena or all
of it. One BFMC team typed per-run node-ID lists into YAML and pressed a GUI
Start, with organiser UWB localisation ([BFMC]). Our assumption is a named
route given as start, via and destination nodes on the TechFest graph, typed in
before launch
([ConOps purpose](../../design/concept-of-operations.md#purpose-and-scope),
[external dependencies](../../design/README.md#external-dependencies)).

**Unconfirmed:** how officials announce the route, and whether we can edit the
configuration between announcement and start.

## 4. Gaps for a real competition run, highest risk first

1. **The car has never driven itself.**
   - U4 bench test is open.
   - A6-phys Phase B T8–T12 are open: camera and actuator calibration, then
     Qualification on tape.
   - Nothing on the ground until U4 passes
     ([pre-Inc-3 plan](../plans/2026-12-06-pre-increment-03-physical-navigation.md)).
   - Without this there is no physical run at all.
2. **Physical launch runs Qualification only.**
   - `task:=basic_heat` and every route task are refused on the car.
   - `course:=` is sim-only.
   - The physical adapter has no reverse, so parking is impossible.
   - Basic, Intermediate, Semifinal and Finale are **sim-only**.
3. **Perception on real props is unproven.**
   - C3: real signs, lights, dolls and paint.
   - C5: Pi CPU with the detector running.
   - The real-detector closed-loop run is open even in sim.
   - All Intermediate results use sim ground truth
     ([stage C close](../handoffs/2026-12-13-increment-03-stage-c-close.md)).
4. **Localisation along a route is unproven on the car (C4).** It has
   dead-reckoned odometry only, no organiser localisation, and the lateral
   measurement is missing.
5. **Reverse and parking checks C1 and C2 are not started.**
6. **No real course data.**
   - No official layout or route.
   - Overlay positions are team estimates.
   - Bus-lane and fog rules, speed zones and the start pose are unknown.
   - Keep-left is still our interpretation.
7. **No start-day runbook.** No document covers launch, Arm and Start at an
   event table, how the operator view reaches a laptop, the turnaround between
   runs, or Finale-morning rule entry. This page is the closest thing.
8. **No time-limit handling.** No deadline in the task state.
9. **No timed trackside rehearsal on record.** Sim runs take about 250 s per
   Intermediate case. No physical end-to-end rehearsal exists.
10. **Skipped stage C checks.** Review, clean rebuild, per-mode sims and replay
    were skipped by the user's choice (stage C close §2). These are sim risks,
    lower than the car risks above.

## 5. One-page rehearsal checklist

"Docs" means the item is in our documents, at the linked or named place.
"Suggestion" is my proposal.

**Night before**

- [ ] Drive battery charged; the Pi has a supply that does not undervolt. *(Docs: pre-Inc-3 G3)*
- [ ] Code pushed, pulled on the Pi, `pi-setup.sh --check-only` clean. *(Docs: bringup Pi scripts)*
- [ ] Course data entered: start, `via`, `to`, and the official overlay if one was received. *(Suggestion)*
- [ ] Questions sent to officials: time limit, attempts, start signal, laptop and Start button allowed, whether Stop or the cutoff counts as an intervention, route announcement, bus lane, fog and speed zones. *(Docs: REQ-RUN-08, open inputs table; the list is my suggestion)*

**Before each run**

- [ ] Cutoff pressed; car placed at the declared start, heading checked. *(Docs: commissioning, D12)*
- [ ] Firmware `READY,UAMC,2,DRIVE` seen at least once this session. *(Docs: commissioning T7)*
- [ ] Launch with the intended `task:=` and `tracker:=`; no refusal message. *(Docs: bringup physical launch)*
- [ ] `car_probe --strict` passes (IMU, wheel, scan, camera, motion feedback, diagnostics). *(Docs: car probe)*
- [ ] Lane check: slide the car 5 cm and the lane offset changes by about 5 cm. *(Docs: commissioning T11 step 1)*
- [ ] Operator view shows Ready and the right task, course and route. *(Docs: REQ-RUN-01)*
- [ ] One person owns Stop and one owns the cutoff; nobody else near the car. *(Suggestion)*

**Start**

- [ ] Release the cutoff, Arm, check acceptance, Start on the official signal. *(Docs: ConOps; the signal is my suggestion)*
- [ ] Note the wall-clock start time. *(Suggestion: no timeout in software)*

**During**

- [ ] Hands off. A hold with a reason is correct; do not "help". *(Docs: REQ-BASIC-04; [Brief] −5 per touch)*
- [ ] Stop or cutoff only for danger or the official time limit. *(Docs: REQ-RUN-05, REQ-SAFE-09)*

**After**

- [ ] Read the result and reason; confirm standstill; press the cutoff before lifting the car. *(Docs: ConOps step 4)*
- [ ] Note the session directory, tape measurements and the officials' score. *(Docs: evidence to retain; physical runs are not machine-scored)*
- [ ] Reset to a disarmed start for the next run; time the turnaround. *(Docs: REQ-RUN-06; timing is my suggestion)*

**Rehearsal itself** *(suggestion)*: run the whole list once, end to end, on
the taped practice course. Record how many minutes it takes from power-on to
Start.
