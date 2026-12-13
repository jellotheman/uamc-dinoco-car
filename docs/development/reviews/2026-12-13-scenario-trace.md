# Scenario trace: where each hard situation breaks, in simulation and on the car

Read-only review written on 2026-12-13 against `increment-3` at `a129fac`. Nothing was built,
run or edited, apart from this file. Code paths are relative to `ros2_ws/src/` unless they start
with `docs/`. Line numbers are at `a129fac`. The worktree has uncommitted edits in
`uamc_bringup/` (owned by another session). Where a fact depends on one of those files, it was
read with `git show HEAD:`. Every review document was treated as a claim and checked against the
code. Anything not checked is labelled **unverified**.

**Why this exists.** The car has no producer for route crosswalk occupancy. Every simulation test
passed because a simulation-only "truth observer" publishes it. This trace looks for every gap of
that kind at once. Each step is traced from the sensor through the perception node, the topic,
the mission rule handler (or the arbiter), motion authority and the actuator, then to the scorer
in simulation.

**Words used.**

- A *producer* publishes a topic. A *consumer* reads it and acts on it.
- A *seam* is a place where behaviour can be swapped without editing the caller. The thing
  plugged into a seam is an *adapter*.
- A *placeholder* is an adapter that exists, so the wiring is complete, but does not yet do the
  real work.
- The *truth observer* is `uamc_sim` `truth_observer`. It publishes perfect observations from the
  simulator's own pose (D11) and can never run on the car.
- *Ready*, *Arm* and *Start* are the authority's three gates (REQ-RUN-02, -03).
- A *hold* stops the car and keeps the run alive. A *fault* ends the run.

**The two environments.**

- **(a) Sim.** Gazebo with the truth observer, as in today's tests: `practice.launch.py
  course:=intermediate`.
- **(b) Car.** The Pi 5 and the ESP32, with the camera, the LiDAR, wheel odometry and the IMU. It
  has no organiser localisation, and the detector is YOLOX-nano on the Pi's CPU.

The "full course" means the Semifinal: one Arm and one Start, with lane keeping, a stop sign, a
crossing, a static obstacle, a signal, a roundabout, parking and speed zones.

## 1. Summary: gaps ranked by risk at the event (16–18 Dec 2026)

The event is three days away. Ranking weighs three things: what costs points or safety at the
event, what blocks a whole heat, and what fails silently.

| Rank | Gap | Where it bites | Register |
| --- | --- | --- | --- |
| 1 | The car's launch runs only Qualification. Basic and every route task are refused at launch. | Car: no heat can be driven | S-1 |
| 2 | Even with the refusal lifted, the car launch starts no course matcher, detector or observation node, and nothing on the car publishes landmarks, zones or bays. | Car: route tasks cannot run | S-2, S-3, S-4, S-5, S-6 |
| 3 | A route run cannot Start on the car. Start needs an accepted landmark snap, and no car landmark producer exists for a route. | Car: blocks Start | S-3 |
| 4 | Route tasks steer only by odometry and the map. The lane camera does not steer, and nothing corrects the sideways offset between line crossings. | Car: lane departure, −5 each time | S-8 |
| 5 | After the cutoff, software keeps authorising motion. No check of commanded against measured speed was found, so releasing the cutoff may restart motion. | Car: safety (unverified) | S-25 |
| 6 | There is no Arm, Start or Stop command-line tool, and no Qt display is reachable at the trackside. | Car: the run cannot be started cleanly | S-26 |
| 7 | A frozen camera does not stop a route task. Authority's required inputs for route tasks do not include the camera. | Car: drives blind between features | S-24 |
| 8 | Holds have no end: an occupied bay, an unclear junction, or an obstacle outside a bypass stretch. There is no run time limit. | Both: the run never ends by itself | S-15, S-16, S-27 |
| 9 | Crosswalk zones cover the car's own lane only, and route crosswalks do not stop first (Q-1 is not built). | Both: −10 for failing to stop for a pedestrian | S-10, S-11 |
| 10 | Signal permission lost between the stop point and the line holds the car on the crosswalk. | Both | S-14 (G1) |
| 11 | Losing the route position faults the run: dead reckoning beyond 10 m (13 m on Intermediate), or 3 rejected snaps. | Car: a long course faults | S-23 |
| 12 | Mission keeps only the latest zone or signal message. A second producer, such as Wi-Fi or LiDAR, would mask the first. | Both, latent | S-9 |
| 13 | Speed zones have no consumer and no scorer verdict. | Both | S-18 |
| 14 | A repeated signal or roundabout is silently dropped. The ring zone is bound per roundabout, not per entry. | Both, full course | S-19, S-20 |
| 15 | The sim cannot model a pedestrian who steps on late, a pedestrian with a body, lane departure scoring, or a full-arena course. | Sim: false confidence | S-12, S-13, S-32, S-36 |

One strategic fact stands out. Basic's lane-based path, with white marks (D6) and LiDAR zones,
is closer to the car than any route task. The car still refuses it
(`uamc_bringup/uamc_bringup/physical_practice.py:108-113`). See S-35.

## 2. The shared chain

Most scenarios reuse one chain. This table is the evidence the scenario tables refer to.

| Link | Sim producer → consumer | Car producer → consumer |
| --- | --- | --- |
| Route position `/localization/route_progress` | `course_matcher` starts in course sessions (`uamc_bringup/launch/practice.launch.py:599-611`). Mission reads it (`uamc_mission/src/practice_mission.cpp:234-238`); so does authority (`uamc_authority/src/motion_authority.cpp:108-136`). | **Missing.** The car's node list has no matcher (`physical_practice.py:72-76`, `:384-457`). |
| Landmarks `/perception/landmarks` | The truth observer publishes them (`uamc_sim/src/truth_observer_node.cpp:126`), re-shown at Arm (`:132-150`). The matcher reads them (`uamc_localization/src/course_matcher_node.cpp:95-96`). | **Missing for routes.** The lane node publishes only when `publish_landmarks` is set (`uamc_perception/src/lane_perception.cpp:78-81`), which is only for white Basic scenes (`uamc_bringup/uamc_bringup/effective_session.py:411`). The observation node publishes no `LandmarkEvent` (`uamc_perception/src/observation_node.cpp:84-86`). |
| Signals `/perception/signals` | The truth observer (`truth_observer_node.cpp:114`), or the observation node with `observation:=true` (`practice.launch.py:619-627`). Mission reads them (`practice_mission.cpp:246-252`). | **Not launched.** The car refuses the detector and observation nodes (`practice.launch.py:282-285`). |
| Zones `/perception/zones` (ring, crosswalk, junction exit, stop-line conflict area) | The truth observer (`truth_observer_node.cpp:117`). Mission reads them (`practice_mission.cpp:253-257`) and resolves each with `zone_observation` (`uamc_mission/include/uamc_mission/signal_observations.hpp:20-49`). | **Missing for routes.** The only other producer is Basic's LiDAR region check, anchored on camera marks with two fixed IDs (`uamc_perception/src/stopping_assessment.cpp:82-103`, `:190-213`). |
| Bays `/perception/bays` | The truth observer only (`truth_observer_node.cpp:116`). Mission reads them (`practice_mission.cpp:239-245`). | **Missing.** |
| Pedestrians and cars `/perception/objects` | The observation node publishes them (`observation_node.cpp:86`, `:276-301`). **No consumer** in mission or authority (grep, §6). | Not launched; no consumer. |
| Steering reference | Route tasks use `CourseReference` only (`uamc_task/src/task_definition.cpp:81, 93, 106, 122`) and track the course path (`practice_mission.cpp:970-988`). | The same code, but nothing on the car corrects the sideways offset (S-8). |
| Final gate | Authority. Ready (`blocker`) checks the reference, scan, Basic course features, backend, motion and recorder (`uamc_authority/src/motion_authority_checks.cpp:280-328`). The run gate checks the joined `TaskState` sources and the scan corridor (`:446-552`). | The same, with `/sim/backend` remapped to `/physical/backend` (`physical_practice.py:446-449`). |
| Actuator | `sim_adapter`. | `vehicle_link` to the ESP32. It refuses reverse (`uamc_bringup/src/physical_adapter/actuator_calibration.cpp:506`). |
| Scorer | `score_intermediate` scores crosswalks, stop lines, the signal, the roundabout, the obstruction, parking, the bus lane and no hold on a crosswalk (`uamc_bringup/scripts/score_intermediate:93-131`). | Physical sessions are not scored (walkthrough §2, unverified here). |

## 3. Scenario traces

The `sim` and `car` columns say whether each step exists in that environment, with its source
line.

### Scenario 1 · A pedestrian waits at the kerb, steps on as the car approaches, and is still crossing at release

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| See the pedestrian | Camera → detector → observation node, which votes 2 of 3 and takes range from the LiDAR | — | Optional (`observation:=true`) | **No**: not launched (`practice.launch.py:282-285`) | S-2 |
| Turn the pedestrian into crosswalk occupancy | — | — | Truth observer zone flag only (`uamc_sim/src/truth_observer.cpp:377-379`) | **No adapter** from objects to zone | S-4 |
| Waiting at the kerb counts as occupied | The zone polygon | `zone_observation` | **No**: the zone covers the own lane only (`uamc_course/test/data/practice_intermediate_section_overlay.yaml:147`) | **No** | S-10 |
| Steps on as the car approaches | Truth observer schedule | `YieldHandler` | **Cannot be simulated**: zones are occupied always or *until* a time, never *from* a time (`truth_observer.cpp:377-379`) | — | S-13 |
| Stop at the crosswalk first (Q-1) | — | `YieldHandler` `full_stop` | **No**: the crosswalk handler is built without `full_stop` (`practice_mission.cpp:690-691`; `uamc_mission/include/uamc_mission/yield_handler.hpp:52`) | No | S-11 |
| A clear view releases the car | Fresh, fully seen Clear (`signal_observations.hpp:39`), within 1.5 m (`uamc_mission/include/uamc_mission/crosswalk_route.hpp:34`) | `YieldHandler` (`uamc_mission/src/yield_handler.cpp:22-39`) | Yes | No producer | S-4 |
| Pedestrian in the oncoming half when the car releases | — | — | Reads Clear, so the car goes | The same | S-10 |
| Pedestrian steps on after the front passes the near edge | — | The handler is done at `entered_` (`yield_handler.hpp:61`). Only authority's scan veto remains (`motion_authority_checks.cpp:530-534`). | The veto is never exercised: the sim pedestrian has no body | LiDAR veto, if the doll is in the scan plane (**unverified**) | S-12 |
| Score | `route_crosswalk` from zone truth (`score_intermediate:93-108`) | — | Judges the zone, not a body | — | S-13 |

### Scenario 2 · A static obstacle before a crosswalk, inside a junction, or where bypass is forbidden

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| See the obstacle | `/scan` | `RouteObstruction`, scan only (`uamc_mission/src/route_obstruction.cpp:32-35`) | Yes | Yes (the LiDAR is in the car launch) | — |
| Is passing allowed here? | Overlay `bypass_stretch` zones (`overlay.yaml:199`) | `bypass_stretches` (`uamc_mission/src/route_bypass.cpp:42-72`) | Yes; one stretch on the Intermediate route | Car route tasks are refused | S-1 |
| Obstacle on a stretch but the path crosses a keep-out (crosswalk, ring, junction octagon, bus lane) | `bypass_keep_out` (`route_bypass.cpp:74-116`) | `RouteBypassHandler` waits with the refusal reason (`route_bypass.cpp:196-198`) | Holds with a reason, forever | The same | S-15 |
| Obstacle outside every stretch (junction, before a crosswalk) | — | No mission handler. Authority's veto gives zero output with "Obstacle veto in stopping envelope", with no fault and no hold in mission (`motion_authority_checks.cpp:530-534`) | Mission's `TaskState` says Travel; the car stands still forever | The same | S-16 |
| A crosswalk or stop line inside a stretch | Overlay data | Runner activates steps one after another (`uamc_mission/include/uamc_mission/task_runner.hpp:155-165`). No guard in `compose_route_sequence` (`practice_mission.cpp:369-425`) | A later handler only goes live after the bypass step ends, so the crossing would not be yielded | The same | S-17 |
| Return to the lane | `route_aligned` from the route estimate | `RouteBypassHandler` Verify (`route_bypass.cpp:232-249`) | Yes | It depends on sideways accuracy (S-8) | S-8 |
| Score | `route_obstruction` (`score_intermediate:109-112`) | — | Yes, on one stretch | — | — |

### Scenario 3 · Red turns green while a pedestrian is still on the junction crosswalk ahead of the signal line

On the keep-left course the car meets `cw_junction_south` before `sl_junction_south`
(`overlay.yaml` junction comment above `stop_lines`). The signal's hold point moves short of the
crosswalk (`practice_mission.cpp:377-384`). Because that hold point is at or before the crosswalk,
the signal step joins the crosswalk step and both are live together
(`uamc_mission/src/route_steps.cpp:19-20`).

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Light state | Truth observer, or the camera through the observation node | `signal_observations` (`signal_observations.hpp:53-86`) | Yes | Not launched | S-7 |
| Hold at red, short of the crosswalk | `SignalHandler` (`uamc_mission/src/signal_handler.cpp:73-79`) | Arbiter, then authority | Yes | No route on the car | S-1 |
| Green, but the pedestrian is on the crosswalk | Crosswalk zone | The joined `YieldHandler` holds on Occupied (`yield_handler.cpp:36-37`, `:55`) | Yes, if the pedestrian is in the own-lane polygon | No producer | S-4, S-10 |
| Pedestrian clears, so release | — | The crosswalk releases on a fresh Clear; the signal permits on green plus a clear exit (`signal_handler.cpp:58-60`) | Yes | — | — |
| Light turns amber after the car passes the crosswalk's near edge, before the signal line | — | `entered_` latches only at the signal line (`signal_handler.cpp:61-65`), so the car holds on the crosswalk | **Bug confirmed** (review §7.2) | The same | S-14, G1 |
| Detector latency against the 0.35 s evidence timeout (`practice_mission.cpp:670`; detector 7 Hz, `uamc_perception/config/detector.yaml:23`) | — | `SignalHandler` `current()` (`signal_handler.cpp:53-55`) | Truth: 10 Hz, 0.10 s latency (`uamc_sim/uamc_sim/truth_config.py:15-16`) | **Unmeasured** (C5). A stale light holds forever | S-7 |

### Scenario 4 · A speed zone spans a signal hold and a bypass

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Zone data | Overlay `speed_limit` rule (`overlay.yaml:210`), resolved per edge (`uamc_course/include/uamc_course/snapshot.hpp:110-112`), and `speed_hint_mps` on each reference point (`uamc_course/include/uamc_course/reference.hpp:26`) | **None** (grep, §6) | No consumer | No consumer | S-18 |
| Camera sees a speed sign | Detector | — | The class list has no speed sign (`uamc_perception/config/uamc_classes.txt:10-22`) | The same | S-18 |
| A cap that survives a hold and a maneuver | Needs an always-live handler | Runner has only the one sequenced stack (`task_runner.hpp:155-176`) | No | No | S-18, D-1 |
| Bypass speed inside the zone | `RouteBypassHandler` 0.10 and 0.06 m/s (analysis D-3) | Arbiter minimum | Lower than cruise, so it complies today by accident | — | — |
| Score | — | `score_intermediate` has no speed verdict (`:113-131`) | No | — | S-32 |

### Scenario 5 · A stop-sign intersection: full stop, then cross traffic or an unclear view

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Stop line position | Overlay `kind: stop` lines (`overlay.yaml:57-58`), bound per pass (`uamc_mission/src/crosswalk_route.cpp:23-40`) | `YieldHandler` with `full_stop` (`practice_mission.cpp:693-697`) | Yes | No route on the car | S-1 |
| Stop sign detected | Detector `stop` class | **None**: mission does not read `/perception/signs` (`practice_mission.cpp:234-257`) | Not needed | Not needed | — |
| Camera distance to the line | `CourseFeatures` | `RouteEvidence.stop_line_m` is never filled on routes (`uamc_mission/include/uamc_mission/signal_handler.hpp:44`; no write in `practice_mission.cpp`) | Route position only | The route margin is 0.15 m (`uamc_mission/include/uamc_mission/stop_target.hpp:88`) | S-22 |
| Full stop, then a clear conflict area | Zone `z_*_conflict`, 0.3–0.8 m boxes just past the line (`overlay.yaml:171-180`) | `yield_handler.cpp:42-50` | Yes | No producer | S-5 |
| Cross traffic approaching but not yet in the box | — | — | Reads Clear, so the car goes | The same | S-5 (design) |
| Unclear view (coverage below 1) | — | Unknown, so it holds (`signal_observations.hpp:39`) | Holds forever | The same | S-15 |
| Score | `route_stop_line` (`score_intermediate:87-89`) | — | Yes | — | — |

### Scenario 6 · A roundabout entry with a car in the ring, and a dropped frame or stale zone while waiting

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Ring occupancy | Truth observer zone `z_rb1_ring` | `YieldHandler` with no release window: it goes only on a fresh Clear, decided each tick (`yield_handler.cpp:22-24`) | Yes | **No producer** (LiDAR or detector car class into a zone) | S-5 |
| Which zone each entry uses | One `ring_zone` per roundabout (`uamc_mission/src/roundabout_handler.cpp:21`). The zone "serves entry 318 only" (`overlay.yaml:137`) | — | One entry only | — | S-20 |
| A dropped frame while waiting | The stale view holds before the line | `yield_handler.cpp:17-19` | Yes (truth 2 % dropout, `truth_config.py:17`) | Fail-safe, but the 0.35 s timeout against detector latency is unmeasured | S-7 |
| A forward route snap while held | Matcher snap | `entered_` latches on position alone (`yield_handler.cpp:11-13`) | Not exercised | A real risk with real snaps (decisions log, T10 "Carried") | S-21 |
| Inside the ring | — | The handler is done at entry (`yield_handler.hpp:61`); only authority's scan veto remains | Yes | Yes | — |
| Score | `roundabout` (`score_intermediate:80-85`) | — | Yes | — | — |

### Scenario 7 · The assigned bay is occupied or uncertain

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Bay occupancy | Truth observer only (`truth_observer_node.cpp:116`) | `bay_observations` (`signal_observations.hpp:101-123`) | Yes | **No producer** | S-6 |
| Occupied | — | `ParkingHandler` holds "Bay occupied: not entering" (`uamc_mission/src/parking_handler.cpp:72-76`) | Holds forever | — | S-15 |
| Uncertain | — | Holds "Bay not seen free" at the inspection point (`parking_handler.cpp:78-82`) | Holds forever | — | S-15 |
| Another bay, or end without parking | — | **None**: one bay from the manifest (`practice.launch.py:576-577`) | No | No | S-15 |
| Reverse into the bay | `vehicle_link` | — | Yes | **Refused**: `actuator_calibration.cpp:506`; the task is not `physical` (`task_definition.cpp:102-114`) | S-34 |
| Authority's own check of the bay pose | — | `BayPose` trusts mission (review D-8) | No | No | G7 (Q-7) |
| What the Brief scores | Parking appears only as −5 outside the lines. The +30 needs a full circuit with no intervention (walkthrough §1; Brief **unverified** by me). An endless hold forces an operator Stop. | — | — | — | S-15 |

### Scenario 8 · 0.3 m of odometry drift before a stop line on the car, with a missed landmark snap

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Drift grows | EKF odometry | Matcher. Its sigma grows at 5 % of travel (`uamc_localization/include/uamc_localization/route_localizer.hpp:24`) | `odom_error:=car_like` exists | Real drift | — |
| A missed snap | No camera landmark on the car | — | Truth event dropout defaults to 0 (`truth_config.py:18`) | Likely | S-3 |
| Stop short of the line | `decide_stop_target` takes the route distance minus 0.15 m (`uamc_mission/src/stop_target.cpp:82-88`) | Handlers | Yes | 0.3 m of error is more than the 0.15 m margin, so the car can overrun by about 0.15 m, onto the crosswalk where one follows | S-22 |
| Camera distance to the line | Lane node `CourseFeatures` | Not wired on routes (S-22). D10 says the drawn bars may sit elsewhere (review §6) | No | No | S-22 |
| More than 10 m (13 m on Intermediate) without a snap | Status `DEAD_RECKONING` (`uamc_localization/src/route_localizer.cpp:335`; `practice.launch.py:610`) | Authority no longer counts the reference as usable (`motion_authority.cpp:117`), so it faults (`motion_authority_checks.cpp:288-292`, `:343-349`) | Covered by the 13 m setting | **The run faults** | S-23 |
| 3 rejected snaps, or the first snap rejected | `LOST` (`route_localizer.cpp:275-277`) | The same fault | — | The run faults | S-23, S-31 |
| Sideways error | Only line-like landmarks correct `d`, valid for 1.0 m (`route_localizer.cpp:229-231`; `route_localizer.hpp:39`). No lane input exists (grep, §6) | — | Small in sim | Grows | S-8 |

### Scenario 9 · The route passes the same signal or roundabout twice

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Bind each pass | `signal_route` keeps the earliest (`signal_handler.cpp:41`); `roundabout_route` too (`roundabout_handler.cpp:20`) | One step each (`practice_mission.cpp:382-390`) | The second pass is unhandled | The same | S-19, G5 |
| Crosswalks and stop lines | One binding per pass (`crosswalk_route.cpp:29-33`, `:47-52`) | — | Yes | — | — |
| Matcher landmarks | "every route position where its edge is driven" (`route_localizer.hpp`, `LandmarkIndex` comment) | Snap | Which pass it picks is **unverified** | — | — |
| Scorers | They test membership, so the second pass is not scored (review §7.3 item 1) | — | Silent | — | S-19 |
| Full-arena course | Only a section overlay exists (`uamc_course/test/data/*overlay.yaml`, three files) | — | No full circuit | — | S-36 |

### Scenario 10 · Lost camera, LiDAR or ESP32 link; the operator's Stop; the cutoff; a time limit

| Event | Path | Sim | Car | Gap |
| --- | --- | --- | --- | --- |
| Camera frozen (the process is alive, no frames) | Route tasks name only `CourseReference` as a state source (`task_definition.cpp:82, 123`). Ready does not check the camera (`motion_authority_checks.cpp:280-328`). The recorder checks that a publisher exists, not that it is fresh (`uamc_bringup/src/session_monitor.cpp:44-57`). Handlers hold only at their own features. | The car keeps driving between features | The same | S-24 |
| Camera process dies | No publisher → recorder not ready → authority blocker → fault (`session_monitor.cpp:48`; `motion_authority_checks.cpp:324-326`, `:345-349`) | — | Yes, indirectly (timing **unverified**) | — |
| LiDAR lost | Scan stale → blocker → fault (`motion_authority_checks.cpp:293-295`) | Yes | Yes; `rplidar_node` respawns (`physical_practice.py:417-421`), but the run has ended | — |
| ESP32 link lost | Backend status stale → fault (`motion_authority_checks.cpp:316-320`). A `vehicle_link` exit shuts the launch (`practice.launch.py:205-208`). Firmware goes neutral after 300 ms (commissioning T8 `bench6`). | — | Yes | — |
| Operator Stop | `/authority/stop` → cancelled (`motion_authority.cpp:371-381`) | Qt view | **No CLI; no Qt display at the trackside** | S-26 |
| Physical cutoff | Cuts drive power only. No commanded-against-measured check was found; the only "stall" code is a telemetry stall (`uamc_bringup/src/actuator_sweep/sweep_plan.hpp:28-30`) | — | Releasing it may resume motion (**unverified**) | S-25 |
| Official time limit | No deadline anywhere (grep, §6). IF-COURSE has no field (`docs/design/interface-control.md:558-559`). REQ-RUN-08 (`docs/design/system-requirements.md:34`) | No | No | S-27 |

### Scenario 11 · The Finale's surprise rule (a closed edge), and a moving obstacle or an overtake

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Closure | Overlay `closures` (`overlay.yaml:217`), applied when the route is planned at launch (`reference.hpp:145`) | Planner | Yes, at launch only | No route on the car | S-28 |
| Rule types the code does not know | The snapshot rejects only an empty type (`uamc_course/src/snapshot.cpp:338`) | — | **An unknown rule is silently accepted.** Fog `visibility` has no consumer (`overlay.yaml:203`) | The same | S-38 |
| Mid-run detour | — | None (walkthrough §3) | No | No | S-28 |
| Moving car | Observation node, `velocity_valid = false` always (`observation_node.cpp:295`) | **None** | No moving actor in the sim (§6) | Not launched | S-29 |
| Following | Authority caps speed by braking distance to the scan contact (`motion_authority_checks.cpp:537-540`) | — | A crude follower, by accident | The same | S-29 |
| Slow car on a bypass stretch | `RouteObstruction` sees only the scan (`route_obstruction.cpp:32-35`) | `RouteBypassHandler` may pass it as if static | Untested | Risk of an illegal overtake, −20 | S-29 |

### Scenario 12 · Lane following on painted road on the car, and the handoff into a junction

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Lane observation | `lane_perception` | Qualification's lane tracker | Runs in every sim session (`practice.launch.py:580`) | Runs (`physical_practice.py:443`) | — |
| Lane steers a route task | — | Route tasks list only `CourseReference` (`task_definition.cpp:81, 93, 106, 122`) | No | No | S-8, GL |
| Lane corrects `d` and heading in the matcher (D3) | — | The localizer has no lane input (grep, §6) | No | No | S-8, GL |
| Painted-to-junction handoff | — | None | No | No | GL |
| Lane-departure score (10 per segment, −5 per departure) | — | `score_intermediate` has no lane verdict (`:113-131`) | No | — | S-32 |

### Scenario 13 · The start: place the car, declare the start, Arm and Start, with no Qt display

| Step | Producer | Consumer | Sim | Car | Gap |
| --- | --- | --- | --- | --- | --- |
| Declared start | Manifest `start` (`uamc_sim/config/course_intermediate.json:22`), passed explicitly (`practice.launch.py:609`) | Matcher (`course_matcher_node.cpp:64-79`) | Yes | No matcher, no course | S-2 |
| Spawn equals start | Launch spawn (`practice.launch.py:251-254`) | — | Exact | Placed by hand. A first snap more than the gate away (at least 0.30 m, `route_localizer.hpp:27`) is rejected, and the run is LOST (`route_localizer.cpp:275`) | S-31 |
| Ready | Route feed UNINITIALISED or ACQUIRING counts (`motion_authority_checks.cpp:288-292`) | — | Yes | — | — |
| Arm | The matcher starts its run at the new arm (`course_matcher_node.cpp:125-133`). The truth observer re-shows the visible landmarks (`truth_observer_node.cpp:132-150`) | — | The first snap arrives | **No landmark producer** | S-3 |
| Start | Authority needs `LOCALISED` (`motion_authority.cpp:117`, `:425-426`); status stays ACQUIRING until the first accepted snap (`route_localizer.cpp:334`) | — | Yes | **Refused**: "Course reference is not localised" | S-3 |
| Operator input | Qt view, or `headless:=true` (`docs/guides/car-commissioning.md:326-336`) | — | Yes | No CLI (`uamc_bringup/CMakeLists.txt:155-157`) | S-26 |
| Start light | One light at the start (walkthrough §1) | `signal_route` needs a movement edge pair (`signal_handler.cpp:16-20`) | Not modelled | — | S-33 (**unverified need**) |
| Random start | — | The matcher needs a declared start (`course_matcher_node.cpp:77-79`) | No | No | S-30 |

### Scenario 14 (added) · A Semifinal back-to-back turnaround

After a terminal result, the matcher restarts only at a new arm (`course_matcher_node.cpp:125-133`),
and the car must again sit on the declared start. The Brief's rules on touching and turnaround are
unconfirmed (walkthrough §1). The physical car has no route, so this is not yet exercised on the car.
See S-30 and S-31.

### Scenario 15 (added) · Two producers on one observation topic

Mission keeps one latest message per topic (`practice_mission.cpp:247-257`; `zones_.update`). A
`ZoneObservation` from one source leaves out the zones it did not observe (the message comment at
`uamc_interfaces/msg/ZoneObservation.msg`). So a LiDAR ring producer alternating with a camera
crosswalk producer would make every other tick Unknown, and the car would stutter-hold. The same
happens for signals from the camera and a Wi-Fi feed: an empty camera target `("", "")`
(`observation_node.cpp:262-264`) cancels a Wi-Fi green. This is S-9.

## 4. Gap register

The **Covered by** column names the planned group that covers each gap: G0–G8, GL or GC (post-T12
plan, `docs/development/plans/2026-12-13-post-t12-task-architecture.md:416-426`, `:519-522`), or
the Q-3, Q-4 or Q-7 answers (`:526-534`). "NEW" proposes a group. The proposed new groups are:

- **GV**: route tasks and Basic on the car.
- **GP**: car perception adapters.
- **GR**: run limits and capability readiness.
- **GS**: simulation scenario coverage.
- **GF**: Finale.

The plan records that no G0–G8 group changes what the car can do (`:446-448`).

| ID | What is missing | Covered by | Env |
| --- | --- | --- | --- |
| S-1 | The car's launch accepts only tasks with `physical` set, which is Qualification only (`physical_practice.py:43, 108-117`; `task_definition.cpp:58`). | NEW GV | Car |
| S-2 | The car launch starts no `course_matcher`, `object_detector` or `observation_node` (`physical_practice.py:72-76`; `practice.launch.py:282-285`). | NEW GV | Car |
| S-3 | There is no car landmark producer for routes: lane landmarks are Basic-white only (`effective_session.py:411`); there is no sign or bay `LandmarkEvent` adapter. Start needs the first snap (`motion_authority.cpp:425-426`). | NEW GP | Car |
| S-4 | No crosswalk occupancy on the car: `/perception/objects` is unread, and there is no object-to-zone adapter. | NEW GP | Car |
| S-5 | No ring, junction exit or stop-line conflict-area producer on the car. Conflict boxes miss approaching cross traffic. | NEW GP | Car (producer); both (design) |
| S-6 | No bay occupancy on the car. The rear re-check is carried from T11 (decisions log). | NEW GP | Car |
| S-7 | Signals on the car: the observation node is not launched; detector latency against the 0.35 s timeout is unmeasured. | C5, plus NEW GV | Car |
| S-8 | No lane steering on routes, and no lane correction of `d` in the matcher. | GL; AR8 with C4 | Both |
| S-9 | Mission keeps one message per topic, so several producers mask each other. | NEW GP (one writer or fuser per topic) | Both, latent |
| S-10 | Crosswalk zones cover the own lane only. The answer to widen them is recorded (plan `:501-503`) but not built, and no group owns it. | NEW, fold into G7 (D-5) | Both |
| S-11 | Route crosswalks do not stop first (Q-1). | G7 (D-5) | Both |
| S-12 | Once the near edge is passed, only the scan veto protects the pedestrian, and the sim pedestrian has no body, so that path is never exercised. | NEW GS | Sim |
| S-13 | The truth observer cannot make a zone occupied *from* a time. | NEW GS | Sim |
| S-14 | Signal (and stop-line) permission is lost between the stop point and the line. | G1 | Both |
| S-15 | Holds never end: an occupied or uncertain bay, an unclear junction, a bypass refusal. There is no give-up policy. | NEW GR | Both |
| S-16 | An obstacle outside a bypass stretch causes only authority's veto. Mission reports Travel and the decision record has no reason. | AR4 done-check (plan `:180-182`), no G group. NEW, fold into GC | Both |
| S-17 | A crosswalk or stop line inside a bypass stretch goes unhandled while the bypass step is live, and there is no guard. | NEW, a guard with G5 | Both, data-latent |
| S-18 | Speed zones have no consumer and no camera sign class. | G7 (Q-5) | Both |
| S-19 | A repeated signal or roundabout is silently dropped in mission and in the scorers. | G5 (Q-3 full binding) | Both |
| S-20 | One ring zone per roundabout, not per entry. | NEW, with G5 | Both, full course |
| S-21 | The roundabout entry latches on position alone, so a snap while held can commit entry. | NEW, with GL or C4 | Car |
| S-22 | The 0.15 m route margin is less than the expected drift, and the camera line distance is not wired on routes. | GL partly (plan `:236-238`); D10 answer | Car |
| S-23 | DEAD_RECKONING or LOST faults the run, and a full course has longer landmark gaps. | NEW, policy with GL and C4 | Car |
| S-24 | A frozen camera does not fault route tasks, against IF-OBSERVATIONS ("Loss of a source required for motion invokes the authority fault path", `interface-control.md:128-130`) and REQ-SAFE-04. | NEW GR | Both |
| S-25 | No commanded-against-measured motion check after the cutoff (**unverified absence**). | NEW (safety; car work) | Car |
| S-26 | No Arm, Start or Stop CLI on the Pi. | Planned car item (plan `:506-508`), not in G0–G8 | Car |
| S-27 | No run deadline (REQ-RUN-08). | NEW GR | Both |
| S-28 | Surprise rule: closures apply only at launch; no full-arena overlay; no mid-run detour. | NEW GF | Both |
| S-29 | Moving objects carry no velocity and have no consumer. The bypass may overtake a slow car. | G6 seam (Q-4) for the later adapter; NEW guard now | Both |
| S-30 | Random start: there is no start-search mode (D12, later). | NEW GF | Both |
| S-31 | Hand placement beyond the snap gate makes the run LOST at its first snap. | NEW (runbook and C4) | Car |
| S-32 | Scorer: no lane-departure or speed-zone verdict on route tasks. | NEW, extend G2 | Sim |
| S-33 | The start light is not bound (**need unverified**). | NEW GR | Both |
| S-34 | Car parking: the adapter refuses reverse; the authority bay check is open. | G7 (Q-7, AR6), C2; NEW adapter change | Car |
| S-35 | Basic on the car is refused although white marks exist in sim (`physical_practice.py:108-113`). | NEW GV | Car |
| S-36 | No full Semifinal course in sim; only a section overlay. | NEW GS | Sim |
| S-37 | The route bypass and RPP do not read `/local_costmap`. | GC | Both |
| S-38 | Unknown overlay rule types are accepted silently, and fog has no consumer. | NEW GR | Both |

**Count of NEW gaps:** 29. They are S-1 to S-6, S-9, S-10, S-12, S-13, S-15, S-17, S-20, S-21,
S-23 to S-25, S-27 to S-36 and S-38. S-7, S-16, S-29 and S-34 also have a NEW part.

## 5. Placeholder seams for the Semifinal and Finale

**Rule: a placeholder never passes silently.** A task that needs a capability, when only a
placeholder provides it, refuses at Ready with a reason. Mid-run, it holds.

### 5.1 What the code can already express

| Mechanism | What it gates | When | Code |
| --- | --- | --- | --- |
| `reference_sources` | Steering sources. An unknown one throws when authority is built. | Launch (the node dies) | `motion_authority.cpp:93-141` |
| `state_sources` | Each named source must be in `TaskState.sources`, fresh, and in authority's own history. Otherwise authority waits for the join, then faults. | During the run, not at Ready | `motion_authority_checks.cpp:123-133`, `:135-153`, `:164-198` |
| `course_marks` | Authority requires fresh `CourseFeatures` in `blocker`. **This is the only per-task input that gates Ready.** | Ready | `motion_authority.cpp:52, 79-89`; `motion_authority_checks.cpp:296-300` |
| `physical` | The car launch refuses the task with a reason. | Launch | `physical_practice.py:114-117` |
| Route binding | Mission throws when a crosswalk or stop line has no zone, or the signal or roundabout is ambiguous. | Launch | `crosswalk_route.cpp:11-19`; `practice_mission.cpp:142-147` |
| Observation validity | `meta.valid = false` resolves to Unknown, so the car holds. | Mid-run | `signal_observations.hpp:24, 59, 105` |

**Limits of what exists.**

- `Source` is a closed set: `LaneTracker`, `CourseReference`, `Camera`, `Scan`
  (`uamc_task/include/uamc_task/task_definition.hpp:14-20`).
- The authority history for `Camera` is filled only from `/perception/course_features`, and only
  when `course_marks` is set (`motion_authority.cpp:79-89`).
- Nothing records which node provides a capability, so a truth observer and a placeholder look the
  same to the consumers. D11 relies on the car launch never starting the truth observer.

### 5.2 Proposed mechanism: declared capabilities with Ready refusal

1. **`TaskDefinition.capabilities`.** An enum list such as `SignalState`, `CrosswalkOccupancy`,
   `RingOccupancy`, `JunctionOccupancy`, `BayOccupancy`, `RouteLandmarks`, `SpeedZones`,
   `MovingObjects`, `RunDeadline` and `StartSearch`. Export it in `tasks.json` beside `physical`
   (`task_definition.cpp:166-191`).
2. **Bringup resolves one provider per capability into `session.json`.** Each provider records
   its node, topic, `ObservationMeta.source` and a `placeholder` flag. For the car, the launch
   refuses `truth` and `placeholder` providers for a required capability, extending
   `refuse_selections`.
3. **Authority.** Generalise `needs_course_` into a loop in `blocker()`. For each required
   capability, the last message on its topic must be valid, fresh, and from the declared
   `source_id`; otherwise Ready says, for example, "Crosswalk occupancy: placeholder only". Keep
   `state_sources` for the run-time join, and add a history per capability topic so the join can
   name it (fixes S-24).
4. **One writer per observation topic.** A small fuser per topic merges sources by item ID and
   publishes one message. Unknown or conflicting items stay Unknown, which closes S-9.
5. **Overlay rule types.** Each rule type that the course data uses must be either implemented
   or listed as "ignored with reason". A task whose course uses an unimplemented type refuses at
   launch, which closes S-38.

### 5.3 Per capability

| Capability | Where it plugs in | Placeholder today | How it fails safe |
| --- | --- | --- | --- |
| Speed zones; later camera confirmation | Data: `snapshot.speed_limits()` (`snapshot.hpp:110-112`). A new always-live `SpeedZoneHandler` in a second, standing `HandlerStack` inside `TaskRunner`. The arbiter already takes the minimum cap (analysis D-1). Camera: a `SignObservation` speed-sign class, used only as a cross-check. | The handler caps at cruise and logs "speed zone: overlay only". The camera adapter publishes nothing and is not required. | A task requiring `SpeedZones` on a course that declares none refuses at launch. A stale route cursor keeps the last cap (plan AR5). The cap only lowers speed. |
| Wi-Fi light feed | A `wifi_signal_bridge` publishes `SignalObservation` with `meta.source = SOURCE_WIFI` (`ObservationMeta.msg`) into the `/perception/signals` fuser. | The bridge publishes `meta.valid = false` with "Wi-Fi feed format unknown". | Unknown leaves the aspect Unknown, so the car holds (`signal_observations.hpp:59-79`). The fuser reports green only when no valid source reports red, yellow or unknown for that movement. |
| Pedestrian from the detector | An `object_zone_adapter` (`uamc_perception`) reads `ObjectObservation`, TF `map→base_link` and the overlay crosswalk zones, and writes `ZoneObservation` (`source = CAMERA`). Coverage is the visible fraction of the polygon. | Publishes each crosswalk zone with coverage 0. | Coverage below 1 is Unknown, so the car holds (`signal_observations.hpp:34-46`). Ready refuses a `CrosswalkOccupancy` that only a placeholder provides. Widening the zones to the kerb needs coverage 1 from a camera that cannot see it whole, so the real adapter must define coverage on the observable part. Decide this with S-10. |
| LiDAR ring, junction and bay occupancy | A `scan_zone_adapter` projects overlay polygons through TF and counts scan points, giving `ZoneObservation` and `BayObservation` (`source = LIDAR`). | Publishes coverage 0 or `meta.valid = false`. | Holds as above. Polygons shift with route error, so they need a margin (S-22). |
| Moving obstacle, following and overtake | `ObjectObservation.velocity` (already in the message). A standing `FollowHandler` gives a speed cap. Overtake is the third adapter on the G6 maneuver seam (Q-4). | `FollowHandler` caps speed by object range and refuses when the velocity is invalid. The overtake adapter always refuses with "overtake not built". | In a task requiring `MovingObjects`, `RouteBypassHandler` refuses to pass an object it cannot class as static. Without this, a slow car is bypassed (S-29). Authority's braking cap stays the last gate (`motion_authority_checks.cpp:537-540`). |
| Surprise-rule closures | A `rules.yaml` file passed as a launch argument and merged into the overlay's `closures` before planning (`reference.hpp:145`), recorded in `session.json`, so the morning change needs no rebuild. Mid-run replanning is a later `RouteProvider` adapter. | At launch only; mid-run replanning refuses. | A closure on the planned route with no legal alternative refuses at launch with the edge named. An unknown rule type refuses (S-38). |
| Run deadline | A `TaskDefinition` deadline, or a session parameter, plus a `TaskState` deadline field (`interface-control.md:55-56`, `:558-559`). A standing `DeadlineHandler` returns `FinishWhenStopped` with "time limit". Authority checks the same deadline independently and revokes with a timeout outcome (REQ-RUN-08). | Deadline 0 means none, and is recorded as "no deadline". | A task declaring `RunDeadline` without a value or time source refuses at Ready. A give-up policy for endless holds (S-15) can use the same seam: hold for at most *t* seconds, then end with a reason. |
| Random start | A `course_matcher` parameter `start_mode: declared | search`. | `search` publishes UNINITIALISED with "start search not built". | Start is already refused while not LOCALISED (`motion_authority.cpp:425-426`). Ready currently passes because of `route_bootstrap` (`motion_authority_checks.cpp:288-292`), so `StartSearch` must also be checked at Ready. |
| Route landmarks on the car | A `sign_landmark_adapter` turns confirmed signs into `LandmarkEvent`s with the landmark ID that `RouteBinding` already assigns (`observation_node.cpp:79`). The lane node's `publish_landmarks` turns on for routes. | Publishes nothing, and the matcher reports "waiting for the first landmark" (`route_localizer.cpp:372`). | Start is refused (above). Add a Ready check that a landmark lies within camera range of the declared start. |

## 6. What I could not verify

- **The Brief.** I did not read the PDF. Scoring, penalties and the start light come from the
  walkthrough's reading (`2026-12-13-competition-run-walkthrough.md` §1).
- **Pi timing.** Detector latency and CPU on the Pi (C5), and whether a 0.35 s evidence timeout
  can be met at 7 Hz with voting.
- **Doll in the scan plane.** Whether the LiDAR scan plane sees the pedestrian doll, which the
  Scenario 1 veto path needs.
- **Commanded-against-measured check (S-25).** No such check was found by searching
  `uamc_bringup`, `uamc_authority` and `uamc_mission` for stall and stuck logic. A check under
  another name may exist.
- **Fault timing on camera death.** The exact time from a camera process death, through the
  recorder, to an authority fault.
- **Repeated landmarks.** Which pass the matcher's `LandmarkIndex` picks for a landmark the route
  passes twice.
- **Basic at real junctions.** How Basic's lane-based path behaves at a real junction turn on the
  arena (S-35). Its scenes are straight (review D-3).
- **Grep evidence.** "No consumer" claims rest on searches of runtime code, excluding tests:
  - `/perception/objects`, `/perception/signs`;
  - `speed_hint_mps`, `speed_limits`;
  - `time_limit`, `deadline`;
  - `lane` in `route_localizer.cpp`;
  - moving actors in `uamc_sim`.
- **Organiser rules.** Route assignment, time limit, turnaround, what counts as an intervention,
  and whether a waiting pedestrian must be yielded to are all unknown.
- **Physical scoring.** That physical sessions are refused by the scorers is taken from the
  walkthrough and not re-checked.
- **Documentation index.** This file was the only file I was allowed to write, so it is not yet
  linked from `docs/development/reviews/README.md`.
