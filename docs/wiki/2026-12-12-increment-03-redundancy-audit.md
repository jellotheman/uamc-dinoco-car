# Redundancy audit, Increment 3 stage B (2026-12-12)

> Snapshot taken at `35e5137` (R3) by a read-only worker, before T8f a-d acted on it. Line numbers
> are from that commit and have moved; the findings were applied in T8f (a-d), see the
> [decisions log](2026-12-10-increment-03-decisions.md#implementation-log). Kept as the record of what
> was found and why, not as current code.

- **Repo:** `/home/sreer/projects/uamc-increment-3`, branch `increment-3`, HEAD `35e5137` (R3).
- **Working tree:** another worker has uncommitted edits to `course_observations.cpp`, `practice.launch.py`,
  `replay_smoke.py`, `observation_smoke.py`, `test-replay.sh` and a new `observation_session.py`.
  These are the stage B review fixes M2, S2, S8 and S11.
- **Line numbers** below are from HEAD unless marked. Paths are under `ros2_ws/src/` unless they start
  with `scripts/` or `docs/`.
- **Method:** read the required docs (AGENTS, READMEs, design overview, Increment 3 plan, seams page,
  codebase survey, stage B review) and the code. No build, sim or edit.
- **Vocabulary:** from the codebase-design skill (module, interface, seam, adapter, depth, locality).
  "One owner" means one module whose interface every caller crosses.
- **Already raised by the stage B review:** S7, S9 and N5–N9. They appear below only where they belong
  to a larger pattern, and are cited, not repeated.

Sizes: S = about a session, M = 2–3 sessions, L = more.

---

## Ranked findings

### 1. Two course models run side by side (code + functional). **L. Highest value; blocks Increment 4.**

| Concern | Legacy "scene JSON" (Qualification, Basic) | Course snapshot (Intermediate) |
| --- | --- | --- |
| Course data | `uamc_sim/config/basic_practice.json`, `practice.json`: a linear chain of `segments` plus a `basic` block of x-coordinates and distances | GraphML + overlay → `uamc_course::CourseSnapshot`, exported as JSON by `course_export` |
| World writer | `uamc_sim/uamc_sim/scene.py` (`_box`, `_line`, `_basic_marks`, `WHITE_PAINT`) | `uamc_sim/uamc_sim/course_world.py` (its own `_box`, `_fmt`, `_sub`, `PAINT_COLOUR`, `_stop_line`, `_crosswalk`) |
| Scorer events | `bringup/scripts/score_basic` (1023 lines): Basic events by x-coordinate (`finish_mark - s[1]`, lines 213–214), its own phase-sequence and dwell checks | `scorer_core.py` `@evaluator` registry keyed by overlay IDs (`landmark_passed`, `localization_error`) |
| Position scoring | `scorer_core.course_position` projects onto the nearest segment (survey §9.2 item 10) | `/sim/route_truth`, from the one `ArcLengthPath` |
| Operator drawing | `uamc_operator/src/course_view.cpp:77` draws `segments` | `course_model.cpp` parses `course_view.json` |
| Validation | `effective_session.py:217-330` (Python) **and** `uamc_mission/src/basic_course.cpp:137-180` (C++) check the same invariants (finish band ordering, corridor holds the offset footprint, pair skew) | `CourseSnapshot::build` |
| Parameters | each `basic_*` number is the JSON value, then again as a node default in `basic_course.cpp:137-158`, again in `BasicLimits` (`basic_policy.hpp:36-52`), and the finish band again in `uamc_task/src/task_definition.cpp:71-72` | overlay only |

- **Risk:**
  - Every fix lands twice, in writer, scorer, operator and validator.
  - Defaults that equal the JSON hide a missing parameter.
  - The scorer core promised in the seams page ("don't fork scorer logic") covers only the course
    events. The Basic stop, crosswalk, bypass and finish verdicts still live only in `score_basic`.
- **Increment 4 (Semifinal):** the circuit runs the Basic events *on the course*. Scoring them by
  overlay ID means a third copy of the stop, crosswalk, bypass and finish verdict logic, unless
  `score_basic`'s logic moves into `scorer_core` evaluators first.
- **Recommendation: merge into the `uamc_course` owner.**
  - Write the Qualification and Basic scenes as overlays on a small straight graph (stop line,
    crosswalk, finish, obstacle as overlay items).
  - Generate both worlds with `course_world.py`.
  - Port the `score_basic` and `score_practice` verdicts to `scorer_core` evaluators keyed by overlay ID.
  - Draw both in the operator from `course_model`.
- **Keep the scene-JSON readers until** the archived S6/S7 and pre-T3b recordings no longer need
  re-scoring: `score_basic --archived` and `test-scorer-compat.sh`. After that, move them to
  `docs/archive` / a frozen tool.
- **Order:** do this before T12, or at the latest as the first Increment 4 ticket.

### 2. Stop position and stop rule have several sources and no single decider (the user's example). **M.**

These are the sources today:

- **(a) Camera line, `CourseFeatures`.**
  - Producer: `lane_perception.cpp:70`.
  - Consumers: mission (`basic_course.cpp:185`), authority's finish check
    (`motion_authority.cpp:80`, `motion_authority_finish.cpp:15-28`) and `stopping_assessment.cpp:94`,
    which anchors the crossing region on the mark.
- **(b) Camera line, `LandmarkEvent`.**
  - The same `CourseMarkings` are published again (`landmark_events.cpp:117-145`, opt-in
    `publish_landmarks`).
  - Only the course matcher consumes them.
- **(c) Truth observer `LandmarkEvent`s.**
  - They go on the same topic, `/perception/landmarks`. See finding 4.
- **(d) Overlay position + route cursor.**
  - `landmark.offset_m` along the route, through `ArcLengthPath::s_of_edge_offset`.
  - Mission has the seam (`HandlerInput::route`, `route_cursor.hpp`) but no adapter yet:
    `route_cursor_from_progress` is called only from its test.
- **(e) Sign detection.**
  - `SignObservation` "stop" from the T8 observation node and the truth observer.
  - **Nothing consumes it.**
  - `SignInstance.msg` and D5 forbid using its range as a stop distance.
- **Rule encoding in the overlay.** It is written up to four times, with no check between them:
  - `stop_lines[].kind` ∈ {stop, yield, signal} (`overlay.hpp:28-34`, `overlay.cpp:231`)
  - `signs[].type` (free-form)
  - `signals[].stop_line`
  - `roundabouts[].entries` plus a zone rule `yield_to_circulating`
- **These already disagree.** In `uamc_course/test/data/practice_intermediate_section_overlay.yaml`:
  - `sl_ring_342` on edge 1366 is `kind: yield` (line 33).
  - `sign_stop_342` on the same edge, 5 cm later, is `type: stop` (line 49).
  - Edge 1366 is also `rb1_entry_342` (line 62) under the ring zone's `yield_to_circulating` (line 84).
  - So one entry says yield three ways and stop once.
  - `kind` is read only for drawing a dashed line (`course_world.py:353`, `course_model.cpp:78`), so
    nothing has caught this yet. T9 and T10 will be the first readers.
- **Naming adds confusion.** `StopSignHandler` and handler kind `stop_sign`
  (`basic_handlers.hpp:57-70`, `task_definition.hpp:50`) read only `evidence.stop_line_m`
  (`basic_handlers.cpp:90-120`). No sign is involved.
- **Recommendation (one owner each):**
  - **Rule = overlay, owned by `uamc_course`.**
    - Each stop line gets one rule. `signals[]` may only point at `kind: signal` lines, and every
      `signal` line needs a signal.
    - A stop or yield `sign` must name its `stop_line` and match its kind (or drop `kind`, and
      derive it from the sign or signal that references the line).
    - Make `CourseSnapshot::build` refuse a mismatch.
    - Fix the fixture.
  - **Position = one "stop target" module in mission** that the stop, yield and signal handlers read.
    - Near the line: the camera line distance.
    - Otherwise: route `s` to the overlay line (only when the matcher is LOCALISED), with a wider margin.
    - The matcher keeps using line events as snaps. That is fusion, and it already has one owner:
      the matcher's jump gate.
  - **Sign detection = a confirmation, not a decider.**
    - A seen sign that disagrees with the overlay rule gives a hold or a recorded flag.
    - With no course, it is unused.
  - **Rename** `StopSignHandler` to `StopLineHandler` (or `IntersectionStopHandler`). Recorded
    `TaskState.handler` strings change, but scorers key on `phase_id`; grep finds no Python use of
    `stop_sign`.
- **Increments 4–5:** the Semifinal and the surprise rule (REQ-FINAL-03, "the organiser's announced
  rule") change rules as overlay data. That works only if the rule is in one place.

### 3. Course and route setup is copied into five C++ nodes and three launch sites, and the reference config is never passed. **M.**

- **The copies.** Each of these nodes declares `graph_file`, `overlay_file`, `route_start_id`,
  `route_via` and `route_to`, then calls `CourseSnapshot::build` and `plan_route_reference` itself:
  - `course_matcher_node.cpp:36-50`
  - `truth_observer_node.cpp:58-66`
  - `sim_route_driver.cpp:36-44`
  - `observation_node.cpp:124-142`
  - `lane_perception.cpp:179-207`

  Stage B review S9 covers two of these.
- **Launch builds the dict three times:**
  - `practice.launch.py:515-552` (twice)
  - `localize_sim.launch.py:41-44`
  - `practice_sim.launch.py:184`
- **The reference config is never passed.**
  - No caller passes `ReferenceConfig` (`reference.hpp:96-101`), so `min_radius_m = 0.411` and
    `spacing_m = 0.05` are code defaults.
  - The measured car value lives in `physical_vehicle.yaml:52` (`min_turn_radius_m`), and
    `trackers.yaml:39,84` holds it again.
- **Risks:**
  - The "one arc-length parameterisation" (seams page) holds only because all five nodes happen to
    use the same defaults. If one node gets a different spacing or radius, `route_s` differs between
    the matcher, the truth observer and the binders. That error is silent.
  - When the car's radius is measured (C4), the route builder keeps refusing or accepting corners
    against 0.411.
- **Recommendation: merge into `uamc_course` plus one small ROS helper.**
  - Add a `CourseRoute` value (snapshot + planned edges + `ArcLengthPath`) and one
    `declare_course_route(node)` that reads the parameters, including `min_radius_m` from the profile.
  - Add one `course_binding(effective)` in the launch.
- **Increment 4:** every lap-long node needs the same route. Increment 5's surprise-rule replanning
  must swap the route in one place.

### 4. `/perception/landmarks` has two possible publishers, kept apart only by launch convention. **S.**

- **Publishers:** the truth observer (`truth_observer_node.cpp:116`) and `lane_perception`
  (`lane_perception.cpp:74`, `publish_landmarks`).
- **Today they are kept apart because:**
  - only the white Basic variant turns camera landmarks on;
  - a course session has only the truth observer (decision log, T7 entry).
- **Signs and signals differ.** For those, the truth observer's copies move to `/sim/truth_*` when the
  camera node is on (`truth_config.py:44-48`). Landmarks have no such rule.
- **Risk:** in T12 ("run again with the detectors"), the matcher would snap to both sources at once:
  perfect truth events plus camera events. The run then looks like perception evidence while truth
  carries it. This breaks D11.
- **Recommendation: keep both sources, with an explicit owner.**
  - Apply the signs/signals rule to landmarks too: the truth observer's landmarks move to
    `/sim/truth_landmarks` whenever camera landmarks are on.
  - Make the launch refuse both on one topic.
  - Do it before T12.

### 5. Two task runners repeat the same tick loop; a third is coming. **M.**

- **`QualificationPolicy::step`** (`qualification_policy.cpp:86-101`, run inline in
  `practice_mission.cpp:565-604`) and **`BasicPolicy::run_tick`** (`basic_policy.cpp:98-140`, run by
  `BasicCourse`) both do the same steps:
  1. arbitrate the proposals
  2. restart the standstill timer if asked
  3. call `TaskPolicy::step`
  4. settle the handlers
  5. `apply_settlements`
- **Each has its own:**
  - Evidence struct
  - handler factory (`make_qualification_handler`, `make_basic_handler`)
  - `HandlerStack` instance
  - TaskState publishing path
- **`practice_mission.cpp:95-97` infers which runner to use from the handler names:**
  `has_handler(ObstacleStop)` vs `StopSign || Bypass`.
- **There is task-specific branching outside the handlers** (`practice_mission.cpp:505-525`):
  Qualification holds on a missing steering, Basic faults.
- **`TaskPolicy::step_continuing` and `ContinuingEvidence` are dead.** They appear in
  `task_policy.hpp:57-86` and `task_policy.cpp:62` but are called only from tests. The survey flagged
  this as unused before Increment 3, and it is still unused.
- **Risk:** T9–T12 need a route runner (handlers activated by route position, not a fixed script).
  Without a merge, that becomes a third copy.
- **Recommendation: merge into one `TaskRunner`.** It owns the TaskPolicy, the stack, the arbiter
  and the settlement loop, with the evidence as a template parameter or a variant. Delete
  `step_continuing`, or make it the hold primitive the T9/T10 handlers actually use.

### 6. Two "is the conflict area clear?" messages. **M (with finding 1).**

- **`CrossingOccupancy`** (Basic):
  - It has fixed `intersection_*` and `crosswalk_*` fields.
  - Its region is anchored on the camera-seen mark (`course_observations.hpp:72-74`,
    `stopping_assessment.cpp`).
- **`ZoneObservation`/`ZoneState`** (T3a):
  - It is keyed by overlay zone ID.
  - Its own comment says it covers "ring yield zone, junction exit, crossing"
    (`ZoneState.msg:1`).
  - Only the truth observer publishes it.
- **The `UNKNOWN/CLEAR/OCCUPIED` constants are defined five times:**
  - `BasicState`/`BasicStateV2`
  - `CrossingOccupancy`
  - `StoppingAssessment*`
  - `ZoneState`
  - `TaskState.COVERAGE_*`
- **Risk:**
  - T9's "blocked exit" and the course crosswalk yield will need a real LiDAR source.
  - Without a decision, a second region checker appears beside `observe_course_region`, publishing
    the other type.
- **Recommendation: merge into `ZoneObservation`.**
  - The LiDAR region check (`observe_course_region`) publishes `ZoneObservation` for overlay zones
    and crosswalks, anchored on the overlay (through the route cursor) or on the camera mark when it
    is near.
  - Keep `CrossingOccupancy` until Basic runs on an overlay (finding 1), then archive it.

### 7. Speed limits and closures can each be written two ways in the overlay. **S. Matters for Increments 4–5.**

- **Speed limits:**
  - `speed_hints[]` and zone rule `speed_limit` are merged by minimum in
    `reference.cpp:51-75`.
  - The zone path drops a malformed `speed_mps` silently (`catch (...) {}`).
  - It reads only `zone.edges`, so a **polygon-only** speed zone, written like the fog example,
    gives **no limit and no error**.
- **Closures:** `closures[]` and the zone rule `lane_use … penalty: closed` (fixture lines 86–92)
  overlap the same way.
- **Risk:** the Semifinal scores speed-zone compliance (brief p. 6, REQ-COMB-02). A limit that is
  silently not applied is exactly that failure.
- **Recommendation:**
  - Pick one encoding. Zone rules are already generic, so delete `speed_hints`.
  - Resolve polygons to edges in `CourseSnapshot::build`.
  - Validate rule parameters at parse time.

### 8. Topic catalogues are defined in about eight places. **S–M.**

- **The lists:**
  - `practice.launch.py:40-67`: `RECORD_TOPICS`, `COURSE_TOPICS`, `DETECTOR_TOPICS`,
    `OBSERVATION_TOPICS`, `BASIC_DIAGNOSTICS`, `OPTIONAL_RECORD_TOPICS`
  - `physical_practice.py:59-69`: `RECORD_TOPICS`, `OPTIONAL_RECORD_TOPICS`
  - `replay.launch.py:27-61`: `HISTORICAL_TOPICS`, `PHYSICAL_TOPICS`, another `COURSE_TOPICS`, another
    `DETECTOR_TOPICS`, and an `OBSERVATION_TOPICS` that means something else
  - `truth_config.py:40-53`
  - `scorer_core.py:174-179`
  - `replay_smoke.py:32-48`
  - `localize_smoke.py:33`
  - `archive.py:8-13`
- **Risk:** the plan rule "a new topic goes into the recorder list and the replay check in the same
  ticket" depends on editing all of these. Review N8 found the two `OBSERVATION_TOPICS` already
  disagree.
- **Recommendation: merge into one `topics.py` module** (in `uamc_bringup` or `uamc_sim`). It tags
  each topic sim, physical, course, optional, historical or versioned, and every list is derived from
  it.

### 9. Camera model and projection are implemented several times. **S–M.**

- **C++: two camera adapters.**
  - `GroundProjection` (`course_observations.hpp:17-30`) copies the `CameraCalibration` fields flat
    and projects with a hand-written `distort` (`course_observations.cpp:104-115`).
  - `observation::CameraGeometry` (`range_estimation.hpp:29-33`) wraps `CameraCalibration` and
    back-projects with `cv::undistortPoints`.
  - `evaluate_detector_main.cpp:59-85` reads the camera from a file a third way.
- **Python: three projections** with different visibility rules (review S7):
  - `dataset_labels.py:44-103`
  - `observation_smoke.py:127-167`
  - the truth observer's facing test in C++ (`truth_observer.cpp:95-109`)
- **Recommendation: merge into one `CameraGeometry` in `uamc_perception`.**
  - `GroundProjection` becomes `CameraGeometry` plus a ground height.
  - Forward projection goes through `cv::projectPoints`, or keeps the hand-written `distort` and
    pins it with a test against `cv::projectPoints`.
  - In Python, `dataset_labels` becomes the one projection, and the smoke test imports it.

### 10. Calibrated geometry is repeated as code defaults. **S.**

- **Repeated values:**
  - wheelbase `0.232` is a default in `practice_mission.cpp:106`, `sim_route_driver.cpp:46,102`,
    `stopping_assessment.cpp:57` and `sim_adapter.cpp:31`, plus the YAML files;
  - footprint `0.30/0.10/0.125` in `basic_course.cpp:150-152`;
  - `0.411` in finding 3;
  - Basic distances in finding 1.
- **Risk:**
  - The design asks for "a single source of calibrated geometry".
  - A default hides a launch that forgot the parameter. `localize_sim.launch.py` passes no wheelbase
    to `sim_route_driver` today.
  - When the car is measured, the node silently keeps the sim value.
- **Recommendation:** declare calibrated geometry without defaults (`declare_parameter<double>(name)`)
  so that a missing value fails at startup. Keep the values only in the profile YAMLs and test fixtures.

### 11. Two "where am I along the run" numbers for handlers. **S. Matters for Increment 4.**

- Basic handlers use `BasicEvidence::progress_m`, the rear-axle odometry travel
  (`basic_policy.hpp:58`, `phase_start_m`, the search limits).
- Course handlers will use `route_s_m` from `RouteProgress` (via `HandlerInput::route`).
- `TaskState` carries both (`progress_m`, `route_s_m`).
- **Risk:** on the Semifinal circuit, the same stop and crosswalk handlers run on a route. Each
  handler would have to pick a number, so some will use odometry and some the matcher.
- **Recommendation:** give `HandlerInput` one along-track position: route `s` when there is a route,
  otherwise odometry progress. The handlers never choose.

### 12. Colour vs white course marks: a migration leftover with a car-side catch. **S.**

- **The two implementations sit behind the one `CourseMarkings` interface** (`MarkPaint`,
  `course_observations.hpp:53-62`). This is the intended ownership.
- **Colour is still the default everywhere:**
  - `practice.launch.py:619` `marks`;
  - replay falls back to colour (`replay.launch.py:169`);
  - `marks` is sim-only (`physical_practice.py:78`), so **the car runs the colour detector**
    (review N13) against white paint.
- The finish is magenta in both paints.
- **Recommendation: keep it as an explicit migration.**
  - Make white the physical default now. Colour would see nothing on the car.
  - Flip the sim default to white at T12.
  - Delete the colour path when archived colour recordings are only re-scored, not recomputed (the
    same condition as finding 1).
  - Write this removal condition into D6.

### 13. Truth observer vs camera detectors: deliberate and mostly explicit. **Keep.**

- **D11 is a deliberate backup:** behaviour is proven on truth, then the run is repeated with the
  detectors.
- **The code makes most of it explicit:**
  - `meta.source`;
  - signs and signals move to `/sim/truth_*`;
  - the oracle runs are marked (the work in progress for M2).
- **Remaining gaps:**
  - landmarks (finding 4);
  - the three label projections (finding 9);
  - the truth observer's defaults are written in both Python (`truth_config.py:13-27`) and C++
    `ObserverConfig`. They are pinned by a test in each language, so this is acceptable, but the
    C++ side could read the Python-exported JSON the way `uamc_task` exports `tasks.json`.

### 14. Messages kept for old recordings. **Keep until a stated condition. S.**

- **Kept messages:**
  - V1/V2 pairs: `AuthorityStatus`, `AuthorizedDrive`, `DriveIntent`, `DriveRequest`,
    `MissionStatus`, `StoppingAssessment`;
  - `BasicState` and `BasicStateV2`, which are now archive-only behind `TaskState`.
- **Where they are used:**
  - `archive.py:8-13`;
  - the operator's `subscribe_versioned` (`practice_view.cpp:373-425`) and the V1 `to_display`
    overloads (`display_data.hpp:79-91`);
  - `score_basic:259-280`;
  - `replay.launch.py:57-61`.
- **Naming debt:** `StoppingAssessmentV2.lane_source` is kept for archives, although it is now any
  reference source.
- **`BasicStateV2` is still needed** for its phase constants (`basic_course.cpp:32-33`, the
  static_assert pin). Move those constants into `uamc_task` or `BasicPhase` first.
- **Recommendation:** write down the removal condition. The operator stops replaying pre-V2 bags, and
  `test-scorer-compat.sh` decodes them from the frozen schemas under `docs/archive`. Then move the V1
  `.msg` files out of the live package. Not before Increment 4.

### 15. Smaller duplicates. **S each.** Fix them when the code is touched.

- **Python yaw:**
  - `scorer_core.py:37`
  - `observation_smoke.py:61`
  - `dataset_generator.py:185`
  - `test_ekf_synthetic.py:110`

  C++ is consolidated in `uamc_assessment/angle.hpp`. Keep `scorer_core.yaw` as the one Python copy
  (review N7). The yaw-to-quaternion in `nav2_controller_tracker.cpp` is still open (plan G6 row).
- **Detection code:** three box types and two IoU functions; the class list is parsed three times;
  `NOT_SIGNS` is hard-coded (review N5 and N6).
- **Sign vocabulary:** sign type names come from free-form overlay `signs[].type`, `sign_art.ART`,
  the detector class file and the class names in `observation.yaml`. Validate overlay sign types
  against the class list in `CourseSnapshot::build`, because the binder matches by string
  (`landmark_events.cpp:69`).
- **Edge ID has three representations:**
  - `int32 EdgeId` in `uamc_course`;
  - `string` in `RouteProgress` and `TaskState`;
  - `uint16` plus its own parse in `route_progress_cursor.hpp:28-36`.

  Use one parse helper from `uamc_course`.
- **Sim route driver:** `sim_route_driver` and `RouteDriver` (`route_driver.hpp`) are sim-only
  stand-ins. The plan says they go at T9. Keep that removal condition visible in the T9 ticket.
- **Set-pose teleport:** `course_smoke.py:111` shells out to `gz service`, while `gz_pose.GzPose`
  exists. The axle height `0.052` is written three times (review N7).

---

## Deliberate duplicates worth keeping (and why)

- **Mission and authority both judge the finish band**:
  - mission: `FinishMarkerHandler`;
  - authority: `motion_authority_finish.cpp:15-28`.

  This is the design's independent authorisation. Keep it.
  - Both read the same `CourseFeatures`, so the evidence is common-mode. Only the decision is
    independent. Say so in IF-RUN.
  - The band numbers should come from one place, `TaskDefinition.finish`. Today mission reads its own
    `basic_finish_*` parameters with defaults again.
- **Python scorer geometry vs C++ assessment** (`scorer_core` footprint, separation and margin
  helpers): an oracle should not reuse the code it judges. Keep it, but in one Python module
  (`scorer_core`) only.
- **Python launch validation vs C++ node validation of Basic limits:** the launch check gives a fast,
  readable failure. Keep the launch check, but derive both from one source, which is the overlay after
  finding 1.
- **Layered stops:** the mission hold engine, authority revocation, the adapters' command timeouts
  and the operator Stop are defence in depth with one owner per layer. They are not redundancy. The
  only real redundancy in the hold engine is the dead `step_continuing`.

---

## View on stop line vs stop sign

The two detections are not redundant. They answer different questions:

| | Stop **line** (T7, cheap image rows) | Stop **sign** (T8, learned detector) |
| --- | --- | --- |
| Answers | **Where** exactly to stop: cm-level distance, lateral offset and yaw | **Which rule** applies: stop, yield/priority, roundabout, parking |
| Range quality | About 3 cm sigma (`landmark_events.cpp` `ahead_sigma_m`) | Known-size range from a 6 cm face, coarse. D5 and `SignInstance.msg` forbid using it as a stop distance |
| Other users | The matcher's main snap landmark (D3). Without lines, along-route drift grows; there is already a 19 m gap with no landmark | None yet: nothing subscribes to `/perception/signs` except the operator and scorer |
| Basic (no course) | The only source of the stop position | Unused. The rule comes from the task's handler order |

**The real redundancy is elsewhere:**

1. **The rule is written several times in the overlay,** and the copies already disagree on edge 1366
   (finding 2).
2. **On a course, sign detection duplicates what the overlay already knows.** The overlay and the
   route cursor give the rule and an approximate position before the camera sees anything.

**Proposed split, with one owner each:**

- the overlay decides the **rule**;
- one mission "stop target" decides the **position**: the camera line when near, otherwise the
  overlay `s` with a margin;
- the matcher fuses lines as snaps;
- sign detection is a **cross-check and fallback.** A mismatch with the overlay, or an unexpected
  stop sign, holds the car or is recorded. Under the Grand Finale surprise rule, it is the
  evidence that a rule changed.

Also rename `StopSignHandler`: it never reads a sign, and its name is likely part of why the two look
redundant.

## What this means for Increments 4–5 (summary)

- **Semifinal (Increment 4).** Findings 1, 5, 11 and 3 come first:
  - The Basic events must run and be scored on the course model.
  - Handlers need one along-track position.
  - Lap-long nodes need one route owner.
  - Speed zones (finding 7) must have one encoding that fails loudly.
- **Grand Finale (Increment 5).**
  - The surprise rule and closures need one rule encoding and one route owner (findings 2, 3 and 7).
  - Moving traffic will add a `ZoneObservation` and object producer from LiDAR. Decide finding 6
    first, so `CrossingOccupancy` does not get a third sibling.
