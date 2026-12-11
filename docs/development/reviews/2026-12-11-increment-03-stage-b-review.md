# Increment 3 Stage B review (T7, T8a, T8b, T8c)

**2026-12-11 | Fixed point `0c2bc61`, HEAD `5c582b6` on `increment-3`. Scope: d6eb115 (T7),
6792dcb (T8a), 6370adc (T8b) and 5c582b6 (T8c).**

This is the Opus review of Stage B, which the
[Increment 3 plan](../plans/2026-12-10-increment-03-intermediate-heat.md#definition-of-done-every-ticket)
asks for. It covers:

- T7: white stop lines and crosswalks, and the camera's landmark events
- T8a: the NCNN detector node and the detection core
- T8b: the observation node, with voting, range and light state
- T8c: the dataset generator, the Colab notebook and the offline evaluation

The review was read-only. No code was changed, and no build, sim or replay was run.

## Method

The `code-review` skill ran two fresh sub-agents in parallel.

- **Standards** read:
  - AGENTS.md and the root, docs and workspace READMEs
  - the testing guide
  - `docs/design/` (architecture and interface control)
  - the READMEs of `uamc_perception`, `uamc_sim` and `uamc_bringup`
  - the Stage A and Stage B ownership tables
  - the skill's smell baseline
- **Spec** read:
  - plan rows T7 and T8, the scope rules, the definition of done and "What stage A taught"
  - decisions D5 and D6, the S2 facts, and the Stage B log entries
  - the Pi camera detection research
  - the T8c accuracy page
  - the Stage B worker state, with its "reviewer should look at" list

The lead reviewer then read these by hand, looking for real failures:

- the white mark detector (`course_observations.cpp`)
- `detection_core` (letterbox, YOLOX decode, NMS)
- the Focus layer in `NcnnBackend`
- the light-state reader, the frame voter and the pipeline
- known-size and LiDAR range
- `LandmarkBinder`
- the observation node
- `evaluation_core` and `evaluate_detector`
- `dataset_labels.py`
- the launch, recording and replay wiring

Every finding below is tagged with the axis it came from: **[Std]** (Standards), **[Spec]** or
**[Lead]** (the lead reviewer's own reading). The axes are not merged: within each severity, the
findings are grouped by source, not ranked against each other. Paths are under `ros2_ws/src/`
at `5c582b6`.

Ranks:

- **must-fix:** a bug or a contract break
- **should-fix:** a design problem, or a gap that later tickets would trip over
- **nit:** small

## Verdict

Stage B is in good shape.

- **Ownership holds where it matters most.** There is one YOLOX decode, `detection_core`. The
  node, the `detect_image` CLI, `evaluate_detector` and the notebook all use it.
- **One light-state function and one voter.** `ObservationPipeline` is reused by the offline
  evaluation, so the evaluation has no second copy of range or light state.
- **Range uses the shared camera model and `angle.hpp`.**
- **One sign texture name.** The texture was renamed from `yield` to `priority`, and a test pins
  the textures to the class list.
- **Defaults are unchanged.**
  - `detector`, `observation`, `camera_observations` and `publish_landmarks` are off.
  - `marks` defaults to colour, and `light_scheduler` to on.
  - The physical launch refuses the detector and the observation node.
- **Sources stay apart.** Truth and camera never share a topic, and no consumer branches on
  `meta.source`.
- **The NCNN path is compiled only when NCNN is found,** so CI exercises the build without it.

The YOLOX checks against the reference also pass:

- grid order, row then column within each stride
- no 0.5 offset, and `exp` on the box size
- sigmoids are already applied in the exported head
- top-left letterbox padded with 114
- the Focus phase order: (0,0), (1,0), (0,1), (1,1)

The honesty of the claims is good. The logs say plainly that:

- the work is sim-only
- the oracle boxes are not a model
- the sign hold-out targets are not met
- the light-state target is met only on idealised lamps

There are two must-fix findings, and both concern evidence and safety rather than the decode:

- **M1.** The light reader can say GREEN with no colour evidence at all.
- **M2.** The T8b oracle run puts truth-derived boxes through the camera path and records them
  as `SOURCE_CAMERA`.

Neither affects driving today, because nothing consumes `/perception/signals` until T10. Both
are cheap to fix now, and expensive once T10 and T12 build on them.

The should-fix findings are mostly about:

- the replay gate, which cannot generate the new topics by itself
- geometry the white detector and the range code assume (box cut by the image edge, bar width,
  approach angle)
- a second labelling projection in Python

## Must-fix

**M1 [Lead]. The light reader returns GREEN on lamp position alone.**

- **Where:**
  - `uamc_perception/src/light_state.cpp:94-128`
  - `observation_pipeline.cpp:62-66`
- **What:**
  - When no hue is readable, the state is the band with the brightest 90th-percentile value,
    with confidence up to 0.7.
  - This happens when fewer than 3 pixels are coloured enough (S ≥ 90, V ≥ 100).
- **Concrete failure:**
  - Take a loose or slightly low housing box from the detector. The crop is the box, and the
    pipeline adds no margin check. Its bottom third then holds a sunlit floor patch, a white
    wall or a specular glint (V around 255, S low).
  - The real lamp is red but dim on an auto-exposed camera (V around 150).
  - `lit` becomes band 2, so the position says Green. No hue is seen, because white is not
    coloured.
  - The result is `Green`, with confidence 0.4–0.7. Three such frames in five confirm a vote
    for green.
- **Why it matters:** a "go" is reported with no colour evidence at all. The header says
  "Unknown (which means hold)". The fallback breaks that guarantee exactly where it matters.
- **Tests:** they pin the fallback only for red
  (`test_light_state.cpp:75` `ALampWashedCompletelyToWhite…`).
- **Fix:**
  - Make the fallback asymmetric: position alone may give Red or Yellow, never Green. Green
    needs `hue_seen`.
  - Optionally, also check that the crop's aspect ratio is roughly that of a housing (about
    1:3 to 1:5) before reading by position.
  - Add a test: bright white bottom band, dim red top band, no colour, expect Unknown or Red.

**M2 [Spec + Lead]. Oracle boxes go out as camera observations, and the recording keeps them.**

- **Where:** `uamc_bringup/test/observation_smoke.py:10-12, 94, 253-264` and
  `observation_node.cpp:38-49`.
- **What:**
  - In `test-sim.sh observe --detector oracle`, the script publishes boxes projected from the
    simulator's true poses on `/perception/detections`.
  - The observation node republishes what follows from them with `meta.source = SOURCE_CAMERA`
    and `source_id = observation_node`.
  - The recording is kept "for the replay check" (`observation_smoke.py:18-19`).
  - Its `session.json` says only that the detector ran (idle), with no oracle mark.
  - `replay_smoke.py:257-290` then accepts every message as camera evidence.
- **Spec:** D11 says "no result from [the truth observer] counts as perception evidence", and
  the source field is the only way consumers and the scorer can tell.
- **Concrete failure:** an oracle recording replayed or archived later reads as a real camera
  run with perfect light states. T12's "with the T7/T8 detectors" check could be met by it.
- **Fix:** pick one.
  - Have the oracle publish on its own topic (for example `/sim/oracle_detections`), and start
    the node with `detections_topic` remapped. Record an `oracle: true` marker in `session.json`.
  - Or give the observation node a `source` parameter that the oracle run sets to truth.

  Then make `replay_smoke.py` refuse an oracle session as camera evidence.

## Should-fix

### Lead reviewer

**S1. A box cut by the image edge gives a confident but wrong range and light read.**

- **Where:**
  - `detection_core.cpp:137-140`: `to_source` clips boxes to the image.
  - `range_estimation.cpp:73`: depth is `fy · H / box.height`.
  - `observation_pipeline.cpp:63`: the light crop is cut from the same box.
- **What:** a box that touches the top or bottom edge has a truncated height. The range then
  comes out too long, yet `valid` is true with the normal variance.
- **When it happens:**
  - The 24 cm housing at about 0.5–0.7 m, where T8c found it does not fit in the frame.
  - Any sign partly out of view.
- **Effect on the light:** the thirds of a truncated housing no longer line up with the lamps.
  This is safe today only because hue disagreement gives Unknown. With M1's fallback, it would
  not be safe.
- **Fix:**
  - In `place_by_known_size`, refuse (or inflate the variance) when the box is within about
    2 px of the top or bottom edge. That needs the image size in `CameraGeometry`, which the
    calibration has.
  - Skip the light read on such a box, or mark it.
  - Test both cases.

**S2. The white detector assumes the sim's bar width and a square approach.**

- **Where:** `course_observations.cpp:116-140` and `:200-213`.
- **What:**
  - A row counts as wide only if its white extent is 27–34 cm (`WHITE_LANE_COVER · 0.35` to
    `WHITE_MAX_EXTENT_M`).
  - This fails in three concrete cases:
    - **Bar touching the lane lines.** A real stop line that joins the lane lines makes a run
      of about 39 cm, above the 34 cm maximum, so it is never seen. The same happens if blur
      at 1.2–1.4 m bridges the 3.5 cm gap between the sim's 28 cm bar and the lane line.
    - **Oblique approach.** A grid row crosses a bar of depth d at heading θ over d / sin θ.
      For the sim's 6 cm bar, that drops below 27 cm at about 13°, so the stop line vanishes
      when the car approaches at an angle, for example coming out of a curve. Tests cover only
      about 0.1 rad (`test_course_observations.cpp:332`), and Basic is straight.
    - **Stop line close to a crosswalk.** A stop line within 12 cm of a crosswalk joins the
      stripe group, so it is not reported as a stop line. If the pitches then differ by more
      than ×1.4 (`:346`), neither the stop line nor the crosswalk is reported.
- **Fix:**
  - Measure the extent between the lane lines, not as an absolute width. Clip the run at the
    lane-line columns the lane tracker already knows, or accept white touching them.
  - Add synthetic tests at 10°, 15° and 20° and for a bar touching the lines.
  - Treat a leading band whose depth or gap differs from the group as a separate stop line.
  - Record these limits in the D6 status as "until C3".

**S3. A single white-mark frame still latches the mission.**

- **Where:** `lane_perception.cpp` publishes each frame's `CourseFeatures`. The Basic mission
  latches on one observation (`basic_handlers.cpp:151`).
- **Evidence:** the T7 log notes "one spurious stop-line frame latches mission
  `prior_conflict_denied`". The fix there was to make the detector more conservative.
- **Why:** white paint is far easier to confuse than saturated blue (glare, white objects, a
  lane-line junction). On the car, one glare frame ends a Basic run.
- **Fix:** confirm a white stop line or crosswalk over N of M frames before it reaches
  `CourseFeatures` or `/perception/landmarks`.
  - Reuse `FrameVoter` (it is generic and keyed by string), keyed by mark kind, with the
    distance taken from the current frame.
  - Keep the colour path unchanged.

**S4. The observation node finds a detection's image by an 8-frame count, not by time.**

- **Where:** `observation_node.cpp:84, 99-104, 215-234`.
- **What:** at a 30 Hz camera, 8 frames last 0.27 s. If detection takes longer than that,
  which is plausible on the Pi with the full stack (C5), no detection finds its image. Then:
  - every light becomes Unknown
  - every range is invalid
  - only a reason string says so
- **Fix:**
  - Keep images by age (for example `image_buffer_s: 1.0`).
  - Count the misses in the 10 s report.
  - Add a node test where the detection arrives late.

**S5. The offline evaluation does not run the node's configuration.**

- **Where:** `evaluate_detector_main.cpp:98` uses a default `evaluation::Options`, so
  `PipelineConfig` keeps its C++ defaults. `uamc_sim/uamc_sim/eval_args.py` passes neither
  `strides` nor any `observation.yaml` value.
- **What:** today the defaults equal `observation.yaml`. Once C3 tunes `light_min_peak`,
  `sign_height_m` and the rest in the YAML, the accuracy table will judge a different light
  reader and range from the one that runs.
- **Fix:** give `evaluate_detector` an `--observation-params observation.yaml` option. Read it
  through the same parameter names the node uses: one small `pipeline_config_from(map)` shared
  by both. Pass `strides` through `eval_args`.

**S6. Binding a signal ignores where the light is.**

- **Where:** `landmark_events.cpp:86-110`.
- **What:** `bind_next_signal` binds whatever housing is seen to the first overlay stop line
  within 3 m ahead. A cross-street head, or the next junction's head seen past an out-of-view
  near one, gets this junction's signal ID and movements.
- **Why:** D5 intends this binding to come from the route and the overlay. But nothing checks
  that the detected head is on the car's side and near the stop line.
- **Fix:**
  - Compare the known-size placement (bearing and approximate range) with the overlay head's
    pose, within a generous gate. If they disagree, leave the ID empty.
  - The course library already exports head poses (Stage A R2).
  - The node test needs a second head.

### Standards

**S7. The labels use a second projection and visibility rule in Python, and the smoke test a
third.**

- **Where:**
  - `uamc_sim/uamc_sim/dataset_labels.py:44-85` (`CameraView.to_pixels`)
  - `:98-103` (`_faces_camera`)
  - `uamc_bringup/test/observation_smoke.py:127-167` (`project`, `box_of`)
- **What:**
  - The truth observer measures facing from the lens and accepts `>=`
    (`uamc_sim/src/truth_observer.cpp:95-109`).
  - `dataset_labels` measures from `base_link` and accepts `>`.
  - So at the 75° edge, the dataset and the truth observer disagree about what is visible.
- **Rule:** the ownership page says labels come from "the same source as truth observer", and
  that the camera model is not re-derived.
- **Fix:**
  - Make `dataset_labels` the one Python owner, and have `observation_smoke` import it.
  - Measure facing from the lens position.
  - Pin it with a test against the truth observer's numbers, or the C++ rule through a small
    CLI.
  - Record the owner on the seams page.

**S8. The new topics are recorded but not regenerated by the replay gate.**

- **Where:** `scripts/test-replay.sh`.
- **What:**
  - There is no `--marks white` option, so the camera `/perception/landmarks` of white Basic
    (`practice.launch.py:330-332`) was replayed only by hand.
  - `--camera-observations` with the committed model-less `detector.yaml` records no
    detections. `replay_smoke.py` checks only topics that have messages, so it passes with
    nothing checked.
- **Rule:** the testing guide and plan rule say a new topic goes into "the recorder list and
  the replay check in the same ticket".
- **Fix:**
  - Add `test-replay.sh --marks white`.
  - When `--camera-observations` is given, fail if `/perception/detections`,
    `/perception/signs` or `/perception/signals` is empty.

**S9. The binder setup is copied between two nodes.**

- **Where:** `observation_node.cpp:124-154` and `lane_perception.cpp:179-207`.
- **What:** the two copies of `configure_binder` / `route_s` are the same: the same parameter
  names, snapshot build, route plan and progress-age gate. The launch also repeats the course
  dict (`practice.launch.py:515-524` and `:536-546`).
- **Fix:**
  - Add a `RouteBinding` helper in `landmark_events.hpp` that owns the binder and the progress
    subscription and reads the parameters, and use it from both nodes.
  - Add one `course_binding(effective, sim_share)` in the launch.

### Spec

**S10. The closed-loop T8 check is not done, and it is not listed as open.**

- **Spec:** the T8 row says "Sim closed-loop detection of the scene's signs and lights".
- **What:**
  - `test-sim.sh observe` teleports the car to fixed poses (`observation_smoke.py:263`).
  - No run detects while the car drives the route.
  - T8c's open list and the D5 status row ("T8b … done in sim") do not mention this.
- **Fix:** add "closed-loop detection while driving (needs a trained model)" to T8c's open list
  and to D5. Leave T8 ☐.

**S11. In a course session, `observation:=true` hands the topics to an idle node.**

- **Where:** `practice_sim.launch.py:173-177`.
- **What:**
  - With the default `detector.yaml`, which has no model, the truth observer's signs and
    signals move to `/sim/truth_*`.
  - Nothing then publishes on `/perception/signs` or `/perception/signals`. Only a warning
    every 10 s says why.
- **Why:** T9–T11 consumers would starve silently.
- **Fix:** refuse `observation:=true` in a course session unless `detector_params` names a
  model. The oracle mode (M2) would pass an explicit flag instead.

**S12. No pre-T7 recording was replayed.**

- **Spec:** T7 says "old recordings replay".
- **What:** the fallback `recorded.get('course_mark_paint', 'colour')`
  (`replay.launch.py:169`) ran only on recordings made after T7.
- **Fix:** replay one archived Basic recording from before `0c2bc61` with
  `test-replay.sh --record`, and log it at the gate.

## Nits

- **N1 [Lead].** The header comment and the code disagree on the crosswalk stripe count.
  - `course_observations.hpp:50` says a crosswalk is "a run of at least three"; the code
    accepts two (`course_observations.cpp:129`, `WHITE_STRIPES_MIN = 2`).
  - The scene validator requires three (`effective_session.py` `_validate_white_crosswalk`).
  - Pick one. Three is safer against a double stop line.
- **N2 [Lead].** `LandmarkBinder` has two selection rules.
  - `bind` takes the nearest landmark within 0.75 m; `bind_next_*` take the smallest s in a
    window (`landmark_events.cpp:22-110`).
  - `bind` also uses the matcher's own estimate to choose the ID, which the matcher then snaps
    to, so it can only confirm the estimate within 0.75 m.
  - Document that the matcher's jump gate, not the binder, rejects a wrong ID.
- **N3 [Lead].** `evaluation_core.cpp:114-168` matches truth objects greedily in file order,
  not best-IoU-first. This matters only for overlapping objects of one class; write it down.
- **N4 [Lead].** `dataset_labels.py:118-119` clips boxes to `width - 1` and `height - 1`.
  `to_source` clips to `width` and `height`. Use the same convention.
- **N5 [Std].** Box types and IoU are duplicated.
  - Three box types: `detection::Box`, `evaluation::PixelRect` and `observation::PixelBox`.
  - Two IoU functions: `detection_core.cpp:101` and `evaluation_core.cpp:91`.
  - Fix: let `evaluation_core` use `detection::Box` and one exported `iou`.
- **N6 [Std].** The class list is parsed three times: `detection_core.cpp:146`,
  `dataset_generator.py:52-55` and `dataset_check.py:20`. `accuracy_table.py:20` hard-codes
  `NOT_SIGNS`. Use one Python reader, and derive "not signs" from `observation.yaml`'s class
  names.
- **N7 [Std].** Constants are repeated.
  - Quaternion→yaw is re-derived in Python: `dataset_generator.py:185`,
    `observation_smoke.py:59`, and `scorer_core.py:37` already.
  - The 0.052 m axle height appears three times: `dataset_labels.py:29`, `gz_pose.py:13` and
    `course_world.py`.
  - Keep one of each in `uamc_sim`.
- **N8 [Std].** Topic lists are defined twice and disagree.
  - `DETECTOR_TOPICS` is defined in both `practice.launch.py:53` and `replay.launch.py:47`.
  - `OBSERVATION_TOPICS` means different sets in the two files.
  - Define both once in `truth_config.py`, with distinct names.
- **N9 [Std].** `replay_smoke.py` `TRUTH_OBSERVATIONS` now includes the camera-only
  `/perception/objects`. Rename it to `OBSERVATION_TOPICS`.
- **N10 [Std].** `image_to_bgr` (`dataset_generator.py:189-196`) duplicates
  `cv_bridge.imgmsg_to_cv2(msg, 'bgr8')`. Use the maintained helper if `cv_bridge` is available
  in that environment.
- **N11 [Spec].** The plan Done column and the log entries say "the `T7:` commit" with no hash.
  Fill in d6eb115, 6792dcb, 6370adc and 5c582b6 in the docs pass. Also add T7's missing
  "sim proves / needs the car" sentence.
- **N12 [Spec].** Licence notice for the Focus layer.
  - `ncnn_backend.cpp:10-43` (`YoloV5Focus`) follows the layer in NCNN's YOLOX example.
  - If it was adapted from that code, not just its description, add the BSD-3 notice.
- **N13 [Lead].** White paint has no car path. `marks` is sim-only (`physical_practice.py:78`),
  so the car's Basic runs the colour detector. That is correct for now; record "car white-paint
  switch" as a C3 item.

## Checked and fine

- **Letterbox:**
  - the scale is the smaller of the two ratios
  - the image is placed top-left and padded with 114
  - a model of the wrong shape is rejected with a clear message
- **Mapping back:** `to_source` inverts the letterbox.
- **NMS:** class-wise, with a cap.
- **Detector thread:**
  - it keeps only the latest frame
  - it never queues
  - a zero stamp is rejected
  - the image header is kept on the array and on each detection
- **NCNN loading:**
  - a missing model, class list or bad parameter leaves the node idle, never crashed
  - the backend is compiled only with `UAMC_HAVE_NCNN`
- **Frame voter:**
  - the window and the required count are clamped
  - an empty frame still counts
  - the light window advances on frames with no housing, so a state cannot outlive its light
  - the gap reset is `max_gap_s`
- **LiDAR placement:**
  - it compares wrap-safe angles against the span edges, with a ±90° guard
  - it takes the nearest cluster within the cluster gap
- **Truth observer:** it moves to `/sim/truth_signs` and `/sim/truth_signals` only when the
  session's `observation.enabled` is set. It stays the default.
- **`accuracy_table --oracle`:** it refuses to judge detection.
- **Notebook:**
  - it calls the repo's decode and Focus patch
  - Ultralytics (AGPL) stays off, with a warning
  - no weights are committed
  - a test keeps the `.ipynb` in step with `build_notebook.py`
- **`course_world.py`:** the `HOUSING_SIZE_M` and `_sign_model` refactor keeps the world output
  (the course smoke passes, per the worker log).

## Gate notes (not rerun here)

These are worker results. All runs were `--incremental`, and no clean gate has run yet.

- **T7:**
  - Basic white 6/6, Qualification 4/4, Basic colour 6/6, and both replays pass.
  - `test-sim.sh all` was **not clean** in four runs. The unmodified baseline also failed 1/10.
  - A clean `all` on an idle machine is still owed at the stage gate.
- **T8a–c:** `test-ros` passed (1887, 1955 and 2014 tests, 0 failures); quick, basic, course
  and replays pass. No non-incremental `test-ros` has run.

## Fixes applied

Fixed on `increment-3` in the `R3:` commits after `714a18b` (`git log 714a18b..HEAD`). Details and checks
are in the "Review fixes (R3)" entry of the [decisions log](../../wiki/2026-12-10-increment-03-decisions.md).
Two findings the review did not list came out of the gate and are in the log entry: a turned white reading
added a stop line to a crosswalk, and the gate caught it.

| Finding | Result |
| --- | --- |
| M1 (light never GREEN from position alone) | Fixed (`35e5137`). Position alone gives red or yellow; green needs a green hue, else Unknown. Tests: white bottom band over a dim red lamp, green washed to white. |
| M2 (oracle boxes recorded as camera evidence) | Fixed (`b48ec19`). The oracle run keeps no bag and marks its `session.json` `oracle: true`; the launch records `oracle` when `oracle_detections:=true`; `replay_smoke.py` refuses an oracle session. |
| S1 (edge-clipped boxes) | Fixed (`35e5137`). `place_by_known_size` refuses a box within 2 px of the top or bottom edge; the light crop is not read. |
| S2 (white detector geometry) | Fixed (`1f8f803`, `627a0f8`). Lane-line columns are masked, the ground is read turned by 0.2 and 0.4 rad (smallest turn that finds a mark wins), a deeper lead band is a stop line before a crosswalk. Tests at 10, 15 and 20 degrees, a bar touching the lines, and a recorded sim frame. Limits recorded "until C3". |
| S3 (one frame latches the mission) | Fixed (`1f8f803`). White stop line and crosswalk go through `FrameVoter` 3 of 5 (`MarkConfirmation`); colour unchanged. |
| S4 (image buffer by count) | Fixed (`38d85fe`). `image_buffer_s` (1 s) by stamp; misses counted in the 10 s report; late-detection node test. |
| S5 (evaluation ignores `observation.yaml`) | Fixed (`38d85fe`). `pipeline_config_from(ParameterSource)` is shared by the node and `evaluate_detector` (`--obs`); `strides` passed; `dataset.sh --observation-params`. |
| S6 (binding ignores the light's position) | Skipped. It needs the overlay head poses and a second head in view; the Intermediate scene has one signalised junction, so it cannot misbind today. Recorded as open for T10/T12 in the perception README. |
| S7 (second projection and visibility rule) | Fixed (`ca31160`, `b48ec19`). `dataset_labels.faces_camera` measures from the lens and accepts `>=`, pinned to the same numbers in `test_truth_observer.cpp`; `observation_smoke` uses `dataset_labels`. Owner: `dataset_labels` (Python), `truth_observer` (C++). |
| S8 (replay gate cannot generate the new topics) | Fixed (`b48ec19`). `test-replay.sh --marks white`; `--camera-observations` requires non-empty detections and signals (`--require-replayed`) and a model-less detector is refused at launch. |
| S9 (binder setup copied) | Fixed (`b6ae0e7`). `RouteBinding` used by both nodes; one `course_binding()` in the launch. |
| S10 (closed-loop detection not listed open) | Fixed (docs). Listed open in D5 and the T8c accuracy page; T8 stays unticked. |
| S11 (observation hands topics to an idle node) | Fixed (`b48ec19`). A course session refuses `observation:=true` unless the detector names a model or `oracle_detections:=true`. |
| S12 (no pre-T7 recording replayed) | Skipped. No archived pre-`0c2bc61` Basic recording is kept on this machine; the fallback `recorded.get('course_mark_paint', 'colour')` is unit-tested in `test_replay_launch.py`. Needs one old archive at the stage gate. |
| N1 (stripe count comment) | Fixed. The header says two or more (a far view shows two); the scene validator still asks for three. |
| N2 (two binder selection rules) | Fixed (documented in the perception README: the matcher's jump gate rejects a wrong ID). |
| N3 (greedy matching) | Fixed (documented in the perception README). |
| N4 (clip convention) | Fixed (`ca31160`). |
| N5 (box types and IoU) | Skipped. Three small types over three contexts; merging touches `detection_core` and the evaluation tests for no behaviour change. |
| N6 (class list parsed three times) | Skipped. Needs a shared Python reader and an `observation.yaml` derived "not signs" list; do it with the next class change. |
| N7 (repeated constants) | Skipped. Same reason as N6; no mismatch today. |
| N8 (topic lists defined twice) | Fixed. Defined once in `truth_config` (`DETECTOR_TOPICS`, `CAMERA_OBSERVATION_TOPICS`, `REPLAYED_OBSERVATION_TOPICS`). |
| N9 (`TRUTH_OBSERVATIONS` name) | Fixed. Renamed `OBSERVATION_TOPICS` in `replay_smoke.py`. |
| N10 (`image_to_bgr`) | Skipped. Not tested against the `cv_bridge` Python build in the dataset environment; a four-line helper with tests. |
| N11 (hashes, T7 sentence) | Fixed in the decisions page (hashes, D6 limits). The plan checklist is the coordinator's. |
| N12 (Focus layer licence) | Fixed. Attribution note added; the layer is written from behaviour and phase order. |
| N13 (white paint on the car) | Fixed (docs). Recorded as a C3 item in the perception README and D6 row. |
