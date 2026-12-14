# Practice perception

## Basic course observations

The labeled Basic practice scene enables two additional observations in the
existing perception nodes. Lane perception classifies blue stop, green
crosswalk and magenta finish paint in color images. It uses the same
calibrated ground projection and acquisition-time transform as lane
perception. A fit to a transverse edge reports forward and lateral metres
and road heading in the image-time `base_link`. A valid view can contain no
course mark. Use its observed flags before using the corresponding geometry.

### White stop lines and crosswalks (T7, D6)

Lane perception's `course_mark_paint` parameter selects the paint of the stop line
and the crosswalk: `colour` is the rehearsal paint above, `white` is the
competition paint. It has **no default** (T8f-a): the colour detector sees nothing on white
paint, so a launch that sets `observe_course_marks` must say which paint it means. The
simulator takes it from the Basic scene's `marks` (still `colour`; the white default comes at
T12), the car from its profile (`perception.course_mark_paint`, `white`), and the replay of an
older recording falls back to `colour` (those recordings predate the white paint). The node
refuses to start with marks on and no paint. Both fill the same `CourseMarkings` (`observe_course_markings`, one
output struct and one `/perception/course_features` message); the paint is a second
implementation behind it, chosen per run, so Qualification, the old Basic and old
recordings are unchanged. Sim and replay evidence only, until C3 captures real paint.

The white detector samples the same ground grid (1 cm, through the shared
`GroundProjection` and camera model, forward 0.40 to 1.50 m) and treats a ground sample
as white when every channel is at least `lane_min_brightness` (145) and the channels
differ by at most 50. A row is *wide* when its white, ignoring runs under 5 cm (lane
lines, a dashed centre line), reaches across 70 % of the 0.35 m lane (and not more than
0.37 m) and is at least 20 % of its extent, so a doll standing on a crosswalk still
leaves its stripes readable. Consecutive wide rows form a band 2 to 10 cm deep.
- **Stop line:** a band with no other chunky white within 4 to 15 cm either side and
  whose far side is in view; a lone bar near the far limit is left undecided, since the
  next stripe of a crosswalk could be just beyond it. A stop line is reported down to
  0.41 m, like the colour mark.
- **Crosswalk:** two or more bands, 2 to 12 cm apart, with pitches within a factor 1.4
  (the real crosswalk's 3 cm stripes and 4 cm gaps are inside this; C3 checks the range
  at which they resolve).
- **Lane lines and a bar that touches them:** a column that is white in at least half of the rows
  in view is a lane line (or the dashed centre line) and is set aside before the rows are read, so
  a bar that touches the lines, or is blurred into them, is as wide as the lane between them.
- **Angled approach:** the ground is also read turned by 0.2 and 0.4 rad either side (the smallest
  turn that finds any mark wins and the others are not consulted: a turned reading of a straight
  crosswalk took one stripe for a stop line and ended every white Basic run), because a grid row cuts a bar of depth d at heading t over
  d / sin t only. Sim tests cover bars at 10, 15 and 20 degrees and a crosswalk at 10, 15 and 20.
- **Stop line before a crosswalk:** in a group of four or more bands the first is a stop line, not a
  stripe, only when its depth differs by 3 cm from the stripes' (the gap is not used: a stripe split by
  blur or an occupant must never become a stop line).
- **Confirmation:** the stop line and the crosswalk are each reported only when seen in 3 of the
  last 5 frames and in this frame (`MarkConfirmation`, the shared `FrameVoter`; parameters
  `course_mark_vote_window` and `course_mark_vote_required`), so one glare frame cannot latch the
  Basic mission. The colour paint is reported frame by frame as before.
- **Limits until C3:** a stop line separated from a crosswalk by under 2 cm, an approach beyond
  about 25 degrees, or stripes and bars wider than the 0.37 m lane are not read; real paint
  widths, glare and blur are measured at C3. The car has no white-paint switch yet (`marks` is
  sim only, `physical_practice.py`): its Basic runs the colour detector (C3 item).
- **Edge:** the near edge of the band, fitted as for colour marks (forward, lateral,
  heading); glare blobs, which are round, fail the straight-edge fit.
- **Finish:** still the magenta colour mark in both paints, because the organiser's
  finish marking is not known.

`publish_landmarks` (default false, needs `observe_course_marks`) also publishes one
`LandmarkEvent` per observed mark on `/perception/landmarks`, `source = camera`,
`source_id = lane_perception`, geometry in the image's `base_link`
(`landmark_events`, `landmark_events.hpp`). Off by default because in a course session
the truth observer already feeds the matcher; the white Basic variant turns it on. A
mark is bound to an overlay landmark ID by `LandmarkBinder` (built from the
`uamc_course` snapshot and the planned route) when `graph_file`, `overlay_file`,
`route_start_id`, `route_via`, `route_to` and `route_min_radius_m` (the route setup every node
takes, see [uamc_course](../uamc_course/README.md#one-route-setup)) are given and the matcher's
`/localization/route_progress` is fresh: the landmark of that kind nearest to
`route_s + ahead_m` within 0.75 m. Basic has no course, so its events carry an empty
landmark ID ("could not be associated", which the matcher ignores). Wiring a course
session to camera events (and the full-width bars and longitudinal zebra of the course
scene, which this detector does not read) is T12's.

Stopping assessment associates the observed stop and crosswalk edges with
the selected practice region depths and width. It checks the entire region
against actual scan rays. It emits at most one result per original scan and
requires the original image and scan stamps to differ by at most 0.10 s in
the labeled scene. The query adds localization padding and bounds planar
translation and yaw across the actual source skew with the vehicle profile's
speed, wheelbase and steering limits. Live transport and rendered camera
behavior need practice verification. The result retains both stamps. An
unseen mark or an inadequately covered region yields Unknown. Consumers
check both original source ages and advancement independently.

See [practice interfaces](../uamc_interfaces/README.md) for message bindings and
[Basic scene geometry](../uamc_sim/README.md#basic-practice-scene) for dimensions.


## 2-D detector (T8a, D5, sim and replay only until the car)

`object_detector` finds the nine signs, the traffic-light housing, the pedestrian doll
and the obstacle car in the camera image and publishes `vision_msgs/Detection2DArray` on
`/perception/detections` ([contract](../../../docs/design/interface-control.md#if-observations)).
It is the first of three D5 parts: T8b (the observation node: voting, range, light state
by brightness and hue in the housing crop; [below](#camera-observation-node-t8b-d5-sim-and-replay-only-until-the-car)) reads this topic, and T8c (dataset generator,
Colab notebook, [offline evaluation](#offline-evaluation-t8c-d5-sim-and-replay-only-until-the-car)) trains and measures the model. Light state is not a class.

**Off by default.** Nothing starts it unless asked: `practice.launch.py ... detector:=true
[detector_params:=FILE]` (simulation only, needs the camera) runs it beside the session and
records `/perception/detections` (replay carries it); Qualification, Basic and the course
sessions are unchanged, and the truth observer stays the observation source. It can also run
alone, `ros2 run uamc_perception object_detector --ros-args --params-file FILE`, or be
composed as the component `uamc::detection::DetectorNode` (library `libdetector_node.so`).

**Behaviour.** Subscribes to `image_topic` (`/camera/image_raw`, sensor-data QoS, depth 1)
and keeps only the newest frame: a worker thread takes it at most `rate_hz` (7) times a second
and a frame replaced before it was taken is counted as dropped, never queued. The reply carries
the image's own stamp and frame (a zero stamp is skipped). The network uses `num_threads` (2)
NCNN threads. With no model configured, an unreadable file, a class list that is missing or
empty, or an NCNN-less build, the node logs one error saying why, stays alive and publishes
nothing, so it never breaks a launch. A model whose output does not match the configured input
size, strides and class count fails each frame (logged, throttled), not the node. Every 10 s of
work it logs frames in, processed, dropped and failed and the mean and last `detect()` time.

**Parameters** (`config/detector.yaml`): `model_param`, `model_bin`, `class_names_file`,
`input_name`/`output_name` (NCNN blob names, `in0`/`out0` for pnnx), `input_width`/`input_height`
(multiples of 32, matching the export; default 416 x 320), `strides`, `rgb_input`, `mean`/`norm`
(empty = the official YOLOX expectation: 0-255 BGR, no normalisation),
`score_threshold` (0.4, on objectness times class score), `nms_threshold` (0.45),
`max_detections`, `rate_hz`, `num_threads`, and the two topics. The model is
configuration: any YOLOX-layout NCNN export works with its class list.

**Classes** (`config/uamc_classes.txt`, order = class index): `stop`, `parking`, `priority`,
`crosswalk`, `highway_entrance`, `highway_exit`, `roundabout`, `one_way`, `no_entry`,
`traffic_light`, `pedestrian`, `obstacle_car`. The sign names follow the organiser's nine sign
faces and the overlay's free-form `signs[].type`; the simulator draws all nine (T8d: the organiser's printed faces, so
`priority` is the yellow diamond; each texture file is named as this list names it, and a uamc_sim test pins that every
texture name is a class here and every sign class has a texture, so there is one name and no alias). `obstacle_car` plus a LiDAR range is the camera
option for low obstacles (G1) and the Grand Finale's moving-traffic input (observation node).

**Code layout.** `detection_core` (static library, OpenCV only, no NCNN and no ROS):
`compute_letterbox`/`apply_letterbox` (scale to fit, grey-114 padding right and bottom),
`decode_yolox` (grid and stride, objectness times best class score, as in the Apache-2.0 YOLOX
project's demo post-processing), `non_max_suppression` (class-wise), `to_source` (back to the
image's pixels, clipped), `parse_class_names`, and `YoloxDetector` (image in, source-pixel
detections out) over the `InferenceBackend` seam. `NcnnBackend` (built only when NCNN is
found) is one backend; tests use a fixture backend. The `detect_image` tool (NCNN builds only)
runs the same code over image files: T8c's offline evaluation links `detection_core` and
uses the same `YoloxDetector`, so there is one preprocessing and decode implementation.

### NCNN

NCNN (BSD-3-Clause) is optional at build time. Without it `./scripts/test-ros.sh` builds and
passes: CMake prints `NCNN not found; building the detector without its NCNN backend`, the
node runs idle and says so, and the NCNN tests and `detect_image` are skipped. NCNN is not
vendored and no model weights are committed.

**WSL (done on the development machine, no sudo, no extra dependencies).**

```bash
# pinned release tag 20260526; tarball sha256 da1ade826bc22858a9fb87ae052789bbd614d042b3ec2c22e6544ca83db6bc04
mkdir -p ~/.local/src/ncnn && cd ~/.local/src/ncnn
curl -L -o ncnn.tgz https://github.com/Tencent/ncnn/archive/refs/tags/20260526.tar.gz
mkdir src && tar xzf ncnn.tgz -C src --strip-components=1 && cd src && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/.local/opt/ncnn \
  -DNCNN_VULKAN=OFF -DNCNN_BUILD_TOOLS=OFF -DNCNN_BUILD_EXAMPLES=OFF -DNCNN_BUILD_BENCHMARK=OFF \
  -DNCNN_BUILD_TESTS=OFF -DNCNN_SHARED_LIB=OFF -DNCNN_OPENMP=ON -DCMAKE_POSITION_INDEPENDENT_CODE=ON
make -j2 && make install        # about 15 minutes at -j2
export UAMC_NCNN_PREFIX=$HOME/.local/opt/ncnn   # before test-ros.sh, test-sim.sh, colcon build
```

`UAMC_NCNN_PREFIX` is added to CMake's prefix path (`find_package(ncnn)`), and
`scripts/test-ros.sh` passes it through its clean environment. `-Dncnn_DIR=<prefix>/lib/cmake/ncnn`
or a system install also work with plain `colcon build`. The build log line
`uamc_perception: NCNN <version> found` confirms it.

**Pi 5 (aarch64; not yet done, the Pi is unpowered, S3).** The ROS stack runs in the Jazzy
docker container, so NCNN has to be inside it (or in a prefix the container mounts). The same
commands build natively on aarch64 (NCNN selects NEON itself); use `make -j2` or `-j3` for the
Pi's memory, set the same prefix and rebuild `uamc_perception`. NCNN has a Vulkan path, which is
off here: the Pi's CPU is the target. S3 measures the real speed; the figure below is not it.

### Smoke test with the official COCO YOLOX-nano (local only)

To exercise the real NCNN path before our own model exists, the Apache-2.0 official
`yolox_nano.onnx` (Megvii YOLOX release `0.1.1rc0`, sha256
`c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d`; fixed at 416 x 416) was
converted with the prebuilt `pnnx` release 20261020 (zip sha256
`6cfff631178e02e62542e72bf14e0045dfce62095bbc1f633176e9c0778ab8a6`):
`pnnx yolox_nano.onnx inputshape=[1,3,416,416] fp16=0`. pnnx writes the Focus stem as
`Tensor.slice` layers that NCNN cannot load; replace the `Split`, four `Tensor.slice` and the
following `Concat` by one line `YoloV5Focus focus 1 1 in0 9` (and lower the layer and blob
counts in the header), which `NcnnBackend` registers as a custom layer (the same layer
the YOLOX and YOLOv5 NCNN examples use). Result files (`model.param` sha256
`34549186858ccb99a1c395ead280b389cbc143ac7731a75c5544a8a2bab2dfee`, `model.bin`
`4b129f484b02cad58f01bc9b474c59b68187b0a205997942fd2fcaecb85d2867`) live under
`~/.local/share/uamc/models/`, never in the repository. With the default BGR 0-255 input a COCO
stop sign scored 0.97 through `detect_image` and 0.96 through the node (box and stamp right);
feeding ImageNet-normalised RGB found nothing, so the defaults above are the right ones for
the official export. A COCO model knows `stop sign` and `traffic light` but not our other
classes: it proves the path, not the accuracy (T8c's job). Speed on this WSL CPU (x86-64, 2
threads, 416 x 416, whole `detect()` including letterbox and decode, mean of 20 runs):
about 17 ms per frame. That is not a Pi figure.

Run it: `detect_image --param model.param --bin model.bin --classes coco_classes.txt
--input 416x416 --repeat 20 image.jpg` (from `lib/uamc_perception/`, with the install sourced).

### Tests

`detection_core_test` (letterbox geometry and padding, decode on synthetic tensors for each
stride, thresholds and shape refusals, class-wise NMS, mapping back, class-list parsing, the
full detector over a fixture backend); `detector_node_test` (isolated ROS domain: idle with no model,
failing or throwing loaders, an unreadable class list, header and stamp copying, class names
and pixel boxes, latest-frame-only, rate pacing, zero stamps, wrong tensor shape);
`ncnn_backend_test` (NCNN builds only: a weightless network shows channel order, RGB swap, mean
and norm, threads, the Focus layer, missing and invalid files).

## Camera observation node (T8b, D5, sim and replay only until the car)

`observation_node` turns the detector's boxes into the typed team observations: it votes across
frames, places what it confirms, reads the light, and publishes `SignObservation`
(`/perception/signs`), `SignalObservation` (`/perception/signals`) and `ObjectObservation`
(`/perception/objects`) with `meta.source = SOURCE_CAMERA`, `source_id = "observation_node"`, the
detection's image stamp and `base_link` geometry. Consumers read the same types the truth observer
publishes and never branch on the source. Contract:
[IF-OBSERVATIONS](../../../docs/design/interface-control.md#if-observations).

**Off by default, truth observer stays the default source.** `practice.launch.py
detector:=true observation:=true [observation_params:=FILE]` (sim only; `environment:=physical`
refuses it) starts it beside the detector. In a course session the truth observer's signs and
signals then move to `/sim/truth_signs` and `/sim/truth_signals` (recorded as the reference), so two
sources never share a topic; without `observation:=true` nothing changes. It can also run alone
(`ros2 run uamc_perception observation_node --ros-args --params-file config/observation.yaml`) or as
the component `uamc::observation::ObservationNode` (library `libobservation_component.so`).
`./scripts/test-sim.sh --detector PARAMS --observation` passes both flags to the quick, basic and
qual cases; `test-sim.sh observe` runs the node's own check (below).

**Inputs.** `/perception/detections` (a detector frame, the clock of the voting), the
`/camera/image_raw` frame with the same stamp (kept for `image_buffer_s` = 1.0 s by stamp, at most `image_buffer_max` = 150; a detection
whose image has gone gets no light state and is counted in the 10 s report), `/camera/camera_info` and the TF from `base_link` to the
image frame at the image's stamp (the shared camera model, `read_camera_calibration`), `/scan`
(the nearest scan within `scan_max_skew_s`, 0.2 s) and, in a course session,
`/localization/route_progress`. No detections, no output: with the detector idle the node publishes
nothing and says so after 10 s. An empty detector frame is a frame (empty observations, so a vote
window moves on). A gap over `max_gap_s` or a clock that goes back resets the voting.

**Cores (pure C++, no ROS, `observation_core`, each unit-tested).**
- `frame_voter` (`FrameVoter`): an item is confirmed when it is in `required` of the last `window`
  processed frames: signs and lights 3 of 5, pedestrians and obstacle cars 2 of 3. It is
  published only while it is also in the current frame, so a range is never older than the frame
  it is stamped with. One instance of a class at a time (the best-scoring one); two signs of the
  same class in view are voted as one (Grand Finale traffic will need tracking: `track_id` stays 0).
- `range_estimation`: `place_by_known_size` (signs 6 cm, light housing 24 cm, from the box height:
  depth = fy x height / pixels, the box centre's ray undistorted through the calibration and moved
  to `base_link`; variance from a 1.5 px box-height error) and `place_by_lidar` (the box's left and
  right edges as bearings from the camera, the nearest cluster of at least 3 scan returns inside,
  its centroid; the seam for low obstacles, G1, and moving traffic, the Grand Finale). Range and
  bearing are polar about the `base_link` origin, as T3a states. A sign's range names where it is;
  it is never a stop distance (D5).
- `light_state` (`read_light_state`): one function on the housing crop, not detector classes. The
  crop is split into three bands, red over yellow over green; the lit lamp is the band whose
  brightest 10 % is at least `light_min_peak` (110) and beats the others by `light_min_contrast`
  (50); the state is that lamp's position, and the hue of its coloured pixels, when readable,
  must agree or the answer is Unknown (which means hold). A lamp washed to white by an LED keeps
  its state by position alone, at lower confidence (`hue_seen` false), for red and yellow only:
  green with no green hue is Unknown, because no colour evidence must never mean "go". A housing
  box cut by the top or bottom image edge is not read and not ranged (its height is truncated).
  Dark, uniformly bright (sun) or two lit lamps give Unknown. The voting then needs 3 of 5 frames of the same state; a
  housing in view with no confirmed state is published as `UNKNOWN`, explicitly.
- `observation_pipeline` (`ObservationPipeline`): one frame in, voted and placed signs, light
  states and objects out; the node only moves messages in and out.

**Binding to the overlay.** With `graph_file`, `overlay_file`, `route_start_id`, `route_via`,
`route_to` (the practice launch fills them in a course session) and a fresh route progress, a
confirmed sign gets the landmark ID of the next overlay sign **of its type** on the route within
`bind_ahead_m` (3 m) ahead or `bind_behind_m` (0.5 m) behind (`LandmarkBinder::bind_next_sign`),
and a light gets the next overlay signal's ID and all its movements (`bind_next_signal`; the
head shows one state to all of them). Without a course the IDs stay empty ("could not be
associated"). Binding uses the route cursor and the overlay's own type, never the range. `RouteBinding`
(`route_binding.hpp`) owns the parameters, the snapshot, the route and the progress-age gate for both
this node and the lane node. Limits: `bind` takes the nearest landmark within 0.75 m while
`bind_next_*` take the next one in a window, and a wrong ID is rejected by the matcher's jump gate,
not by the binder; the binder does not compare a detected head's position with the overlay head's
pose, so with two heads in view the nearer stop line's ID is used (open for T10/T12).

**Class names.** The model's class list decides the names: every class that is not
`light_class`, `pedestrian_class` or `car_class` is a sign and is published under its own name,
the overlay's `signs[].type` (so `priority`, one canonical name, see the classes above). With the
COCO smoke model, `pedestrian_class: person`, `car_class: car` map its names; the stop sign comes
out as `stop_sign` (there is no alias table).

**Parameters:** `config/observation.yaml` (topics, class names, real sizes, vote windows, light
and LiDAR thresholds, binding window). Everything is provisional until C3.

**Sim check** (`test-sim.sh observe`, `uamc_bringup/test/observation_smoke.py`): the car is placed
at 0.5 to 2.0 m in front of each sign and the junction's light of the Intermediate scene, twice:
with an oracle detector (boxes projected from the true poses, which measures voting, range and
light state alone) and with the configured model. The numbers are in the
[decisions log](../../../docs/wiki/2026-12-10-increment-03-decisions.md#implementation-log). Only
the COCO smoke model exists, so sign detection is partial, and nothing here is a detection
accuracy: that is T8c's table and C3's real props. The sim has parked-car props (T11) but no pedestrian or moving vehicle, so the LiDAR object path is unit- and node-tested, not driven in the sim.

**Tests:** `frame_voter_test`, `range_estimation_test`, `light_state_test`,
`observation_pipeline_test` (synthetic frames, rendered housings, a LiDAR wall), `observation_node_test`
(domain 80: typed output with source camera and the image's stamp, no detections no output, empty
frame, no TF) and the binder cases in `landmark_events_test`.

### Measured route landmarks (B11a, inactive by default)

`route_observations` (default `false`) adds one `/perception/landmarks` publisher to
`observation_node`. B11a does not change launch assembly: the truth observer and the
Basic-white lane writer remain alternatives, not additional route landmark sources.
[B11b](../../../docs/development/plans/2026-12-14-b11b-route-occupancy.md) owns
activation and exclusivity for `/perception/landmarks`, `/perception/signals`,
`/perception/zones` and `/perception/bays`. New sensors should provide private inputs
to that owner, not publish competing partial snapshots. Hybrid diagnostics still use
truth for zones, bay availability and landmarks.

- **After Arm only.** A fresh, advancing detector stamp must match a buffered image
  and be strictly after the Arm stamp and at most 0.50 s old. Both camera and
  `base_link ← map` TF are queried at image acquisition, not at the latest pose.
  The progress prior must match `route_id` (default `route`) and the course revision;
  the prior's age limit is `route_progress_max_age_s` (1.0 s). ACQUIRING is usable
  only as a landmark search prior after Arm, alongside LOCALISED and DEAD_RECKONING.
  The display sign and signal associations above are unchanged.
- **Signs.** The existing 3-of-5 rule confirms the class; replayed images are not
  votes for route landmarks. The overlay class and side, route-pass window (3.0 m
  ahead, 0.5 m behind) and geometric residuals (0.25 m longitudinal, 0.45 m to the
  expected side) must leave one plausible pass. The event contains the camera's
  measured `ahead_m`, `lateral_m` and variance, not an overlay point or polar range.
- **Bays.** Project eligible bay regions through the calibrated camera onto the floor,
  fit paint from two rails and a measured end, and require two consecutive fits of
  the same ID. An ambiguous or missing fit breaks confirmation. `parking` sign detections
  are not evidence of paint; paint is not bay availability, a rear-clearance check or
  a finish decision. Both types publish acquisition-stamped OBSERVED events in `base_link`
  with camera provenance and `along_route_valid=false`.
- **Ground plane.** `base_link` is at the rear axle centre, so the floor is
  `z = -rear_axle_height` in that frame. `rear_axle_height` is finite and nonnegative,
  defaults to the sim profile value of 0.052 m, and is tested at 0.052 m and 0.042 m.
  B11b T4 must pass `effective.profile['rear_axle_height']`; B12 must pass
  `perception['rear_axle_height']` (currently 0.042 m).

`landmark_events_test`, `bay_landmarks_test` and `observation_node_test` exercise the
association, paint and ROS interfaces with synthetic images, calibration and TF. This
is sim-only evidence. B11b still needs detector-in-loop evidence with truth off; B12
needs C3 real paint/props and intrinsics/mount, and C5 camera/detector latency and CPU
measurements. See the [B11a plan](../../../docs/development/plans/2026-12-14-b11a-route-landmarks.md).

## Offline evaluation (T8c, D5, sim and replay only until the car)

`evaluate_detector` (installed beside `detect_image`; `evaluation_core` is the library) scores a detector on a
dataset the [generator](../uamc_sim/README.md#detector-dataset-generator-t8c-sim-only) wrote, with no ROS
and no new decode:

- **Detections** come from the node's own `YoloxDetector` (`--mode model`, needs NCNN) or are the labelled
  boxes (`--mode oracle`: perfect detection, which measures the range and light-state steps alone).
- **Range and light state** come from `ObservationPipeline`, the T8b path: the found box is run through a fresh
  pipeline of one frame (no voting) for its known-size range (signs 6 cm, housing 24 cm, the camera model and
  the dataset's `camera.json` transform) and, for a signal head, `read_light_state` on the housing crop.
- **Matching.** A labelled object is found when a detection of the same class overlaps it with IoU of at
  least 0.5 (`--iou`); each detection serves one object; detections that serve none are false positives,
  binned by the distance the frame was set up for. A detection of another class on the object is recorded as
  a confusion. `--alias model_name=our_name` maps a model's class names onto the dataset's (the COCO smoke
  model: `"stop sign=stop,traffic light=traffic_light"`).
- **Output.** One row per object and per false positive (`results.tsv`); `uamc_sim.accuracy_table` turns it into
  the markdown table: recall and precision per class and distance band (0.5, 1.0, 1.5, 2.0 m of true range from
  the rear axle, within 0.25 m), range error of found objects, light-state accuracy (over found housings
  and over all housings), and the plan's provisional hold-out targets stated as met or NOT MET. The sign
  target (90 %) is the recall at 0.5 to 1.5 m per class. The light target (95 %) is today `accuracy_of_found`
  (correct of the found housings) pooled over all distance bands, not only 0.5 to 1.5 m, and it does not count
  a lamp the detector missed; the table also lists `accuracy_of_all` (correct of all labelled housings) beside
  it, and the 2026-12-12 decision is to report both and say which was met (the verdict row in the code still
  judges `accuracy_of_found` only).

`./scripts/dataset.sh evaluate DATASET --mode oracle|model [--detector-params FILE]` runs both; the model's
options are read from the same parameter file `object_detector` uses (`uamc_sim.eval_args`), so the model
evaluated is the model the node would load, including its `strides`. The range and light-state steps run
with the observation node's own values: `--observation-params FILE` (default the installed
`config/observation.yaml`) is turned into `--obs name=value` options by `uamc_sim.eval_args`, and
`pipeline_config_from` (`observation_pipeline.hpp`) maps those names onto `PipelineConfig` for the node
(ROS parameters) and the evaluation alike, so the table judges the light reader and range that run.
Matching is greedy in file order, not best IoU first, which matters only for overlapping objects of one
class. The steps from a trained model to a table are in the
[training README](../uamc_sim/training/README.md#steps-kaggle-one-command-after-the-setup). Tests: `evaluation_core_test` (the objects file,
bands, IoU, found sign range, the three lamp states through the light-state core, a missed sign, a box that is
too loose, a confusion, one detection per object, the results columns).

**Results so far** (a 120-frame generated hold-out, full tables in the
[wiki page](../../../docs/wiki/2026-12-11-t8c-offline-accuracy-sample.md)): with oracle boxes light state 30 of 30 and
known-size range error 2 cm short at 0.5 m to 8 cm short at 2.0 m; with the COCO smoke model parking,
priority and roundabout signs 0 % (no such class), stop 37 % at 0.5-1.5 m, housing found 100 % at 1.0-2.0 m with
light state 30 of 30. The plan's hold-out targets (every sign class 90 % at 0.5-1.5 m, light state 95 %) are
**not met** for signs with that model, which has no class of ours; the light-state figure is met only on
idealised rendered lamps. A YOLOX-nano on our classes is being trained on Kaggle (`scripts/train.sh`, started
2026-12-12, not finished when this was written); its hold-out table and the verdict against both targets are
not recorded yet (pending: T8 hold-out table). No housing is fully in view at 0.5 m, so
that band has no light-state samples.

## Camera model

Lane perception reads `/camera/camera_info` and projects ground points into the
image as captured; it never rectifies a frame. With every `D` entry zero (the
simulator) it is a pinhole camera taken from `P`, as before. With a non-zero
`D` it uses `K` and projects through the distortion model, the same model as
`cv::projectPoints`: `plumb_bob` with 4 or 5 coefficients, or
`rational_polynomial` with 8. Any other model or size is refused, and the lane
observation says why ("Unsupported camera distortion: ..."). The frame id,
image size, stamp skew and acquisition-time transform checks are unchanged. The
course-mark observations share the projection, so they use the same model.

Lane perception projects paired camera paint into a body-relative path.
The [practice launch](../uamc_bringup/README.md) starts lane perception and
stopping assessment. Isolated replay can also recompute the lane observation.

Stopping assessment uses the scan frame at acquisition, the same footprint
and wheelbase as the simulator profile, and the exact requested steering.
The assessment reports swept contact distance separately from nearest
footprint clearance. It checks the newly swept front and flanks, including
the rear-corner sweep during a turn. Invalid, occluded or insufficient
coverage yields unknown. The horizontal 360-degree simulation scan assumes
an obstacle intersects the scan plane and uses positive infinity for an
observed clear ray. Full physical coverage and obstacle observability remain
commissioning checks. The [ROS-free assessment library](../uamc_assessment/README.md)
computes swept geometry. The stopping node owns scan and request freshness,
TF lookup at acquisition time, and assessment provenance.

The shared sample header applies ROS time to source age and steady time to
source advancement. The stopping node, mission and authority each apply it
to their own inputs. See the [interface control document](../../../docs/design/interface-control.md#shared-conventions).

### Route zone and bay coverage (B11b)

With `route_observations` in truth-off Intermediate, the same node publishes
`/perception/zones` (`SOURCE_FUSED`, image header with image and scan references)
and `/perception/bays` (`SOURCE_LIDAR`, scan header and scan reference alone).
Only a full, unobstructed `assess_conflict_region` of the authored rectangle gives
coverage 1 and Clear/Free. A positive return inside gives Occupied even if other
rays are occluded. A missing transform, partial scan or unsupported rectangle is
not free space. The optional camera-object hook still vetoes a clear crosswalk or
conflict patch; it does not require the sign/light model to see people or cars.
Image/scan pairing uses acquisition-time transforms and a maximum 0.20 s skew.
Bays update independently at advancing scan stamps, including rear/side rays; an
unavailable transform gets a bounded retry without changing the source stamp.
Paint is a landmark, not evidence of an empty bay.

The synthetic checks cover whole clear, occlusion, partial positive returns, source
stamps, and refusal without qualifying inputs. Camera geometric coverage is
diagnostic, not authorization; actual sightlines, LiDAR coverage and latency at the
route holds are still for the coordinator's live sim probes. The [verified NCNN
model](../../../docs/wiki/2026-12-13-verified-detector-training.md) has no
pedestrian/car examples and no C3/C5 physical evidence. In simulation pass the
profile's 0.052 m rear axle height for the paint projection; do not reuse that
value as a physical calibration.

## Stopping assessment sources

`stopping_assessment` answers a `/drive/request` whose `source` is a reference source
the `task` parameter's definition ([`uamc_task`](../uamc_task/README.md)) declares,
not only `lane_tracker`.

For physical Qualification commissioning, the opt-in
`allow_unobserved_stopping_corridor` parameter reports any measured contact
in the forward sweep even when part of the sweep is unobserved. If it finds no
contact in an incomplete sweep, coverage remains unknown. See the assessment
library for the horizon reported alongside an unknown result.

## Conflict-area check (Basic)

With `observe_course_marks`, `stopping_assessment` pairs each course-feature image with a scan
(within `course_pair_max_skew_s`) and checks the LiDAR region beyond each mark the camera saw:
the intersection beyond the stop line (`course_intersection_length_m` deep) and the crosswalk
(`course_crosswalk_length_m`), both `course_conflict_region_width_m` wide. It publishes the result
as `ZoneObservation` on `/perception/zones` (T8f-c, the one conflict-area message): one
`ZoneState` per observed area, under the IDs `course_intersection_zone_id` and
`course_crosswalk_zone_id` (required, no default; the Basic scene's `conflict_zones` names them),
`meta.source = lidar`, `meta.inputs` = the image, then the scan. Before T8f-c it published
`CrossingOccupancy` on `/perception/crossing_occupancy`; old recordings keep it.
These numbers, and `max_speed`, have no defaults here: the session's Basic scene is their one
source (T8f-c).
