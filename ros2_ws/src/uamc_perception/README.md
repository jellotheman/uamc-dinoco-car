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
and the crosswalk: `colour` (default) is the rehearsal paint above, `white` is the
competition paint. Both fill the same `CourseMarkings` (`observe_course_markings`, one
output struct and one `/perception/course_features` message); the paint is a second
implementation behind it, chosen per run, so Qualification, the old Basic and old
recordings are unchanged. Sim and replay evidence only, until C3 captures real paint.

The white detector samples the same ground grid (1 cm, through the shared
`GroundProjection` and camera model, forward 0.40 to 1.50 m) and treats a ground sample
as white when every channel is at least `lane_min_brightness` (145) and the channels
differ by at most 50. A row is *wide* when its white, ignoring runs under 5 cm (lane
lines, a dashed centre line), reaches across 75 % of the 0.35 m lane (and not more than
0.34 m) and is at least 20 % of its extent, so a doll standing on a crosswalk still
leaves its stripes readable. Consecutive wide rows form a band 2 to 10 cm deep.
- **Stop line:** a band with no other chunky white within 4 to 15 cm either side and
  whose far side is in view; a lone bar near the far limit is left undecided, since the
  next stripe of a crosswalk could be just beyond it. A stop line is reported down to
  0.41 m, like the colour mark.
- **Crosswalk:** two or more bands, 2 to 12 cm apart, with pitches within a factor 1.4
  (the real crosswalk's 3 cm stripes and 4 cm gaps are inside this; C3 checks the range
  at which they resolve).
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
`route_start_id`, `route_via` and `route_to` are given and the matcher's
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
by brightness and hue in the housing crop) reads this topic, and T8c (dataset generator,
Colab notebook, offline evaluation) trains and measures the model. Light state is not a class.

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
faces and the overlay's free-form `signs[].type`; the simulator draws only four of them today
(`stop`, `roundabout`, `parking` and a `yield` triangle standing in for `priority`; T8c decides
whether the dataset renames or aliases it). `obstacle_car` plus a LiDAR range is the camera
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
full detector over a fixture backend); `detector_node_test` (domain 79: idle with no model,
failing or throwing loaders, an unreadable class list, header and stamp copying, class names
and pixel boxes, latest-frame-only, rate pacing, zero stamps, wrong tensor shape);
`ncnn_backend_test` (NCNN builds only: a weightless network shows channel order, RGB swap, mean
and norm, threads, the Focus layer, missing and invalid files).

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

## Stopping assessment sources

`stopping_assessment` answers a `/drive/request` whose `source` is a reference source
the `task` parameter's definition ([`uamc_task`](../uamc_task/README.md)) declares,
not only `lane_tracker`.
