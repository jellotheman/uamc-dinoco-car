# Camera detection on the Pi 5

Researched 2026-12-10. Nothing here was built or run on the Pi. Evidence tags:
**[SRC]** read in a primary source (URL given), **[INF]** my inference or
arithmetic, **[OPEN]** must be measured on the car.

Question: what is the most practical, CPU-light way to detect traffic signs,
traffic-light state, pedestrians and obstacle vehicles on the Pi 5, fast
enough for 0.2 to 0.5 m/s driving, and how should it be trained and verified?

## 1. Recommendation

1. **Detector:** one small Apache- or BSD-licensed CNN detector (first choice
   YOLOX-nano, second choice YOLO-Fastest v2 or PicoDet-S), trained on our own
   classes, run through **NCNN** from a C++17 node on the CPU. No accelerator
   for now.
2. **Input:** capture 640 x 480, feed the detector about 416 x 320 (a
   non-square input, multiples of 32), at **7 Hz by default** (every second
   camera frame), up to the camera's 14 Hz if the CPU budget allows. Use 2
   NCNN threads so lane, EKF, LiDAR and Nav2 keep their cores.
3. **Traffic-light colour:** the detector finds the light *housing* as one
   class. A classical brightness-and-hue test on the full-resolution crop
   reads the lamp state. Do not train red, yellow and green as three
   detector classes.
4. **Stability:** copy the image header into every detection, vote over
   several frames, and let the mission bind a confirmed detection to a stop
   line using range from LiDAR (pedestrians, vehicles) or known object size
   (signs, lights).
5. **Fallback if the CPU budget fails:** the Raspberry Pi AI HAT+ (Hailo-8L,
   13 TOPS, from $70). **Fallback if the learned detector fails on the car:**
   colour segmentation, shape test and a tiny classifier for the nine signs,
   and the same hue test for lights (section 4).
6. **Do not use Ultralytics YOLO** unless the whole repository (and weights)
   will be public, because of the AGPL-3.0 licence (section 2.2).

## 2. Candidate detectors

### 2.1 Published Pi 5 speed

Qengineering publishes NCNN results on a Raspberry Pi 5 for many detectors.
The numbers are frames per second for inference only (no camera, resize or
post-processing) [SRC
<https://github.com/Qengineering/YoloFastestV2-ncnn-Raspberry-Pi-4>,
<https://github.com/Qengineering/YoloX-ncnn-Raspberry-Pi-4>]. The column is
headed "RPi 5 2900". The page does not say what 2900 means. I read it as a
2.9 GHz overclock, but that is unconfirmed [OPEN]. A stock Pi 5 runs four
Cortex-A76 cores at 2.4 GHz [SRC <https://www.raspberrypi.com/products/raspberry-pi-5/>].
If the label does mean 2.9 GHz, expect about 17% less (2.4 / 2.9) [INF].

| Model (NCNN) | Input | COCO mAP | Pi 5 FPS as published | At stock clock if 2.9 GHz [INF] | Licence |
| --- | --- | ---: | ---: | ---: | --- |
| YOLO-Fastest v2 | 352 x 352 | 24.1 | 78.5 | about 65 | Qengineering code BSD-3 [SRC]. Original repo licence not shown on the page I read [OPEN]. |
| PP-PicoDet | 320 x 320 | 27.0 | 53.7 | about 45 | Apache-2.0 per the task brief. I did not confirm it from the page [OPEN]. |
| NanoDet | 320 x 320 | 20.6 | 43.2 | about 36 | Apache-2.0 per the task brief [OPEN]. |
| YOLOX nano | 416 x 416 | 25.8 | 38.6 | about 32 | Apache-2.0 [SRC <https://github.com/Megvii-BaseDetection/YOLOX>] |
| NanoDet-Plus | 416 x 416 | 30.4 | 30.0 | about 25 | Apache-2.0 per the task brief [OPEN]. |
| YOLOX tiny | 416 x 416 | 32.8 | 17.2 | about 14 | Apache-2.0 [SRC] |
| YOLOv8 nano | 640 x 640 | 37.3 | 20.0 | about 17 | AGPL-3.0 |

YOLOX nano has 0.91 M parameters and 1.08 GFLOPs at 416 [SRC YOLOX README
above]. YOLO-Fastest v2 has 0.25 M parameters and 0.212 GFLOPs at 352
[SRC <https://github.com/dog-qiuqiu/Yolo-FastestV2>].

Ultralytics' own Pi 5 table for the newest model, YOLO26n at 640, FP32,
inference only [SRC <https://docs.ultralytics.com/guides/raspberry-pi/>]:

| Runtime | ms per image | Frames per second [INF] |
| --- | ---: | ---: |
| PyTorch | 299.09 | 3.3 |
| ONNX | 125.99 | 7.9 |
| OpenVINO | 104.55 | 9.6 |
| LiteRT (TFLite) | 123.30 | 8.1 |
| MNN | 91.87 | 10.9 |
| **NCNN** | **67.03** | **14.9** |

That page lists no 320 or 416 result and no YOLOv8n or YOLO11n per-format
row (only a YOLO11n ONNX row at 147.2 ms). I found no published Pi 5 number
for any of these at 320 [SRC web search, 2026-12-10]. Two readings follow:

- NCNN is the fastest of the runtimes Ultralytics measured on this CPU,
  about 1.9 times faster than ONNX Runtime-style ONNX inference [INF from
  the table].
- Cost scales roughly with pixel count, so a 416 x 320 input has 0.32 times
  the pixels of 640 x 640 [INF]. A YOLO-class nano model at that size should
  land near 20 to 30 ms, but this is an estimate and must be measured [OPEN].

### 2.2 Licence

Ultralytics YOLO (v8, 11, 26) is **AGPL-3.0** [SRC
<https://github.com/ultralytics/ultralytics/blob/main/LICENSE>]. Section 13
requires source offered to anyone who interacts with a modified version over a
network. Ultralytics says AGPL use means "publicly releasing the complete
corresponding source code for the entire derivative work", including scripts,
configuration and, where applicable, model weights, and that closed or
non-open R&D needs a paid Enterprise licence [SRC
<https://www.ultralytics.com/license>]. The page does not mention
competitions. Using it is fine only if the team will publish the whole
repository, weights included. The Apache and BSD detectors above avoid the
question, and the cost is slightly lower accuracy per model size.

### 2.3 Runtimes

- **NCNN:** BSD-3-Clause, built for ARM NEON with int8 and multi-core
  scheduling, Linux aarch64 builds listed [SRC <https://github.com/Tencent/ncnn>].
  It has a plain C++ API (`ncnn::Net`, `from_pixels_resize`) and no Python
  dependency. Fastest measured on the Pi 5 in the Ultralytics table above.
- **ONNX Runtime, OpenVINO, LiteRT, MNN:** slower in that table (91 to 126
  ms for YOLO26n at 640). ONNX Runtime is a reasonable second choice if a
  model has no NCNN converter. OpenVINO's gain is mostly on Intel CPUs
  [INF]. I did not read the OpenCV DNN benchmarks. Treat it as untested.
- Model conversion is the only friction: PyTorch to ONNX to NCNN (`onnx2ncnn`
  or `pnnx`) can fail on unusual operators. Pick models with maintained NCNN
  demos (YOLOX, NanoDet, YOLO-Fastest all have them) [INF].

### 2.4 Classical approach for signs (fallback)

Colour segmentation to find candidate squares, a shape test, then a tiny
classifier on a 32 x 32 crop. For the classifier, MicronNet is a published
small sign classifier whose authors report 98.39% test accuracy in PyTorch
on Bosch's sign challenge data [SRC <https://github.com/utkarshg99/bosch-tsr>].
The repo does not name the dataset or give parameter count, so do not read
that figure as applying to our faces [OPEN]. The track's nine faces are a
closed set printed from one PDF [SRC
<https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/trafficsigns.html>],
so a template or small-CNN classifier is plausible. The risk is the
candidate-finding step: a 60 mm face is about 7 to 27 pixels wide at 1 to 3
m (section 6), so thresholds on colour and edges will be fragile under
auto-exposure [INF]. This is why a learned detector is the first choice and
the classical path is the fallback.

## 3. Optional accelerators

| Option | Cost and support | Integration effort [INF] | Verdict |
| --- | --- | --- | --- |
| Raspberry Pi AI HAT+ (Hailo-8L 13 TOPS; Hailo-8 26 TOPS variant) | "From $70"; Pi 5 only; Pi runs Hailo demos through `rpicam-apps` with YOLOv6, YOLOv8, YOLOX and YOLOv5 detection [SRC <https://www.raspberrypi.com/products/ai-hat/>, <https://www.raspberrypi.com/documentation/computers/ai.html>]. Needs 64-bit Raspberry Pi OS Trixie and HailoRT. The older AI Kit is discontinued [SRC same page]. | Medium. Our Pi is Debian 13 [SRC dinoco-vehicle-inspection.md]. We would need HailoRT in the Jazzy container, the PCIe device passed through, a model compiled to Hailo's format, and a C++ wrapper. The Hailo demos target `rpicam` cameras, not a USB webcam, so the ROS node is ours to write. | Upgrade path, not first choice. |
| Coral USB Accelerator | Retailer listing says retired. Official `pycoral` wheels stop at Python 3.9; Jeff Geerling reported install on Debian 12 (Python 3.11) as very difficult [SRC web search 2026-12-10: <https://dev.to/jmolinasoler/google-coral-edge-tpu-on-python-312-ubuntu-2404-what-actually-works-3mmf>, <https://core-electronics.com.au/coral-usb-accelerator.html.md>]. | High. | Reject. |

Published Hailo-8L throughput for YOLOv8 varies widely by source. One
community post reports 121.4 FPS for YOLOv8n at batch 8 on a Pi 5 with
HailoRT 4.19.0 [SRC <https://community.hailo.ai/t/raspberry-pi-5-with-hailo-8l-benchmark/746>].
Batch 8 is not our case (one stream, batch 1). Whatever the real number, an
accelerator would be far faster than we need, so its value is CPU relief,
not speed [INF]. Decide after measuring the CPU share of the NCNN node on
the car (section 7).

## 4. Traffic-light specifics

Facts about the lights: 24 cm tall, three lamps of 4.5 cm, five units (one at
the start, four at the junction), and each light also broadcasts its state
over Wi-Fi UDP, with no packet format given [SRC
<https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html>].

**Why a housing detector plus a colour test.** At 2 m a 4.5 cm lamp is about
8 to 10 pixels across and the 24 cm housing about 41 to 55 pixels tall at 640
x 480 (section 6) [INF]. After downscaling to a 416-wide input, lamps shrink
to about 5 to 7 pixels. A detector must then tell red from yellow from a
handful of pixels, which is hard to train and hard to debug. The housing is a
large, distinctive target, and the lamp state is a simple measurement taken
on the **original-resolution crop** [INF].

**Auto exposure matters.** Published work on traffic lights reports that lamp
pixels over-saturate, so colour is lost and lamps look white and larger than
they are; red can look yellow or white; common remedies use intensity as well
as hue, a circularity test and temporal tracking [SRC web search 2026-12-10:
<https://www.jstage.jst.go.jp/article/ipsjjip/24/2/24_349/_article>,
<https://vbn.aau.dk/ws/files/224024993/main.pdf>]. Our camera runs auto
exposure at 14.2 fps, which suggests exposure-limited output [SRC
camera-driver-and-esc-research.md]. A bright lit lamp against a dim track
can drive auto exposure either way [INF].

**Recommended reading of the state [INF]:**

1. Inside the detected box, split into three vertical zones (check the real
   housing orientation first [OPEN]).
2. For each zone find the brightest blob (V channel), then take hue from the
   **ring around the saturated core**, not from the core itself.
3. Combine hue with *position* (top, middle, bottom lamp) so a washed-out
   red at the top is still red.
4. Report Unknown when the brightness contrast between the zones is low
   (lamp off, glare, or the box is too small).
5. Treat red and yellow as stop, and green as go only after several
   consecutive agreeing frames (section 5.4).

The AD repo supports the hybrid split. It detects a `lights` box and also has classes `green light`, `yellow light` and
`red light` in its class list, and still ships an HSV `LightClassifier` with
brightness-adaptive thresholds and a backup classifier
(`/home/sreer/projects/AD/src/perception/config/sign_params.yaml`,
`.../include/LightClassifier.hpp`). That repo is evidence the 3-class
detector alone was not enough for them. I did not see their accuracy
numbers [OPEN].

**Use the UDP feed as a cross-check, not the only source.** The site gives no
format, port, timing or freshness contract, so it cannot yet be relied on.
BFMC team OPTINX lists a UDP client for traffic-light status next to its
YOLOv8-ONNX detector [SRC <https://github.com/mahatosumit/BFMC_2026>]. If the
UDP stream is confirmed at the event, vision becomes a fallback and a
disagreement check. Do not design around it before the format is known.

## 5. ROS 2 integration

### 5.1 Node structure

- A C++17 `rclcpp` **composable node** `uamc_perception::SignDetector`,
  loaded in the same component container as the camera driver where
  possible. Intra-process transfer avoids copying 640 x 480 frames, but I
  could not read the Jazzy intra-process page (the docs site blocked the
  fetch), and whether `usb_cam`'s `image_transport` camera publisher
  delivers zero-copy to a composed subscriber is untested [OPEN]. Start with
  a normal subscription. A 640 x 480 RGB frame is 0.92 MB, so at 14 Hz the
  copy is about 13 MB/s, which is small [INF].
- Subscribe with a depth-1, best-effort QoS. The detector must run
  **latest-frame-only**: when busy, it drops old frames and never queues.
- Decimate in the callback: process every Nth frame (N = 2 gives about
  7 Hz at 14.2 fps).
- Run inference on a worker thread so the executor stays responsive, and
  publish when the result is ready.
- Resize with NCNN's `from_pixels_resize` straight from the image buffer.
  `usb_cam` with `mjpeg2rgb` already gives `rgb8` [SRC
  camera-driver-and-esc-research.md section 1.2], so use `PIXEL_RGB` and avoid
  an OpenCV conversion.

### 5.2 Output message

`vision_msgs` is available on Jazzy at version 4.3.0 and includes
`Detection2DArray`, `Detection2D`, `ObjectHypothesisWithPose`, `BoundingBox2D`
and `LabelInfo` [SRC <https://index.ros.org/p/vision_msgs/>]. A `Detection2D`
has `header`, `results[]`, `bbox` and an optional tracking `id`, and its
documentation says the header should match the header of the source image
[SRC <https://github.com/ros-perception/vision_msgs/blob/ros2/vision_msgs/msg/Detection2D.msg>].

Recommended split [INF]:

1. **Raw detector output:** `vision_msgs/Detection2DArray` with `class_id`
   strings and scores. Standard tools (rviz, Foxglove, bag inspection) can read
   it. Add `vision_msgs/LabelInfo` once for the class list.
2. **Confirmed objects:** a team message in `uamc_interfaces`, produced by a
   second small node that does voting, ranging and state extraction (below).
   It carries class, stable id, range and bearing in image-time `base_link`,
   light state, confidence, and the source image stamp. This matches the repo's
   rule that consumers check original source age themselves [SRC
   uamc_perception/README.md].

### 5.3 Timestamps

- Copy `msg->header` (stamp and `frame_id`) from the input image into the
  `Detection2DArray` header. Never use `now()`.
- The repo notes that `usb_cam` 0.8.1 stamps wrongly on the apt build (early by
  0 to 1 s) and that the Pi builds a fixed commit [SRC
  camera-driver-and-esc-research.md "Timestamp bug in 0.8.1"]. The detector
  must reject images whose stamp is zero or far from `now()`, as lane
  perception does.
- Publish a second figure for diagnostics, the processing delay (`now()`
  minus image stamp) at publish time. Mission uses stamp age, so a 100 ms
  inference is visible as age rather than hidden.
- Acquisition-to-host delay is already about 36 ms p95 [SRC
  dinoco-vehicle-inspection.md]. Budget for detection result age: 36 ms
  host + decode + 30 to 70 ms inference + vote delay [INF].
- At 0.5 m/s a 0.25 s delay is 0.125 m of travel [INF]. That is acceptable
  for a stop line approach with a margin, but the stop-line trigger distance
  should include speed times result age.

### 5.4 Temporal voting

- The VROOM team (first at BFMC 2024) required a detection in **4 of 6
  consecutive loops** before reacting, which added about 0.3 s +- 0.1 s [SRC
  <https://www.mdpi.com/2075-1702/13/6/514>]. They ran at 10 to 20 FPS on a
  Jetson. At our 7 Hz, 4 of 6 costs about 0.57 s [INF]. Prefer **3 of 5** for
  signs at 7 Hz (about 0.43 s) and 2 of 3 for pedestrian and vehicle
  *presence* because the cost of a missed stop is higher [INF].
- Associate frames by class plus bounding-box overlap (IoU) or centre
  distance. A simple tracker is enough. Do not add a heavy tracker [INF].
- Use hysteresis: enter on N hits and leave only after M consecutive misses,
  so a sign dropping out in glare does not release a stop.
- For lights, vote on the state itself and keep Unknown distinct from Green.
  Never go from red to green on one frame.
- Per-class confidence thresholds: AD used 0.6 to 0.7 for signs and set a
  per-class maximum distance (1.5 m for blocks, 5 m for cars, 3 m for the
  rest) [SRC AD `config/sign_params.yaml`].

### 5.5 Range: binding a 2D detection to the world

Geometry from the repo: camera lens about 235 mm ahead of the rear axle,
205 mm above the floor (163 mm above `base_link`), pitch down about 15 to 30
degrees by eye and not measured; LiDAR plane 175 mm above the floor, about
210 mm ahead of the rear axle [SRC dinoco-vehicle-inspection.md]. Signs sit
about 20 cm up, nearly at camera height [SRC trafficsigns page].

| Object | Range method [INF] | Why |
| --- | --- | --- |
| Pedestrian doll, obstacle vehicle | **LiDAR bearing match.** Convert the box centre column to a bearing with the calibrated camera model, look up the scan at the image stamp, take the nearest return within a few degrees. Fall back to flat-ground geometry from the box bottom edge when no return matches. | Both are solid, ground-standing, at least as tall as the 175 mm scan plane for a car model; the doll's height is not given [SRC otherelements page]. |
| Traffic sign | **Known size.** Range = focal length x 0.06 m / box height in pixels, with the bearing from the box centre. Check against the LiDAR return only if one exists at that bearing. | The face is at camera height, so flat-ground geometry gives no range. The pole is only 12 mm wide [SRC techfest-racetrack.md], so LiDAR may miss it. AD used the same idea: a size-based expected distance and rejecting depth readings more than 3 times off [SRC AD `src/signFastest.cpp`]. |
| Traffic light | Known size from the 24 cm housing height, same formula. | LiDAR plane is below most of the housing. |

Size-range error: a 1 pixel box error on a 14-pixel sign (about 2 m) is about
7%, or about 0.14 m [INF]. This is enough to decide "this sign belongs to the
approach in front of me", not to place a stop line. The mission should bind a
confirmed sign or light to the next stop line along the route (from the course
graph and the lane/stop-mark observations), not use the sign range as the stop
distance. Camera pitch, focal length and distortion must be calibrated before
any of these ranges are trusted [SRC dinoco-vehicle-inspection.md, "revisit
when the mount changes"].

## 6. Pixel sizes and input choice

Pixel size on the image for the objects that matter, computed as
focal length x size / range [INF]. Two focal lengths because the real camera
is not calibrated: **343 px** is the simulation's 1.5 rad horizontal FOV at 640
wide [SRC `ros2_ws/src/uamc_sim/config/profile.yaml`], and **457 px** is an
assumed 70 degree lens placeholder [OPEN]. At 1280 x 720 double everything.

| Object (size) | 0.5 m | 1 m | 1.5 m | 2 m | 3 m |
| --- | ---: | ---: | ---: | ---: | ---: |
| Sign face (60 mm), f = 343 / 457 | 41 / 55 | 21 / 27 | 14 / 18 | 10 / 14 | 7 / 9 |
| Lamp (45 mm), f = 343 / 457 | 31 / 41 | 15 / 21 | 10 / 14 | 8 / 10 | 5 / 7 |
| Housing height (240 mm), f = 343 / 457 | 165 / 219 | 82 / 110 | 55 / 73 | 41 / 55 | 27 / 37 |

Reading [INF]: after a 640-to-416 downscale (factor 0.65) a sign at 1.5 m is
9 to 12 pixels, which is small but within what the nano detectors above are
used for. Signs beyond 2 m will not be reliable, and that is fine for 0.2 to
0.5 m/s since the car needs the sign at about 1 to 2 m. Therefore:

- **Capture 640 x 480.** The camera delivers 14.2 fps at both 720p and 480p
  [SRC dinoco-vehicle-inspection.md], so 720p costs more decode for no extra
  rate. If real signs prove too small, crop the upper-middle region at native
  resolution instead of feeding more pixels to the whole frame [INF].
- **Input about 416 x 320**, letterboxed from 640 x 480. Measure 352 x 288 and
  480 x 384 as well [OPEN].
- Signs sit near horizon height and pedestrians and cars lower, so a crop
  saves little; the full frame is the safe default [INF].

## 7. CPU budget

All numbers below are estimates to be replaced by measurement on the car [OPEN].

- Camera and decode: OpenCV read plus resize took about 15% of one core in an
  eight-second probe [SRC dinoco-vehicle-inspection.md].
- Detector cost per frame: a YOLOX-nano class model gets 38.6 FPS (about 26
  ms) at 416 x 416 with four threads, or about 32 FPS (31 ms) at stock clock
  if the "2900" label is an overclock [SRC Qengineering, derating by INF].
  With 416 x 320 input (0.77 times the pixels) about 24 ms; with only 2
  threads and contention from the other nodes, assume **40 to 60 ms** [INF].
- At 7 Hz, 50 ms per frame is 0.35 core-seconds per second, about 9% of the
  Pi's four cores. At 14 Hz it is about 18% [INF].
- Add the colour test and voting (under 1 ms to a few ms on a small crop)
  and the image copy and conversion: about 0.05 to 0.1 core [INF].
- **Estimated share: about 0.3 to 0.5 of one core at 7 Hz, 0.6 to 1.0 core at
  14 Hz**, leaving most of four cores for LiDAR, EKF, Nav2 costmap and lane
  perception [INF]. The unknown is how heavy the rest of the stack is, and
  memory bandwidth contention.
- Check: run the full stack with the detector at 7 Hz and 14 Hz; record `top`
  per process, detection age p95 and the lane observation age, and confirm
  lane perception and the mission freshness limit (0.35 s) are not degraded
  [SRC camera-driver-and-esc-research.md]. If lane age rises, drop the
  detector to 5 Hz or move to the AI HAT+.
- Set the detector's nice level above the lane node's. Lane steering is the
  safety-critical loop, signs are not [INF].

## 8. How BFMC teams did it

| Team or source | Detector and hardware | Notes |
| --- | --- | --- |
| VROOM, Aristotle University of Thessaloniki, 1st place BFMC 2024 [SRC <https://www.mdpi.com/2075-1702/13/6/514>] | YOLOv9-c for signs and lights, trained on about 10,000 in-house images per class, on a **Jetson Orin NX 16 GB** (replaced the Pi 4). 50 to 100 ms latency. | Left the Raspberry Pi, so not a Pi 5 data point. Voting 4 of 6 loops. Pedestrians by pose estimation, vehicles by segmentation. |
| OPTINX (BFMC 2026) [SRC <https://github.com/mahatosumit/BFMC_2026>] | YOLOv8-nano ported to ONNX Runtime on a Raspberry Pi 5, 640 training size. | README lists runtime latency benchmarking as unfinished and gives no FPS. UDP client for light status. A search snippet of a related fork claimed 19 to 25 FPS, but I could not find it in the README I read, so I do not use it. |
| danadascalescu00 BFMC repo [SRC <https://github.com/danadascalescu00/BoschFutureMobilityChallenge>] | YOLO for semaphore and person, custom ROS nodes. | No hardware or FPS stated. |
| Simon Li AD repo (local, `/home/sreer/projects/AD/src/perception`) | **YOLO-Fastest v2 on NCNN at 352 x 352** (`src/yolo-fastestv2.cpp`, model files about 0.5 MB), and YOLOv8n via TensorRT on a Jetson Orin Nano (`scripts/trt_export.py`). 13 object classes plus separate HSV light classifier. Range from a RealSense depth image, with a size-based sanity check. | Closest design to our plan, minus the depth camera. Confidence thresholds 0.6 to 0.7 and per-class distance limits. Single frame counters (`counter_thresholds` all 1), so no voting in the config I read. |

The pattern: strong teams moved to Jetson-class GPUs; teams on a Pi use a
small detector (NCNN or ONNX) and keep it simple. There is no published Pi 5
BFMC frame-rate I could cite [OPEN].

## 9. Data

### 9.1 Public datasets

Roboflow Universe has BFMC-labelled sign and light sets, found through search
snippets only, because Roboflow pages returned HTTP 403 to my fetches [SRC
web search 2026-12-10]:

| Dataset | Notes |
| --- | --- |
| Sign Detection For Bosch Event <https://universe.roboflow.com/object-dectection-bt6rg/sign-detection-for-bosch-event-8ignw> | CC BY 4.0 per the listing. No description. |
| Traffic Light Recognition Bosch <https://universe.roboflow.com/abhiroop-ajith/traffic-light-recognition-bosch> | CC BY 4.0; 9 classes including lamp colours and two speed signs. |
| Signals Bosch <https://universe.roboflow.com/laneandsignals/signals-bosch> | Listing shows 8 images. |
| BFMC traffic-sign sets <https://universe.roboflow.com/bangthe/bfmc-traffic-sign-5yiej>, <https://universe.roboflow.com/eduard-ybxyf/bfmc-traffic-sign-detection>, <https://universe.roboflow.com/bfmc-kpvwq/traffic-sign-tubaf-robotik> | Sizes and licences not read. |

The Bosch challenge's sign set and scale differ from TechFest's nine faces
and our camera, so the sets may not match our classes or our viewpoint
[INF]. Use them only after checking class names against the TechFest PDF,
the licence (CC BY needs attribution), and a visual sample. Treat them as
extra negatives and look-alikes, not as the training set [INF].

### 9.2 Synthetic data from Gazebo

- Place the printable faces from the official PDF [SRC
  <https://avishkar-13.github.io/techfest-racetrack-docs/_downloads/09e0ff97de6a68afe779c5ccceca3c05/TrafficSign.pdf>]
  as textures on 60 mm faces at 20 cm height, with the pole and base from
  the official STL files [SRC techfest-racetrack.md].
- Randomise lighting, exposure, sign pose and distance (0.4 to 3 m), floor
  texture, background clutter, motion blur, JPEG quality and colour balance.
  Domain randomisation lets a detector trained only on simulated images work
  on real ones in the original robotics study [SRC
  <https://arxiv.org/abs/1703.06907>]. That result is for grasping, so it
  supports the method, not our accuracy [INF].
- The simulated camera should match the real one: 640 x 480, field of view
  and JPEG artefacts (add JPEG compression to rendered frames). Re-render with
  the real intrinsics once measured. Whether the Gazebo camera sensor can
  render textured sign faces headlessly (the simulator runs server-only, per
  the A6-sim commit log) has not been checked [OPEN].
- Include hard cases on purpose: partly hidden signs, signs at oblique angles,
  lights at 1 to 3 m, lights off and glare, pedestrians partly behind a sign,
  and **no-object background frames**.

### 9.3 How many real images

Ultralytics' general guide asks for at least 1,500 images and 10,000 labelled
instances per class, 0 to 10% background images, and variety in time of day
and lighting [SRC <https://docs.ultralytics.com/yolov5/tutorials/tips_for_best_training_results/>].
That is for training from scratch. VROOM used about 10,000 images per class
[SRC mdpi above]. Our plan [INF, a judgement not a measured value]:

- **Sim:** 3,000 to 10,000 randomised frames covering about 13 classes (9
  signs, traffic-light housing, pedestrian, vehicle, perhaps ramp/tunnel
  marker) as pretraining.
- **Real:** about **100 to 300 labelled real images per class**, collected by
  driving the car (or pushing it) past the printed signs, lights, doll and a
  model car on the real track in different light (morning, midday, with the
  venue's lamps), at several distances. Save images from the actual camera
  mode with the actual exposure setting. Fine-tune the sim-pretrained model
  on these.
- **Hold-out:** at least 50 real images per class from a **separate session**
  (another day or lighting) that is never used for training, to measure the
  domain gap honestly.
- Collect first, label later, so the capture list can start on the next
  physical session. Use any label tool that writes COCO or YOLO text.

**Domain gap, expected [INF]:** sim textures are flat and sharp, the real
camera shows MJPEG blocking, auto-exposure swings, colour shifts, lens
distortion, print gloss and finger-height-scale clutter around the track. The
real fine-tune set exists to close that gap.

## 10. Verification plan, sim first then real

Run the checks in `docs/guides/testing.md` that match the files touched
(`./scripts/test-ros.sh`, `./scripts/test-sim.sh`, `./scripts/test-replay.sh`).

1. **Offline detector, no ROS:** per-class precision and recall on the
   hold-out set, **split by distance bin** (under 1 m, 1 to 2 m, over 2 m) and
   by lighting. Record the confusion matrix, particularly stop vs
   no-entry vs priority, and red vs yellow.
2. **Speed on the Pi:** per-frame inference time p50 and p95 for 320, 352 and
   416 inputs, with 2 and 4 threads, with and without the rest of the stack
   running. Record CPU use and temperature over ten minutes (throttling).
3. **Sim closed loop:** the car approaches each sign, light, doll and model car
   in Gazebo. Pass criteria: confirmed detection by the required distance,
   correct class, no confirmed detection on empty track, mission stops at the
   right line. Use `./scripts/test-sim.sh quick` for the gate [SRC AGENTS.md].
   Simulation proves the integration and logic, not real accuracy.
4. **Replay:** record real camera streams, and replay them through the same
   detector node with `./scripts/test-replay.sh`. Results must be
   deterministic given the same model and frames [INF], so thresholds can be
   tuned offline.
5. **Real, stationary:** car on blocks or held still, signs and lights placed
   at 0.5, 1, 1.5, 2 m. Record detections, class, range error against a tape
   measure, and result age.
6. **Real, moving at low speed with the actuator disabled or supervised:** push
   or drive past at 0.2 m/s then 0.5 m/s. Count missed signs, false stops per
   minute on a loop with nothing placed, and flicker in light state. These
   physical runs follow the supervised commissioning rules in `AGENTS.md`.
7. **Acceptance numbers are not set by this note.** Choose targets (recall at
   a distance, false stops per run, age p95) with the design requirements and
   record them before the real session [OPEN].

Passing sim, replay or CI does not establish physical readiness [SRC
`AGENTS.md`].

## 11. Open items

1. Measure real camera focal length, FOV, distortion and mount pitch.
2. Measure NCNN inference time on the car for 2 candidate detectors at 3
   input sizes, with the full stack running.
3. Confirm the "RPi 5 2900" meaning, and the NCNN licence status of
   YOLO-Fastest v2, NanoDet and PicoDet from their own repositories.
4. Test whether the composable node can receive zero-copy frames from
   `usb_cam`.
5. Get the UDP traffic-light format, or confirm it is not provided.
6. Photograph the real housing: lamp order, lamp spacing, brightness under the
   Lenovo camera's auto-exposure, and whether a fixed exposure helps.
7. Decide whether the repository will be public (affects any Ultralytics use).
8. Check sizes and licences of the Roboflow BFMC sets (pages blocked fetches).

## 12. Sources

- Track: <https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/trafficsigns.html>,
  <https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/otherelements.html>,
  <https://avishkar-13.github.io/techfest-racetrack-docs/data/racetrack/arena.html>
  (arena: 1.6 m rolls, 2 cm normal lines; no lighting data on that page).
- Pi 5: <https://www.raspberrypi.com/products/raspberry-pi-5/>
- Benchmarks: <https://docs.ultralytics.com/guides/raspberry-pi/>,
  <https://github.com/Qengineering/YoloFastestV2-ncnn-Raspberry-Pi-4>,
  <https://github.com/Qengineering/NanoDetPlus-ncnn-Raspberry-Pi-4>,
  <https://github.com/Qengineering/YoloX-ncnn-Raspberry-Pi-4>
- Models: <https://github.com/Megvii-BaseDetection/YOLOX>,
  <https://github.com/dog-qiuqiu/Yolo-FastestV2>,
  <https://github.com/PaddlePaddle/PaddleDetection/tree/release/2.8.1/configs/picodet>
  (PicoDet-S 320 on Snapdragon 865 is 9.56 ms, a phone, not a Pi),
  <https://github.com/Tencent/ncnn>
- Licence: <https://github.com/ultralytics/ultralytics/blob/main/LICENSE>,
  <https://www.ultralytics.com/license>
- Accelerators: <https://www.raspberrypi.com/products/ai-hat/>,
  <https://www.raspberrypi.com/documentation/computers/ai.html>,
  <https://community.hailo.ai/t/raspberry-pi-5-with-hailo-8l-benchmark/746>
- BFMC: <https://www.mdpi.com/2075-1702/13/6/514>,
  <https://github.com/mahatosumit/BFMC_2026>,
  <https://github.com/danadascalescu00/BoschFutureMobilityChallenge>,
  <https://github.com/utkarshg99/bosch-tsr>
- ROS: <https://index.ros.org/p/vision_msgs/>,
  <https://github.com/ros-perception/vision_msgs/blob/ros2/vision_msgs/msg/Detection2D.msg>
- Training: <https://docs.ultralytics.com/yolov5/tutorials/tips_for_best_training_results/>,
  <https://arxiv.org/abs/1703.06907>
- Local: `docs/reference/techfest-racetrack.md`,
  `docs/reference/camera-driver-and-esc-research.md`,
  `docs/reference/dinoco-vehicle-inspection.md`,
  `ros2_ws/src/uamc_perception/README.md`,
  `/home/sreer/projects/AD/src/perception/` (config, `src/signFastest.cpp`,
  `src/yolo-fastestv2.cpp`, `include/LightClassifier.hpp`)
