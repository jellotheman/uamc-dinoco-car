# AD reference implementation study

Studied 2026-12-10 at AD commit cb73d5ad (Simon Li's `AD` repository, a Bosch
Future Mobility Challenge entry written for ROS 1 Noetic). Read-only study.
AD was cloned at `/home/sreer/projects/AD` and was not modified. This page
is a reference for Increments 3 to 5 (Intermediate Heat, Semifinal, Grand
Finale; see the [event mapping](../design/README.md#event-mapping)). It does
not change any UAMC requirement.

**Citation format.** `AD@cb73d5ad:path:line`. Paths are relative to the AD
repository root. Line numbers are those of commit cb73d5ad. Anything marked
"not verified" could not be confirmed from the clone.

**Jargon used below.**
Dead reckoning means estimating position by adding up motion
(wheel speed, steering, heading) with no outside position fix.
Landmark relocalization means correcting that estimate whenever a
sensor sees something whose true map position is known.
A "state machine" here means code that holds one named mode at a time and
switches modes on events. MPC (model predictive control) means solving a short
optimisation every control step to choose steering and speed along a
reference path. IPM (inverse perspective mapping) means warping the camera
image into a top-down view of the road.

## Contents

1. [Findings that matter most](#1-findings-that-matter-most)
2. [Architecture and behaviour logic](#2-architecture-and-behaviour-logic)
3. [Route planning and localization](#3-route-planning-and-localization)
4. [Perception](#4-perception)
5. [Parking](#5-parking)
6. [Control](#6-control)
7. [Quality, lessons and licences](#7-quality-lessons-and-licences)
8. [Mapping to Increments 3, 4 and 5](#8-mapping-to-increments-3-4-and-5)
9. [What this study did not verify](#9-what-this-study-did-not-verify)

## 1. Findings that matter most

1. **AD's route following does not depend on a live position device.** The
   arena position service (the "traffic server") is read once, at start-up,
   to set the start pose
   (`AD@cb73d5ad:src/control/src/Utility.cpp:131-150`,
   `AD@cb73d5ad:src/control/src/TrafficClient.cpp:427`). During the run the
   car dead-reckons from the wheel encoder, steering command and IMU yaw
   (`AD@cb73d5ad:src/control/src/Utility.cpp:846-880`,
   `AD@cb73d5ad:src/control/include/Utility.hpp:246-256`). Dead-reckoning
   drift is cancelled by three landmark corrections: detected signs at known
   map positions, stop lines at intersections, and the lane's lateral offset
   (`AD@cb73d5ad:src/control/src/Controller.cpp:742-791`, `:793-830`,
   `AD@cb73d5ad:src/control/src/Utility.cpp:529-638`). This is the pattern to
   copy for a car with no external localization. It also needs a hand-surveyed
   landmark table, which AD hard-codes for the BFMC arena
   (`AD@cb73d5ad:src/utils/include/utils/constants.h:148-336`).
2. **AD's behaviour code is a flat enum with blocking helper loops, not a
   reusable state machine.** The 13-value `STATE` enum has at least five
   states that do nothing or are never entered (section 2.2). Most behaviours
   (stop sign, traffic light, pedestrian wait, parking) are `while` loops
   that block the control loop (`AD@cb73d5ad:src/control/src/Controller.cpp:301-309`,
   `:543-576`, `:694-740`). Copy the ideas, not the structure.
3. **Roundabout, priority sign, crosswalk and no-entry sign have no
   behaviour in AD.** They are only landmarks for relocalization and
   path-attribute labels. The car follows its pre-planned path and does not
   yield or merge (`AD@cb73d5ad:src/control/src/Controller.cpp:1356-1425`).
   Do not look to AD for REQ-ROUTE-03.
4. **Parking is open-loop and hard-coded.** The bay is chosen from a
   hard-coded list; the maneuver is a three-stage reverse S-curve that ends
   on a yaw-angle or distance threshold, and there is no final pose check
   against the bay (`AD@cb73d5ad:src/control/src/Controller.cpp:310-420`).
   It targets parallel bays only. Its stage structure is worth copying; its
   constants are not portable.
5. **AD's perception assumes a depth camera.** Every detection's range comes
   from an Intel RealSense aligned depth image
   (`AD@cb73d5ad:src/perception/include/Perception.hpp:110`,
   `AD@cb73d5ad:src/perception/include/SignFastest.hpp:479`). The UAMC car
   has a USB webcam and an RPLIDAR C1. Detector code ports; range estimation
   does not.
6. **Detector: Ultralytics YOLOv8-family model run through TensorRT on a
   Jetson Orin Nano GPU.** Only the weights ship in the repo
   (`AD@cb73d5ad:src/perception/models/trt/`). They are AGPL-3.0 by their
   embedded metadata, so they are a licensing hazard. The Raspberry Pi 5
   has no CUDA; AD's CPU path is the 352 by 352 YOLO-FastestV2 model on NCNN
   (`AD@cb73d5ad:src/perception/src/yolo-fastestv2.cpp:21-22`).
7. **Lane detection does not steer AD.** The lane detector only feeds
   position and heading corrections and the stop-line distance. Steering
   comes from MPC tracking the planned graph path
   (`AD@cb73d5ad:src/control/src/Controller.cpp:1289-1324`).
8. **Overtaking is done by editing the reference path**, not by a separate
   controller: the path ahead is shifted sideways with a ramp-in and
   ramp-out (`AD@cb73d5ad:src/control/include/PathManager.h:259-422`,
   `AD@cb73d5ad:src/control/src/Controller.cpp:990-1207`). The decision
   logic is a reusable checklist. Everything is BFMC-lane-geometry specific.
9. **Licence.** Root `LICENSE` is the unfilled Apache-2.0 template (no named
   copyright holder), every `package.xml` says `TODO`, and a bundled ALGLIB
   copy is GPL (section 7.3). Treat AD as ideas to re-implement, not code to
   copy, unless the owner confirms terms in writing.

## 2. Architecture and behaviour logic

### 2.1 Packages, processes and topics

AD is a catkin workspace under `src/`
(`AD@cb73d5ad:README.md:44-56`). The packages that matter:

| Package | Role | Where |
| --- | --- | --- |
| `control` | The one real-time program (`controller`): state machine, MPC, path following, object tracking, relocalization, camera threads | `AD@cb73d5ad:src/control/src/Controller.cpp` (1844 lines) |
| `planning` | A library, not a node, in the current code: GraphML load, Dijkstra, spline, speed profile | `AD@cb73d5ad:src/planning/src/` |
| `perception` | Header-only detectors compiled into `controller` (plus standalone nodes for tests) | `AD@cb73d5ad:src/perception/include/` |
| `utils` | Custom messages (`Sign`, `Lane3`, ...), services, and `constants.h` (the hard-coded map) | `AD@cb73d5ad:src/utils/` |
| `communication`, `gui`, `persistence` | TCP link to a PyQt dashboard; SQLite for camera and graph parameters | `AD@cb73d5ad:src/communication/`, `AD@cb73d5ad:src/gui/` |
| `localization` | robot_localization EKF config and plots, off by default | `AD@cb73d5ad:src/localization/config/ekf.yaml` |

**Single process.** `main()` builds the camera and perception threads
(`Perception::CameraNode`), the planner and the state machine in one
process, then runs the state machine on the main thread with a four-thread
async spinner
(`AD@cb73d5ad:src/control/src/Controller.cpp:1799-1840`). Camera frames,
lane detection and sign detection run on their own threads and hand results
over through atomic "latest message" slots
(`AD@cb73d5ad:src/perception/include/Perception.hpp:27-62`, `:335-370`).
Few things go over ROS topics: `/camera/color/image_raw`, `/camera/depth/...`,
`/gps`, `/odometry/filtered` (only with `ekf:=true`), and
services `/goto_command` and `/set_states`
(`AD@cb73d5ad:src/control/src/Controller.cpp:56-57`,
`AD@cb73d5ad:src/localization/config/ekf.yaml`). The README's wording that
localization "employs robot_localization" is not what a real run does: the
launch default is `ekf:=false` (`AD@cb73d5ad:src/control/launch/controller.launch:3`).

**Control rate.** The loop runs at `1/T` with `T = 0.1 s` from the MPC
config, so 10 Hz
(`AD@cb73d5ad:src/control/src/Controller.cpp:55`,
`AD@cb73d5ad:src/planning/scripts/config/mpc_config35.yaml`).

**Hardware (from the README and launch files).** Jetson Orin Nano,
RealSense colour plus depth at 640 by 480, 30 fps, an STM32 board for motor,
servo, encoder and IMU over serial
(`AD@cb73d5ad:README.md:190`,
`AD@cb73d5ad:src/perception/include/Perception.hpp:110-111`,
`AD@cb73d5ad:src/control/include/Sensing.h:259-263`). The serial protocol is
line-based text frames such as `@7:pitch;yaw;calib...;;\r\n`
(`AD@cb73d5ad:src/control/include/Sensing.h:82`, `:151`).

### 2.2 The behaviour state machine

**Location and structure.** One class, `StateMachine`
(`AD@cb73d5ad:src/control/src/Controller.cpp:42`), holds an integer
`state` and runs one big `if/else if` chain inside `run()`
(`AD@cb73d5ad:src/control/src/Controller.cpp:1346-1790`). The enum and its
name table live in the shared constants header
(`AD@cb73d5ad:src/utils/include/utils/constants.h:75-100`). There is no
class hierarchy, no transition table and no per-state object.

| State | What it does | Line |
| --- | --- | --- |
| `INIT` | Waits for Start (dashboard) or starts at once | `Controller.cpp:1595` |
| `MOVING` | The main driving state. Every tick: solve MPC, check intersection, run the sign, light, parking and car checks, relocalize | `:1356-1425` |
| `APPROACHING_INTERSECTION` | Only prints. Never entered | `:1426` |
| `LANE_FOLLOWING` | Only prints. Never entered | `:1428` |
| `WAITING_FOR_STOPSIGN` | Stops, then back to `MOVING`. Never entered (stop-sign wait is done inline) | `:1430` |
| `WAITING_FOR_LIGHT` | Same | `:1433` |
| `PARKING` | Drive to bay start, run hard-coded maneuver, fix x offset | `:1438-1566` |
| `PARKED` | Wait `stop_duration` | `:1568` |
| `EXITING_PARKING` | Reverse hard-coded maneuver, then re-find path index | `:1576-1592` |
| `INTERSECTION_MANEUVERING` | Only prints. Never entered | `:1593` |
| `DONE` | Stop the car | `:1603` |
| `KEYBOARD_CONTROL`, `TESTING` | Developer tools | `:1608`, `:1734` |

Evidence that stop-sign, traffic-light and crosswalk handling is not in
states: `MOVING` calls `check_intersection()`, `check_light()` and
`check_car()` inline, and each can block for seconds
(`AD@cb73d5ad:src/control/src/Controller.cpp:1358-1415`). Only five
states are meaningful: `INIT`, `MOVING`, `PARKING`, `PARKED` and
`EXITING_PARKING`, plus `DONE`.

**Transitions.** `INIT` to `MOVING` on Start
(`Controller.cpp:274-285`), `MOVING` to `PARKING` when a park sign is
detected within 1 m and its measured range roughly matches the expected
distance to the known sign (`Controller.cpp:1367-1412`),
`PARKING` to `PARKED` to `EXITING_PARKING` to `MOVING`, `MOVING` to `DONE`
when within tolerance of the final waypoint and past 90 percent of the path
(`Controller.cpp:1420-1422`). A Stop command forces `INIT`
(`Controller.cpp:274-285`).

### 2.3 How each situation is handled

| Situation | What AD does | Evidence |
| --- | --- | --- |
| Intersection and stop sign | The planner tags the path with the intersection pose list; each intersection has one associated sign slot whose type is unknown (`NONE`) until the camera has seen it enough times. On reaching the intersection (within 0.37 m, heading within 30 degrees) a `STOPSIGN` triggers a fixed 1 s stop; any other sign, or no sign, drives through. A missed intersection is declared when the target index is 1 m of path past it | `Controller.cpp:422-541`, `GroundTruth.h:68-146`, `tunable_params.yaml:37`, `:50` |
| Priority, no-entry, roundabout sign | Used as relocalization landmarks only. No yield or merge behaviour | `Controller.cpp:581-620` |
| Crosswalk | Slower reference speed on crosswalk path points; the car stops for a pedestrian detected within 0.75 m ahead of the path, polled every tick in every state | `PathUtils.cpp:86-101`, `Controller.cpp:694-740`, `tunable_params.yaml:53-54` |
| Pedestrians | Tracked in world frame with a Kalman filter; stop-and-wait loop in 0.2 s steps | `Tracking.h:369-381`, `:513`, `Controller.cpp:694-740` |
| Traffic light | If the next intersection's slot is a light, and a tracked light seen in the last 0.5 s within 0.75 m is red or yellow, stop and wait up to 7.53 s for green (then go anyway). The colour comes from a small HSV classifier on the detector crop. `has_light: false` disables the UDP light feed | `Controller.cpp:543-576`, `LightClassifier.hpp:28-120`, `tunable_params.yaml:55` |
| Roundabout | A path attribute only. The search window for the nearest path point is sized to one roundabout circumference (3.95 m) so the car cannot jump laps | `PathManager.h:45`, `:463-494` |
| Highway | Path attribute: reference speed times 1.33, a separate overtaking allowance, and different lane-correction rules. Highway entry and exit signs are landmarks | `PathUtils.cpp:86-101`, `Controller.cpp:640-676`, `tunable_params.yaml:48` |
| Parking | Section 5 | |
| Overtaking | Section 2.4 | |
| Emergency stop | A depth-image patch in front of the car; if the nearest point is under 447 mm and enough pixels are close, the sign message carries a sentinel row and the controller halts until clear | `SignFastest.hpp:244-296`, `sign_params.yaml:17`, `Controller.cpp:678-692` |

### 2.4 Overtaking and moving vehicles

`check_car()` (`AD@cb73d5ad:src/control/src/Controller.cpp:990-1207`) is a
long checklist that ends in either "edit the path" or "stop":

1. Take tracked cars with enough accumulated confidence and a recent
   detection; the nearest in the car's own lane and the nearest in the
   adjacent lane are found by measuring distance to the path and to the path
   shifted one lane sideways (`:1033-1099`).
2. Reject the pass if the lane line is solid (path attribute must be
   dotted, dotted crosswalk or highway), if the lane is not the same type at
   the end of the pass, if the relative speed is under a threshold, or if an
   adjacent-lane car is inside the pass distance (`:1146-1170`).
3. Compute the pass length from relative speed, then call
   `PathManager::change_lane` to shift the waypoints sideways with ramps
   and densify the points (`:1172-1195`,
   `AD@cb73d5ad:src/control/include/PathManager.h:259-422`).
4. If a pass is not allowed and the car ahead is closer than the tailing
   distance, stop for 2 s (`:1197-1205`).

It uses tracked car speed from a Kalman filter
(`AD@cb73d5ad:src/control/include/Tracking.h:369-381`). While an overtake
is active, lane-based position correction is held off
(`AD@cb73d5ad:src/control/src/Utility.cpp:561`). Typical numbers are tuned
for BFMC cars and lanes (`LANE_OFFSET`, `CAR_LENGTH`,
`min_dist_to_car: 0.34`). The vehicle detections are independent of any
sign, so this part is the most reusable idea for Increment 5.

## 3. Route planning and localization

### 3.1 Loading the graph

`Track::read_graph()` parses a GraphML file with TinyXML2 into a Boost
adjacency-list directed graph
(`AD@cb73d5ad:src/planning/src/map/Track.cpp:32-115`). It reads only node
keys `d0` (x), `d1` (y) and `d2` (an integer attribute), plus edge
source/target. The edge key `d3` ("dotted") that appears in the file is
ignored (`Track.cpp:96`, `AD@cb73d5ad:src/planning/src/persistence/track.graphml:1-8`).
The attribute enum (`Track.hpp:19`) is: normal, crosswalk, intersection,
one-way, highway-left, highway-right, roundabout, stop-line, dotted, dotted
crosswalk, fog, tunnel, ramp.

The file AD ships (`track.graphml`) has 536 nodes and 580 edges, a densified
and re-labelled variant of the official BFMC graph; the UAMC reference counts
505 node IDs in the published graph
(`docs/reference/techfest-racetrack.md`, "Digital route graph"). The team
therefore cannot reuse AD's `track.graphml` for the TechFest layout, but the
approach (add an attribute column to every node) transfers.

### 3.2 Path search

- A "run" is an ordered list of node IDs in `runs.yaml`
  (`AD@cb73d5ad:src/planning/src/persistence/runs.yaml:1`, loaded in
  `AD@cb73d5ad:src/planning/src/PathPlanner.cpp:86-107`), or a list of
  map clicks from the GUI snapped to the nearest nodes
  (`PathPlanner.cpp:23-46`).
- Between each consecutive pair of waypoints, Boost Dijkstra with
  straight-line edge length as the cost
  (`AD@cb73d5ad:src/planning/src/PathPlanner.cpp:109-136`,
  `AD@cb73d5ad:src/planning/src/map/Track.cpp:184-232`).
- The start point is either a node chosen by distance and heading, or a
  temporary vertex inserted at the current position and connected to the
  heading-compatible nearest node, then removed after planning
  (`PathPlanner.cpp:48-72`, `Track.cpp:253-279`). Heading comes from the
  first outgoing edge only (`Track.cpp:160-173`), which is fragile at
  junctions.
- No turn penalties, no one-way or legality checks beyond edge direction,
  and failure is `exit(1)` (`PathPlanner.cpp:124-127`).

### 3.3 From sparse nodes to a drivable path

1. Cumulative chord length is the parameter `t`; two ALGLIB penalised
   regression splines fit `x(t)` and `y(t)` through all path nodes with
   default smoothing 0 (`AD@cb73d5ad:src/planning/src/utils/SplineUtils.cpp:13-64`,
   `AD@cb73d5ad:src/planning/include/utils/SplineUtils.hpp:19`).
2. Each segment is resampled by arc length (trapezoid integration and
   bisection) so points are equally spaced in distance; density is
   `1 / (v_ref * T)` points per metre, with crosswalk segments denser and
   highway segments sparser (`SplineUtils.cpp:92-145`).
3. Each sample gets position, tangent heading, normal, curvature and the
   source attribute (`SplineUtils.cpp:133-143`).
4. A speed column is added: highway times 1.33, crosswalk divided by 1.5, a
   linear ramp from zero over the first second
   (`AD@cb73d5ad:src/planning/src/utils/PathUtils.cpp:86-120`).
5. The controller unwraps heading jumps (`PathManager.h:552-575`), builds the
   intersection list by walking the path
   (`PathManager.h:100-205`), and finds progress with a windowed nearest-point
   search that only moves forward, widened to one roundabout circumference
   (`PathManager.h:463-516`).

The speed-in-the-path idea is directly relevant to REQ-COMB-02 (speed zones).

### 3.4 How AD knows where it is

| Source | Role | Evidence |
| --- | --- | --- |
| Arena position service ("traffic server", over TCP) | **Start pose only.** Averaged over 25 samples with outlier rejection and clustering. With `use_gps:=false` the start pose is a launch parameter | `Utility.cpp:131-203`, `TrafficClient.cpp:414-470`, `controller.launch:20-22`, `:45` |
| Wheel encoder plus steering command plus IMU yaw | **Dead reckoning during the run**: kinematic bicycle model integrated with RK4, encoder speed sanity-filtered against the commanded speed, pitch compensation | `Utility.cpp:731-750`, `:846-900`, `Utility.hpp:84-116` |
| robot_localization EKF | Optional (`ekf:=true`), off by default. Config uses the RealSense IMU and `/odom` | `controller.launch:3`, `ekf.yaml` |
| Sign landmarks | A tracked sign (one of the surveyed positions) within 0.9 m of its map position and within 45 degrees of heading shifts the dead-reckoned `x0, y0` by the difference | `Controller.cpp:742-791`, `tunable_params.yaml:38-39` |
| Stop line | The camera's stop-line distance plus the car pose predicts an intersection point; if within 0.1 m of the map's intersection, shift pose. Disabled in the shipped config | `Controller.cpp:793-830`, `tunable_params.yaml:3` |
| Lane lateral offset | Compare the planned path point ahead with the lane centre point from the camera; if the lateral error is under 0.15 m for 3 consecutive frames with spread under 1.5 cm, shift pose sideways | `Utility.cpp:529-638`, `tunable_params.yaml:4-7` |
| Lane heading | On a straight section with both lane lines fitted and heading within 1.1 degrees of the grid direction, reset the IMU yaw offset (at most every 30 s) | `Utility.cpp:640-677`, `tunable_params.yaml:9`, `:64-67` |
| Known-grid assumption | Heading snaps to the nearest of four compass directions (the BFMC arena is axis-aligned) | `Controller.cpp:832-920`, `constants.h:148-153` |

Two properties make this workable for AD and limit its transfer.
First, the BFMC arena is an axis-aligned grid, so "nearest compass heading"
and "lane centre positions in a table" are valid shortcuts. Second, the
landmark table and every correction threshold are tuned on one surveyed
arena. A TechFest-style layout needs its own table.

The team's constraint is the same as AD's `use_gps:=false` case: AD's
fallback is a fixed, parameterised start pose followed by dead reckoning
and landmark correction (`AD@cb73d5ad:src/control/src/Controller.cpp:215-262`,
`AD@cb73d5ad:src/control/launch/controller.launch:20-22`). The README does
show a mode with no position device: "if gps is not used, click on any
destination point on the map in the gui" (`AD@cb73d5ad:README.md:212`).
AD does not document how often that mode drifted past a correctable error, and
the study found no measurement of it in the repo.

### 3.5 Object memory on the map

Detections are turned into world coordinates, then merged into a persistent
list: known-static objects (signs and lights tied to surveyed poses),
cars and pedestrians (each with a Kalman filter), and everything else
(`AD@cb73d5ad:src/control/include/Tracking.h:65-208`, `:369-381`, `:513`,
`AD@cb73d5ad:src/control/src/Utility.cpp:336-510`). Each object accumulates a
confidence score over repeated sightings, and behaviour code only acts when
the score passes a per-class threshold
(`AD@cb73d5ad:src/control/config/tunable_params.yaml:35`). An empirical
polynomial corrects the range and lateral error of sign poses
(`tunable_params.yaml:13-24`). An earlier UAMC study already compared this
memory with UAMC's bypass design
(`docs/wiki/2026-12-06-ad-persistence-bypass.md`).

## 4. Perception

### 4.1 Detector

| Item | Finding | Evidence |
| --- | --- | --- |
| Primary model | Ultralytics YOLOv8-family detector exported to ONNX (export script uses Ultralytics `YOLO(...).export(format='onnx')`; ONNX metadata names Ultralytics 8.1.2), run by a TensorRT engine wrapper at FP16. The launch default selects a "YOLOv11" wrapper whose header lives in a git submodule that is empty in this clone | `trt_export.py:1-8`, `yolov8.h:30-31`, `controller.launch:85`, `SignFastest.hpp:29`, `:144-151`, `.gitmodules` |
| Weights shipped | Ten ONNX/PT pairs of about 12 MB (ONNX), roughly the size of a nano-scale model. The configured one is `linxinya`. Not run, so exact variant and input size are not verified | `sign_params.yaml:16`, `models/trt/*.onnx` |
| Input size | Read from the TensorRT engine at runtime (letterbox resize); not stored in the repo | `yolov8.cpp:51-74` |
| Fallback model | YOLO-FastestV2 on NCNN, CPU, 352 by 352, 6 threads, three weight files of 481 KB | `yolo-fastestv2.cpp:21-22`, `:17-30`, `models/ncnn/` |
| Runtime and hardware | TensorRT 8.6 and CUDA 11.4 on Jetson Orin Nano (a developer PC with CUDA 11.8 for training and testing) | `CMakeLists.txt:97`, `:177`, `Cuda&TrtInstall.md`, `README.md:190` |
| Frame rate | Not documented. The camera is 30 fps; sign and lane threads wake on each new frame. Launch exposes `camera_rate` 50, `lane_rate` 30, `sign_rate` 30. No measured throughput or latency in the repo | `Perception.hpp:335-370`, `controller.launch:86-90` |
| Classes (13 in the model, 16 after colour split) | oneway, highwayentrance, stopsign, roundabout, park, crosswalk, noentry, highwayexit, priority, lights, block, pedestrian (named `girl` in the model file), car. The light colours (green, yellow, red) are produced by a classifier on the "lights" crop | `linxinya.txt:1-12`, `sign_params.yaml:1-4`, `SignFastest.hpp:357-372` |
| Training data | **Not in the repo.** Model metadata names a local training config for the main model and a "custom COCO" config for another. `.gitignore` excludes `datasets_bb/`, `train640/` and similar. No dataset URL anywhere. The only link is a team Google Drive folder for project documents | `.gitignore:17-20`, `project_management_links.adoc:9` |
| Thresholds | Per-class confidence 0.60 to 0.70, per-class maximum range 3 m (5 m for cars, 1.5 m for block) | `sign_params.yaml:2-4` |

**Traffic-light colour.** Convert the detector's crop to HSV, blur, Otsu
threshold the brightness channel, find bright blobs, and test hue ranges for
red, yellow and green with adaptive saturation and value thresholds
(`AD@cb73d5ad:src/perception/include/LightClassifier.hpp:28-120`). It is
small, testable and detector-independent. It was tuned on toy lights, as its
own comment says (`LightClassifier.hpp:26`).

**Range.** Median of valid depth pixels in the box, with farther objects
excluded behind nearer ones using an occlusion mask
(`AD@cb73d5ad:src/perception/include/SignFastest.hpp:479`, `:667`), then
optionally corrected from slant range to ground distance using camera
height (`SignFastest.hpp:491-495`). An older plausibility check compares
measured range with range implied by box height (`SignFastest.hpp:227-242`);
it is commented out in the current path (`SignFastest.hpp:489`).

**World pose.** Pixel box plus range plus camera mount plus car pose gives
a map position (`AD@cb73d5ad:src/control/include/Utility.hpp:338-380`),
which is the input to tracking and landmark correction.

### 4.2 Lane, stop line and crosswalk

- **Lane detection**: adaptive-threshold the greyscale image, warp to a
  top-down IPM view with a calibrated camera mount, find the two lane lines
  with histogram column peaks and sliding windows, and fit cubic
  polynomials, producing 40 centre-line waypoints and a centre offset
  (`AD@cb73d5ad:src/perception/include/LaneDetector.hpp:155`, `:481-577`,
  `:753-808`, `:866-938`, `:967-1013`, `:601`;
  `AD@cb73d5ad:src/perception/config/lane_params.yaml`). The README's phrase
  "histogram-based" matches this (`README.md:77`).
- **Stop line**: in the IPM binary image, the first row where white pixels
  fill at least 75 percent of the lane width is a stop line; its distance is
  that row's offset from the car (`LaneDetector.hpp:716-751`). A second
  detector `findStopLineEx` adds the line angle and a confidence value
  (`LaneDetector.hpp:358`, `:497-503`).
- **Crosswalk**: no marking detector. The sign class "crosswalk" and the
  path attribute stand in for it, and pedestrians come from the detector.
- **Camera mounting**: a calibration folder estimates the RealSense pitch,
  roll and yaw from a printed target and a wall
  (`AD@cb73d5ad:src/perception/scripts/calibration/README.md`,
  `calibrate_realsense_mount.py`), and a field-fitted error model corrects
  sign range (`tunable_params.yaml:13-24`). The UAMC team has already built
  its own offline camera calibration
  (`docs/reference/camera-driver-and-esc-research.md`).

**Unused code.** `src/perception/include/sort/` (a SORT tracker with
Hungarian assignment and Kalman tracker) is not referenced from any
CMake file or header in the inspected tree (grep found no include).

## 5. Parking

AD handles **parallel parking in the BFMC test and final arena only**; no
perpendicular routine was found
(`AD@cb73d5ad:src/control/src/Controller.cpp:310-420`, grep for
"perpendicular" finds only camera-geometry code).

**Bay detection and selection** (`Controller.cpp:1367-1412`, `:1438-1536`):

1. A detected `PARK` sign within 1 m
   (`AD@cb73d5ad:src/utils/include/utils/constants.h:37`) whose measured
   range is within 1 m of the expected distance to the known park sign
   (`Controller.cpp:1370-1382`). The sign also relocalizes the car
   against the nearer of two surveyed park-sign poses (`:1385-1405`).
2. Ten surveyed bay centres exist, five on each side, 0.723 m long and
   0.362 m wide (`GroundTruth.h:163-168`, `constants.h:41-42`, `:69-70`).
3. The car creeps forward by `detected_dist + 1.5 bay lengths` plus a
   multiple of the bay length for each bay already taken. A bay is taken if
   a detected car is within 0.2 m of its centre (`Controller.cpp:1447-1498`).
   Left or right is chosen by bay index parity (`:1494-1495`).

**Maneuver** (`Controller.cpp:310-420`): three stages, each ends on a
threshold.

| Stage | Steering | Speed | Ends when |
| --- | --- | --- | --- |
| 1 | full lock one way | reverse | yaw has turned about 0.22 pi (about 40 degrees) from the start heading, within 0.1 rad |
| 2 | full lock the other way | reverse | yaw is back at the start heading, within 0.1 rad |
| 3 | full lock, same side as stage 1 | forward | yaw is within about 0.03 rad of the start heading |

All three stages run at full steering lock, so the distance-based exit
branch in `maneuver_hardcode` (used only when steering is near zero) is not
exercised by parking (`Controller.cpp:388-394`).

Constants: `parking_base_yaw_target: 0.22`, `parking_base_speed: -0.2`,
`parking_base_thresh: 0.1` (`tunable_params.yaml:44-46`). The yaw target is
nudged by the initial lateral error. Exit reuses the routine with the speed signs changed (reverse, then
forward twice) (`Controller.cpp:322-336`, `:1576-1592`).

**Standstill and pose check.** After the maneuver, if the longitudinal error
to the bay centre exceeds 0.15 m, the car creeps until within 0.05 m
(`Controller.cpp:1538-1566`). There is no check of lateral offset, final
heading or bay occupancy after the maneuver, and no formal standstill
confirmation. UAMC's REQ-ROUTE-04 asks for measured standstill and bay
position, so those checks must be new work.

**Other parking code.** There is an acados-based parking optimiser prototype
(`AD@cb73d5ad:src/planning/scripts/mpc_acados_park2.py`,
`AD@cb73d5ad:src/planning/scripts/config/mpc_config_park.yaml`) used with
the simulator; the car does not use it.

## 6. Control

- **Algorithm.** Nonlinear MPC (acados solver generated from a CasADi model)
  on a kinematic bicycle model with slip angle beta: states `x, y, yaw`,
  inputs speed and steering, horizon 40 steps of 0.1 s, soft constraints
  on rates of change, steering limits of about +25 and -21.5 degrees
  (`AD@cb73d5ad:src/planning/scripts/mpc_acados2_clean_rate_beta.py:91-131`,
  `AD@cb73d5ad:src/planning/scripts/config/mpc_config35.yaml`,
  `AD@cb73d5ad:src/control/include/MPC.hpp:45`, `:508`).
- **Per-speed solvers.** One generated solver per cruise speed
  (25, 32, 35, 120 to 500 cm/s), each a folder of generated C code checked
  in (`AD@cb73d5ad:src/control/src/acados/`,
  `AD@cb73d5ad:src/control/include/MPC.hpp:1-31`). Changing speed means
  regenerating, so the repo carries many near-duplicate trees.
- **Reference.** The next 40 path points with their heading and per-point
  speed (`AD@cb73d5ad:src/control/src/Controller.cpp:1289-1324`). The target
  index advances by closest-point search plus one, with a periodic reset
  (`PathManager.h:496-531`).
- **No pure pursuit** in the car code. A pure-pursuit-like controller is not
  present; the README claims MPC only.
- **Speed planning.** Speeds are attached to path points by attribute
  (section 3.3). Stops are inserted by the state machine, which zeroes the
  command in a loop and then resets the MPC solver
  (`Controller.cpp:301-309`, `:505-508`). There is no braking or decel
  profile for a stop at a point.
- **Relation to UAMC.** UAMC is moving to a Nav2 Regulated Pure Pursuit
  controller (`docs/reference/nav2-jazzy-controller-research.md`). AD's
  MPC is not a reason to change that decision; it is evidence that a
  tracker with a reference path and a per-point speed can drive
  parking-free BFMC runs.

## 7. Quality, lessons and licences

### 7.1 Strengths worth copying

- The per-class confidence accumulation and recency gate before acting on a
  detection (`tunable_params.yaml:35-36`).
- Treating fixed signs as known-position landmarks to cancel drift.
- Baking per-point speed and an attribute label into the path.
- A windowed forward-only nearest-point search that cannot jump laps.
- Overtaking by path editing, with explicit rejection reasons, each logged.
- Gate-style relocalization (cooldowns, consecutive-frame checks, error
  spread limits, a post-sign hold-off) so a bad correction does not
  snap the pose (`Utility.cpp:529-638`, `tunable_params.yaml:5-8`).
- A calibration workflow with tests for the camera mount
  (`AD@cb73d5ad:src/perception/scripts/calibration/tests/`).

### 7.2 Weak points and hard-coded hacks

- **Map and tuning baked into code.** Lane-centre positions, sign poses,
  intersection poses and park-sign poses are literal arrays
  (`constants.h:148-336`); thresholds with oddly specific values such as
  `7.53`, `5.37`, `0.753` are everywhere (`tunable_params.yaml:35`,
  `LaneDetector.hpp:728`).
- **Blocking control loop.** Waits and maneuvers loop inside the state
  machine thread (`Controller.cpp:301-309`, `:350-420`), so nothing else in
  that thread (including the emergency check, in some branches) runs
  meanwhile.
- **Dead and misleading structure.** Unused states (section 2.2), a 1844-line
  `Controller.cpp`, a README whose "Control" section was copied from a
  different package and describes ROS commands and acados set-up that do
  not match the current launch, and a README claim of an EKF that is off by
  default.
- **Missing or empty pieces.** The `YOLOv11` header and the TensorRT
  wrapper library are in a git submodule that is not populated here
  (`.gitmodules`); `onnx2engine`, a binary, is checked in.
  The SORT tracker is unreferenced.
- **Fragile planning.** `exit(1)` on a missing node or path
  (`Track.cpp:289-290`, `PathPlanner.cpp:124-127`); heading from the first
  outgoing edge only (`Track.cpp:160-173`).
- **Type-punning.** The tracker casts `vector<shared_ptr<Derived>>*` to
  `vector<shared_ptr<RoadObject>>*` (`Tracking.h:618-624`), which is undefined
  behaviour in C++.
- **Very few tests.** Only calibration tests were found
  (`src/perception/scripts/calibration/tests/`); two top-level scripts
  `car_function_test.py` and `car_brief_test.py` run against hardware. A
  Jenkins file builds in a GPU Docker image (`Jenkinsfile:20-30`).
- **Magic correction fits.** Range correction polynomials fitted from field
  CSVs (`tunable_params.yaml:13-24`) are specific to one camera and mount.
- **One state, two meanings of "real".** Many behaviours branch on a global
  `real` flag (simulator versus car), so simulator success does not say much
  about the car.

### 7.3 Licences

| Component | Licence evidence | Consequence |
| --- | --- | --- |
| Root repository | Apache-2.0 text with the appendix template left unfilled (`Copyright [yyyy] [name of copyright owner]`) (`AD@cb73d5ad:LICENSE:189-201`) | Permissive in form, but there is no named copyright holder and no per-file notices. Ask the owner before copying code |
| ROS package manifests | `<license>TODO</license>` in nine packages; `utils` says `Bosch ECC` (`src/*/package.xml`) | No declared per-package licence |
| `src/alglib` | GPL v2 or later headers (`AD@cb73d5ad:src/alglib/include/interpolation.h:7-16`); statically used by the planner's spline | Copyleft. Do not link or copy |
| Detector weights | ONNX metadata says AGPL-3.0, Ultralytics 8.1.2 | Copyleft covers distribution of the weights and derived code. Train replacement weights on UAMC data |
| `src/vision_opencv-noetic` | BSD-3-Clause (Willow Garage) | Fine, but a ROS 1 vendored copy, so irrelevant |
| Embedded platform | Derived from Bosch's firmware; Bosch terms (mbed-os is vendored) | Not relevant to UAMC firmware |
| `engine.h` | Looks like a TensorRT C++ wrapper pattern; licence header not found. Not verified | Do not copy |

No licence file was found for the NCNN model weights. The YOLO-FastestV2
files carry a Chinese-language comment style consistent with the upstream
`dog-qiuqiu` project; the upstream licence was not checked.

### 7.4 Lessons stated or evident in the repository

The repository has no written lessons-learned document. What it does show:

- Position drift is the dominant problem, since most of the code is
  correction logic: sign, stop-line, lane and yaw corrections, each with its
  own cooldown and rejection gate (`Utility.cpp:529-677`,
  `Controller.cpp:742-920`).
- Range error from the camera needed an empirical correction table
  (`tunable_params.yaml:13-24`; analysis scripts and reports in
  `AD@cb73d5ad:src/perception/scripts/data_analysis/2026/`, for example
  `lateral_error_analysis/lateral_error_report.md`).
- Several model files and many MPC variants were kept side by side, which
  suggests model and speed were tuned late and repeatedly
  (`models/trt/`, `src/control/src/acados/`).
- Yaw drift and wheel-encoder spikes needed explicit filtering
  (`Utility.hpp:84-116`).
- The 2025 status-report PDFs under
  `AD@cb73d5ad:documentation/2025-Documentation/` (sign detection, parking
  tests, position estimate tests, tracking quality evaluation) were not
  read; see section 9.

## 8. Mapping to Increments 3, 4 and 5

Verdict key. **Adopt pattern**: copy the idea and write new C++17 code.
**Port with care**: reuse the algorithm, rewrite against UAMC data, and
check the licence first. **Ignore**: not useful for UAMC.

| Increment | UAMC need | AD piece | Verdict | Why |
| --- | --- | --- | --- | --- |
| 3 (Intermediate Heat) | REQ-ROUTE-01, take assigned exits | GraphML load, Dijkstra between waypoints, run lists (`Track.cpp:32-232`, `PathPlanner.cpp:86-136`) | Adopt pattern | The idea (named waypoint list, shortest path, then smooth) is standard. UAMC's graph has co-located node IDs that AD's coordinate snapping would merge (`docs/reference/techfest-racetrack.md`). Add turn legality and explicit failure reporting, which AD lacks |
| 3 | Sparse nodes to drivable path | Spline resample by arc length, per-point attribute and speed (`SplineUtils.cpp:13-145`, `PathUtils.cpp:86-120`) | Adopt pattern | Re-implement with a permissive library or Nav2 path smoothing. Do not use ALGLIB (GPL) |
| 3 | Localization without a device | Dead reckoning plus landmark and lane corrections (`Controller.cpp:742-920`, `Utility.cpp:529-677`) | Adopt pattern | Closest match to UAMC's wheel-encoder plus IMU EKF. Treat a landmark fix as a measurement fed to the EKF with a covariance, not a direct overwrite of `x0, y0`. Needs a surveyed TechFest landmark table |
| 3 | REQ-ROUTE-02, traffic signal | HSV light classifier on a detected light crop; hold until green (`LightClassifier.hpp:28-120`, `Controller.cpp:543-576`) | Port with care (classifier), Ignore (wait loop) | Classifier is small and independent of the detector, but tuned on toy lights. AD proceeds after 7.53 s even if still red, which contradicts "red, unknown and blocked hold before entry". Light-to-movement binding is not modelled in AD |
| 3 | REQ-ROUTE-03, roundabout yield and exit | Nothing | Ignore | AD has no yield logic (finding 3). Its lap-jump-safe progress search (`PathManager.h:463-494`) is the only transferable piece |
| 3 | REQ-ROUTE-04, park in bay | Reverse S-curve parking and exit (`Controller.cpp:310-420`, `:1438-1592`) | Adopt pattern | Use the three-stage idea (reverse arc, counter-arc, straighten) with UAMC geometry and a closed-loop final check. AD's constants are for another car; there is no final pose check, so REQ-ROUTE-04's acceptance needs new code. For the planner, UAMC may be better served by a path planned from the bay and executed by the same tracker |
| 3 | Sign detection | YOLO detector, class list, confidence accumulation (`SignFastest.hpp`, `tunable_params.yaml:35`, `Tracking.h:65-208`) | Adopt pattern | Class list and the confidence-over-time gate are useful. AD's model files are AGPL and trained on BFMC signs; the Pi 5 has no CUDA, so use an NCNN or ONNX Runtime CPU detector at 14 fps and retrain. Range must come from camera geometry and the LiDAR, not depth |
| 3 | Pedestrian and crossing | Tracked pedestrian within 0.75 m of path stops the car (`Controller.cpp:694-740`) | Adopt pattern | Simple and reusable if written as an event, not a blocking loop |
| 4 (Semifinal) | REQ-COMB-01, one continuous task | One `MOVING` loop with event checks (`Controller.cpp:1356-1425`) | Ignore (structure), Adopt pattern (cooldowns) | Flat enum with blocking sub-loops does not meet UAMC's mission and authority separation. Per-feature cooldown and hold-off timers are worth keeping |
| 4 | REQ-COMB-02, speed zones | Speed per path point from attribute (`PathUtils.cpp:86-120`) | Adopt pattern | Matches the UAMC design of a speed limit attached to the reference. UAMC must also record measured speed versus zone for the check |
| 4 | Combined run, lane-marking landmarks | Lane lateral and yaw corrections gated by straight sections (`Utility.cpp:529-677`) | Port with care | Needs a straightness test and a camera lane fit. The UAMC lane tracker already exists; only the gating rules transfer |
| 4 | REQ-COMB-03, run record | Debug logs and GUI (`Utility.cpp` debug calls) | Ignore | AD logs text for humans, with no structured per-event record |
| 5 (Grand Finale) | REQ-FINAL-01, slow or stop for moving traffic | Kalman-tracked cars with speed; stop when closer than tailing distance (`Tracking.h:369-381`, `Controller.cpp:1197-1205`) | Adopt pattern | Tracking moving objects in the world frame with a velocity estimate is the right shape. UAMC has LiDAR, which AD does not use, so this can be sturdier |
| 5 | REQ-FINAL-02, pass only where allowed and clear | `check_car` checklist and `change_lane` path editing (`Controller.cpp:990-1207`, `PathManager.h:259-422`) | Adopt pattern | Best-fit piece of AD for the final. Reuse the rejection list: legality from path attribute, relative speed, adjacent-lane clearance, end-of-pass lane type, then a path edit with ramps. Rewrite on UAMC's reference-path and keep-out interfaces |
| 5 | REQ-FINAL-03, announced rule such as a closed exit | Replan by re-running Dijkstra from the current position (`PathManager.h:664-690`) | Adopt pattern | Planning from the live pose and a mutable graph is what is needed; AD handles route changes by shipping graph variants such as `track_noright.graphml` and `runs_136removed.yaml`, not by editing the graph at run time |

## 9. What this study did not verify

- Nothing was built or run. Behaviour claims come from reading the code.
- The PDF reports under `documentation/2025-Documentation/` could not be
  rendered (no PDF renderer installed), so their content is unread.
- The detector's exact architecture and input size were not extracted from
  the ONNX files; only metadata strings and file sizes were inspected.
- The `third_party/ObjectDetection` submodule (the TensorRT wrapper and
  `YOLOv11.h`) is empty in the clone, so the default detector path could not
  be read.
- No measured frame rate, latency, localization drift or success rate is
  published in the repository.
- The separate Gazebo simulator repository AD refers to
  (`AD@cb73d5ad:README.md:112`) was not examined.
- BFMC rules and the arena position service were read only through AD's use
  of them, not from the organiser's current documents.
- The GUI package and the Embedded firmware were not studied in depth.
- This page is not yet linked from `docs/reference/README.md` or
  `docs/README.md`; add a row to each if it is kept.
