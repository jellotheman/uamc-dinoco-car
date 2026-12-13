# BFMC reference comparison: simonli357/AD versus our stack

Date read: 2026-12-13. Read-only research; nothing was built or run.

Sources actually read:

- `https://github.com/simonli357/AD`, default branch, commit `cb73d5ad6a407273e125e53a8b559687431cc6f0` (2026-05-20, "end index safety"). README and `documentation/BFMC_CarRunInstruction.md` describe a BFMC 2025 car (README links a "BFMC 2025 Finals - Arena Run" video). The repo has kept being developed into 2026.
- `https://github.com/ECC-BFMC/Documentation`, commit `fcef2cd21376e9c219dd2756eb922612e92777bf` (repo pushed 2026-12-02), pages under `source/data/` (racetrack, vehicletoeverything, useful/simulator, brain/stateMachine).
- The ECC-BFMC org (Brain, Embedded_Platform, Documentation, Simulator, Computer, Shared) listed via the GitHub API.

Method note: file sizes come from the repo's git tree at that commit. Line counts are exact only where I downloaded the file (stated). Elsewhere "about N lines" is bytes divided by roughly 35 to 40, and is an estimate.

Caveat on scope: this is one team. The README says their pipeline is for BFMC, with a finals video. I did not verify their placement or scores. Treat it as "one working reference", not "what competitive teams run".

## 1. How their stack is structured

Language and framework: ROS 1 Noetic, catkin, Ubuntu 20.04 (README "Dependencies"). Mostly C++ for the runtime controller and perception, Python for planning, GUI, calibration and analysis. Build is `catkin_make`. Jenkinsfile (45 lines) only checks out and builds in a Docker image. It runs no tests.

Packages under `src/` (excluding vendored `vision_opencv-noetic`, `alglib`, bundled `sqlite3`):

| Part | Where | Size (code files) | Notes |
|---|---|---|---|
| Control + behaviour | `src/control/` | `Controller.cpp` 1844 lines (exact), `Utility.cpp` 1020 (exact), `PathManager.h` 724, `Utility.hpp` 594, `EgoCar.h` 344; headers about 180 kB; MPC in `MPC.hpp` (44 kB) | One executable holds the state machine, MPC, sign handling, overtaking, parking, sensor fusion. About 5k hand-written lines in the main files by my estimate. `src/control/src` has 264 files (about 2 MB) but 509 files in the repo are acados `c_generated` code, so the hand-written part is a small share. |
| Perception | `src/perception/` | `include` 12 files about 160 kB, `src` 9 files about 93 kB, `scripts` 34 Python files about 243 kB (calibration, data analysis) | Histogram lane detector (`LaneDetector.hpp`), YOLO-Fastest-V2 on NCNN or YOLOv8 on TensorRT (`SignFastest.hpp`, `yolov8.cpp`), light colour classifier, SORT tracker. Perception C++ is about 250 kB, roughly 6-7k lines (estimate). |
| Localisation | `src/localization/`, plus EKF inside control | Small: `ekf.yaml`, launch files, two plotting scripts | Uses the maintained `robot_localization` package (README). Fused inputs: organiser GPS (UWB), IMU, odometry. Also sign- and lane-based relocalisation in `Controller.cpp` (`find_sign_for_relocalization`, `lane_based_relocalization`). |
| Planning | `src/planning/` | `scripts` 86 files about 453 kB, but most are config YAMLs and graph/SVG/CSV data. Real code is about a dozen Python files (`path2.py` 30 kB, `path_f1.py` 25 kB, `find_optimal_path_*.py`, `global_planner.py` 10 kB); C++ side about 32 kB | GraphML in, spline-smoothed waypoint arrays out. Dozens of `runs*.yaml` / `mpc_config*.yaml` variants are checked in (a sign of per-day tuning, not of a structured config system). |
| Simulation | `src/simulation/` plus the separate repo `simonli357/Simulator` (Gazebo, ROS 1) | about 20 kB C++ here | Traffic managers for cars, pedestrians, roundabout, highway (`include/traffic/*Manager.hpp`). The actual world lives in the other repo, which I did not read. |
| GUI / tooling | `src/gui/` | 69 files, about 477 kB Python (PyQt5) | Start/stop, re-plan, click-to-set destination, live view. Plus calibration and analysis scripts under `perception/scripts`. |
| Embedded | `Embedded_Platform/` | 100 files, about 2.3 MB | Bosch firmware, modified. |
| Comms | `src/communication/` | about 74 kB | TCP client to the organiser's traffic/GPS server. |

Overall: a handful of ROS packages, one big controller process. Nothing separates behaviours into per-rule handlers. Hand-written code is on the order of tens of thousands of lines (estimate), with the central logic in one roughly 2k-line file.

## 2. How they handle competition tasks

Architecture: a finite state machine class `StateMachine` in `src/control/src/Controller.cpp` (`StateMachine::run`, line 1345 onward). The README says "finite state machine". States seen in the loop include `MOVING`, `PARKING`, `WAITING_FOR_STOPSIGN`, `WAITING_FOR_LIGHT`, `DONE`. `APPROACHING_INTERSECTION` and `LANE_FOLLOWING` are present but their branches just print. Most behaviour is not states at all: it is `if` checks called every cycle inside the `MOVING` state (lines 1359-1420): `check_intersection()`, `find_sign_for_relocalization()`, `check_light()`, `check_car()`, `pedestrian_detected2()`, `check_emergency_stop()`. It is not a behaviour tree and not a task runner.

Per task (all in `Controller.cpp` at that commit):

- **Lane keeping:** the car follows a precomputed path from the planner using MPC (acados). The histogram lane detector is used for lane-based relocalisation (`lane_based_relocalization`, gated by `Tunable::lane`), not as the primary steering input. Inference from README ("Perception: Lane Detection ... histogram-based") plus the loop.
- **Stop sign:** `check_intersection()` matches the next intersection from a hand-built list (`GroundTruth.h`, `intersections_all` with an associated sign). When the car reaches the intersection and the expected sign is `STOPSIGN` it calls `stop_for(stop_duration)`. If no sign is associated it deliberately does not stop ("not stopping for safety").
- **Traffic lights:** `check_light()`: if the intersection's sign is `LIGHTS`, it looks at tracked light objects detected within 0.5 s and within `max_light_dist`; on red/yellow it loops `stop_for` up to 7.53 s waiting for green. A fixed timeout, not a signal.
- **Crosswalk / priority / roundabout:** these are intersection-sign types ("proceeding..."), so the car does not stop; speed or path handling comes from the attribute stored in the graph. `ATTRIBUTE { NORMAL, CROSSWALK, INTERSECTION, ONEWAY, HIGHWAYLEFT, HIGHWAYRIGHT, ROUNDABOUT, STOPLINE, DOTTED, DOTTED_CROSSWALK }` (`PathManager.h`, line 68).
- **Pedestrians:** `pedestrian_detected2()` stops if a tracked pedestrian is within a threshold of the upcoming path indices; resumes when it disappears.
- **Parking:** sign detection, then relocalisation against two empirical sign poses, then `STATE::PARKING` calls `parking_maneuver_hardcode(...)`, a fixed multi-stage yaw-target manoeuvre with tunable constants. Hard-coded sequence. Limited to 3 attempts (`park_count < 3`).
- **Static and moving obstacles / overtaking:** `check_car()` (line 990 onward) is a long rule set: can overtake only on highway or dotted attributes, relative-speed threshold, adjacent-lane clearance, then it rewrites the planned path with `PathManager::change_lane(...)` to the other lane and back. A path-edit approach, not a separate planner.
- **Highway / tunnel:** highway left/right attributes, a speed ratio (`hw_speed_ratio`), highway entrance/exit signs used for relocalisation. I found no tunnel-specific handler in the files I searched (grep for "tunnel" in `Controller.cpp` gave no hits). Inference: the tunnel is likely handled by the EKF/odometry continuing without camera or GPS, but I did not verify that.
- **Roundabout:** attribute plus sign-based relocalisation only; I found no dedicated roundabout behaviour.

How they know the course: the organiser's competition graph (GraphML) is loaded by the planner (`src/planning/scripts/maps/Competition_track_graph_*.graphml`, node `new_attribute` field read in `test_all_runs.py`). Sign and intersection poses are hard-coded in `GroundTruth.h` and the planner config. Routes are hand-written destination lists per run, e.g. `src/planning/scripts/config/runs0509.yaml` is `run158: [182, 136, 179, 173, ...]` (node ids). With GPS enabled the car plans from its start to all destination nodes; without GPS the operator clicks a destination in the GUI (README "Start the Run").

How a run starts: ssh to the Jetson, `roscore`, then one `roslaunch control controller.launch camera:=true use_gps:=true real:=true realsense:=true use_traffic_server:=true gps_id:=10`, then press Start in the PyQt GUI after the path appears. `BFMC_CarRunInstruction.md` also requires aligning the car heading to north and pressing the STM32 reset before placing the car. So one launch plus a manual start button.

## 3. Simulation and testing

What they have:

- A Gazebo simulator (separate repo `simonli357/Simulator`; the official ECC-BFMC Simulator is also Gazebo/ROS 1). The control README runs the same controller in Gazebo with ground truth or EKF pose (`ekf:=true/false`), with and without signs.
- `src/planning/scripts/test_all_runs.py` (59 lines, read) loops over starting points, builds an MPC `Optimizer` from the graph and runs each route offline. A run-through script, no assertions that I saw in the part I read.
- `test_log/*.txt` is raw build or run output (e.g. `260516.txt` is 13 lines of make output), not test results.
- Hardware bring-up scripts: `car_function_test.py` (475 lines) and `car_brief_test.py` (342 lines) talk to the STM32 over serial (comms check, steering sweep). Calibration tests exist under `src/perception/scripts/calibration/tests/` (two pytest-style files).
- Video-based detector evaluation (`videoDetector.cpp`, `testNode.cpp`), and PDF test reports under `documentation/2025-Documentation/Status_2/testing_documents/` (basic movement, parking, pedestrian detection, position estimate, sign detection, vehicle detection), all PDFs I did not open.
- Jenkins CI builds only.

What I found no evidence of: unit tests for the state machine or the rule logic, an independent scorer, automated pass/fail per task, replay or bag-based regression, CI that runs the simulator. I did not read their PDF reports or the Simulator repo, so absence is "not seen in the repo tree", not "does not exist".

## 4. What the competition provides or expects

From ECC-BFMC/Documentation at the commit above:

- **Track:** official SVG maps for a Test Track and Race Track (`racetrack.rst`). Fixed element positions: start semaphore, parking signs at both ends of each parking zone, traffic lights at each entry of the designated intersection, roundabout, highway entry/exit, crosswalk signs, fixed tunnel location, different lane widths.
- **Other elements** (`racetrack/otherelements.rst`): five traffic lights (one at the start, four at the intersection); pedestrian dolls (one waiting at a designated crosswalk, another may cross at a non-signalled location depending on the team's scenario); obstacle vehicles in static mode (broken car) and dynamic mode (moving); highway separator blocks; a ramp before the highway entrance; a tunnel on the speed curve.
- **Localisation:** a UWB (Qorvo MDEK1001) localisation system at the venue, exposed as LocSys over WebSocket (`wss://locsys.boschfuturemobility.com`), authenticated by a per-team API key; position in metres with a quality percentage, at 0.05 to 5 s intervals (`vehicletoeverything/TrafficCommunication.rst`). The Documentation also publishes a replica recipe for teams. The page says the older simulated UDP/TCP servers are not compatible with the current client, which matters because AD's `TrafficClient` uses a TCP/UDP-discovery protocol, so their code is for an earlier protocol version. Inference: AD's client matches the 2025-era server, not the current one.
- **Graph file:** the traffic-communication page discusses the map graph and intersection node representation (lines about 214-216). I did not follow it to a downloadable GraphML link, and I did not find the organiser GraphML in the Documentation tree I listed. AD's own README says planning loads a GraphML, so I treat "organiser publishes a graph" as likely but unverified here.
- **Provided platform:** Raspberry Pi running the official Brain (Python; its own mode state machine, dashboard, traffic-communication process) and a Nucleo with the embedded firmware. AD replaced this with a Jetson plus ROS and modified firmware, so Brain is not mandatory in practice (inference from AD's repo, not a rule statement).
- **Simulator:** official is Gazebo on ROS 1 Noetic ("any newer ROS 1 distribution should also work", `useful/simulator.rst`).
- **Rules, scoring, heats, stages:** I found none in the Documentation repo's pages (grep for rule, heat, qualification, score found nothing relevant). I am not stating any rule or scoring detail. The rulebook is presumably on `boschfuturemobility.com`, which I did not fetch.

## 5. Comparison with ours

Our side, as given in the brief (I did not re-read our repo): course graph with an overlay of stop lines, crosswalks and zones; a task runner with a handler per rule; an independent scorer per task; a truth-observer sim; a per-ticket test regime.

Real differences, where they are simpler or skip things:

1. **Behaviour structure.** Theirs is one process with per-cycle `if` checks and a few states, tuned constants, hard-coded manoeuvres (parking). Ours is a handler per rule, which is more modular and swappable but is more code and more interfaces.
2. **Course knowledge.** Both use a graph. Theirs stores a small per-node attribute and hard-codes sign and intersection poses in a header and config. Ours uses an overlay of stop lines, crosswalks, zones. Same idea, richer representation on our side.
3. **Route entry.** Theirs is a hand-written node-id list per run plus a GUI Start button (or GPS-derived destinations). If ours is a route given as nodes, that is equivalent.
4. **Verification.** They test by running the car and the simulator and by reports; no independent scoring, no behavioural regression found. Ours has scorer, truth-observer and per-ticket gates. This is the largest difference in effort, and the one most likely to be "over-built" relative to what won, if the goal is only to finish a heat. It is also the part that tells us whether a behaviour is actually correct.
5. **Control and perception sophistication.** They invest heavily in MPC (acados), EKF with sign and lane relocalisation, YOLO plus tracker, and GPU deployment. Whether we match that depends on our perception and control scope, which this comparison did not cover. A simpler tracker would be a different trade, not a clear saving.
6. **Dead and duplicate code.** They keep many variants (`runs0215`, `runs0412`, `mpc_config*beta`), commented code and stubbed states. That is fast iteration debt, not a design to copy.

Requirements ours may address that theirs does not (inference, since I saw no evidence they address them):

- Per-rule correctness evidence (scorer, observer) rather than watching a run.
- Rules where a silent skip is unsafe: theirs deliberately does not stop at an intersection with no associated sign, and waits for a light with a fixed 7.53 s timeout. Whether the rulebook penalises those I cannot say.
- Roundabout and tunnel have no dedicated handler in what I searched. If our requirements demand them, ours covers more.
- Reproducible simulation and replay. Their regression is manual.

Things that look like genuine over-build risk on our side (inference, one reference only): per-ticket test regime and independent scorers cost effort that this team does not appear to spend. They also depended on the organiser's GPS during the run, so the course-knowledge problem was largely handed to them. Our design should be checked against whether we get the same localisation at the event.

What this does not show: we cannot conclude from one repo that most competitive teams run this way. Their performance, rankings, and the 2026 rules are not established by what I read.
