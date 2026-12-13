# UAMC documentation

## Run the system

- [Run situation-based tests and checks](guides/testing.md) (`test-ros.sh`,
  `test-sim.sh`, `test-replay.sh`, `test-firmware.sh`).
- [Build and source the ROS 2 workspace](../ros2_ws/src/README.md), or run the
  [clean Jazzy check](../ros2_ws/src/README.md#clean-build-and-test).
- [Run the qualification practice simulation](guides/practice-simulation.md).
- [Commission the car and drive it](guides/car-commissioning.md): bench test,
  calibrations and the supervised Qualification runs, step by step.
- [Choose a lane or bypass tracker and compare them in simulation](../ros2_ws/src/uamc_bringup/README.md#trackers)
  (`tracker:=`, `bypass_tracker:=`, `odom_error:=`, `./scripts/benchmark-trackers.sh`).
- [Run the Intermediate course scene in simulation](../ros2_ws/src/uamc_bringup/README.md#course-session-sim-only)
  (`practice.launch.py course:=intermediate obstacle:=absent`, `test-sim.sh course`,
  `test-sim.sh localize`, `test-sim.sh observe`, `test-replay.sh --course`). Increment 3 is partial: this is
  sim only. T12 closed in sim on a reduced gate; the skipped checks are run in steps B1 and B14 of the
  [current plan](development/plans/2026-12-13-post-t12-task-architecture.md#current-plan-overhaul-2026-12-13).
- [Generate the detector's training dataset, train it in Colab and score it offline](../ros2_ws/src/uamc_sim/training/README.md)
  (`scripts/dataset.sh generate|check|evaluate`; sim only, T8c).
  `scripts/train.sh` trains it unattended on Kaggle (T8e). The [verified training result](wiki/2026-12-13-verified-detector-training.md) meets the provisional simulated hold-out targets. The reusable script still needs mounted-dataset identity verification.
- [Run Basic Heat](../ros2_ws/src/uamc_bringup/README.md#basic-heat-practice)
  or [replay a recording](../ros2_ws/src/uamc_bringup/README.md#isolated-replay).
- [Run the physical practice on the car](../ros2_ws/src/uamc_bringup/README.md#physical-practice-launch)
  (`practice.launch.py environment:=physical`, `car_probe`, `pi-setup.sh`; needs the camera and actuator calibrations).
- [Calibrate the car's camera offline](../ros2_ws/src/uamc_bringup/README.md#camera-calibration-tools)
  (`camera_capture`, `camera_intrinsics`, `camera_mount`).
- [Build the Dinoco ESP32 firmware and capture sensor data](../ros2_ws/src/uamc_firmware/README.md).

## Understand the system

- [System design and competition milestones](design/README.md) links the
  operating scenarios, requirements, architecture, interface contracts and
  verification gates.
- [TechFest racetrack reference](reference/techfest-racetrack.md) covers the
  published layout, markings and route graph.
- [Dinoco vehicle inspection](reference/dinoco-vehicle-inspection.md) records
  the physical vehicle's device inventory, provisional sensor mounts and
  stationary captures; read it before vehicle or commissioning tasks.
- [Nav2 Jazzy controller research](reference/nav2-jazzy-controller-research.md)
  records Nav2 1.3.14 facts for RPP, controller hosting and `controller_server`;
  read it before Nav2 controller or planner work.
- Increment 3 research: the [AD reference study](reference/ad-reference-study.md),
  [behaviour architecture](reference/behaviour-architecture-research.md),
  [camera detection on the Pi 5](reference/pi-camera-detection-research.md) and
  [route, localization and parking](reference/route-localization-parking-research.md).
- [Camera driver and ESC research](reference/camera-driver-and-esc-research.md)
  compares the Jazzy USB camera drivers, offline camera calibration and hobby
  ESC neutral behaviour; read before camera or actuator calibration work.
- [ROS package documentation](../ros2_ws/src/README.md) links the module
  READMEs next to their code.

## Continue project work

- [Development](development/README.md) links implementation plans and handoffs.
  Start with the [stage C close](development/handoffs/2026-12-13-increment-03-stage-c-close.md)
  handoff (what T12 delivered, what was skipped) and the
  [current plan](development/plans/2026-12-13-post-t12-task-architecture.md#current-plan-overhaul-2026-12-13),
  then the [Increment 3 stage B remaining](development/handoffs/2026-12-12-increment-03-stage-b-remaining.md),
  [stage C](development/handoffs/2026-12-12-increment-03-stage-c.md) (starting checkpoint) and
  [stages S and A](development/handoffs/2026-12-11-increment-03-stages-s-a.md) handoffs.
  The [physical navigation handoff](development/handoffs/2026-12-04-pre-increment-03-physical-navigation.md)
  covers the work ahead of Intermediate Heat.
- [Wiki](wiki/index.md) holds dated decisions, inspection findings and results
  from Chief of Staff sessions; it stays the chronological decision and
  evidence index, while current reference material lives in
  [reference](reference/README.md).
- [Archive](archive/README.md) holds completed plans, old prompts and
  superseded design notes.
