# Reference

Source and reference material describing external systems, hardware and
courses. Files use short topic names (`topic.md`); images live in sub-folders
next to their documents.

| File | Purpose |
| --- | --- |
| [ad-reference-study.md](ad-reference-study.md) | Simon Li's ROS 1 BFMC stack (AD `cb73d5ad`): architecture, routing, localization, perception, parking, control and licences, with a verdict per Increments 3–5. |
| [behaviour-architecture-research.md](behaviour-architecture-research.md) | Structuring the driving behaviour layer: hand-written state machines, BehaviorTree.CPP, SMACC2, YASMIN, Autoware and Apollo patterns; read before mission behaviour work. |
| [pi-camera-detection-research.md](pi-camera-detection-research.md) | Sign, traffic-light, pedestrian and vehicle detection on the Pi 5 CPU (NCNN, YOLOX-nano and alternatives), training data, ROS 2 integration and CPU budget. |
| [route-localization-parking-research.md](route-localization-parking-research.md) | GraphML routing, Nav2 Route Server, smooth paths, route-relative localization without a positioning device, parallel-parking feasibility and the roundabout. |
| [techfest-racetrack.md](techfest-racetrack.md) | Published TechFest arena layout, markings and route graph, reviewed against the site source. |
| [techfest-racetrack-images/](techfest-racetrack-images/) | Images licensed with the racetrack reference. |
| [dinoco-vehicle-inspection.md](dinoco-vehicle-inspection.md) | Physical Dinoco vehicle device inventory, provisional sensor mounts and stationary captures; read before vehicle or commissioning tasks. |
| [camera-driver-and-esc-research.md](camera-driver-and-esc-research.md) | `usb_cam` 0.8.1 vs `v4l2_camera` 0.7.3 for the car's MJPEG webcam, offline checkerboard calibration and camera mount from `solvePnP`, and hobby ESC neutral behaviour; read before camera or actuator calibration work. |
| [nav2-jazzy-controller-research.md](nav2-jazzy-controller-research.md) | Nav2 1.3.14 facts from the source: RPP parameters and Ackermann limits, hosting a controller plugin, `controller_server`/`FollowPath`, checkers, lifecycle, MPPI; read before Nav2 controller or planner work. |
