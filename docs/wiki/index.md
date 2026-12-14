# UAMC wiki

The wiki holds dated decisions, evidence and task results, including findings
from Chief of Staff sessions. Wiki records are named `YYYY-MM-DD-topic.md`.
Add new records here and link them from this index. For the current design,
use the [design overview](../design/README.md). For a continuation note
prepared on request, use the [handoffs](../development/handoffs/README.md).

## Code reviews

- [2026-12-06 A2 physical actuator adapter](2026-12-06-a2-physical-actuator-adapter.md)
  records the offline serial and adapter fix verification and open bench gates.
- [2026-12-06 verification retrospective](2026-12-06-verification-retrospective.md)
  records the clean Jazzy check, launch coverage and archived scorer regression.
- [2026-12-05 v2 thermo-nuclear review](2026-12-05-v2-thermo-nuclear-review.md)
  records the whole-codebase review and links the ranked findings and verification.
- [2026-12-05 v2 Deslop review](2026-12-05-deslop-review.md) records the
  shared cleanup criteria, two scoped changes and verification.
- [2026-12-05 review fix round 1](2026-12-05-review-fix-round-1-geometry.md)
  records the geometry A fix that hardens the stopping assessment's
  transform, footprint and curvature checks.
- [2026-12-05 review fix round 2](2026-12-05-review-fix-round-2-bypass.md)
  records the geometry B fix that makes the bypass steer only a
  clearance-checked alignment, with the Option B provenance ruling.
- [2026-12-06 review fix round 3](2026-12-06-review-fix-round-3-run-control.md)
  records the Run control A action status and pending request fix, and its
  integration and archived-scoring evidence.
- [2026-12-06 review fix round 4](2026-12-06-review-fix-round-4-launch.md)
  records replay ownership, simulator session precedence and launch verification.
- [2026-12-06 review fix round 5](2026-12-06-review-fix-round-5-firmware.md)
  records firmware bus-retry recovery, Pi decoder baseline safety, and the
  repeatable C++/Python host test harness.
- [2026-12-06 review fix round 6](2026-12-06-review-fix-round-6-authority.md)
  records motion authority's explicit `std::variant` run-phase ownership,
  phase-disposal tests, and live simulation verification.
- [2026-12-06 review fix round 8](2026-12-06-review-fix-round-8-operator.md)
  records the operator view's explicit `std::variant` request state,
  unified V1/V2 display types, and headless gtest suite.
- [2026-12-09 test-gate speed](2026-12-09-test-gate-speed.md) records where
  the clean `test-ros.sh` and `test-sim.sh quick` gates spend their time and
  the opt-in incremental, package-scoped and parallel-ctest development loop.
- [2026-12-06 testing framework](2026-12-06-testing-framework.md) records the
  situation-based `scripts/test-*.sh` commands, `docs/guides/testing.md`, and
  the fast cross-node `practice_mission` ↔ `motion_authority` contract test.
- [2026-12-06 Basic bypass live-evidence fix](2026-12-06-basic-bypass-live-evidence.md)
  records the departure-proof vs live-freshness split, coherent departure
  pairing, bypass-only lookahead, and live Basic scoring verification.
- [2026-12-06 Basic bypass freshness diagnosis](2026-12-06-basic-bypass-freshness-diagnosis.md)
  traces the nominal simulator stop to a mismatch between path provenance and live freshness.
- [2026-12-06 AD persistence study](2026-12-06-ad-persistence-bypass.md)
  compares AD's obstacle tracking with UAMC's Round 2 bypass alignment fix.

## Vehicle inspection and rehearsals

- [2026-12-14 steering recalibration at ±750 µs](2026-12-14-steering-recalibration-750us.md) records the ±500/±750 µs sweeps (`steer2`, `steer3`), tape+gyro validation (`steer4-tape`), symmetric 0.446 rad / 0.486 m profile caps, and the accepted 0.411 m route reference contract.
- [2026-12-13 physical command cadence](2026-12-13-physical-command-cadence.md) records the T11 encoder slowdown, 20 Hz workaround, Pi probe and open LiDAR scan gate.

- [2026-12-08 sensor commissioning](2026-12-08-sensor-commissioning.md)
  records the BNO055 mount and bias, the AS5600 counts per metre and
  forward sign, and the firmware cadence fix verified at 50/100 Hz on the car.
- [2026-12-08 A3 sensor bridge on the car](2026-12-08-a3-sensor-bridge-on-car.md)
  records the live 50/100/10 Hz rates, stamp lags, static TF and the box test
  that confirmed the LiDAR mount yaw.
- [2026-12-09 A4 EKF on the car](2026-12-09-a4-ekf-on-car.md)
  records the 50 Hz odometry, the 0.05° per 5 min standstill heading drift,
  the 1.07 gyro z scale, the axle-average encoder shaft and 2–3 cm circle
  closure.
- [2026-12-09 A5 costmap on the car](2026-12-09-a5-costmap-on-car.md)
  records marking, clearing and the window following a push on the car,
  the C1's `inf` no-return rays, the confirmed LiDAR x, and the forward-dipping
  scan plane that misses low objects beside the car.
- [2026-12-09 A4 wheel-plus-IMU EKF decisions](2026-12-09-a4-wheel-imu-ekf-decisions.md)
  records the standstill gyro-bias, launch and test-scope choices for the
  EKF, the `robot_localization` facts to check on the car, the T1-T3
  findings with commit IDs and the code review with its fixes (vy = 0
  measurement, encoder jitter tolerance).
- [2026-12-09 A5 rolling local costmap decisions](2026-12-09-a5-rolling-local-costmap-decisions.md)
  records the costmap launch, sim odometry relay, test-scope and `odom`
  freshness choices, and the `nav2_costmap_2d` 1.3.14 facts (silent
  defaults, stale-scan behaviour) to check on the car.
- [2026-12-10 A6-phys supervised physical trial decisions](2026-12-10-a6-phys-decisions.md)
  records the facts found or calculated before the car trial (steering
  limit, tightest curve, start-board calibration target, legacy run ranges)
  and the proposed serial-owner, standstill, launch, camera and actuator
  calibration choices.
- [2026-12-10 A6-sim Regulated Pure Pursuit evidence](2026-12-10-a6-sim-rpp-evidence.md)
  records the RPP vs `lane_steering` benchmark on Qualification and Basic,
  the car-like odometry arm, the gates, what the sim can't show, and what
  changes for the operator with each launch argument.
- [2026-12-09 A6-sim Nav2 Regulated Pure Pursuit decisions](2026-12-09-a6-sim-rpp-decisions.md)
  records the tracker-seam, in-process Nav2 host, empty-costmap, lane-path,
  bypass, speed and sim-odometry-error choices, with Nav2 1.3.14 and codebase
  facts and a findings log per ticket.
- [2026-12-08 A3 sensor bridge decisions](2026-12-08-a3-sensor-bridge-decisions.md)
  records the serial-owner and launch-scope choices for the Pi sensor bridge
  and the RPLIDAR C1 driver facts to check on the car.
- [2026-12-04 Basic Heat rehearsal](2026-12-04-basic-heat-rehearsal.md)
  records the Increment 2 checkpoint evidence and remaining dependencies.
- [2026-12-02 qualification rehearsal](2026-12-02-qualification-rehearsal.md)
  records simulation scores, controlled faults, replay evidence and open gates.

## Design decisions

- [2026-12-10 Increment 3 decisions](2026-12-10-increment-03-decisions.md)
  records the behaviour layer, course model, route-relative localization,
  authority generalisation, detector, parking, sim, traffic-side,
  truth-observer and start-pose choices (D1–D12), the user questions Q1–Q7,
  a [status table](2026-12-10-increment-03-decisions.md#status-on-2026-12-11-stages-s-and-a-done-in-sim)
  (stages S and A done in simulation; D3 smoothing, D5–D7 and D9 not done) and
  the per-ticket [implementation log](2026-12-10-increment-03-decisions.md#implementation-log)
  (S1, S2, T3a, T1, T3b, T4, T2, T6a–c, T5, O1 and the two review fixes).
  This status table is a dated snapshot; see the current plan and the verified detector result below.
  Related records: the [stages S and A handoff](../development/handoffs/2026-12-11-increment-03-stages-s-a.md),
  [review half 1](../development/reviews/2026-12-11-increment-03-stage-a-review-half-1.md),
  [review half 2](../development/reviews/2026-12-11-increment-03-stage-a-review-half-2.md),
  and the S2 and O1 screenshots in [assets](assets/): the sign and light renders
  ([montage](assets/s2-montage-red-green-0.5-2.0m.png)) and the
  [operator course view](assets/o1-operator-course-view.png).
- [2026-12-13 Verified detector training and hold-out](2026-12-13-verified-detector-training.md) records the full-dataset Kaggle run, dataset verification, per-class results and remaining closed-loop checks.
- [2026-12-14 S-8 estimator replay](2026-12-14-s8-estimator-replay.md) separates camera-path bias from the stop-line re-hold using recorded simulation inputs.
- [2026-12-13 Sim feedback speed](2026-12-13-sim-feedback-speed.md): where a 4-minute Intermediate run spends its time and the cheaper checks (offline re-score of a recording, matcher replay) that find failures first.
- [2026-12-13 BFMC reference comparison](2026-12-13-bfmc-reference-comparison.md): how the open-source `simonli357/AD` stack handles the same tasks, and where ours differs.
- [2026-12-11 T8c offline accuracy on a generated sample hold-out](2026-12-11-t8c-offline-accuracy-sample.md)
  records the per-class, per-distance table for the oracle boxes and the COCO smoke model on a
  generated hold-out, with the plain statement that the plan's sign targets are not met and no model
  trained on our classes exists yet (simulation only).
- [2026-12-12 Increment 3 redundancy audit](2026-12-12-increment-03-redundancy-audit.md)
  records the read-only stage B audit of second copies of one idea (scene JSON against the course model,
  duplicated lists and helpers) that T8f a-d then acted on. A snapshot at `35e5137`, not current code.
- [2026-12-10 Increment 3 codebase survey](2026-12-10-increment-03-codebase-survey.md)
  maps the runtime graph, mission, authority, perception, tracking, interfaces
  and sim at `96c4f69`, and where Increments 3–5 attach or will meet resistance.
- [2026-12-02 design baseline](2026-12-02-design-baseline.md) records the scope
  of the five design documents and the evidence used to define the first run.
- [2026-12-02 operator workflow review](2026-12-02-operator-workflow-review.md)
  records the direction on simplifying the run and reusing useful views.
- [2026-12-02 whole-project planning review](2026-12-02-whole-project-planning-review.md)
  records the shift to cumulative competition coverage and the decisions it exposed.
- [2026-12-02 Increment 2 architecture review](../archive/increment-2-architecture-plan.md)
  and its [operator Q&A](../archive/increment-2-qa.md) record the package layout,
  migration sequence and decisions for Basic Heat.
