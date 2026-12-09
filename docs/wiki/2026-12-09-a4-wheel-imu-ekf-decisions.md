# A4 wheel-plus-IMU EKF decisions

2026-12-09 · `v2` at `d092351` · Task **A4** of the
[pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md).
Implementation plan and tickets:
[A4 wheel-plus-IMU EKF plan](../development/plans/2026-12-09-a4-wheel-imu-ekf.md).
This page is the Chief of Staff record for A4. Later findings are added as
new dated entries. Earlier entries are marked superseded, not rewritten.
Inputs come from [A3 on the car](2026-12-08-a3-sensor-bridge-on-car.md) and
[sensor commissioning](2026-12-08-sensor-commissioning.md).

## Decisions on 2026-12-09

**Learn the gyro bias at standstill.** `robot_localization`'s EKF has no
gyro-bias state, so the BNO055's rest bias (about 0.07 °/s total, 0.02 °/s
on the vertical axis, per commissioning) would turn into about 1–4°/min of
heading drift. The user chose (the recommended option) to have the sensor
bridge estimate the bias while the wheel encoder reads zero and the gyro
shows no real rotation, and subtract it. Rejected: a fixed bias in the
profile (it wanders with temperature) and accepting the drift (A5 and A6
would inherit it).

**EKF in the physical sensors launch.** The user chose (the recommended
option) to start `ekf_node` as a child of `physical_sensors.launch.py`, with
a `localization` group in the strict physical profile, so the
[snapshot-over-arguments rule](2026-12-06-review-fix-round-4-launch.md)
covers the filter settings too. Rejected: a separate localization launch.

**Synthetic test, no sim EKF.** As of `d092351`, the sim publishes
`/imu/data` (noiseless) and `/sim/odometry` (no drift) but not A3-shaped
`/imu/data_raw` or `/wheel/twist`, and it has no `odom → base_link`. The
user chose (the recommended option) a test that runs the real `ekf_node`
against synthetic straight, circle and standstill inputs, with
`./scripts/test-sim.sh quick` as a regression check only. Sim odometry
wiring is deferred to A5/A6-sim. Rejected: a sim relay now, which would
touch `practice.launch.py` without measuring drift.

**Agent defaults, not contested by the user:**

- Fuse wheel vx and IMU yaw rate only, in planar mode. This matches the
  Nav2 `robot_localization` setup guide and v1's `ekf.yaml`. The
  accelerometer stays out: about 4° of suspension tilt fakes about
  0.7 m/s² forward acceleration, and the scale is 2.7 % low.
- Output on `/odometry/filtered` and `odom → base_link`, no `map` frame, no
  `/feedback/motion` (IF-FEEDBACK).
- Settings live in `uamc_bringup`'s physical profile. No new
  `uamc_localization` package, because the profile, launch and snapshot
  convention already live there.

## Facts on 2026-12-09 (research notes, not yet verified on the car)

Sources: the installed `robot_localization` 3.8.3 package and upstream
`jazzy-devel` source (newer than 3.8.3; line numbers may differ).

- `ekf_node` subscribes to every sensor with `SensorDataQoS` (best effort),
  so the A3 best-effort publishers connect. T3 proves it on the installed
  version.
- `print_diagnostics` defaults to false in the code, despite the docs.
- The EKF has **no input-timeout diagnostic**. After `sensor_timeout` it
  keeps predicting at the last velocity. The A3 bridge's stale-stream
  diagnostics stay the fault source. A5 decides how consumers gate on them.
- The IMU is rotated into `base_link` with the `/tf_static` mount. If that
  transform is missing, IMU measurements are dropped silently.
- With `predict_to_current_time` false, the output is stamped at the last
  measurement (10–30 ms old). The plan sets it true.
- **Risk:** which differential shaft the encoder reads is still unknown. One
  output shaft gives about ±8 % speed error at a 1 m radius (sign flips with
  turn direction). A front differential reads up to about 15 % high at full
  lock. T4 settles it with circles in both directions.

## T1 findings on 2026-12-09 (`aceb8cd`, `9d3075f`)

- As of `aceb8cd`, `sensor_bridge` learns the gyro bias on all three sensor
  axes at standstill and publishes corrected angular velocity on
  `/imu/data_raw`. Standstill is judged on ESP32 sample times. A lost wheel
  frame (sequence gap) also restarts the dwell. A continuous rotation above
  the guard counts as one rejection, not one per sample.
- The new `imu_bias` profile group (`profile_revision`
  `physical-2026-12-09-1`) has CHOSEN values: dwell 1.0 s, window 2.0 s,
  guard 0.02 rad/s, blend 0.2. The implementer added upper caps (times at
  most 600 s, guard at most 1.0 rad/s). The settings are required even when
  learning is disabled.
- Diagnostics: a new `sensor_bridge: gyro bias` status, WARN until the first
  window is learned.
- `./scripts/test-ros.sh`: 568 tests, 0 failures.
- Friction: `colcon build --packages-up-to uamc_bringup` was OOM-killed on
  the 5 GB WSL machine. Building sequentially with `MAKEFLAGS=-j2` worked.
  Later briefs say so up front.
- On 2026-12-09 the user warned that the T4 hand-pushed circles and loop
  can't be exact (steering lock not yet known, limited room). The plan isn't
  changed. The shaft check uses wheel distance against gyro heading change
  over any steady-steering arc, so it doesn't need a closed circle.

## T2 findings on 2026-12-09 (`37b966f`)

- As of `37b966f`, `physical_sensors.launch.py` starts `ekf_filter_node`
  (`robot_localization` `ekf_node`) right after `static_tf`, with or without
  the LiDAR. Its parameters come only from the snapshot's `localization`
  group (`profile_revision` `physical-2026-12-09-2`). The fused variables
  (wheel vx, IMU vyaw) and frames are constants in the launch, not profile
  fields, because they are design decisions.
- The loader also requires absolute, distinct topic names and queue sizes
  from 1 to 1000. The launch doesn't check that `robot_localization` is
  installed, because the existing no-driver test stubs every package lookup;
  the `exec_depend` covers it.
- PyYAML reads `1e-6` as a string, so the profile writes `1.0e-6`.
- `./scripts/test-ros.sh`: 614 tests, 0 failures.

## T3 findings on 2026-12-09 (`3df002d`)

- As of `3df002d`, `ekf_synthetic_test` (domain 86) runs the installed
  `ekf_node` 3.8.3 with the launch-built parameters and the profile's
  `/tf_static` mount against best-effort synthetic inputs. This confirms the
  QoS research entry above for 3.8.3: best-effort publishers connect.
- Measured on synthetic, noise-free input: standstill exactly 0; worst
  position error 1.2 cm and yaw error 0.007 rad over 3 s straight and
  circle runs (tolerances 5 cm and 0.04 rad). A flipped-mount case shows a
  wrong mount reverses the turn.
- With `predict_to_current_time` the output is stamped at the filter's own
  time, within about 20 ms and never in the future. Steps in speed are
  followed within three or four 20 ms ticks. `/tf` starts before the first
  `/odometry/filtered`.
- Friction: a crashed first run left orphan `ekf_node` and
  `robot_state_publisher` processes that corrupted the next run. The test
  now sets `PR_SET_PDEATHSIG` on its children.
- Gates: `./scripts/test-ros.sh` 620 tests, 0 failures;
  `./scripts/test-sim.sh quick` passed both cases.

## Code review on 2026-12-09 (`1f01ced`)

An Opus reviewer ran the `code-review` skill against `v2..A4` at `1f01ced`,
with Opus sub-agents for the Standards and Spec axes. The report is a
supervisor note and isn't committed. It confirmed the bias learner's time
logic, the all-axis guard, the reader-thread locking, the 15-element config
order, snapshot-only EKF parameters and that nothing feeds
`/feedback/motion`.

- **Bug (P1):** nothing measured sideways speed, so the vy and ay variances
  grew without bound. A 60 s standstill probe of the installed `ekf_node`
  reached a pose y variance of 49 m² while the pose values stayed right.
  This contradicts the "tiny vy process noise" entries above, which are
  superseded. **Decision (user, recommended option):** the bridge publishes
  vy = 0 with a small variance on `/wheel/twist` and the EKF fuses it, the
  Nav2 pattern for car-like wheel odometry. A test checks the covariance
  stays bounded.
- **Risk (P3):** A3 saw ±1 encoder count at rest, and the learner needed
  exactly zero. **Decision (user, recommended option):** allow 1-count jitter
  per frame and a small net count per window, both in the profile.
- Should-fix, accepted: a guard breach restarts the dwell (P2); the input
  topic names are fixed in code, not editable in the profile (P4); learning
  gets its own tight wheel-gap limit instead of the 500 ms stale timeout
  (P5); the synthetic test forces its own domain (S1) and fails rather than
  skips when `robot_localization` is missing (S2).

## Review fixes on 2026-12-09 (`b0f05f7`, `9ca683a`, `6322a6f`)

A Sonnet implementer fixed the code review findings on `A4`.
`profile_revision` is now `physical-2026-12-09-3`. The T1 to T3 entries above
describe the code before these fixes; where they disagree, this entry wins.

- **P1, vy = 0 measured.** As of `b0f05f7` the bridge adds `linear.y = 0` to
  every `/wheel/twist` that carries a speed, with variance
  `wheel.lateral_sigma_mps` squared. The value is 0.05 m/s (CHOSEN: about 3
  degrees of tyre slip at 1 m/s, so a hard turn isn't forced to zero sideways
  speed). As of `9ca683a` the EKF fuses vx and vy, the process noise of ax, ay
  and az is exactly 0, and vy's is 1e-6. The earlier "tiny vy process noise"
  entries are superseded.
  - Probe of the installed `ekf_node` 3.8.3, 60 s standstill, pose y
    variance: before 49.1 m2 (twist vy 0.0785), after 1.5e-3 m2 (twist vy
    5.0e-6, a plateau). Pose x, y and yaw variance still grow linearly and
    slowly (x 7.7e-5, yaw 7.5e-5 at 60 s) because nothing observes position;
    that is dead-reckoning behaviour, not the earlier fourth-power growth.
  - `6322a6f` adds a 20 s standstill case to `ekf_synthetic_test` with
    absolute limits, a no-faster-than-linear check on the pose variances and
    a plateau check on the twist variances. With the old settings put back,
    it fails (y variance 0.53 m2 at 19.5 s against a limit of 5e-3).
- **P3, encoder jitter.** A wheel frame counts as standstill with
  |delta| of at most `imu_bias.standstill_max_delta_counts` (1), and the counts
  summed over a window must stay within `standstill_max_net_counts` (2). Both
  are required profile fields. A creep of one count every 0.4 s is rejected, one
  count per second is accepted. The T4 standstill check still has to record
  `gyro_bias_windows_learned`.
- **P2 and P5.** Any guard breach, or a net-count breach, restarts the dwell
  (the slow tail of a hand turn is waited out; a tail longer than the dwell
  itself is still learned). Learning uses its own `imu_bias.max_wheel_gap_s`
  (0.05 s, five wheel periods) instead of the 500 ms stale timeout, and a gap
  also restarts the dwell. Mutation check: with the old behaviour put back, the
  new guard, tail, gap and slow-roll tests fail.
- **P4 and S3.** The EKF input topics are constants (`WHEEL_TOPIC`,
  `IMU_TOPIC` in `physical_profile.py`), checked against the topics the
  bridge publishes. The profile keeps only the output `odometry_topic`, which
  can't equal an input and must be a valid ROS name (a token starting with a
  digit is rejected at load time; the review's claim about double underscores
  was wrong, rcl accepts them).
- **S1, S2, P6, flipped-mount liveness.** The synthetic test forces domain 86
  and localhost discovery for itself and its children, fails if
  `robot_localization` is missing, and builds the EKF parameters, remapping and
  static TF through `plan()` (the snapshot path). The flipped-mount case now
  runs through `run_case`, so it checks the filter is alive and prints logs.
- **Learner paths and diagnostics.** New core tests: clock resync, a
  backward ESP32 clock jump with and without restarted sequences, link loss
  without a banner, and a guard breach on each axis. The `standstill`
  diagnostic reads false once the IMU stream is stale.
- **Skipped.** The line-length and data-clump smells, the duplicated bias
  caps and the "restart session" helper (S5) were left as they are: no
  behaviour change and the reviewer called them optional. The gyro bias being
  below one LSB (review P11) is a T4 note, added to the plan's standstill
  item. The review's P7 (regular cases can't detect a wrong mount yaw) stays as
  the test docstring says.
- **Cost.** The synthetic test takes about 40 s (was about 18 s) and its CTest
  timeout is 240 s.
- **Gates at `6322a6f`.** `./scripts/test-ros.sh`: 658 tests, 0 failures
  (620 before). `./scripts/test-sim.sh quick`: both cases passed.
  `ekf_synthetic_test` passed three runs in a row. The sim doesn't run the
  EKF, so it is only a regression check.

## Review fixes on 2026-12-09 (`b0f05f7` → `f91e2ea`)

A Sonnet implementer fixed the accepted findings in four commits. Only the
tip is green, because the bridge, profile and launch changes depend on each
other. `profile_revision` is `physical-2026-12-09-3`.

- P1: `/wheel/twist` carries vy = 0 with `wheel.lateral_sigma_mps` 0.05,
  and the EKF fuses vx and vy. Process noise for ax, ay and az is 0, and for
  vy 1e-6. In the 60 s standstill probe, the pose y variance went from
  49.1 m² to 1.5e-3 m², and the vy variance levels off at 5e-6. The pose
  variances still grow slowly and linearly, as dead reckoning must. The
  test asserts no faster than linear growth and fails with the old settings.
- The learner tolerates 1 count per frame and 2 net per window. Guard and
  net-count breaches restart the dwell. `max_wheel_gap_s` is 0.05. The EKF
  input topics are shared constants, tested against the bridge.
- The synthetic test forces domain 86, fails if `robot_localization` is
  missing, and builds its parameters through `plan()`.
- Skipped: style-only smells. The review noted the learned bias is below
  one gyro LSB, so T4 checks whether the correction measurably helps.
- Gates: `./scripts/test-ros.sh` 658 tests, 0 failures;
  `./scripts/test-sim.sh quick` passed both cases.

## On-car results on 2026-12-09 (`c255e4d` → `d49cf42`)

See [A4 EKF on the car](2026-12-09-a4-ekf-on-car.md).

- The gyro-bias decision above is confirmed: a 5 min standstill drifted
  0.05° instead of about 5.2°. The review's one-LSB concern (P11) didn't
  bite; the corrected mean yaw rate was 2.6e-6 rad/s.
- The encoder-shaft risk above is resolved: the AS5600 reads the rear
  differential input (axle average), as `/wheel/twist` assumes.
- New finding: the BNO055 gyro reads about 6.5 % low about z. On
  2026-12-09 the user agreed to the supervisor's proposal of a measured
  scale. As of `efcfc71`, `imu_calibration.gyro_scale` is [1.0, 1.0, 1.07],
  applied after the bias. After a Pi rebuild at `d49cf42` (34 s), the bridge
  ran with that scale, odometry published at about 50 Hz, and every
  diagnostic was OK.
- The user and supervisor dropped the separate loop run: the full-lock
  circles closed within about 2–3 cm with the scale applied (offline replay).
- Open: the encoder reads about 13 % short in tight hand-pushed turns
  (recheck under motor drive, A6-phys). `ekf_synthetic_test` failed once in
  10 runs under `--ctest-jobs` on 2026-12-09 (wall-clock paced); it passes
  alone, which is how the clean gate runs it.
