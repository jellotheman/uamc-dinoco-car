# Steering recalibration at ±750 µs and accepted route radius gap

2026-12-14 · branch `increment-3` · calibration/firmware commit `907a089` (followed by test/docs sync).

T10 steering sweeps were repeated after widening `kSteeringSpanUs` in
`ros2_ws/src/uamc_firmware/dinoco_esp32/drive_pwm.h` from ±400 µs (`861eb64`) to ±500 µs
(`steer2.jsonl`) and then ±750 µs (`steer3.jsonl`, 750–2250 µs around 1500 µs neutral).
Throttle PWM (`±300 µs`) did not change, so the committed `throttle2.jsonl` speed table
(max measured `0.179 m/s`, cap `0.17 m/s`) was kept unchanged.

## Measurements and validation

| Recording / check | Span | Left lock | Right lock | Symmetric limit / radius |
| --- | --- | --- | --- | --- |
| `steer1.jsonl` (`861eb64`) | ±400 µs | 0.541 m (0.405 rad) | 0.591 m (0.374 rad) | 0.374 rad / 0.592 m |
| `steer2.jsonl` | ±500 µs | 0.501 m (0.434 rad) | 0.544 m (0.403 rad) | 0.403 rad / 0.545 m |
| `steer3.jsonl` (committed) | ±750 µs | **0.485 m** (0.446 rad) | **0.470 m** (0.458 rad) | **0.446 rad / 0.486 m** |
| `steer4-tape.jsonl` (tape triangle) | ±750 µs | 0.475 m | 0.475 m | — |
| `steer4-tape.jsonl` (chord + gyro) | ±750 µs | 0.455 m | 0.429 m | — |

Three independent measurements bracket the ±750 µs full-lock turning radius at **0.43–0.50 m**.
The `steer3.jsonl` fitter dropped full left (`-1.0`, settled `v/ω` 0.489 m) against `-0.75`
(0.485 m), and the tape check confirmed both commands trace effectively the same circle: at the
0.08 m/s circle throttle the front tires scrub even when the wheels visually point steeper toward
the mechanical stops (hand-pushed A4 radii 0.341 m left / 0.410 m right). Widening PWM further
therefore buys no usable path radius.

The stock MJX Hyper Go H12Y+ steering servo is the **S2090S** (manual p. 27), whose pulse-width
limit is unpublished; the ±750 µs span was verified on the car with no binding at either lock
before the on-ground sweeps.

## Route reference contract (user decision, 2026-12-14)

Checking `course_export` on the Intermediate route (`start_route` via `318,333` to `227`)
shows the route plans up to `0.4282 m` and refuses from `0.4283 m` upward (nodes 59, 54,
334, 333 need 0.428–0.437 m). Rather than redrawing the route or widening `reference.yaml`, the
user decided to:

- Keep `ros2_ws/src/uamc_course/config/reference.yaml` at `min_radius_m: 0.411` so all
  courses and tests plan cleanly.
- Accept full-lock steering saturation and any resulting lane-boundary point loss on those four
  tight Intermediate turns (Qualification's 0.665 m curve fits with margin).
- Update `test_route_reference_config.py` to enforce `reference == 0.411` and
  `profile_radius >= reference`. It now passes and is **no longer a known red blocker** for
  Track B, simulation, or commissioning.

## Open physical scope

This closes T10 actuator calibration and firmware span updates only. T9 camera calibration
(provisional simulator FOV in `camera_calibration.yaml`), LiDAR near-range stopping coverage,
and T11/T12 physical qualification/tracker runs remain open.

Raw recordings are stored locally outside git under
`~/.local/state/uamc/rewrite-delivery/increment-03-evidence/car/a6phys-t8/`.
