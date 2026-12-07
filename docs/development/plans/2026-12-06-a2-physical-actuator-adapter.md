# Task A2 · v2 physical actuator adapter plan

2026-12-06. Implementation and offline verification plan for **Task A2** of the
[Pre-Increment 3 physical navigation plan](2026-12-06-pre-increment-03-physical-navigation.md),
on branch `A2` forked from `v2` (`d4423b7`).

## Goal & scope

Build the **v2 physical actuator adapter** (`physical_adapter`) in C++17 inside
`ros2_ws/src/uamc_bringup/`, translating `motion_authority`'s approved
`/drive/authorized` (`AuthorizedDriveV2`) Ackermann commands into normalized
`S,<steer>,<throttle>\n` serial frames for the Dinoco ESP32 firmware
(`UAMC_ENABLE_LEGACY_PWM=1`).

- **In scope (offline, no vehicle required):**
  - Strict measured actuator calibration loader (`actuator_calibration.{hpp,cpp}`)
    preserving v1's version 1 YAML schema, provenance checks, monotonic
    interpolation, deadband, and no-extrapolation rules.
  - ESP32 serial protocol codec & line classifier (`esp32_protocol.{hpp,cpp}`)
    aligned with Round 5 `dinoco_esp32` (`READY,UAMC,1,LEGACY_PWM`, rejection of
    `READY,UAMC,1,SENSORS` and `FAULT,UAMC,...`, and CRC-16/CCITT-FALSE
    validation of interleaved `I1`/`W1` telemetry lines).
  - Bounded POSIX serial worker (`serial_transport.{hpp,cpp}`) with exclusive
    open (`TIOCEXCL`), `poll()`-bounded read/write timeouts, handshake handling
    across interleaved telemetry, generation-based invalidation, no command
    replay, and fail-closed disconnect (no auto-reconnect).
  - Pure adapter state machine (`physical_adapter_core.{hpp,cpp}`) enforcing
    `IF-ACTUATION` and `sim_adapter` invariants (session/backend/sequence
    checks, source age & future skew bounds, armed/run identity requirement for
    nonzero speed, neutral requalification after startup/fault, local command
    expiry watchdog, clock rollback/stall checks, and honest `BackendStatus`
    without fabricating `/feedback/motion`).
  - Thin ROS 2 node (`physical_adapter_node.cpp`) installed as
    `uamc_bringup/physical_adapter`.
  - Comprehensive GoogleTest suite (`test_physical_adapter.cpp`) including real
    Linux PTY end-to-end transport tests.
- **Out of scope (deferred to U4 / A3 / A6-phys):**
  - Physical vehicle bench test (`U4`), real calibration measurements, live
    ESP32 flashing, ROS sensor bridging (`A3`), and modifying `uamc_firmware`
    or `practice.launch.py`.

## Module boundaries (`ros2_ws/src/uamc_bringup/`)

```text
src/physical_adapter/
├── actuator_calibration.hpp / .cpp   # Strict v1 YAML loader + command mapper
├── esp32_protocol.hpp / .cpp         # S,steer,throttle encoder + Round 5 line/CRC classifier
├── serial_transport.hpp / .cpp       # SerialPort seam + POSIX termios/poll worker
├── physical_adapter_core.hpp / .cpp  # Pure IF-ACTUATION state machine & watchdog
└── physical_adapter_node.cpp         # Thin rclcpp::Node wrapper
test/
└── test_physical_adapter.cpp         # GTest unit + Linux PTY end-to-end suite
```

## Contracts & invariants

1. **Calibration (`actuator_calibration`):**
   - Exact v1 YAML schema: `version: 1`, `provenance` (8 non-empty,
     non-placeholder string fields), `steering` (`deadband_rad`, `samples`),
     `throttle` (`deadband_mps`, `samples`). Reject duplicate keys, missing or
     extra keys, booleans, NaN/Inf, out-of-range outputs outside `[-1, 1]`,
     non-increasing inputs, non-monotonic outputs, missing zero center or
     missing negative/positive steering travel, or invalid throttle neutral.
   - `validate_caps(max_speed, max_steering)` verifies operating caps fit within
     the measured envelope.
   - `map_command(speed_mps, steering_rad)` rejects negative speed or
     out-of-envelope values; maps `0 < speed < min_moving_speed` to calibrated
     neutral with `sub_minimum_speed = true`; clamps `|steering| <= deadband_rad`
     to `0.0`; piecewise linear interpolation otherwise.
2. **Protocol (`esp32_protocol`):**
   - `encode_drive_command(steer, throttle)` formats `S,%.3f,%.3f\n`, mapping
     `-0.000` to `0.000`, rejecting non-finite or out-of-`[-1, 1]` values.
   - `classify_esp32_line(line)` recognizes:
     - `READY,UAMC,1,LEGACY_PWM` → actuation ready
     - `READY,UAMC,1,SENSORS` → wrong firmware (fail handshake)
     - `FAULT,UAMC,...` → firmware fault (fail handshake)
     - `I1,...` / `W1,...` with valid CRC-16/CCITT-FALSE (`0x1021`, init `0xFFFF`) → telemetry (ignored safely during handshake and active session)
     - `I1,...` / `W1,...` with invalid CRC → invalid telemetry
     - Anything else → unknown line
3. **Serial transport (`serial_transport`):**
   - Explicit device path (no fallback), 115200 8N1 raw, exclusive open.
   - Handshake waits up to `handshake_timeout`, tolerating valid `I1`/`W1`
     telemetry frames emitted during the firmware's 3 s startup neutral, and
     fails immediately on `READY,UAMC,1,SENSORS`, `FAULT,UAMC,...`, oversized
     lines (>128 bytes), EOF, or timeout.
   - Immediately sends calibrated neutral upon handshake before marking ready.
   - Single pending slot with generation invalidation. Calibrated neutral cannot
     be replaced by motion and must be fully written to the host before motion
     can proceed. Bound TX by the remaining command budget and the write timeout;
     recheck generation and budget before each nonblocking write. Drop expired
     motion when no bytes were accepted. If a stale frame was partially accepted,
     close without writing any suffix. Host writes cannot recall accepted bytes
     or prove controller acceptance. Check available RX before TX; an active
     `READY` is session loss. No auto-reconnect; `close()` attempts neutral if
     the link can still safely write a full frame.
4. **Adapter core (`physical_adapter_core`):**
   - Consumes `AuthorizedDriveV2` fields matching `session_id`,
     `backend_session_id`, strictly increasing `sequence`, `frame_id == "base_link"`,
     canonical wire `stamp > 0`, source age in `[-future_tolerance, max_source_age)`, finite
     `speed` in `[0, max_speed]`, `|steering| <= max_steering`, and non-empty
     `arm_id` & `run_id` whenever `speed > 0`.
   - Requires a fresh neutral command (`speed == 0`, `|steering| <= deadband`)
     after startup and after any command fault/expiry, fully written at the host
     before non-neutral motion.
   - Local command expiry (`command_timeout`) and ROS clock rollback/stall
     invalidate active motion and command neutral, checking the previous decision
     and stall before processing a renewal.
   - Never fabricates `MotionFeedback`. Status defaults to `/physical/backend`;
     future physical-only launch must explicitly bind the authority input.

## Verification & bookkeeping

1. Run `./scripts/test-ros.sh` from repository root (clean Jazzy build + all
   registered tests including `test_physical_adapter`), then `./scripts/test-sim.sh quick`.
2. Run independent read-only review via `reviewer` subagent on the branch diff.
3. Update `ros2_ws/src/uamc_bringup/README.md` with a concise section
   documenting `physical_adapter` and its offline tests.
4. Record dated results in `docs/wiki/2026-12-06-a2-physical-actuator-adapter.md`
   and link it in `docs/wiki/index.md`.
5. Note Task **A2** offline completion in
   `docs/development/plans/2026-12-06-pre-increment-03-physical-navigation.md`
   (keeping **U4** unticked until vehicle bench verification).
