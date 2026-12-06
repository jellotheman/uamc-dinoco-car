# Situation-based testing framework on 2026-12-06

On 2026-12-06, following the
[Basic bypass live-evidence fix](2026-12-06-basic-bypass-live-evidence.md) and
[Round 5 firmware work](2026-12-06-review-fix-round-5-firmware.md) (base
`15f7982` on `v2`), we replaced the ad-hoc verification flow and routine
archived-scorer checks with a unified, situation-based testing framework.

## Decisions

- **Replace routine `scorer_regression` checks with situation-specific commands
  under `scripts/`:**
  - `scripts/test-ros.sh` — canonical clean ROS 2 Jazzy build and full
    `gtest`/`pytest` suite (`scripts/verify-jazzy.sh` now delegates to it so
    `.github/workflows/verify-jazzy.yml` stays unchanged).
  - `scripts/test-firmware.sh` — host C++17 + Python decoder/transcript/PTY
    tests plus both ESP32 `arduino-cli` builds (`UAMC_ENABLE_LEGACY_PWM=0/1`).
  - `scripts/test-sim.sh [quick|basic|qual|all]` — live headless Gazebo
    simulations on an isolated localhost `ROS_DOMAIN_ID` (never 97),
    immediately graded by `score_practice` and `score_basic` on the **fresh**
    recordings.
  - `scripts/test-replay.sh` — isolated domain-97 `replay_smoke.py --live`
    check against a fresh or supplied closed session alongside a separate
    disarmed live Gazebo graph.
  - `scripts/test-scorer-compat.sh` — niche wrapper around `scorer_regression
    compare` strictly for edits to offline scorers or archived `.msg` schemas,
    never for normal runtime rounds.
- **Add fast Gazebo-free cross-node contract coverage in `uamc_bringup`:**
  Added `ros2_ws/src/uamc_bringup/test/test_mission_authority_contract.py`
  (`mission_authority_contract_test` on localhost domain 83), wiring the real
  `practice_mission` and `motion_authority` executables together to verify
  sustained Basic bypass past the 0.35 s freshness window, safe faulting on
  frozen live sensors, and direct `/authority/stop` action/result agreement in
  ~11 seconds inside `./scripts/test-ros.sh` and CI.
- **Canonical testing guide & updated project rules:**
  Added [docs/guides/testing.md](../guides/testing.md) with a "What did I
  change? → What to run" table, archived
  [docs/archive/scorer-regression.md](../archive/scorer-regression.md), and
  updated `AGENTS.md`, `README.md`, `docs/README.md`, `ros2_ws/src/README.md`,
  `ros2_ws/src/uamc_bringup/README.md`, and the
  [thermo-nuclear review fix plan](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md)
  (also deferring Round 7 Scoring until last, after Rounds 6 and 8).

## Evidence

- **`./scripts/test-firmware.sh`:** Passed — C++17 (`UAMC_ENABLE_LEGACY_PWM=0`
  and `1`), 16 Python tests (0.188 s), and both ESP32 `arduino-cli` builds
  (310,612 B / 333,543 B flash).
- **`./scripts/test-ros.sh`:** Passed — all 9 ROS packages built, **253 Colcon
  test entries, 0 errors, 0 failures, 0 skipped**, including all 3 new
  `mission_authority_contract_test` cases in 10.55 s.
- **`./scripts/test-sim.sh quick` (domain 112):** Passed — Qualification
  `nominal` (`completed`, `geometry_pass=true`, clearance `0.210 m`) and Basic
  `nominal` (`pass=true`, progress `5.48 m`).
- **`./scripts/test-replay.sh` (domain 97 replay + domain 113 live):** Passed
  — 1,026 historical commands, 305 valid recomputed lanes, 2,075 neutral live
  commands with zero live-graph leakage.

Physical vehicle commissioning and bench actuation checks remain separate
manual gates and are not established by any automated script above.
