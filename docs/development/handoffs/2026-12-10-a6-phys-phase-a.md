# A6-phys Phase A handoff

Written 2026-12-10 on branch `A6-phys` at `c5f0053` plus the commit that adds
this note, in the worktree `/home/sreer/projects/uamc-a6-phys`. Every claim was
true then; check branches and the plan before acting.

It continues the [A6-sim close handoff](2026-12-10-a6-sim-close.md). A6-phys
is the last task of the
[pre-Increment 3 plan](../plans/2026-12-06-pre-increment-03-physical-navigation.md).

## 1. Checkpoint

- **Phase A (no car) is complete** on `A6-phys`: T1–T6, an Opus code review,
  and fixes F1 (DRIVE firmware handshake) and F2. Not merged, **not pushed**.
- **Plan:** [A6-phys plan](../plans/2026-12-10-a6-phys-physical-trial.md).
  **Decisions and the per-ticket record:**
  [A6-phys decisions](../../wiki/2026-12-10-a6-phys-decisions.md) (D1–D9, the
  user's DRIVE rename and default, the review, every ticket's commits).
- **Car runbook:** [car commissioning](../../guides/car-commissioning.md),
  T7–T12 step by step for the user.
- **Firmware:** the repo's sketch builds the DRIVE firmware by default
  (`UAMC_ENABLE_DRIVE 1`, banner `READY,UAMC,2,DRIVE`). The car still runs
  the sensors-only firmware from A5. Flash only in T7.

## 2. Verification

Final gates on 2026-12-10, once from a single clean build: `test-ros.sh`
1462 tests, 0 failures; `test-sim.sh all` 10 of 10; `test-replay.sh` passed;
`test-firmware.sh` passed. None of this is physical evidence.

## 3. Environment

- **Pi:** off during Phase A. The SSH helper from an earlier session is a
  password-prompt wrapper in a session scratchpad, outside the repo; it holds
  a credential and must never be copied into any file. The Pi's hotspot
  address has changed before.
- **Pi container:** must be recreated to map the webcam's by-id node to
  `/dev/video0` (bringup README, "Pi scripts"). The Nav2 controller, RPP and
  `usb_cam` packages are still unchecked there; `scripts/pi-setup.sh`
  installs and checks them.
- **Builds:** don't rebuild per gate. Iterate with `--incremental`; run one
  clean `test-ros.sh` at the end and reuse its install with
  `--install-base` for every sim mode and replay.

## 4. Next actions

1. **The user brings the car online** (sensors-only firmware still flashed).
   Read-only checks first: container packages, `/dev/serial/by-id` and
   `/dev/v4l/by-id`, camera modes, and whether opening the port resets the
   ESP32.
2. **Ask before pushing `A6-phys`** to `origin`; the Pi gets code only by
   `git pull`.
3. **Phase B, T7–T12**, following the runbook: Pi setup and DRIVE flash, U4
   bench test, camera calibration, actuator sweep, Qualification with
   `lane_steering`, then `rpp`. Nothing drives on the ground until T8 passes
   and the user agrees.
4. **Close:** evidence page, tick A6-phys and U4, carried-forward items,
   merge `--no-ff` into `v2`, remove the worktree and branch. Then the
   plan's [Closing this plan](../plans/2026-12-06-pre-increment-03-physical-navigation.md#closing-this-plan):
   move open items into the Increment 3 plan and build the context packet,
   **asking the user about the reading tiers first** (still open since
   2026-12-10). Basic on the car (white-mark perception) moves to Increment 3.
