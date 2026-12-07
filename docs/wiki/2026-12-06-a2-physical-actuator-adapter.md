# A2 physical actuator adapter — offline review-fix verification

2026-12-06/07 · Branch `A2` (merged to `v2`), based on `d4423b7`.
See the [A2 plan](../development/plans/2026-12-06-a2-physical-actuator-adapter.md)
and the [adapter operating constraints](../../ros2_ws/src/uamc_bringup/README.md#physical-actuator-adapter).

## Review fixes and evidence

Two independent blocking review rounds (9 findings total) were fixed and
re-verified by a final independent read-only PASS review:

- Check prior decision expiry and clock stalls before a fresh drive callback can
  renew either. A merely queued renewal keeps a separate budget and never
  replaces the last written motion's watchdog budget. Bound each TX attempt by
  the remaining source and steady budget, and order invalidation against the
  nonblocking write syscall in one lock scope. Tests skip the timer and force
  backpressure, including short writes with only the newline remaining. A stale
  partial frame closes the link without a suffix.
- Keep required neutral ahead of motion and watch previous motion until the
  complete neutral frame is written at the host. An interleaved repeat `READY`
  or firmware fault fails the link before transmitting pending motion, including
  a split banner with its newline withheld (TX inhibited while an incomplete
  `READY,`/`FAULT,` record is pending).
- Validate timestamp wire fields after identity/sequence filtering instead of
  constructing a throwing ROS time. Reject YAML numerics whose value would
  silently differ from the v1 PyYAML `SafeLoader` semantics (octal `010`,
  unsigned-exponent `1e-3`, `.5`, `0.`), while keeping `!!float 1.0e-3` → 0.001
  and `!!int 0` → 0.0.

On the final sources, `git diff --check` passed, and `./scripts/test-ros.sh`
built all nine packages and reported **306 tests with no failures, errors or
skips**, including **32 adapter tests**. `./scripts/test-sim.sh quick` passed
both nominal cases: Qualification `geometry_pass=true` with **0.210 m** finish
clearance, and Basic `pass=true` with **5.48 m** mission progress (ROS domain 108,
evidence root `/tmp/uamc-sim.ALBwgirg`).

## Open gates

Host write completion neither recalls already accepted bytes nor verifies
firmware consumption, PWM, cutoff, or physical standstill. Simulation runs the
simulator adapter, not the physical adapter. No live or replay launch or
firmware changed, and no hardware was exercised. Keep drive power disabled
pending **U4** restrained bench verification; **A3** measured feedback remains
separate. The physical backend status topic defaults to `/physical/backend` and
requires an explicit authority binding in a future physical-only launch.
