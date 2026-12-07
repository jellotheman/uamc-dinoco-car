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

## Deslop pass (2026-12-07)

A read-only deslop sweep of the merge diff (run `1a4a5b9e`, glm-5.3 via the
user's current provider) returned **OK — clean, not slopped**: the contract
comments and both `catch` boundaries (worker thread top, YAML parse) are
justified; no AI-narration phrasing was found. Actions taken from it at
`39c3810`:

- Removed the unreachable second `if (neutral_budget_) return;` guard on the
  motion path of `physical_adapter_core.cpp` (first flagged by the acceptance
  review's P2 note).
- Deleted the unused `#include <memory>` from `actuator_calibration.cpp`.
- Deleted the four decorative `// ==== N. ... ====` section banners from
  `test_physical_adapter.cpp` (no other test file in the repo uses them).

Skip-listed by the reviewer: `<cmath>` include-order nit, `require_exact_keys`
triple-throw shape, `warn_unused_result` silencing idiom, and the plan doc's
"Comprehensive GoogleTest suite" phrasing (historical record, left as written).
`test-ros.sh` was re-run on the deslopped sources before committing.
