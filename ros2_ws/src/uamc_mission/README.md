# Qualification practice mission

The [practice launch](../uamc_bringup/README.md) starts the mission process.
The practice mission uses the [lane tracker](../uamc_tracking/README.md) on the
perceived path and measures progress from simulated rear-axle speed. It holds at a fresh in-path obstacle, then confirms the
declared clearance and measured standstill dwell before asking motion
authority to complete the run. The action goal UUID identifies the run.

Start reserves the current arm before the action server admits the goal.
The first fresh matching intent activates the reservation. An unused
reservation expires at twice the command watchdog and disarms without
producing an active run. The action server allows up to 180 ms for its
registration reply on a separate executor thread to preserve this ordering.
Direct Stop remains available during that wait. Cancel, Complete and Fault
share one asynchronous terminal request slot. Completion uses the latest
observed authority revision for the matching run and arm. Mission keeps
renewing the hold and can retry on a later revision while its own finish
criteria remain met.

A service reply is not a terminal result. On matching revocation from motion
authority, the mission publishes `/mission/result` once. A completed run
succeeds and a faulted run aborts, even if action cancellation was accepted.
A cancelled run reports `CANCELED` only for a canceling goal; direct Stop
without action cancellation reports `ABORTED` with a `CANCELLED` result.

The [interface control document](../../../docs/design/interface-control.md#if-run)
defines run identity and outcomes. The
[verification gate](../../../docs/design/verification-validation.md#first-increment-acceptance)
defines scoring. This package implements a simulation profile only.
