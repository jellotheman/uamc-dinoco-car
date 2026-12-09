# Qualification practice mission

The [practice launch](../uamc_bringup/README.md) starts the mission process.
The practice mission steers through the [tracker seam](../uamc_tracking/README.md)
(parameters `tracker` and `bypass_tracker`, default `uamc_tracking/PurePursuitTracker`;
`tracker_parameters_file` is the ROS parameters file for a tracker made of ROS nodes, such as the
[Nav2 host](../uamc_tracking_nav2/README.md), default none)
on the perceived path and measures progress from simulated rear-axle speed. It holds at a fresh in-path obstacle, then confirms the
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

## Basic bypass tracking

The mission retains the clearance-checked lane-frame path and departure anchor.
It checks a fresh lane fit against the path's expected alignment and transforms
those same path points into the observed vehicle frame only inside the existing
drift bounds. Measured rear-axle travel approximates progress along the path;
it is not a global pose estimate. For the supported Basic practice profile the
bypass uses a fixed 0.35 m pure-pursuit lookahead; the shared lane and
Qualification lookahead remains unchanged. This simulation setting does not
validate other geometry or physical operation.

The first bypass state preserves the checked lane image and scan for departure
proof. Later bypass states reference independently current course-feature and
scan observations; their coverage is still the departure assessment, not a new
full-path clearance claim. Motion authority continues to require matching live
observations and independent stopping evidence.

The [interface control document](../../../docs/design/interface-control.md#if-run)
defines run identity and outcomes. The
[verification gate](../../../docs/design/verification-validation.md#first-increment-acceptance)
defines scoring. This package implements a simulation profile only.
