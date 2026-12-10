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
it is not a global pose estimate. The bypass plans its swerve and proves the
footprint and lane containment (`BypassReference`, `bypass.hpp`) before any
tracker is asked. Its re-anchored points then go through the same reference
adapter as the lane path to the tracker selected for the bypass: parameter
`bypass_tracker` (a pluginlib class, default `uamc_tracking/PurePursuitTracker`),
with `bypass_tracker_parameters_file` for the Nav2 host. It is a separate
instance from the lane's (named `bypass`, so a host runs as `/tracker/bypass`
and `/tracker/bypass_costmap`) with a fixed 0.35 m lookahead for the supported
Basic practice profile; the shared lane and Qualification lookahead remains
unchanged. An odom-frame bypass tracker reads the same odometry and transform
tolerance as the lane tracker, and a single missed tick while driving the
bypass keeps the last steering for the sensor timeout (`SteeringHold`); a
persistent failure is still lost evidence. Qualification loads no bypass
tracker. This simulation setting does not validate other geometry or physical
operation.

The first bypass state preserves the checked lane image and scan for departure
proof. Later bypass states reference independently current course-feature and
scan observations; their coverage is still the departure assessment, not a new
full-path clearance claim. Motion authority continues to require matching live
observations and independent stopping evidence.

The [interface control document](../../../docs/design/interface-control.md#if-run)
defines run identity and outcomes. The
[verification gate](../../../docs/design/verification-validation.md#first-increment-acceptance)
defines scoring. This package implements a simulation profile only.
