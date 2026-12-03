# Swept stopping assessment

`uamc_assessment::assess` evaluates the forward sweep of a rectangular
footprint along a constant-curvature path. The C++17 interface takes the
scan angles and ranges, scan-to-base transform, footprint extents, curvature
and horizon. Distances are in metres and angles are in radians. Use finite
positive footprint extents and a finite positive horizon. Pass finite
curvature in inverse metres, with positive curvature turning left. The
practice adapter caps the horizon at 3 m.
The assessment frame is the rear axle, with x forward and y left.

The result distinguishes occupied, clear to the stated horizon, and unknown.
Occupied coverage reports travel to conservative swept contact and the
nearest initial footprint separation from a return in the sweep. Clear
coverage uses positive infinity for both distance fields. Unknown coverage
reports the reason, with zero-filled distance fields. An assessment yields
unknown if the horizon cannot be represented by the sweep's step counter
when sampled at intervals of up to 1 cm.

The library uses a near-horizontal full-circle scan with a positive angular
increment and an origin within the footprint. Positive infinity in a scan
range represents an observed clear ray. Invalid or occluded rays and
insufficient sensor range yield unknown when they prevent evaluating the
sweep. The [ROS adapter](../uamc_perception/README.md) handles source freshness,
TF lookup at acquisition time, and request provenance under
[IF-OBSTACLE](../../../docs/rewrite/interface-control.md#if-obstacle).

Run the deterministic geometry fixtures from the built
[workspace](../README.md) with `colcon test --packages-select uamc_assessment`.
