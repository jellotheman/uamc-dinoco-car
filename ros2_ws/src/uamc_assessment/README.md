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
[IF-OBSTACLE](../../../docs/design/interface-control.md#if-obstacle).

The forward sweep's optional `PrioritizeDetectedObstacles` policy is used for
physical Qualification commissioning. It reports detected obstacles even if
coverage elsewhere in the sweep is incomplete. An unknown result gives the
calculated horizon when some newly traversed space was observed. It gives
zero for invalid geometry or a sweep with no usable observations. The horizon
on an unknown result describes the sweep length, not the observed clear distance.

Run the deterministic geometry fixtures from the built
[workspace](../README.md) with `colcon test --packages-select uamc_assessment`.

## Angle helpers

`uamc_assessment/angle.hpp` (header-only, ROS-free) holds the one planar-angle helper
set: `wrap_angle` (an angle in (-pi, pi]) and `yaw_from_quaternion`. Mission, the course
library (`uamc_course`), the operator view and the odometry relay use it; add a new
angle helper here rather than a local copy.

## Candidate paths and conflict regions

Use `assess_path` to check the full footprint of a local candidate, including the
return to lane. Each sample poses the rear axle with x, y and yaw in a common
assessment frame. Use 2–1,024 samples, start progress at zero, and supply up to
3 m of cumulative progress. Progress must strictly increase, bound each
XY chord, and step by at most 1 cm, with a 1 µm numerical tolerance on chord
and spacing comparisons. Adjacent poses interpolate linearly in XY and
through the shortest yaw change, which may be at most 0.10 rad per segment.
The first sample is the footprint currently occupied at scan acquisition.
The source should pass the sampled reference it intends to follow under this
interpolation contract.

Each sample uses the larger padding of its adjacent segments, with a 9 mm
minimum. Half the segment's translation bound plus half the corner arc length
bounds the movement of each footprint point to its nearest sample. This
includes between-sample coverage in the query. The scanner and its blind
range must lie inside the initial footprint, conservatively inset to account
for the scan's angular resolution.

Use `assess_conflict_region` to check a closed oriented rectangle defined by
its center, yaw and positive half-extents. This query requires coverage from
near to far, including the boundary and any part inside the scanner's blind
range. The rectangle can lie anywhere around the scanner. Both calls use
metres and radians.

Pass the original full-circle scan and a scan-to-assessment transform at
acquisition. The queries check for finite, nearly horizontal, right-handed
rigid transforms. They use the range of each measured beam over its angular
cell and conservatively include cells that can touch a query boundary. A
return in the queried region or padded sweep reports `Occupied`. Invalid
beams, occlusion and insufficient range yield `Unknown` when they leave an
unobserved part of the query. `Clear` applies to the complete queried geometry
at the supplied scan's resolution. Positive infinity denotes a clear ray
only when supplied by the sensor. Source freshness and feature association
belong to the caller. These queries express regional or candidate coverage.
Continue to use `assess` for stopping distances on the exact motion request.
