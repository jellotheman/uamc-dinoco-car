# Practice perception

Lane perception projects paired camera paint into a body-relative path.
The [practice launch](../uamc_bringup/README.md) starts lane perception and
stopping assessment. Isolated replay can also recompute the lane observation.

Stopping assessment uses the scan frame at acquisition, the same footprint
and wheelbase as the simulator profile, and the exact requested steering.
The assessment reports swept contact distance separately from nearest
footprint clearance. It checks the newly swept front and flanks, including
the rear-corner sweep during a turn. Invalid, occluded or insufficient
coverage yields unknown. The horizontal 360-degree simulation scan assumes
an obstacle intersects the scan plane and uses positive infinity for an
observed clear ray. Full physical coverage and obstacle observability remain
commissioning checks. The [ROS-free assessment library](../uamc_assessment/README.md)
computes swept geometry. The stopping node owns scan and request freshness,
TF lookup at acquisition time, and assessment provenance.

The shared sample header applies ROS time to source age and steady time to
source advancement. The stopping node, mission and authority each apply it
to their own inputs. See the [interface control document](../../../docs/rewrite/interface-control.md#shared-conventions).
