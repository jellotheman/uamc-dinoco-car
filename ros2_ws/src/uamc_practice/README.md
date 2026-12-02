# Qualification practice driving

The [practice launch](../uamc_bringup/README.md) starts four C++ nodes.
Lane perception projects paired camera paint into a body-relative path.
The practice mission tracks that path and measures progress from simulated
rear-axle speed. It holds at a fresh in-path obstacle, then confirms the
declared clearance and measured standstill dwell before asking motion
authority to complete the run. The action goal UUID identifies the run.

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

Motion authority independently checks the live arm, run, intent, lane, scan,
matched request, assessment, backend, recorder and motion feedback before it
issues a bounded command. It revokes authority on Stop or fault and requires
explicit fault reset with restored inputs and measured standstill. Expired
input or clock advancement is checked with wall time as well as ROS time.
Simulator evaluator pose stays on the scoring and display paths.

Start reserves the current arm before the action server admits the goal.
The first fresh matching intent activates the reservation. An unused
reservation expires at twice the command watchdog and disarms without
producing an active run. The action server allows up to 180 ms for its
registration reply on a separate executor thread to preserve this ordering.
Direct Stop remains available during that wait. Cancel and completion use
asynchronous authority requests.

The [interface control document](../../../docs/rewrite/interface-control.md)
defines authority and provenance requirements. The
[verification gate](../../../docs/rewrite/verification-validation.md#first-increment-acceptance)
defines scoring. This package implements a simulation profile only.
