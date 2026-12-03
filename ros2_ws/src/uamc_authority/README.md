# Motion authority

The [practice launch](../uamc_bringup/README.md) runs motion authority in
its own process. This process owns the final authorized motion output.

Motion authority independently checks the live arm, run, intent, lane, scan,
matched request, assessment, backend, recorder and motion feedback before it
issues a bounded command. It revokes authority on Stop or fault and requires
explicit fault reset with restored inputs and measured standstill. Expired
input or clock advancement is checked with wall time as well as ROS time.
Simulator evaluator pose stays on the scoring and display paths.

The [interface control document](../../../docs/rewrite/interface-control.md)
defines authority and provenance requirements. See the
[practice mission](../uamc_mission/README.md) for run registration and completion.
