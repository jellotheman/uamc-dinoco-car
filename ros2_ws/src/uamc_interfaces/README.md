# Practice interfaces

See the [interface control document](../../../docs/rewrite/interface-control.md)
for authority and provenance. The practice action UUID becomes the run ID.
The current authority revision is an Arm and Reset precondition. Stop targets
the current authority session and can revoke any arm within that session.
Registration reserves the arm and proposed run. The first fresh intent
activates the reservation. Completion binds to the active arm and run. Command, lane and scan
stamps identify distinct source samples. All transport is local to the
selected ROS session. These bindings do not enable physical output.
