# Practice interfaces

The Basic observation bindings use two separate recorded streams.

| Topic | Message | Time and validity |
| --- | --- | --- |
| `/perception/course_features` | `CourseFeatures` | Header identifies the original color image. A valid ground view reports explicit observed flags for the stop, crosswalk and finish edges. Distances are forward from the rear axle in the acquisition-time body frame. |
| `/perception/crossing_occupancy` | `CrossingOccupancy` | Header identifies the original scan and `camera_stamp` identifies its paired input. A valid pair may report an unobserved region or Unknown coverage. Only observed Clear coverage resolves the region; consumers also check both original sources for freshness. |


See the [interface control document](../../../docs/rewrite/interface-control.md)
for authority and provenance. The practice action UUID becomes the run ID.
The current authority revision is an Arm and Reset precondition. Stop targets
the current authority session and can revoke any arm within that session.
Registration reserves the arm and proposed run. The first fresh intent
activates the reservation. Completion binds to the active arm and run. Command, lane and scan
stamps identify distinct source samples. All transport is local to the
selected ROS session. These bindings do not enable physical output.
