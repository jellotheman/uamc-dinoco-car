# Task definitions (`uamc_task`)

A ROS-free C++17 library: one `TaskDefinition` per task, in one registry
(`find_task`, `task_definitions`). Motion authority, the stopping assessment and
(from T4) mission and the behaviour layer read it, so a task's rules are data in one
place. It sits in its own package so mission, authority and perception can all
depend on it without a cycle. Decision: [Increment 3 D4](../../../docs/wiki/2026-12-10-increment-03-decisions.md).

| Field | Meaning |
| --- | --- |
| `id`, `title` | The action goal's task string (`obstacle_stop` is Qualification, `basic_heat` is Basic) and a display name. |
| `inputs` | Required inputs (`Scan`, `CourseFeatures`, `TaskState`), each with a freshness class (`Sensor` or `Command`, resolved to the session's `sensor_timeout_s` or `command_timeout_s`). |
| `reference_sources` | Names a `DriveRequestV2.source` may carry for this task (`lane_tracker` today). |
| `state_sources` | `TaskState.sources` names the state must carry and authority joins to its own input history (`camera`, `scan`). |
| `finish` | `FinishRule`: kind (`ObstacleBand`, `MarkerBand`), default band and the session parameters that override it, `needs_finish_state`. |
| `reverse_allowed` | Whether the task may ever reverse. Both this and the live `TaskState.reverse_allowed` must be true. |

The definitions are compiled-in constants; band values stay session parameters.
T4 adds the handler list to this type and T5 the start pose; neither adds a second
registry. Run the tests with `colcon test --packages-select uamc_task`.
