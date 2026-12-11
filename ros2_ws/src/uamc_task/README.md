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
| `handlers` | Rule-handler kind IDs the task runs, in activation order (`handler_kind::`: `obstacle_stop`, `stop_sign`, `crosswalk`, `bypass`, `finish_marker`). Mission's factory maps each ID to a class; the definition only names them. Arbiter ties go to the earlier one. |
| `aliases` | Other names the launch accepts (`qualification` for `obstacle_stop`). `find_task` takes only the ID; `find_task_named` takes either. |
| `practice_title`, `setup_summary` | Operator view strings. |
| `course_marks` | The scene and recording carry the Basic course marks (Basic scene file, course-feature recording topics). |
| `physical` | The task can run on the car today. |
| `reverse_allowed` | Whether the task may ever reverse. Both this and the live `TaskState.reverse_allowed` must be true. |

The definitions are compiled-in constants; band values stay session parameters.
T5 adds the start pose to this type; it does not add a second registry.

**For the launch layer (Python)** the build writes the registry to
`share/uamc_task/tasks.json` (`dump_registry`, from `registry_json()`), and
`uamc_sim.tasks` reads it (`known_ids`, `launch_names`, `canonical`, `course_marks`,
`physical`). The C++ definitions stay the only place a task is described; no task
name is compared anywhere else in production code. The scorers (`score_basic`) and the
smoke drivers are named for the task they serve and are not part of the registry.

Run the tests with `colcon test --packages-select uamc_task`.
