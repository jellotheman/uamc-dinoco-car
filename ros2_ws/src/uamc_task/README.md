# Task definitions (`uamc_task`)

A ROS-free C++17 library (plus the small Python reader of its registry file): one `TaskDefinition` per task, in one registry
(`find_task`, `task_definitions`). Motion authority, the stopping assessment and
(from T4) mission and the behaviour layer read it, so a task's rules are data in one
place. It sits in its own package so mission, authority and perception can all
depend on it without a cycle. Decision: [Increment 3 D4](../../../docs/wiki/2026-12-10-increment-03-decisions.md).

| Field | Meaning |
| --- | --- |
| `id`, `title` | The action goal's task string (`obstacle_stop` is Qualification, `basic_heat` is Basic) and the name authority puts in its status texts. |
| `reference_sources` | The `Source`s a `DriveRequestV2.source` may name for this task (`LaneTracker` for Qualification and Basic; `CourseReference` and `LaneTracker` for the signal, roundabout and Intermediate tasks (B8); `CourseReference` for parking). Authority requires the course reference itself on a route task. |
| `state_sources` | The `Source`s (`Camera`, `Scan`) the `TaskState` must carry and authority joins to its own input history. Empty means authority does not gate on a task state (Qualification). |
| `finish` | `FinishRule`: kind (`ObstacleBand`, `MarkerBand`), default band and the session parameters that override it. |
| `handlers` | Rule-handler kind IDs the task runs, in activation order (`handler_kind::`: `obstacle_stop`, `stop_line`, `crosswalk`, `bypass`, `finish_marker`, and the sim-only route tasks' `signal`, `roundabout`, `parking`, `route_finish`). The sim-only `parking` and `intermediate` (T12: `crosswalk`, `signal`, `roundabout`, `parking` on the connected route; mission runs them in route order) tasks are the only ones with `reverse_allowed`, and finish on `FinishKind::BayPose`. Mission's factories map each ID to a class; the definition only names them. Arbiter ties go to the earlier one. |
| `aliases` | Other names the launch accepts (`qualification` for `obstacle_stop`). `find_task` takes only the ID; `find_task_named` takes either. |
| `practice_title`, `setup_summary` | Operator view strings. |
| `course_marks` | The scene and recording carry the Basic course marks (Basic scene file, course-feature recording topics), and authority requires current course features. |
| `physical` | The task can run on the car today. |
| `start_id` | D12: the overlay start (`uamc_course` `starts`, by ID) the car is placed at; the [course matcher](../uamc_localization/README.md) initialises its route position from it. Empty for Qualification and Basic (fixed scenes, no course); the sim-only `signal_junction` and `intermediate` (`start_route`), `roundabout` (`start_ring_318`) and `parking` (`start_bays`) tasks set it. It is the default start of a course session; a scene manifest's block for the task may override it (`uamc_sim` `course_world.task_start`). A task with a `start_id` is a route task: `tasks.json` carries `route: true` and the launch reads that, not a task list. |
| `reverse_allowed` | Whether the task may ever reverse. Both this and the live `TaskState.reverse_allowed` must be true. |

`Source` is the typed name of an input that task state and drive requests refer to
(`to_string` and `parse_source` convert at the ROS boundary; no other code compares
source strings). A definition holds only fields something reads: the old per-input
freshness table and `needs_finish_state` had no reader and are gone; add a field with
the code that reads it.

The definitions are compiled-in constants; band values stay session parameters.
T5 added the start (`start_id`) to this type; there is no second registry.

**For the launch layer (Python)** the build writes the registry to
`share/uamc_task/tasks.json` (`dump_registry`, from `registry_json()`), and
the Python module `uamc_task.tasks`, installed by this package, reads it (`known_ids`,
`launch_names`, `canonical`, `course_marks`, `physical`, `route`, `start_id`). The car's launch layer imports it
from here, never from `uamc_sim`. The C++ definitions stay the only place a task is described; no task
name is compared anywhere else in production code. `score_basic` reads the registry
(`canonical`, `course_marks`) instead of comparing names. The smoke drivers are named for the task
they serve and are not part of the registry.

Run the tests with `colcon test --packages-select uamc_task`.

## Route capability requirements (B10)

`TaskDefinition::capabilities` and `tasks.capabilities(name)` list requirements in
admission order; they do not select a provider. Every route task requires raw
`camera_frames` and `route_landmarks`. Signal and Intermediate also require
`signal_state`; signal, roundabout and Intermediate require
`conflict_occupancy`; parking and Intermediate require `bay_occupancy`.
Qualification and Basic declare none and retain their existing source joins.
Bringup records the selected providers; authority qualifies them. Raw camera
frames are independent of Basic's derived course-feature `Camera` source and of
B8's lane-steering fallback.
