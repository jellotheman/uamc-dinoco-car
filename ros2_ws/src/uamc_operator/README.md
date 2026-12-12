# Practice operator view

The practice launch opens this view with Arm, Start, Stop and Reset. Course
views use simulator world pose and the prepared scene geometry. The aqua
line is the observed local lane reference, and orange points are LiDAR hits.
The camera clears its image when the last acquisition expires. Readiness,
permission, planned and authorized speed, simulated measured speed and
the confirmed mission outcome each have their own source.

Stop contacts motion authorization directly, including when status is stale.
The view uses the authority session in the effective setup to target Stop.
An uncertain Start stays tied to the attempted arm. Matching active
authority or a confirmed mission result resolves it. Stop supersedes the
pending operation and stays available. A confirmed mission outcome remains
visible as history. The replay launch opens the same read-only viewer.

The practice Qt view retains the v1 dashboard's Overhead and Follow car
views, camera, scan and path. It reads the selected course geometry and
session settings directly. This fits the first scene and its operator
workflow in one window. RViz remains useful for additional ROS diagnostics.

The window and the heading take their titles from the task registry
([`uamc_task`](../uamc_task/README.md): `practice_title`); a recording of a task this build does
not know shows a generic title.

See [practice bringup](../uamc_bringup/README.md) for the launch and recording.

## Course sessions (`course:=intermediate`)

A course session (sim only, Increment 3) has no lane segments or obstacle in its settings.
The view draws it from `course_view.json`, which the practice launch writes beside
`session.json` and names in the session's `course_view` entry. The file holds the section of
the exported course snapshot (nodes, edges, every overlay item), the world index (the pose of
every sign, signal head, stop line, crosswalk and bay as the simulator drew them) and the
planned route. Only the course library reads GraphML and overlay files; the viewer reads the
export, so a replay of the recording draws the same course. A recording made before this file
existed, or one without it, shows "the course is not drawn" and the other panels still work.
Qualification and Basic sessions have no `course` scene entry and are not course sessions: their
window and layout are as before (the launch test checks that none of the new topics is subscribed
there). Since T8f-d they are drawn the same way, though: the practice launch writes their
`course_view.json` too (the practice course's lane, stop line, crossing and finish line from the
snapshot; no route), and `course_view.cpp` has no lane-segment drawing of its own.
The Qualification and Basic courses are therefore drawn from the course model, not from scene
geometry. The view takes its signal colours from the `SignalState` constants (`RED`, `YELLOW`,
`GREEN`) in `uamc_interfaces`, not from a copy of their values. The planned
obstacle is still drawn from the session's scene. A recording made before that, with no course
view file, is drawn by `legacy_course_model` from the lane segments of its scene block (archives
only, removed with `uamc_bringup.legacy_scene`).

| Panel | What it shows | Source |
| --- | --- | --- |
| Course (left) | Lane edges with paint (dashed where passing is allowed), the roundabout ring, junction, stop lines (a light's stop line takes the colour of its signal head), crosswalks, bays, signs, signal heads, and the **planned route in amber**. The **car from the simulator** is the solid blue rectangle with the LiDAR hits and the lane reference; the **car from the course matcher** is a dashed magenta outline, drawn at the `map` to `base_link` transform (tf2), not from its own route interpolation. Where they disagree the matcher is off. The matcher pose is drawn only while its status is localised or dead reckoning. | `/sim/truth`, `/localization/route_progress` (status and the label; the pose is the transform), `/perception/signals` for the colours |
| Task | Active handler, phase, state (travel, hold, finish, fault), the commanded hold, epoch and reason. | `/mission/task_state` |
| Decision | The winning speed cap and its owner, the hold and its owner, the path owner and reference, each handler's proposal, and the reason. | `/mission/decision_record` |
| Route progress | Matcher status, edge, `s` along the edge and along the route, lateral offset and heading error when measured, time since the last correction, its size and landmark, snaps accepted and rejected, and the reason for a non-localised status. | `/localization/route_progress` |
| Signals | One line per movement in view: its state, signal head, how long it has been in that state, and the source of the reading (`truth (truth_observer)` in the simulator). "No signal in view" is stated, an invalid source is flagged. | `/perception/signals` |
| Landmark passes | The last six landmarks the car crossed, newest first, with age and source. | `/perception/landmarks` (crossing events) |

A panel whose topic has never arrived reads "no data" (an older recording does not carry
these topics, and the viewer does not subscribe a different type). A message that has gone
stale (older than 0.6 s of the session clock, or not received for 0.9 s) is shown as
"(stale)" with its last content, so a paused replay still reads. The Task, Decision, Route
progress, Signals and Landmark panels appear only in course sessions.

**Simulator and car.** The sim shows signals from the truth observer and the car from
`/sim/truth`; on the car there is no `/sim/truth` and no truth observer, so the blue car and
the sim source labels are absent and the matcher's pose is the only one. Physical sessions
refuse `course:=` today, so this view of a course is simulation only until the car runs a
course; the same panels will then read the camera and matcher topics.

Course session pure logic is in `course_model.{hpp,cpp}` (the drawing model and the pose on the
route) and `task_display.{hpp,cpp}` (the panel texts, signal states, landmark log); both are
tested without a display. `course_view.cpp` and `practice_view.cpp` are the widgets.

**Test hook.** `practice_view` takes `screenshot_path` (default empty) and `screenshot_after_s`
(default 4.0 wall seconds), or the environment variables `UAMC_OPERATOR_SCREENSHOT` and
`UAMC_OPERATOR_SCREENSHOT_AFTER_S` for a launch that starts the view. With a path it saves the window as a PNG after that time, writes
the panel texts to `<path>.json`, and closes. The launch test uses it with
`QT_QPA_PLATFORM=offscreen`; nothing else sets it. Headless practice runs (`headless:=true`,
used by `test-sim.sh`) do not start the view at all.

![Operator view of a course session driving the route](../../../docs/wiki/assets/o1-operator-course-view.png)

Replay selects each affected subscription independently. The replay launch must
inspect and validate the recorded types before passing the string-array parameter
`legacy_replay_topics` to the viewer. List the actual subscribed paths for
legacy messages: `/authority/status`, `/mission/status`,
`/mission/result`, `/perception/stopping`, and, after replay remapping,
`/historical/drive/request` and `/historical/drive/authorized`.
An omitted path uses the current V2 type. The parameter has no effect in live
mode. The viewer subscribes to one type per path; it does not validate bag
schemas itself. Fixture launches must make the same per-topic selection.
