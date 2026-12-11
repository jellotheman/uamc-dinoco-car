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

Replay selects each affected subscription independently. The replay launch must
inspect and validate the recorded types before passing the string-array parameter
`legacy_replay_topics` to the viewer. List the actual subscribed paths for
legacy messages: `/authority/status`, `/mission/status`,
`/mission/result`, `/perception/stopping`, and, after replay remapping,
`/historical/drive/request` and `/historical/drive/authorized`.
An omitted path uses the current V2 type. The parameter has no effect in live
mode. The viewer subscribes to one type per path; it does not validate bag
schemas itself. Fixture launches must make the same per-topic selection.
