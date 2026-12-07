# Review fix round 4 on 2026-12-06

On 2026-12-06, the Chief of Staff workers and supervisor verified the
[Launch round](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md#round-4--launch--findings-4--8-medium-pair),
covering [replay ownership (finding 4)](../development/reviews/2026-12-05-v2-thermo-nuclear-review.md#4-medium--two-replays-can-share-a-ros-domain-and-mix-observations)
and [session precedence (finding 8)](../development/reviews/2026-12-05-v2-thermo-nuclear-review.md#8-medium--simulation-can-use-settings-that-differ-from-the-recording).
The base was [Round 3](2026-12-06-review-fix-round-3-run-control.md)
checkpoint `83c4e60` on `v2`. At acceptance, Round 4 was unstaged.

## Decisions

- Both live launch files used the same domain validation and rejected the
  reserved replay domain, including alternate spellings of `97`. Replay
  held a nonblocking Linux lock before opening the bag or starting children.
  Ownership lasted through orderly teardown; player failure shut down the
  diagnostic children. On normal playback completion the viewer remained
  open for inspection and retained ownership. Replay kept local discovery,
  native playback, strict type/hash validation, and historical command
  remaps. Recorded service events remained observations, not requests.
- Combined bringup passed the validated session snapshot, rather than a
  second set of fixture and sensor arguments that could disagree with the
  recording. The simulator used the snapshot for its scene, profile,
  obstacle and sensor bridges. Standalone simulation kept its options.
  The saved session format, ROS interfaces and scorer code stayed unchanged.

## Evidence

- Independent `./scripts/verify-jazzy.sh`: all nine packages built; **240
  Colcon entries, zero errors, failures or skips**. The supervisor reran
  **76 focused tests**, including contention before child startup, retention
  after playback and during teardown, release after setup and player failure,
  and conflicting include arguments. The generated SDF and bridge YAML
  agreed with the unchanged recorded selections, including `/scan` and
  `/clock` with both camera topics omitted for the camera-off case.
- The supervisor captured the scorer baseline at `83c4e60`. All **13 archived
  cases** passed and matched the full reports under the [regression runner's
  path normalization](../archive/scorer-regression.md): 12 Basic and one
  Qualification.
- Native playback of legacy Qualification (`20261202T153229Z-14383994`)
  and V2 Qualification (`20261204T082449Z-3f5a50a7`) independently passed on
  localhost domain 97 against a disarmed Gazebo session on domain 105. Each
  replay exposed one clock publisher, historical commands and valid
  recomputed lanes. No replay clock or service-event publishers appeared in
  the live graph; all 2,116 and 2,076 sampled live simulator commands,
  respectively, were neutral. The worker also held the real Qt viewer open
  offscreen after playback and observed a contender rejection.
- A separate live Qualification nominal probe completed. Basic nominal
  faulted on two candidate runs near 2.8 m with `Waiting for matching current
  Basic state, intent and observations`. The supervisor reproduced the same
  outcome at 2.795 m with both `83c4e60` live launch files and the same
  binaries on the same domain. Effective scene, profile, fixture, limits and
  sensor selections matched across all three runs. This reproduces the
  symptom without the Round 4 launch changes; it is not a Basic nominal
  pass or a diagnosis of the underlying fault.

Supervisor logs and reports were retained in
`/tmp/uamc-round4-supervisor.MGgGyQ/`; the worker evidence index was
`/tmp/uamc-round4-launch.J0RVwii1/results.md`. The replay lock was per user
and host, not a security boundary. After a hard kill, parent-death signaling
stops the direct replay children, but the lock can release before they finish
exiting. The [bringup instructions](../../ros2_ws/src/uamc_bringup/README.md#isolated-replay)
document the restart precaution. No vehicle checks were performed. Round 5
(Firmware) was not started.
