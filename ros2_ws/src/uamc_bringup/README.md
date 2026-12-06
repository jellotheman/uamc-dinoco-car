# Practice bringup

This package launches qualification practice, checks recorder discovery and
runs the simulation command adapter. The adapter starts neutral and checks
the authorized session, decision sequence, command age and motion envelope.
It sends neutral on command expiry, a paused clock or missing command bridge.
Launch exits if the adapter or simulator command bridge dies.

Run the practice session after building and sourcing the workspace.

```bash
ros2 launch uamc_bringup practice.launch.py
```

The default domain is 78 unless `ROS_DOMAIN_ID` was already set. The launch
prints the ROS domain and evidence directory. It reserves domain 97 for
replay. Each live launch uses a new Gazebo partition and backend session.
The adapter converts Ackermann motion to Twist. It exposes only the
steering system's odometry twist to the operational graph. The separate
Gazebo world pose is for scoring and display.

The launch writes the effective scene, selected obstacle, simulation profile,
limits and source revision before starting the recorder. An open or interrupted
session has no inferred terminal outcome. Use the mission result and independent
measurements in the bag for that claim. The recorder uses the simulation clock
and starts writing after its first clock sample.

Pass `headless:=true` to omit the operator view; Gazebo still runs and
renders the sensors. Camera, LiDAR and recorder fault overrides and
adjacent/absent obstacle scenes are for verification. See the
[verification plan](../../../docs/design/verification-validation.md#first-increment-acceptance).

## Basic Heat practice

Select the labeled Basic course explicitly.

```bash
ros2 launch uamc_bringup practice.launch.py task:=basic_heat
```

With the default occupied crossing, the vehicle can wait for a clear scan
after the rehearsal actor is removed. The [Basic scene guide](../uamc_sim/README.md#basic-practice-scene)
gives the entity name and removal command. Set `crossing:=occluded` for the
raised panel that obscures part of the scan coverage, or `crossing:=clear`
for an empty crossing. Set `basic_intersection_allowed:=false` to withhold entry
permission or `basic_bypass_allowed:=false` to prohibit the bypass. The Basic
obstacle variants are `in_path`, `blocked`, and `absent`. Qualification also
supports `adjacent` through its own scene.

Basic recordings keep the selected task, scenario and permissions in the
session settings. The `parameters` field records the effective common node
parameters. The recorder also requires the course features, crossing occupancy
and Basic mission progress topics.

## Isolated replay

Inspect a closed recording with the read-only replay launch. Relaunch to
restart playback, or set `start_offset:=SECONDS` to seek from a new process.
The replay viewer displays the launch end reason from `session_end.json`,
if available, when there is no recorded terminal mission result.
`recompute_lane:=true` sends original image, calibration and TF to the lane node.
Its output appears on `/recomputed/perception/lane`. Use `start_offset:=0.0`
(the default) when recomputing so the lane node receives the recorded static TF;
nonzero offsets are rejected with recomputation enabled. When a Basic recording's
saved parameters enable course observation, this also recomputes camera markings
on `/recomputed/perception/course_features`. Recorded diagnostics are not replaced.
The launch starts neither a mission nor any command sink.

Replay and offline scoring verify each recorded UAMC topic's complete type hash
and CDR encoding against the installed interface descriptions before decoding or
playing it. Missing, unknown or mismatched hashes and conflicting topic types
are rejected. Historical and V2 types can coexist on different topics; the
original bag is played natively and is not rewritten. The viewer selects the
recorded type for each affected topic.

```bash
ros2 launch uamc_bringup replay.launch.py record:=/path/to/practice/session
```

Replay uses local discovery in domain 97. Run at most one replay at a time:
there is no lock that prevents a second replay from sharing that domain.

## Launch checks and simulation smoke tests

The registered Ament checks are bag-free. In `uamc_bringup`,
`effective_session_test` checks configuration rejection, agreement between
saved settings and simulator artifacts for matching inputs, and read-only
replay action assembly and rejection paths using synthetic metadata.
`basic_effective_session_test` checks Basic variant rendering and validation;
`archive_test` checks type/hash validation and in-memory CDR decoding.
`basic_score_test` exercises offline scorer checks, and
`scorer_regression_test` checks the regression runner with synthetic inputs.
Run the [archived scorer regression](../../../docs/guides/scorer-regression.md)
separately to compare the real 13-recording matrix. The simulator launch
assembly checks run through `effective_session_test`; `uamc_sim` has no
separate CMake test registration. None of the smoke scripts is registered.

Run the registered checks from `ros2_ws` in a fresh Jazzy shell:

```bash
source /opt/ros/jazzy/setup.bash
out=$(mktemp -d)
colcon --log-base "$out/log-build" build --build-base "$out/build" \
  --install-base "$out/install" --packages-up-to uamc_bringup \
  --cmake-args -DBUILD_TESTING=ON
source "$out/install/local_setup.bash"
colcon --log-base "$out/log-test" test --build-base "$out/build" \
  --install-base "$out/install" --packages-select uamc_bringup \
  --return-code-on-test-failure
colcon test-result --test-result-base "$out/build" --verbose
```

The launch tests inspect actions and generated world and bridge files without
starting ROS nodes, rosbag2 playback or Gazebo. They check that the player
requests a generated clock rather than replaying the bag's `/clock`, but do
not prove a single clock at runtime, discovery isolation, playback of a real
bag, GUI behavior, or vehicle motion and stopping.

### Separate simulation and replay smoke

From `ros2_ws`, with the workspace sourced, the live smoke scripts need
working Gazebo/sensor rendering and an unused local ROS domain other than 97.
They start and stop their own simulation and need no input bag. Set
`ROS_DOMAIN_ID` to that unused domain before running them; otherwise they
default to 78. Run the probes sequentially with separate evidence parents:

```bash
live_evidence=$(mktemp -d)
python3 src/uamc_bringup/test/practice_smoke.py nominal "$live_evidence/qualification"
python3 src/uamc_bringup/test/basic_smoke.py nominal "$live_evidence/basic"
```

Each script creates its own `nominal/` directory and refuses to reuse it.
Inspect `launch.log`, `check.json` (if produced), and the generated session
there. A closed session contains `session.json`,
`bag/metadata.yaml` and the bag data. Use independent scoring and the
[verification plan](../../../docs/design/verification-validation.md#first-increment-acceptance)
for motion acceptance; these probes do not replace it.

Replay smoke requires a real closed session with supported schemas, recorded
camera/calibration/TF sufficient to recompute a valid lane, and a positive
historical authorized command. The `/drive/authorized` and `/mission/result`
topics must be present in bag metadata. Set `record` to that session directory:

```bash
replay_evidence=$(mktemp -d)
python3 src/uamc_bringup/test/replay_smoke.py "$record" "$replay_evidence/replay" --expect 1
# Optional: include a separate disarmed live Gazebo graph.
python3 src/uamc_bringup/test/replay_smoke.py "$record" "$replay_evidence/with-live" --expect 1 --live
```

Run the two commands sequentially, only when domain 97 is unused; `--live`
also requires unused domain 78. The script fixes those domains rather than
honoring a shell override. The destination must not exist. It writes
`replay.log` and, on success, `check.json` with historical-command and
valid-recomputation counts and the observed mission history. `--live` adds
`live.log`, a live recording and the neutral-command count. Use `--expect 1`
for a completed bag, `2` for cancellation, `3` for fault, or `0` for an
interrupted but closed bag (also requires
`session_end.json` and `capture_end.json`). Run against compatible historical
and V2 bags separately for both wire versions. The probe samples replay
command topics and authority services, checks historical command/session and
outcome evidence, and optionally checks live neutral/disarmed observations.
It does not try a second replay, count `/clock` publishers, test every service
or action event, or exercise the GUI, seek or restart.

### Open Round 4 acceptance gates

- **Replay ownership:** A second replay must be rejected before starting
  playback, and another replay must succeed after the owner exits, both on
  normal shutdown and after a child failure. Neither the registered checks
  nor replay smoke verifies this yet. For a regression test, use separate
  launch processes with a stub player (hold it open, then stop it or force a
  failure), a test-local lock directory and no DDS/Gazebo participants. Check
  the contender's rejection and that it never starts its player; then check
  a new invocation starts after the owner is fully stopped. Also force a
  setup failure and verify it leaves no stale ownership. Separately, in
  unused replay/live domains, verify one replay clock and no recorded
  command or service-event influence on the disarmed live graph.
- **Live domain validation:** The registered test checks that full bringup
  rejects the canonical reserved domain ID `97`. It does not establish
  equivalent validation in the standalone simulator or handling of other
  spellings or invalid domain values. Exercise both launch entry points
  without starting their children when adding the common domain checks.
- **Combined session precedence:** Current assembly checks cover matching
  inputs only. The simulator can still use conflicting obstacle or sensor
  arguments instead of the saved settings. The conflicting-input case is
  specified in the [simulator checks](../uamc_sim/README.md#combined-session-precedence).
