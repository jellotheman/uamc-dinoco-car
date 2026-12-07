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
prints the ROS domain and evidence directory. Both live launch entry points
require a canonical decimal domain from 0 through 232 and reserve domain 97 for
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
The launch starts neither a mission nor any command sink. Jazzy can publish
recorded service events as observations; replay does not issue those requests.

Replay and offline scoring verify each recorded UAMC topic's complete type hash
and CDR encoding against the installed interface descriptions before decoding or
playing it. Missing, unknown or mismatched hashes and conflicting topic types
are rejected. Historical and V2 types can coexist on different topics; the
original bag is played natively and is not rewritten. The viewer selects the
recorded type for each affected topic.

```bash
ros2 launch uamc_bringup replay.launch.py record:=/path/to/practice/session
```

Replay sets domain 97 and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, and
clears inherited `ROS_STATIC_PEERS`. One `replay.launch.py` per user in the
same Linux host or WSL instance can own that domain. A second launch fails
before it starts a player or diagnostic node. The launch holds ownership until
its children stop. At normal playback end the viewer and any recomputation node
stay open for inspection; stop the launch before starting another replay. A
nonzero player exit ends the launch and stops its diagnostic nodes.

The lock uses `/tmp/uamc-replay-<uid>-97.lock`. The empty file can remain:
Linux releases the advisory lock when its descriptor closes. Do not remove the
file to restart replay. `UAMC_REPLAY_LOCK_DIR` is for isolated tests; launches
must share the same lock directory to exclude one another. This is not a DDS
security boundary and does not exclude other users, manual players, or custom
middleware discovery configurations. The direct replay children use Linux
parent-death signaling to stop if launch is killed. After `SIGKILL` or a launch
crash the lock can be released before those children have fully stopped; verify
that the old replay processes have exited before restarting.

## Physical actuator adapter

`physical_adapter` translates authorized Ackermann commands from
`/drive/authorized` (`AuthorizedDriveV2`) into normalized
`S,<steer>,<throttle>\n` serial frames for the Dinoco ESP32 firmware built with
`UAMC_ENABLE_LEGACY_PWM=1`. It loads and validates a version 1 measured
calibration YAML (`calibration_file`), enforces the `IF-ACTUATION` session,
sequence, source-age, envelope, armed-identity, neutral-requalification, and
local watchdog checks, and publishes `BackendStatus` on `status_topic` (default `/physical/backend`).
It is not in the live or replay launches. A future physical launch must bind
the authority's backend-status subscription to `/physical/backend` explicitly
(e.g. remap the authority's `/sim/backend` input in a **physical-only** graph);
do not publish physical status on the simulation topic in a shared graph.

The adapter attempts calibrated neutral on startup, command invalidation or
expiry, and orderly shutdown. Motion cannot replace a required neutral;
requalification needs a fresh authorized neutral and a complete host write.
Host serial writes do not acknowledge firmware receipt, PWM application or
standstill. Already accepted bytes cannot be recalled, and serial buffering
can delay delivery beyond the host deadline. If a frame becomes stale after
a short write, the adapter closes the link without appending any bytes to the
partial frame. An observed repeated `READY`, firmware fault or
link failure also fails closed without reconnecting. A fresh process and
neutral requalification are required; a failed link relies on the firmware
watchdog and independent cutoff. The adapter does not fabricate
`/feedback/motion`. Keep drive power disabled pending restrained bench verification.

## Launch checks and simulation smoke tests

The registered Ament checks require no archived recordings. In `uamc_bringup`,
`test_physical_adapter` (GoogleTest) covers strict v1 calibration loading and
mapping, ESP32 framing and Round 5 CRC-16/CCITT-FALSE line classification,
adapter state-machine and watchdog checks, and real Linux PTY serial transport
behavior with scripted backpressure, a short write, and controller reset.
`effective_session_test` checks configuration rejection, agreement between
saved settings and simulator artifacts for conflicting include inputs, and read-only
replay action assembly and rejection paths using synthetic metadata.
`basic_effective_session_test` checks Basic variant rendering and validation;
`archive_test` checks type/hash validation and in-memory CDR decoding.
`basic_score_test` exercises offline scorer checks, and
`scorer_regression_test` checks the regression runner with synthetic inputs.
`replay_launch_test` runs independent launch subprocesses with a test-local lock,
a synthetic empty bag, and a stub player and viewer (no DDS or Gazebo). It checks
contention before child startup, ownership after normal playback and during
teardown, and release after normal shutdown, player failure, and invalid setup.
`mission_authority_contract_test` wires the real `practice_mission` and
`motion_authority` nodes together on localhost without Gazebo to verify
sustained Basic bypass past the freshness window, safe faulting on frozen live
sensors, and direct `/authority/stop` action/result agreement. Use the [testing guide](../../../docs/guides/testing.md) (`./scripts/test-sim.sh`
for live Gazebo simulation + scoring, `./scripts/test-replay.sh` for isolated
replay) for end-to-end runtime verification, and run the
[archived scorer regression](../../../docs/archive/scorer-regression.md)
(`./scripts/test-scorer-compat.sh`) only when changing offline scorers or
archived `.msg` schemas. The simulator launch assembly checks run through
`effective_session_test`; `uamc_sim` has no separate CMake test registration.
None of the smoke scripts is registered.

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

The assembly tests inspect actions and generated world and bridge files without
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

Run the two commands sequentially, only when domain 97 is unused. For
`--live`, set `ROS_DOMAIN_ID` to an unused live domain (default 78). The
destination must not exist. The probe writes `replay.log` and, on success,
`check.json` with the replay clock publisher and sample counts, historical
command and valid recomputation counts, recorded service-event and publisher
counts, and observed mission history. `--live` adds `live.log`, a live recording and
counts of disarmed authority, neutral authorized commands, and neutral
Gazebo-facing commands. Use `--expect 1` for a completed bag, `2` for
cancellation, `3` for fault, or `0` for an interrupted but closed bag (also
requires `session_end.json` and `capture_end.json`). Run against compatible
historical and V2 bags separately for both wire versions.

The probe samples the graph for a single replay clock and absence of live drive
topics and authority services in replay. With `--live`, it checks that historical
topics and the replay clock and service-event publishers are not visible in the
live graph, and observes neutral/disarmed live state while playback runs. It does
not try a second replay, exercise all service or action behavior, or check
the GUI, seek or restart.
