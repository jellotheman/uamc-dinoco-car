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
prints the ROS domain, evidence directory and result location. It reserves
domain 97 for replay. Each live launch uses a new Gazebo partition and backend
session. The adapter converts Ackermann motion to Twist. It exposes only the
steering system's odometry twist to the operational graph. The separate
Gazebo world pose is for scoring and display.

The launch writes the effective scene, selected obstacle, simulation profile,
limits and source revision before starting the recorder. An open or interrupted
session has no inferred terminal outcome. Use the mission result and independent
measurements in the bag for that claim. The recorder uses the simulation clock
and starts writing after its first clock sample.

For headless use, pass `headless:=true`. Camera, LiDAR and recorder fault
overrides and adjacent/absent obstacle scenes are for verification. See the
[verification plan](../../../docs/rewrite/verification-validation.md#first-increment-acceptance).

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
The replay viewer displays the recorded capture end reason if the mission did
not record a terminal result.
`recompute_lane:=true` sends original image, calibration and TF to the lane node.
Its output appears on `/recomputed/perception/lane`. Start from the
beginning when recomputing so the lane node receives the recorded static TF.
For Basic recordings this also recomputes camera markings on
`/recomputed/perception/course_features`. The recorded Basic diagnostics
retain their historical values. The player starts neither a mission nor
any command sink.

Replay and offline scoring verify each recorded UAMC topic's complete type hash
and CDR encoding against the installed interface descriptions before decoding or
playing it. Missing, unknown or mismatched hashes and conflicting topic types
are rejected. Historical and V2 types can coexist on different topics; the
original bag is played natively and is not rewritten. The viewer selects the
recorded type for each affected topic.

```bash
ros2 launch uamc_bringup replay.launch.py record:=/path/to/practice/session
```
