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

The effective scene of a Qualification or Basic session is derived at launch from the practice
course's snapshot (`uamc_course` GraphML and overlay) and its scene manifest
(`uamc_sim/config/course_qualification.json`, `course_basic.json`) by `uamc_sim.practice_scene` (T8f-d):
the lane, spawn, stop line, crossing, finish and conflict area come from the overlay, the paint,
props and Basic task numbers from the manifest, and the session's start is the overlay's start. The
recorded `scene` block keeps the shape the scorers have always read plus `basic.events` (the overlay
IDs of the stop line, crosswalk and finish line). A recording made before this holds a copy of the
older scene JSON; `uamc_bringup.legacy_scene` is the one reader of it (archives only, to be removed
once archives decode from frozen schemas).

The launch writes the effective scene, selected obstacle, simulation profile,
limits and source revision before starting the recorder. An open or interrupted
session has no inferred terminal outcome. Use the mission result and independent
measurements in the bag for that claim. The recorder uses the simulation clock
and starts writing after its first clock sample.

Pass `tracker:=lane_steering|rpp` to choose the lane tracker (default `lane_steering`, the
pure pursuit the car has always used; `rpp` is Nav2's Regulated Pure Pursuit) and
`bypass_tracker:=lane_steering|rpp` to choose the Basic bypass tracker separately (default
`lane_steering` at the bypass's 0.35 m lookahead). See [Trackers](#trackers).

Pass `odom_error:=none|car_like` to inject sim-only odometry error (default `none`). See
[Simulation costmap and odometry relay](#simulation-costmap-and-odometry-relay).

Pass `headless:=true` to omit the operator view; Gazebo still runs and
renders the sensors. Camera, LiDAR and recorder fault overrides and
adjacent/absent obstacle scenes are for verification. See the
[verification plan](../../../docs/design/verification-validation.md#first-increment-acceptance).

## Sim-only route tasks (Increment 3)

`task:=signal_junction signal_case:=...` and `task:=roundabout roundabout_case:=empty|wait|exit1|exit2|exit3`
(course `intermediate`, simulation only) drive the course route through the ordinary mission, tracker,
authority and recorder against the truth observer. `./scripts/test-sim.sh signal` and
`./scripts/test-sim.sh roundabout` run the cases and score each recording with `score_signal` and
`score_roundabout` (events keyed by overlay IDs; `roundabout_events.py` reuses the signal evaluator's
yield-line checks). Neither is a car check. `score_intermediate` and every scorer's stop line events judge each visit
of a feature on the route (B6). The first visit keeps the feature's ID and
later ones are `<id>@<n>`. A feature passed more than once is judged in
per-visit time windows. `score_signal` and `score_roundabout` still refuse
a route that passes their signal or roundabout twice. The scorer reads an entry's
`zone` the same way, and falls back to `ring_zone` for older recordings.

`task:=parking parking_case:=free|occupied|uncertain` is the sim-only T11 task: reverse into `bay_s2`
between two parked box cars (the `occupied` case also parks one in the bay; `uncertain` makes the truth
observer unable to tell). `./scripts/test-sim.sh parking` runs the three cases and `score_parking`
(`parking_events.py`) judges each from sim truth: the free case by the final footprint inside the marks
with at least 1 cm to every line, heading within 8 degrees (the parking task definition owns both, provisional; the scorer reads them from the task registry), standstill, and no contact with the parked
cars; the refusals by never entering, holding on the road, the recorded reason and the bay observation.
The criteria are provisional. Motion authority grants a negative speed only to this task, and the sim
adapter passes it on; there is no reverse on the physical adapter. Not a car check.

Every route task's `session.json` holds `route_rules`: the mission's route numbers (crosswalk release
window, the route margin of a route-only stop target, the route bypass's hold distance, offset, length, shape and return tolerance). The scorers' hold clearance limit is the recorded stop distance (front overhang plus stop target) plus the recorded `route_margin_m` plus a 0.05 m tolerance. Their one source is
`config/route_rules.yaml`. The launch validates it, passes it unchanged to `practice_mission` as parameters
and records the same dict; `score_intermediate` reads the recorded values, so a scorer cannot judge the
car against a rule it did not run. Qualification and Basic sessions have no such block.

`task:=intermediate intermediate_case:=nominal|crosswalk|red_green|bypass_blocked` is the sim-only T12 run on the
connected route (`start_route`, via 318 and 333): yield at each crosswalk, the signal, the roundabout,
then park in `bay_s2` (`intermediate_scenarios.py` reuses the signal and parking scenarios). In
`nominal` everything is clear and green. In `crosswalk` the first crosswalk's zone is occupied until a
sim time, like a pedestrian who crosses and leaves. In `red_green` the light is red when the car reaches
it, then turns green. In `bypass_blocked` a box stands on the lane where the bypass returns (B7): the
bypass is refused with its reason and the probe stops the run (`route_obstruction_refused`).
`./scripts/test-sim.sh intermediate` runs the four cases.
`score_intermediate` scores each recording with the signal, roundabout and parking evaluators and
`route_crosswalk` (`crosswalk_events.py`), all keyed by overlay IDs. `route_crosswalk` checks that the
car stays outside while the crossing is scheduled occupied, last saw it clear before entering, and
holds short of it (in the `crosswalk` case) or crosses without stopping. `score_signal` and
`score_intermediate` also check from truth that no hold left the car on a crosswalk
(`no_hold_on_crosswalk`), and judge the signal hold at its stop point: the near edge of the crosswalk
the line is held short of, derived from the overlay like the mission's (`crosswalk_events.hold_line`).
The bypass of the static obstruction (`route_obstruction`) must be back on the route's line within
0.06 m (the recorded `route_bypass_aligned_lateral_m`, or 0.06 m for an older recording), the mission's own alignment limit; it was
0.08 m, a sim choice with no design basis (Q-6 of the post-T12 plan).
Every course scorer (`score_signal`, `score_roundabout`, `score_parking`, `score_intermediate`) also
counts lane departures from truth (`route_events.lane_departure_check`, the Brief's penalty, "wheels fully
outside the lane"): each episode in which all four wheels (the modelled wheel positions and tyre width, not the
footprint corners) are outside the clear lane width about the planned route's path. The count is the run's
`lane_departures` metric and `no_lane_departure` passes at zero. Not counted: the bypass of the static
obstruction (while the mission's `bypass` phase is active and the car is inside the `bypass_stretch` zone's
stretch) and the parking manoeuvre (while the footprint overlaps a parking bay). Every B1 recording scores
zero. Provisional: the lane is the clear width, the route path is taken as the lane centre, and the
penalty size is the Brief's, not scored.
Perception is the truth
observer. `detector:=true observation:=true` (or `test-sim.sh --detector PARAMS --observation`) moves
signs and lights to the camera node, while zones and bays stay with the truth observer; this has not
been verified for this task. Not a car check. The `no_standstill_before_entry` checks could fail
intermittently when the authority output neutral for one tick as its tick coincided with the
mission's. The authority now keeps the intent that matched the task state, which is expected to
remove this; no before and after count was taken (see the testing guide). Open: the route has no
stop sign and no static obstruction, so REQ-ROUTE-05's Basic events are not in this run.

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
permission or `basic_bypass_allowed:=false` to prohibit the bypass. Set `marks:=white`
(sim only; default is the scene's `colour`) for the white-marked variant of the same
scene (D6): a white stop bar and three white crosswalk stripes in place of the blue
and green marks, with lane perception running `course_mark_paint:=white` and
publishing the camera's `LandmarkEvent`s on `/perception/landmarks` (recorded; no
overlay IDs, because Basic has no course). The geometry the mission and the scorer use
(the marks' near edges) is unchanged and the finish stays magenta. The Basic
obstacle variants are `in_path`, `blocked`, and `absent`. Qualification also
supports `adjacent` through its own scene.

`detector:=true` (sim only, default false, any scene with the camera) also starts the
2-D detector `object_detector` ([uamc_perception](../uamc_perception/README.md#2-d-detector-t8a-d5-sim-and-replay-only-until-the-car))
with `detector_params:=FILE` (a ROS parameter YAML; the default
`uamc_perception/config/detector.yaml` names no model, so the detector idles and says so).
The recorder adds `/perception/detections` (optional for the session monitor, since a
detector without a model publishes nothing), `session.json` gets a `detector` block (the
parameter file, the topic and a note that nothing in the motion path reads it), and
replay plays the topic when the bag has it. It is not in any default launch;
`environment:=physical` refuses it for now.

`observation:=true` (sim only, default false, needs `detector:=true`) also starts the camera
observation node `observation_node`
([uamc_perception](../uamc_perception/README.md#camera-observation-node-t8b-d5-sim-and-replay-only-until-the-car),
`observation_params:=FILE`, default `config/observation.yaml`), which publishes
`/perception/signs`, `/perception/signals` and `/perception/objects` with source camera. In a
course session it is given the course and the route (to bind a confirmed sign or light to the next
overlay landmark) and the truth observer's signs and signals move to `/sim/truth_signs` and
`/sim/truth_signals`, so one topic never has two sources. The recorder adds the camera's signs,
signals and objects (and the truth reference topics in a course session), all optional for the
session monitor; `session.json` gets an `observation` block; replay plays them and the replay
check asserts each message's source against its topic (camera and `observation_node` on the
three topics of a session with an `observation` block, truth on the reference topics). Both flags
are refused for `environment:=physical`. In a course session `observation:=true` also refuses a
detector parameter file that names no model (the default `detector.yaml`): the truth observer's
signs and signals would move to `/sim/truth_*` and nothing would publish the real topics. The
sim check that publishes the detections itself (`test-sim.sh observe`, oracle run) passes
`oracle_detections:=true`; that session is marked `oracle: true` in `session.json`
(`observation.source` is `oracle`), keeps no bag, and `replay_smoke.py` refuses it, so oracle
output is never camera evidence (D11). Detector and observation topic lists are defined once in
`uamc_sim` `truth_config` (`DETECTOR_TOPICS`, `CAMERA_OBSERVATION_TOPICS`, `REPLAYED_OBSERVATION_TOPICS`),
and the course, route and graph parameters for the matcher and the observation node come from
one `course_binding()` in `practice.launch.py`. `./scripts/test-sim.sh --detector PARAMS --observation`
passes them through, and `test-sim.sh observe` runs `test/observation_smoke.py`.

Every node (mission, authority, perception, the session monitor) is given the `task`
parameter for any task, so a task of the registry cannot run silently as Qualification; an
unknown task fails at launch, before a session is created. Only course-mark tasks (Basic)
record the effective `parameters` in `session.json`, so archived Qualification sessions
compare as they always did.

Basic recordings keep the selected task, scenario and permissions in the
session settings. The `parameters` field records the effective common node
parameters. The recorder also requires the course features, the conflict-area zones
(`/perception/zones`; `/perception/crossing_occupancy` before T8f-c) and Basic mission
progress topics.

## Course session (sim only)

`ros2 launch uamc_bringup practice.launch.py course:=intermediate obstacle:=absent`
runs the Qualification task in the Increment 3 Intermediate course scene
([uamc_sim README](../uamc_sim/README.md#combined-session-on-the-course)): the car
starts at the course's declared start pose, the light scheduler and the sim-only
truth observer run beside mission, authority and the recorder, and the recording
adds `/sim/signal_truth`, `/perception/signs`, `/perception/signals`,
`/perception/bays`, `/perception/zones` and `/perception/landmarks` (optional for
the session monitor, so the other scenes and the physical launch record exactly as
before). `session.json` gets `scene.course` (identity, start pose, route) and a
`truth_observer` block (D11: simulation only, source truth, the noise and dropout in
force). `obstacle:=absent` is required, Basic refuses it and `environment:=physical`
refuses it. `truth_seed`, `truth_dropout`, `truth_latency_s` and the sigma arguments
set the observer's stated noise (blank keeps the defaults in the uamc_sim README).
The launch also writes `course_view.json` beside `session.json` (named by the session's
`course_view` entry): the section of the exported course snapshot, the world index and the
planned route (`course_export --route-start/--route-via/--route-to --min-radius`, the same planning the truth
observer and the matcher use). Every route node is given the same seven route parameters by
`uamc_sim.course_route.route_parameters` (the practice launch's `course_binding`, the localize
check and the simulator launch all call it); the radius is `uamc_course/config/reference.yaml`'s.
Topic groups the launches and the scorer share (course topics, Basic diagnostics) are defined once in
`uamc_bringup/topics.py`; the detector and observation names are in `uamc_sim.truth_config`. The [operator view](../uamc_operator/README.md#course-sessions-courseintermediate)
draws the course, the route, the car from `/sim/truth` and from the matcher, the task and the
signals from it, live and in replay (the replay launch hands it the same session directory).
`headless:=true` omits the view.

### Detector-backed Intermediate rehearsal (B11b, sim only)

Truth is the default. For an opt-in bagged and scored nominal run use the verified
sign/signal artifact, not an oracle or the packaged idle detector configuration:

```bash
export UAMC_NCNN_PREFIX="$HOME/.local/opt/ncnn"  # before building uamc_perception
DETECTOR_YAML="$HOME/.local/share/uamc/training/verified-large/model/detector_params.yaml"
./scripts/test-sim.sh intermediate --cases nominal --detector "$DETECTOR_YAML" \
  --observation --no-truth-observer --install-base "$INSTALL" --domain 50
```

The equivalent launch selection is `task:=intermediate course:=intermediate
obstacle:=absent camera:=true lidar:=true detector:=true observation:=true
truth_observer:=false detector_params:=<absolute YAML>`. The launch refuses the
oracle, disabled inputs, synthetic crosswalk schedule and graph/route overrides.
`route_parking_recheck` is on only here, and the observation node receives the
simulation profile's `rear_axle_height` (0.052 m). The car bypass guard is off by
Amendment 1; no moving-car qualification follows from this run.

| Mode | Route signs / signals | Landmarks | Conflict zones / bays |
| --- | --- | --- | --- |
| Default route truth | `truth_observer` | `truth_observer` | `truth_observer` |
| Hybrid `observe` (configured detector or oracle fixture) | `observation_node` | `truth_observer` | `truth_observer` |
| Truth-off Intermediate | `observation_node` | `observation_node` | `observation_node` |

Hybrid truth signs/signals move to `/sim/truth_signs` and `/sim/truth_signals`;
there are no relocated truth observations in truth-off. The recorder retains
`/sim/truth`, `/sim/signal_truth`, `/sim/route_truth`, detections and the real
observation streams. It does not await a first landmark before Arm. Quick and
Basic have no route capability claims; Basic-white retains its lane landmark writer.

The static `kerb_pedestrian` truth-off hold is deliberately incomplete: run
`test/intermediate_smoke.py` directly with that case and the same launch selections,
not the scorer. The probe requires a LiDAR return at the doll, Occupied in the widened
authored crosswalk, measured standstill short of the line and a single operator Stop.
Bag-free assembly and ROS fixtures do not demonstrate either live run. This is not
physical readiness; see the [B11b plan](../../../docs/development/plans/2026-12-14-b11b-route-occupancy.md).

## Course matcher sim check (sim only)

`./scripts/test-sim.sh localize [--odom-error car_like|none] --incremental` is the sim check of the
[course matcher](../uamc_localization/README.md) (Increment 3, T5). The course session has no
autonomous route driving yet (that is T9 onward, through mission and authority), so this mode
starts the standalone simulator (`practice_sim.launch.py course:=intermediate`: world, truth
observer, light scheduler) and `launch/localize_sim.launch.py`, which adds `sim_odom_relay` with the
error preset (default `car_like`), `course_matcher` and **`sim_route_driver`**
(`uamc_mission`, **simulation only**): a node that steers the car along the 77-edge, 31 m route
through the tracker seam (`ReferenceAdapter::adapt_course`, Nav2 RPP by default, `--tracker lane_steering`
for pure pursuit at 0.5 m lookahead, the route window placed in `odom`) at the simulator's practice speed (0.16 m/s), commanding `/sim/cmd_vel`
directly. It has **no mission and no motion authority**: authority and mission need a route task (T9
onward), so this is a test driver, not the car's driver. It refuses to start unless its session file says
`Simulation`. It steers from the **true pose** (`/sim/truth`), standing in for the lane tracker that keeps
the real car in its lane; the matcher is scored on the odometry the car actually produced
(`odom_error`), not on what steers it. `localize_smoke.py` records the run (`/sim/route_truth`,
`/localization/route_progress`, the landmark events, `/odometry/filtered`, `/tf`) and runs
`score_course`; the `localization_error` evaluator checks along-route error at most 0.15 m in the
0.5 s after each applied snap and 0.30 m otherwise (`scored_localization` in the scene manifest,
provisional until C4), no snap rejected, never lost. A second run declares `start_junction` while the
car is placed at `start_route`, and must show the first snap rejected, status LOST with a reason
and no correction ever applied. The truth is the truth observer's `/sim/route_truth`: T2's projection of
`/sim/truth` onto the same route path.

The combined course session (`practice.launch.py course:=intermediate`) also runs the matcher and
records `/localization/route_progress` and `/sim/route_truth` (optional for the monitor; replayed when
present); there the car does not move, so it only shows the start.

## Scorer core

`score_practice` (Qualification), `score_basic` (Basic Heat) and `score_course` (a course
session) are thin task configurations over one module, `uamc_bringup.scorer_core`. The core
holds the recording reader (`open_recording`: `session.json` plus the bag, refused for a
physical session; a course session, one with `scene.course`, also decodes `/sim/signal_truth`,
the five `/perception/` observation topics, `/mission/task_state` and `/mission/decision_record`),
the truth geometry (footprint, separation, corner envelope, lane margin, sampled-interval bounds)
and one result format. Geometry exists only there; the scorers import it.

**Result format.** A scorer writes checks and metrics into a `Ledger` under an event ID. An
event is one thing the run is judged on: a stop line, crosswalk, bypass zone, finish band,
signal or bay. In a course session the ID is the overlay ID. Qualification and Basic are scored by
registered evaluators too (`basic_events.py`, `practice_events.py`, T8f-d): the Basic stop line,
crosswalk and finish line are keyed by the overlay ID of the practice course's item
(`basic_stop_line`, `basic_crosswalk`, `basic_finish`), an archived recording by the older names
(`stop_line`, `crosswalk`, `finish_band`, via `legacy_scene`); the events that are no overlay item keep
their names (`bypass_zone`, `course_containment`; `lane_containment`, `obstacle_clearance`,
`finish_stop`; both also have `run`). Evaluator kinds: `run`, `stop_line`, `crosswalk`, `bypass_zone`,
`finish_band`, `course` (Basic); `practice_run`, `practice_lane`, `practice_obstacle`, `practice_finish`. `Ledger.verdict()` is `{"pass", "events": {id: {"kind",
"pass", "checks", "metrics"}}}`: an event passes when all its checks pass and the run passes when
every event does. `score_basic` and `score_practice` still print their original reports
(`pass`, `geometry_pass`, `checks`, `metrics`; the archived scorer comparison pins them), which
they build from the same ledger, so the two cannot disagree; `--events` prints the shared format
instead. `score_course DIR` always prints it (exit 0 pass, 1 fail, 2 not scorable).

**Task names.** The scorers read the task from the registry (`uamc_task.tasks`): `score_basic`
accepts a session whose task the registry says carries the Basic course marks, and compares the
result and the recorded Start against the session's own task ID. No task name appears in the
scorers.

**Basic stale case.** When `score_basic` judges the `stale` scenario it attributes the mission's fault
reason to the producer that was paused. Which freshness check fires first is a race, so it accepts three
reasons: a request-bound scan assessment, "course scan evidence" and "Required crossing occupancy observation
lost" (`stale_expiry`, commit `d83ac09`). The 0.2 s receipt limit is unchanged, and a message stamped before the
resume may arrive late by up to `sensor_timeout_s` (`resumed_backlog_late_s`, commit `1a8d2c1`). Unit tests are in
`test_score_basic.py`.

**Adding an event evaluator (a later ticket).** To score a new kind of event (a signal
obeyed, a roundabout exit, a parked bay), write one function in `scorer_core.py` with
`@evaluator("signal_obeyed")` taking `(event, recording, ledger)`; it reads what it needs from
`recording.messages(topic)` (add the topic to `COURSE_TOPICS` if it is not there yet) and records
`ledger.check(event['id'], name, bool)` and `ledger.metric(event['id'], name, value)`. Then list
the overlay IDs of that kind in the course scene manifest, `uamc_sim/config/course_<name>.json`,
under `scored_landmarks` (renamed `scored_events` when the second kind arrives), and have
`course_events` return them as `{'id', 'kind', ...}` items. `evaluate_events` runs each by its
kind, so the verdict, `score_course`, and the smoke test pick the new event up with no new
scorer. The manifest a course is scored from is the one recorded with the run (`scene_manifest` in `course_view.json`, beside `session.json`); a recording without it is scored against the installed manifest, with a warning. The one evaluator that exists, `landmark_passed`, takes the crossing from the simulator's truth, not a detector: the first `/sim/route_truth` sample at or beyond the landmark's route position (`planned_route.landmarks` in the recorded snapshot). It checks the landmark is on the route, was reached, and came after the
previous landmark of the route; the demonstrator is the course smoke
(`test-sim.sh course`), which records its drive and scores it. `score_signal` and `score_roundabout` (see Sim-only route tasks) score T9 and T10; `score_parking` scores T11; `score_intermediate` scores T12.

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

`/odometry/filtered` (the sim odometry relay's output) is recorded when it is published, but
`session_monitor` does not require it, and replay plays it back with the other recorded inputs. It
lets a recording be compared with `/sim/truth`. The archive check ignores it: the topic is a
`nav_msgs` type, not a UAMC schema.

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
`UAMC_ENABLE_DRIVE=1`. It loads and validates a version 1 measured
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

**Handshake.** The `READY,UAMC,2,DRIVE` banner is sent once, after the firmware's 3 s startup
neutral, and opening the port may not reset the board, so the host cannot wait for it passively.
The transport flushes the kernel's input queue on open and then sends the firmware a `Q` line
(`Q\n`) at once and every 250 ms (`handshake_query_period`) until the banner arrives or
`handshake_timeout` expires. The firmware answers by forcing both outputs to neutral and
repeating the banner. Meanwhile it tolerates and counts, up to `max_handshake_noise_lines` (32;
ESP32 boot text is about 10 lines), lines that are neither the banner nor valid telemetry: ROM boot
text after a reset, a partial first line, a bad-CRC frame. Valid telemetry is skipped. The
handshake still fails at once on `READY,UAMC,1,SENSORS`, the old `READY,UAMC,1,LEGACY_PWM` banner (the message tells the operator to reflash the DRIVE build), any `FAULT,UAMC,...` line, a line over
128 bytes, or more noise lines than the limit; a timeout reports the queries sent and noise lines
tolerated (`SerialTransportStatus::handshake_queries`, `handshake_noise_lines`). The query is sent
**only** during the handshake. After the banner every A2 rule applies unchanged: calibrated
neutral first, a later `READY` or `FAULT` is session loss, no reconnect. A query cannot move the
car: the firmware ignores it before its startup neutral ends, and otherwise only ends motion.

### Physical limits and the calibration caps

The car's steering limit and RPP's minimum radius live in two places that tests keep
consistent (A6-phys D9; 2026-12-14: full-lock radii of the rear-axle middle measured under
motor drive at the commandable lock, steering command +-1 at the 750 us firmware span,
0.485 m left and 0.470 m right, validated by tape-chord and gyro measurements):

| Value | Where | Number |
| --- | --- | --- |
| Wheelbase | `config/physical_vehicle.yaml` `vehicle.wheelbase_m` | 0.232 m |
| Steering limit | `vehicle.max_steering_rad` (symmetric, from the wider left lock) | 0.446 rad = atan(0.232 / 0.485) = 0.44635, rounded down |
| Minimum turning radius | `vehicle.min_turn_radius_m` | 0.486 m = 0.232 / tan(0.446) = 0.48563, rounded up |
| RPP regulation radius | `config/trackers.yaml` entry `rpp_car`, `regulated_linear_scaling_min_radius` | 0.486 m |
| Route reference radius | `uamc_course/config/reference.yaml` `min_radius_m`, passed to every route node as `route_min_radius_m` (no node has a default; kept at 0.411 m for route planning even though the measured car radius is 0.486 m) | 0.411 m |

The radii measured under drive (0.485 m, 0.470 m) are the profile values. Steering command +-1 is
the commandable lock (firmware 1500 +/- 750 us), not the mechanical lock; and the swept path is
wider than the wheel angle at the 0.08 m/s circle throttle because the front tires scrub (the A4
hand-taped mechanical-lock radii, 0.341 m left and 0.410 m right, stay in the profile provenance
as history). The limit and the radius follow from the measured locks by one rounding rule
(`uamc_bringup/steering_limits.py`): the limit is rounded **down** and the radius **up** to three
decimals, because a rounded-up limit (0.447) is more lock than the measured 0.44635 rad and
`validate_caps` has no tolerance. The profile loader
enforces the rule exactly: `max_steering_rad` must be atan(`wheelbase_m` / the wider lock radius)
rounded down, and `min_turn_radius_m` must be `wheelbase_m` / tan(`max_steering_rad`) rounded up.
`actuator_fit` recommends its limit and radius with the same two functions, and
`test_trackers_config.py` checks `rpp_car` against the profile. The simulator keeps its own 0.50 rad,
0.425 m and `rpp` entry.

**For the physical launch (T6):** pass `vehicle.wheelbase_m` as `wheelbase` and
`vehicle.max_steering_rad` as `max_steering` to mission, motion authority, the stopping assessment
and `physical_adapter`/`vehicle_link`, and select `tracker:=rpp_car` for RPP. The adapter then calls
`ActuatorCalibration::validate_caps(max_speed, max_steering)` at start-up and refuses to run unless
all of these hold for the measured calibration file:

- `min_moving_speed` (the first moving speed of the throttle table) <= `max_speed` <=
  the table's largest measured speed;
- the steering table's measured angles span **both** `-max_steering` and `+max_steering`
  (`min_measured_steering <= -max_steering` and `max_steering <= max_measured_steering`).

The second rule is the one to watch. The fit only reports angles the car actually reached, so if
the measured full lock on either side comes out below 0.446 rad (the left lock is the tighter
one, so it is the likely side), `actuator_fit` still writes a valid file and warns (naming the
recommended `max_steering_rad` and `min_turn_radius_m`, `caps.recommended_*` in its report), and the
adapter would refuse `max_steering` 0.446. Lower the profile's `min_turn_radius_m` /
`max_steering_rad` to what the sweep proves (the loader accepts only the pair the rounding rule
gives, so they stay consistent with each other), or re-measure; never widen the calibration by hand. `max_speed` is not a profile value: choose it inside the table.
The practice cruise speed (`practice_limits.yaml` `cruise_speed_mps` 0.16 m/s) is commanded as
neutral when it is below `min_moving_speed`, so compare the two after T10.

## Actuator sweep and calibration fit

Two offline tools produce the A2 actuator calibration from the real car. `actuator_sweep` drives
the car open loop and records it; `actuator_fit` turns two recordings into the calibration YAML.
Neither is started by any launch file, and neither involves the mission or the authority node.
Physical actuation stays disabled everywhere else; these tools are the only thing that moves the
car in this step, with a person beside it.

### actuator_sweep

```bash
ros2 run uamc_bringup actuator_sweep MODE [options]    # MODE: bench | throttle | steer | reverse
```

It owns the ESP32 port (drive firmware, `DRIVE` banner) through the A2 serial transport
(exclusive open plus an advisory `flock` on the device, which also binds root: if `vehicle_link` or
anything else holds the port it refuses to start) and decodes
telemetry with the A3 bridge core and the physical profile (gyro bias, 1.07 gyro scale, IMU mount,
wheel sign). Stop `vehicle_link` first. Run `actuator_sweep --help` for every option.

| Mode | Where | What it does |
| ---- | ----- | ------------ |
| `bench` | wheels lifted | steer -0.3, 0, +0.3, then throttle steps up to `--bench-throttle-max` (0.25), 3 s each, neutral between |
| `throttle` | on the ground, straight | throttle `--start` 0.20 to `--stop` 0.45 by `--step` 0.025, 2.5 s each, neutral between |
| `steer` | on the ground, slow circles | 9 steering values across [-1, 1] including +-1 and 0 at `--steer-throttle` 0.30, 4 s each |
| `reverse` | wheels lifted only | ESC brake/reverse check, steering 0: throttle -0.15, neutral, -0.15, neutral, -0.25, -0.35 ... up to `--reverse-max` (0.35, at most 0.5), neutral after each, then forward 0.35, 3 s each; always fixed schedule |

A `reverse` recording is for looking at the `cmd` and `wheel` signs; `actuator_fit` refuses it (negative throttle).

`throttle` and `steer` need `--note` (surface, battery; it becomes calibration provenance). A
step travels up to about 2 m on the floor (1 m/s cap times 2.5 s), and the steer runs drive slow
circles; keep the space clear.

**Operator-paced schedule (the default for `throttle` and `steer`).** In a small room a back-to-back
sweep can cover 10 m or more, so after every step the tool sends neutral, waits for the encoder
to show the car standing still (at most 0.02 m/s for 0.5 s), prints the distance the step went
(`step 3 travelled 0.62 m during the step, 0.71 m until it stopped (encoder)`) and which step
comes next, and waits for you. Reposition the car, then type:

| Input | During a step | While paused at neutral |
| ----- | ------------- | ----------------------- |
| any input, even just Enter | stops everything: neutral, exit 3 | |
| `n` + Enter | (counts as any input: stops) | runs the next step, only after the prompt, and only if the encoder shows the car at rest |
| `q` + Enter, end of input, Ctrl-C, SIGTERM | stops (exit 3) | ends the run cleanly (exit 3) |
| anything else | stops | ignored with a hint |

Anything typed before the prompt appears is ignored, so a typed-ahead `n` cannot start a step.
Neutral is resent at 20 Hz for the whole pause and the telemetry stall checks keep running: a
stall while paused ends the run (exit 1) without any motion. A car that does not come to rest
within 10 s of neutral also ends the run. The motion-time cap counts the steps, not the pauses.
`--fixed-schedule` runs the steps back to back as before; `bench` is always fixed.

Safety behaviour (each rule has a test in `test_actuator_sweep.cpp` or `test_actuator_sweep_cli.cpp`):

- Hard caps, whatever the flags: throttle in [0, 0.45] (never reverse, except in the wheels-lifted `reverse` mode: [-0.5, 0.45]), steering in [-1, 1]. A plan
  or any single command beyond them is refused before the port is opened and again before each send.
- Nothing moves until you type `go` and Enter. Anything else, or end of input, cancels with no motion.
- At least 3 s of neutral after the handshake (the ESC arming time) before the first step, and the
  plan puts a neutral between steps and after the last one. The run also needs fresh IMU and wheel
  telemetry and a learned gyro bias before the first step.
- The command is resent every 50 ms (the firmware watchdog is 300 ms).
- During motion any input, Ctrl-C, SIGTERM, SIGHUP, SIGQUIT and stdin end-of-file send neutral and
  exit within a tick (the paced pauses are described above).
- Abort to neutral if IMU or wheel telemetry stalls for more than `--stall-ms` (200, lower only), if
  a wheel speed reading exceeds `--max-speed` (1.0 m/s, lower only; NaN counts), if the motion time
  exceeds `--max-motion-s` (120 s, at most 300), if the link drops or the firmware banner reappears.
- On any exit it sends neutral, closes the port cleanly and finishes the recording. The firmware
  watchdog is the backstop if the process dies.

Exit codes: 0 completed, 1 aborted, 2 usage, 3 stopped by the operator, 4 could not start. A run
that cannot start leaves no recording behind; an existing recording is never overwritten.

Recording (`--out`, JSON lines, schema `uamc-actuator-sweep/1`): a `header` (profile revision,
arguments, note, firmware banner, wheelbase, gyro scale, IMU mount, limits, the whole plan), then
`cmd` records (host time, phase `arming`, `neutral`, `step` or, in a paced run, `pause`, step, steer,
throttle), `imu` records (mapped stamp, base_link gyro z
after bias, scale and mount), `wheel` records (mapped stamp, speed), `event` records (`pause_start` and `pause_end` per pause,
`step_distance` with `during_m` and `to_rest_m` from the encoder odometry) and one `end`
record with the status `completed` or `aborted`.

### actuator_fit

```bash
ros2 run uamc_bringup actuator_fit --throttle throttle.jsonl --steer steer.jsonl \
    --out actuator_calibration.yaml --report actuator_fit_report.json [--esc TEXT] [--servo TEXT]
```

Pure Python with no ROS dependency: from a source checkout it also runs on the Pi
(`python3 ros2_ws/src/uamc_bringup/scripts/actuator_fit ...`). It never overwrites its outputs.
Exit codes: 0 written, 1 rejected (a `rejected` report with the code and reason is still written),
2 usage.

Method:

- **Pauses.** The fitter uses only the commands of `step` phase, so paused (`pause`) time of any length
  is ignored and a paced run is accepted like a fixed one; a changed command inside a step is still
  rejected.
- **Steady window.** The first `max(1.0 s, 0.5 x hold)` of every step is discarded (ESC, motor and
  speed estimate settle within a few tenths of a second). A step is rejected as `unsettled` if the
  means of the two halves of the kept window differ by more than 10 %.
- **Throttle.** Mean wheel speed per step. A step at or below 0.02 m/s did not move. `deadband_mps` is
  the largest mean speed of non-moving steps; the table is `[0, 0]` followed by `[speed, throttle]`
  for each moving step, so `min_moving_speed` is the first moving speed. The dead band in throttle
  (last non-moving step) is reported. The curve must be strictly monotonic.
- **Steering.** Per step, curvature = mean base_link gyro z / mean speed and the path angle
  delta = atan(0.232 x curvature), positive left. The table maps delta to the steer command. The
  sign of the firmware's steering is read from the data (`firmware_positive_steers`), never assumed.
  The centre is the command interpolated where delta crosses zero. Adjacent steps within 0.015 rad
  at the ends are a saturated lock and the one with the larger command is dropped. The report gives
  the full-lock radii (wheelbase / tan delta) next to the A4 hand-measured 0.341 m left and 0.410 m
  right (mechanical lock, not the commandable one), with a warning beyond 10 % (the encoder reads about 13 % short in tight turns).
- **Nothing is extrapolated.** The table covers only what was measured.
- **Rejections** (code in the report): `run_not_completed` (aborted or cut off), `bad_recording`,
  `commands_beyond_caps`, `command_changed`, `wrong_mode`, `recordings_differ` (different profile
  revision, wheelbase, gyro scale, wheel sign or IMU mount), `hold_too_short`, `too_few_samples`,
  `telemetry_gap`, `unsettled`, `direction` (backwards motion), `too_few_moving_steps`, `stall`,
  `non_monotonic` (names the violating pair), `too_few_steps`, `too_slow`, `no_steering_effect`,
  `no_zero_crossing`.

The YAML is the version 1 schema of the A2 loader with all eight provenance fields filled from the run
metadata (device, firmware banner, dates, note, profile revision, recording names and sha256).
`--esc` and `--servo` replace the generic ESC and servo descriptions. The fitted file is verified by the real loader in
`test_actuator_fit_loader`. To check any file with that loader (and the caps at start-up):

```bash
ros2 run uamc_bringup calibration_check actuator_calibration.yaml --max-speed 0.3 --profile config/physical_vehicle.yaml
```

The report's `caps` block states whether the measured steering range covers the profile's
`max_steering_rad` (see [Physical limits and the calibration caps](#physical-limits-and-the-calibration-caps));
if not it gives the largest limit the measurement does cover. Passing these tests proves the tools
behave against a fake car; it says nothing about the real ESC, servo or floor.

## Physical sensor bridge

`sensor_bridge` reads the Dinoco ESP32 `I1`/`W1` telemetry over serial and
publishes it as ROS topics. It reads either firmware build: the DRIVE firmware the car runs
(banner `READY,UAMC,2,DRIVE`) or the sensors-only commissioning build (`READY,UAMC,1,SENSORS`),
with or without a banner. It is read-only: it opens the port, never writes a byte and sends no
handshake query, so a DRIVE firmware under it receives no command and holds neutral through its
300 ms watchdog (a bridge session cannot drive the car). It is started by the
[physical sensors launch](#physical-sensors-launch). Run it by hand with
`ros2 run uamc_bringup sensor_bridge --ros-args -p serial_device:=/dev/serial/by-id/...`.

| Topic | Message | Contents |
| --- | --- | --- |
| `/imu/data_raw` | `sensor_msgs/Imu` | Frame `imu_link`. Gyro and accel only; `orientation_covariance[0]` is -1. Diagonal covariances are the squared noise sigmas. Invalid samples are skipped, never sent as zeros. `angular_velocity` is `gyro_scale * (raw - bias)` per sensor axis: the [standstill gyro bias](#gyro-bias-learning) is subtracted once learned (raw until then, or always when learning is disabled), then the [gyro scale](#gyro-scale) is applied; the diagonal `angular_velocity_covariance` is `(gyro_scale * sigma)` squared; acceleration is never corrected. |
| `/wheel/twist` | `geometry_msgs/TwistWithCovarianceStamped` | Frame `base_link`. `linear.x` is forward speed in m/s, only for continuous wheel rates. Every such sample also carries `linear.y = 0` with variance `wheel.lateral_sigma_mps` squared: a rolling axle has no sideways speed (the car's non-holonomic constraint, which the [EKF](#wheel-plus-imu-ekf) fuses). The other axes have variance 1e6. |
| `/wheel/encoder` | `uamc_interfaces/WheelEncoder` | Every wheel frame that could be stamped: `STATE_*` constant, magnet status, raw counts, delta and shaft rate, each optional value with its own `*_valid` flag (0 means not measured when the flag is false). Sequence gaps are in diagnostics only. |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | Published by `diagnostic_updater` at 1 Hz as four statuses, `sensor_bridge: link`, `sensor_bridge: imu topic status`, `sensor_bridge: wheel topic status` and `sensor_bridge: gyro bias` (see [Gyro bias learning](#gyro-bias-learning)). `link`: serial connection, firmware banner, mapper readiness, CRC and other rejects, overlong lines, banners, refused frames, `settle_discarded`, `resyncs`, unstamped samples; ERROR when the port is down, nothing was published within `stale_timeout_ms` or the firmware was refused. Each stream status merges a `FrequencyStatus` (floor `1000 / stale_timeout_ms` Hz) with `<stream>_receipt_age_s` (host steady-clock age of the newest *published* sample's receipt, or `never`), `<stream>_stale`, accepted and published counts, sequence gaps and missing frames; ERROR when stale. Freshness and rates count published samples only, so a stream of invalid IMU frames reads as stale. |

All data topics use sensor-data QoS (best effort). The bridge never publishes
`/feedback/motion`.

Stamps are acquisition time. The ESP32 microsecond clock is mapped onto the
host steady clock by the lower envelope of the receipt offset
(`ClockMapper`), then onto ROS time as `now() - (steady_now - mapped)`. Nothing
is published until the mapper has seen `ClockMapperConfig::min_observations`
(10) frames, so the first stamps are not one sample's full USB latency. A boot
banner, a backwards ESP32 clock or a silent second resets the mapping. A wheel
twist carries the stamp of the later sample of the pair that produced its rate.
A sample whose stamp cannot be formed (ROS time still 0 under `use_sim_time`, so
`now() - age` would precede the epoch) is skipped, not given a fake stamp, and
counted in the `unstamped_samples` diagnostic. An exception on the serial reader
thread is caught, reported in `serial_error` and the port is reopened.

Parameters are validated when the node starts and a bad value makes it exit.
Every parameter except the two frame ids is **required**: the node has no
calibration or setting defaults, so `config/physical_vehicle.yaml` (through the
launch's session snapshot) is the only source and the snapshot records every
effective value. A launch test compares the passed parameters with the ones the
node declares.

| Parameter | Profile field | Notes |
| --- | --- | --- |
| `serial_device` | `serial.esp32` | Prefer a `/dev/serial/by-id/` path. |
| `serial_baud` | `serial.esp32_baud` | |
| `imu_frame_id`, `base_frame_id` | | Optional; defaults `imu_link`, `base_link`. |
| `wheel_forward_sign` | `wheel.forward_sign` | +1 or -1. Measured: counts fall when the car rolls forward. |
| `wheel_m_per_count` | `wheel.m_per_count` | Measured, runs 1-4 of the [commissioning](../../../docs/wiki/2026-12-08-sensor-commissioning.md). |
| `gyro_scale` | `imu_calibration.gyro_scale` | Per-axis gyro scale (true / measured), 3 values in sensor axes, each finite in [0.8, 1.25]. See [Gyro scale](#gyro-scale). |
| `gyro_noise_sigma_rad_s`, `accel_noise_sigma_m_s2` | `imu_noise.*` | Measured 1-sigma, 3 values each, sensor axes; squared into the covariance diagonals. |
| `wheel_speed_sigma_mps`, `wheel_speed_relative_sigma` | `wheel.speed_sigma_mps`, `wheel.speed_relative_sigma` | Wheel sigma = absolute + relative x \|v\|. Chosen, not measured; the relative term covers the 0.8 to 2.9 % calibration spread. |
| `wheel_lateral_sigma_mps` | `wheel.lateral_sigma_mps` | Chosen, not measured. 1-sigma of the `vy = 0` measurement on `/wheel/twist`. 0.05 m/s is about 3 degrees of tyre slip at 1 m/s. Must be positive. |
| `stale_timeout_ms` | `bridge.stale_timeout_ms` | A stream with no published sample for this long is stale. |
| `max_line_bytes` | `bridge.max_line_bytes` | Longer lines are discarded and the wheel baseline is dropped. |
| `reopen_interval_ms` | `bridge.reopen_interval_ms` | Retry period after the port fails or is missing. |
| `gyro_bias_enabled` | `imu_bias.enabled` | `false` turns learning and correction off: raw gyro is published and diagnostics say disabled. |
| `gyro_bias_dwell_s`, `gyro_bias_window_s` | `imu_bias.dwell_s`, `imu_bias.window_s` | Seconds of standstill before a window starts, and the window length. Chosen. Must be in (0, 600]. |
| `gyro_bias_rotation_guard_rad_s` | `imu_bias.rotation_guard_rad_s` | Chosen. A gyro sample with any \|component\| at or above this is real rotation. Must be in (0, 1]. |
| `gyro_bias_blend` | `imu_bias.blend` | Chosen. Weight of a new window mean against the running bias, in (0, 1]. |
| `gyro_bias_standstill_max_delta_counts`, `gyro_bias_standstill_max_net_counts` | `imu_bias.standstill_max_delta_counts`, `imu_bias.standstill_max_net_counts` | Chosen (1 and 2). Encoder tolerance at rest: a wheel frame is still when \|delta\| is at most the first, and the counts summed over a window must stay within the second. Integers in [0, 10] and [0, 100]; 0 is strict. |
| `gyro_bias_max_wheel_gap_s` | `imu_bias.max_wheel_gap_s` | Chosen (0.05 s). Longest silence of the wheel stream (ESP32 time) during which standstill still counts. Used for learning in place of the 500 ms `stale_timeout_ms`. In (0, 1]. |
| `settle_ms` | `bridge.settle_ms` | After opening the port the kernel input queue is flushed and every line is dropped for this long (counted as `settle_discarded`), except boot banners. Guards against stale bytes from an earlier session. |

The decoder's shaft rate assumes the AS5600's 4096 counts per turn; that is a
constant, not a parameter.

A PWM-fault banner (`FAULT,UAMC,2,PWM_ATTACH`) makes the bridge log an error, publish
nothing and report `refused` in diagnostics until a good banner arrives. A `READY,UAMC,2,DRIVE`
banner is accepted and shown as firmware `DRIVE`.

**Serial ownership.** Only one process may hold the ESP32 port (the open takes
an exclusive lock, `TIOCEXCL`, and an advisory `flock(LOCK_EX | LOCK_NB)` held for the life of the
link; root bypasses the first but not the second, so `docker exec -u 0` cannot open a second owner). The A2 `physical_adapter` needs the DRIVE firmware
and this bridge reads either, but only one of them can hold the port, so the two standalone nodes
are mutually exclusive. When the car may drive, [`vehicle_link`](#vehicle-link) is the single owner of the port
instead and runs both on the drive firmware; `sensor_bridge` stays for sessions that must be
unable to drive.

### Gyro scale

The BNO055 gyro reads about 6.5% low about its z axis. On the car (2026-12-09) four clean
hand-measured full turns gave true/measured factors 1.066, 1.071, 1.074 and 1.071; the profile
uses `imu_calibration.gyro_scale` z = 1.07. Replaying two full-lock circles with it closed
heading to within 0.4 to 1.5 degrees and position to about 2 to 3 cm of tape measurements. x
and y are 1.0 by choice: they were not measured (the EKF fuses only yaw rate).

The bridge publishes `angular_velocity = gyro_scale * (raw - bias)` per sensor axis, so the
scale acts after the bias subtraction and also when learning is disabled. The bias learner
works in raw sensor units, and the `sensor_bridge: gyro bias` diagnostics report that raw
bias (not multiplied by the scale). The angular-velocity covariance diagonal is
`(gyro_scale * sigma)` squared. The node parameter `gyro_scale` is required, with no default.

### Gyro bias learning

The BNO055 gyro has a rest bias of about 0.07 °/s (about 0.001 rad/s per axis), which
the EKF in A4 would integrate into heading drift. The bridge core learns it on all three
sensor axes while the car stands still and subtracts it from `angular_velocity` on
`/imu/data_raw`. Acceleration is untouched; the [gyro scale](#gyro-scale) is applied after the bias, and only it changes the covariance.

- **Standstill** is judged on ESP32 sample times (never the host clock), so IMU and wheel
  frames interleave as they were sampled. It needs wheel frames in state `V` with a count
  delta of at most `standstill_max_delta_counts` in magnitude (the encoder flickers by one
  count at rest), each the next sequence number, for at least `dwell_s`, with the newest
  wheel frame no older than `max_wheel_gap_s`; the counts summed over the window within
  `standstill_max_net_counts` (a slow roll under the per-frame limit adds up and is
  rejected); and **every gyro sample of the window** below `rotation_guard_rad_s` on every
  axis. The guard covers a car pivoted by hand, which can leave the encoder at zero.
- Anything that breaks one of these discards the window in progress **and restarts the
  dwell**: wheel motion, a non-`V` wheel frame, a lost wheel frame, a wheel stream gap, a
  net-count breach and a guard breach alike. So the slow tail of a turn, which can fall
  below the guard again, is waited out and not learned.
- After a full `window_s` of standstill samples the window mean is the first estimate;
  later windows move the bias by `blend` of the difference
  (`bias += blend * (mean - bias)`), then a new window starts. Invalid IMU frames take no
  part.
- Before the first estimate samples are published **uncorrected** and the diagnostics
  say WARN. A boot banner, link loss or ESP32 clock resync keeps the learned bias (a
  sensor property) but discards the window and the dwell. The bias is not saved across
  restarts.
- Raw values stay recoverable: raw = published value / `gyro_scale` + the bias in diagnostics (sensor
  axes).

`sensor_bridge: gyro bias` (diagnostic_updater, 1 Hz) reports: `gyro_bias_enabled`,
`gyro_bias_learned`, `gyro_bias_x_rad_s`, `gyro_bias_y_rad_s`, `gyro_bias_z_rad_s`
(sensor axes, rad/s), `standstill` (as of the newest IMU sample: dwell met and inside the
guard; reported false while the IMU stream is stale), `gyro_bias_windows_learned` and `gyro_bias_guard_rejections` (a continuous
rotation counts once). Level: OK when disabled (message says so), WARN while not learned,
OK once learned. It does not turn the bridge red: a missing bias is a degraded
correction, not a failed sensor.

## Vehicle link

`vehicle_link` is the **only** owner of the ESP32 serial port when the car may drive (A6-phys D1).
It needs the drive firmware (`UAMC_ENABLE_DRIVE=1`, banner `READY,UAMC,2,DRIVE`), which
accepts `S,` drive frames and also streams the `I1`/`W1` telemetry. One node, three jobs, each
done by the same reviewed code as the standalone node:

| Job | Same as | What it does |
| --- | --- | --- |
| Drive | [`physical_adapter`](#physical-actuator-adapter) | The A2 serial transport owns the port; the A2 adapter core drives it from `/drive/authorized` with every handshake, neutral-first, expiry and write-accounting rule unchanged, and publishes `BackendStatus` on `/physical/backend`. |
| Sensors | [`sensor_bridge`](#physical-sensor-bridge) | Every line the transport reads (telemetry, banners, even lines the transport rejects) is handed to the A3 bridge engine, which publishes `/imu/data_raw`, `/wheel/twist`, `/wheel/encoder` and `/diagnostics` exactly as the bridge does. |
| Motion | none | `/feedback/motion` from the encoder alone (below). |

How it differs: `sensor_bridge` owns the port itself and refuses the drive firmware;
`physical_adapter` owns the port and discards the telemetry. `vehicle_link` accepts only the drive
firmware (a `SENSORS` banner is the wrong firmware: the transport fails the link like the adapter
does, and the diagnostics report `refused`), and it never reconnects: a repeated banner, a
firmware fault or a lost link fails closed and needs a new process, as in A2. Telemetry frames
that arrive before the banner are discarded (counted in `settle_discarded`), because without a
banner they may be stale bytes of an earlier session.

**Routing.** The transport (`serial_transport.hpp`) takes an optional `LineSink`: `on_link_up`
when the port opens, `on_line` for every complete line (without the newline on every path, with
the time its last byte was read) and `on_link_down(reason)` when the link ends, with the
transport's final status error, so the sink never has to call back into the transport. The sink runs on the transport's
worker thread, so `vehicle_link` only queues the line (bounded to 1024; overflow is dropped and
shows up as sequence gaps, never as a stalled drive write) and a consumer thread feeds the bridge
engine and publishes. The diagnostics are named after the node: `vehicle_link: link`,
`vehicle_link: imu topic status`, `vehicle_link: wheel topic status`, `vehicle_link: gyro bias`.

**Idle read timing (T2 change).** The transport's worker alternates between writing a pending
drive frame and reading the port, and one read pass takes at most 256 bytes (about 22 ms of line
time at 115200 baud), so it looks for a pending write between passes. When no write is pending
it used to sleep 10 ms after every pass, whether or not bytes were left. With the telemetry
stream now the main input (about 150 lines a second), that ceiling of 256 bytes per 10 ms is
about twice the line rate, enough in steady state but slow for a backlog (after a scheduling
delay, or while a write held the worker): it drained 256 bytes per 10 ms and every line in it
got a receipt time later than its arrival, which the bridge's clock mapper turns into the sample
stamp. The worker now skips the sleep while the last pass stopped at the 256-byte bound
(`more_rx`), so pending bytes are read at once. The effect on timing: while the line is quiet,
receipt time is still quantised to the 10 ms poll (a frame is read within 10 ms of its arrival,
which the clock mapper's lower envelope absorbs, as in A3); a backlog no longer adds to it. A
drive write is not delayed: `submit` wakes the worker at once and the write goes out between
passes.

**`/feedback/motion`** (`uamc_interfaces/MotionFeedback`, QoS depth 5, reliable) comes from the
wheel encoder, never the EKF (IF-FEEDBACK). One message per `/wheel/encoder` sample, about 100 Hz:

- `valid` only for a tracking (`V`) frame with a continuous rate; `speed_mps` is the magnitude of
  the very speed `/wheel/twist` carries from the same frame (exactly `0.0` at standstill; the
  authority wants a speed of at least 0). A baseline, error or missing-magnet frame, or a rate
  broken by a gap, is `valid: false` with the reason (`state B`, `state E`, `state M`, `rate not
  continuous`) and `speed_mps` 0, which means unknown, not stationary.
- `header.stamp` is the wheel sample's acquisition stamp (the same one `/wheel/encoder` carries),
  `frame_id` is `base_link`, and `backend_session_id` is the adapter's, as `motion_authority`
  requires.
- While no wheel sample has been published within `stale_timeout_ms`, or the link is down or
  refused, it publishes `valid: false` stamped now every `motion_feedback_stale_report_period_ms`
  (reason `Wheel stream stale`, `Serial link down: ...`, `ESP32 firmware refused (...)`).

Per sample (not a fixed rate) because the authority needs a stamp strictly newer than the last, a
gap of at most 0.35 s and 0.45 s of continuous standstill: every acquisition stamp serves, a fixed
rate would only repeat or resample them, and the latest speed reaches the authority one wheel
period (10 ms) after the encoder reads it. A tangled cable can still spin the wheels without the
encoder turning (A5): the encoder says nothing about that.

Parameters: all the [bridge parameters](#physical-sensor-bridge) (required, from the profile),
all the [adapter parameters](#physical-actuator-adapter) (`session_id`, `backend_session_id`,
`calibration_file`, `max_speed`, `max_steering`, the timeouts, `status_topic`; the serial device
and baud are the bridge's `serial_device` and `serial_baud`), and
`motion_feedback_stale_report_period_ms` (profile `motion_feedback.stale_report_period_ms`,
required, in (0, 10000]). `reopen_interval_ms` is not used. The [physical practice launch](#physical-practice-launch) starts it; `physical_sensors.launch.py` does not. To run it by hand, give it those parameters. Passing its tests proves the routing and the feedback rules on a pseudo
terminal, not the drive firmware, the cutoff or the wiring.

## Wheel-plus-IMU EKF

The [physical sensors launch](#physical-sensors-launch) runs the maintained
`robot_localization` `ekf_node` (node `ekf_filter_node`, `exec_depend`
`robot_localization`) so the car has a continuous `odom` frame.

| Topic | Direction | Contents |
| --- | --- | --- |
| `/wheel/twist` | in (`twist0`) | `linear.x` (forward speed) and `linear.y` (always 0, with the profile's lateral sigma) are fused. |
| `/imu/data_raw` | in (`imu0`) | Only `angular_velocity.z` (yaw rate) is fused, rotated into `base_link` through the `imu_link` mount. The learned gyro bias is already subtracted by the bridge. |
| `/odometry/filtered` | out | `nav_msgs/Odometry`: pose in `odom`, twist in `base_link` (remapped from `odometry/filtered` to the profile's `odometry_topic`). |
| `/tf` | out | `odom` to `base_link`, the only publisher of that edge. There is no `map` frame. |
| `/diagnostics` | out | The node's own filter-frequency and covariance diagnostics (`print_diagnostics`). |

**What is fused and why.** The wheel speed and the gyro are the two trustworthy
signals. No accelerometer (not calibrated, and gravity would leak into `ax`) and no
orientation (the BNO055 runs in raw mode, `orientation_covariance[0]` is -1). The bridge
also adds `vy = 0` to every wheel twist and the filter fuses it, the usual treatment of
car-like wheel odometry. Without it nothing measures sideways speed, so the filter's `vy`
and `ay` states diffuse and the pose y variance grows with the fourth power of time (A4
code review: 49 m2 after a minute at standstill, while the pose itself stayed put). The
`vy = 0` measurement has a real variance (`wheel.lateral_sigma_mps`, 0.05 m/s) so tyre slip
in a hard turn is not forced to zero, and the profile sets the process noise of `ax`,
`ay` and `az` to exactly 0 because nothing measures acceleration. The pose variance still
grows with time, linearly and slowly (sigma about 4 cm in y and 1 cm in x after a minute),
because heading and speed are integrated from noisy measurements and nothing observes
position; the test suite checks it never grows faster than that.

**Fixed in code, not in the profile.** These are design decisions, not tunables, and
live in `launch/physical_sensors.launch.py`: the input topics (`twist0` is the bridge's
`/wheel/twist`, `imu0` its `/imu/data_raw`; a test checks them against the topics the
bridge publishes), the fused variables
(`twist0_config` is `vx` and `vy`, `imu0_config` is `vyaw` only), the frames (`odom_frame`
`odom`, `base_link_frame` `base_link`, `world_frame` `odom`, so only `odom` to
`base_link` is published), `publish_tf` true, `smooth_lagged_data` false,
`imu0_differential`/`imu0_relative` false, `imu0_remove_gravitational_acceleration`
false and `use_sim_time` false. The launch builds the node's parameter dictionary
only from the re-read session snapshot, never from a YAML file or a launch argument.

**Coasting caveat.** After an input stops, the filter keeps predicting from its last
velocity and publishes a moving odometry. It has no input-timeout diagnostic (`sensor_timeout`
only switches it to predict-only). The bridge's stale-stream diagnostics
(`sensor_bridge: imu topic status`, `wheel topic status`, `link`) stay the fault source;
a consumer must gate on those, not on this odometry. The EKF is **not** a
`/feedback/motion` source and must not be used to certify standstill.

**Assumptions to verify on the car (A4 T4).** `/wheel/twist` is taken as rear-axle-centre
speed. Which shaft the encoder reads is unsettled, so speed in tight turns may be off
by roughly 8 to 15 %. The process-noise values are starting points.

## Trackers

`config/trackers.yaml` holds one entry per selectable tracker. `practice.launch.py` takes
`tracker:=lane_steering` (the default) or `tracker:=rpp`, and the name must be an entry of that
file; `bypass_tracker:=` takes the same names and selects the tracker for the Basic bypass state
only, so `tracker:=rpp` alone leaves the bypass on pure pursuit. An entry has the pluginlib `class` and, for the [Nav2 host](../uamc_tracking_nav2/README.md),
the `host`, `controller` and `costmap` parameters. `lane_steering` is only the class
`uamc_tracking/PurePursuitTracker` (its lookahead is `lookahead_m` in `practice_limits.yaml`);
`rpp` is Regulated Pure Pursuit with the A6-sim plan's values; `rpp_car` is the same entry for the
physical car (regulation radius 0.486 m, the measured outline as costmap footprint), selected by
the physical launch with `tracker:=rpp_car` and by nothing in the simulator. Wheelbase, `max_steering`, the
lookahead and the odometry timeout (`sensor_timeout_s`) stay in the sim profile and
`practice_limits.yaml`, not in this file; `controller.lookahead_dist` and `host.odometry_timeout_s`
are rejected.

`uamc_bringup.effective_session.load` validates the whole file before the launch creates a session:
a key that is unknown, missing or repeated, a class it does not know, a bad value, a `plugins`
list in a costmap, a controller `lookahead_dist`, or an unknown `tracker:=` name all stop the launch with nothing created.
`uamc_bringup.tracker_params` turns an entry into the ROS parameters file the host reads.

The launch records what ran. `session.json` has `trackers`: `lane` and `bypass`, each with the
`selection` (a name in the file) and the `entry` as run; the bypass is `lane_steering` unless
`bypass_tracker:=` says otherwise (its 0.35 m lookahead is fixed in mission). An unknown
`bypass_tracker:=` name stops the launch like an unknown `tracker:=`.
Mission's parameters come from that snapshot: `tracker` and `bypass_tracker` are the entries'
classes, and for `rpp` `tracker_parameters_file` names `tracker_lane.yaml` in the evidence
directory (the entry as sim-time ROS parameters for the host instance `lane`);
`bypass_tracker_parameters_file` likewise names `tracker_bypass.yaml` for the instance `bypass`. The session
snapshot is written once by the launch, so a recording and the processes that made it agree; a
`tracker:=` argument cannot disagree with `session.json`. `./scripts/test-sim.sh --tracker NAME`
passes the argument to every case, and `--bypass-tracker NAME` the bypass's. `test_trackers_config.py` pins the values against the plan and
runs the host on the generated file (ROS domain 92).

## Local costmap

The [physical sensors launch](#physical-sensors-launch) runs the maintained
`nav2_costmap_2d` standalone node (executable `nav2_costmap_2d`, node name
`local_costmap`, namespace `/local_costmap`, `exec_depend` `nav2_costmap_2d`) as a rolling
window in `odom` that follows the car. It is started only when `lidar.enabled` is true,
listed after `ekf_filter_node`, and it configures and activates itself (`autostart_node`),
so there is no lifecycle manager and no bond. A6 (Nav2 Regulated Pure Pursuit) consumes it.
A sim route task records `/local_costmap/costmap` (optional: the session monitor does not require it),
and the replay plays it when the recording has it.

| Topic | Direction | Contents |
| --- | --- | --- |
| `/scan` | in | `sensor_msgs/LaserScan` in `laser_link`, marking and clearing. Unchanged QoS, frame and stamps. |
| `/tf` | in | `odom` to `base_link` from the EKF, and `base_link` to `laser_link`. |
| `/local_costmap/costmap` | out | `nav_msgs/OccupancyGrid` in `odom`: 0 free, 1 to 99 inflated cost, 100 lethal, -1 unknown. The full grid is published at `publish_frequency_hz` (`always_send_full_costmap`). Reliable, transient-local, depth 1. |
| `/local_costmap/published_footprint` | out | The footprint polygon as `PolygonStamped` (also `/local_costmap/footprint`). |

**Shutdown crash (upstream).** The installed `nav2_costmap_2d` 1.3.14 standalone node exits
with SIGSEGV (-11) on every SIGINT or SIGTERM once it has configured (3 of 3 runs, also run
directly, also with only the obstacle layer, also after `lifecycle set ... deactivate` or
`cleanup`; an unconfigured node exits 0). The backtrace is `~Costmap2DROS` at
`costmap_2d_ros.cpp:141`, in the destructor of its `callback_group_` member
(`rclcpp::CallbackGroup::~CallbackGroup`), after the node has logged Deactivating, Cleaning up
and Destroying bond, and after `rclcpp::shutdown()`. The Jazzy and main upstream sources have
no fix and no newer Jazzy package exists (2026-12-09). The car is unaffected, because the
crash happens only at the end of a session. A crashed process on the Pi (`ulimit -c unlimited`,
core_pattern `core`) would drop a core file in the launch cwd every time, so the physical
launch starts only this node with `NO_CORE_DUMP_PREFIX`
(`bash -c 'ulimit -c 0; exec "$0" "$@"'`, in `uamc_bringup.local_costmap`). The crash and
its -11 exit stay in the launch log. Remove the prefix when an upstream release fixes it; an
explicit `lifecycle set shutdown` first is worse (it aborts instead). Pinned by
`test_costmap_runs_with_core_dumps_disabled_so_its_shutdown_crash_leaves_no_core`.

**Footprint.** The polygon is built from the profile's `footprint` group: distances in
metres from `base_link` (the rear-axle centre) to the front, rear, left and right of the
outline (0.281, 0.049, 0.1025, 0.1025). They are the 330 x 205 mm outline the user
measured on 2026-12-09, placed along the car from the wheelbase and tyre size, with about
1.5 cm of error; `local_costmap.footprint_padding_m` (0.02) covers that. The loader
rejects a side that is not positive, so the rectangle always encloses `base_link`. The
footprint is the costmap's own parameter: nothing else reads it.

**Where settings come from.** The `local_costmap` profile group holds the tunables (window
size in integer metres, resolution, update and publish rates, transform tolerance,
padding, obstacle and raytrace ranges with the LiDAR's 0.15 m minimum, the scan's
`expected_update_rate_s`, inflation radius and cost scaling). Everything else is a design
decision fixed in `uamc_bringup/local_costmap.py`, a ROS-free builder the simulator will
share: frames `odom` and `base_link`, `rolling_window`, `track_unknown_space`,
`always_send_full_costmap`, the explicit plugin list (`obstacle_layer`, `inflation_layer`;
the default list would load a static map layer that does not exist), the `/scan` source
(`marking` and `clearing` true, `inf_is_valid` true so a no-return ray clears) and its
height window from -0.1 m to 2.0 m (the scan plane is about 0.13 m above `base_link` on the car, and
the node default of 0 m drops every return). The launch passes a parameter dictionary built
from the re-read session snapshot, with the node's name and namespace set, never a YAML
file or a launch argument.

**Caveats.**

- **Stale scans leave obstacles in place.** If `/scan` stops, the costmap keeps its last
  obstacles and only logs a warning every cycle once the scan is older than
  `expected_update_rate_s`. Nothing is published about it. `scan_watchdog` stays the fault
  source.
- **`odom` coasts.** After the EKF's inputs stop it keeps publishing a moving `odom`, so the
  window keeps rolling. A gate on the bridge's topic-status diagnostics is deferred to A6-phys,
  the first consumer that moves the car (see [Coasting caveat](#wheel-plus-imu-ekf)). If
  `odom` is older than `transform_tolerance_s`, the window freezes.
- **Unknown is -1.** Cells the LiDAR has not seen read -1, not free. A planner must treat
  them as unknown.
- **Startup waits for `odom`.** Until `odom` to `base_link` exists the node is still
  configuring and does not answer parameter requests or publish. The launch sets
  `initial_transform_timeout` to 300 s (nav2's default is 60 s) so a late ESP32 or EKF start
  does not kill it. If `odom` never arrives, the node fails activation and stays inactive for
  the rest of the session, with no respawn: check `ros2 lifecycle get /local_costmap/local_costmap`
  and that `/local_costmap/costmap` publishes (A5 T5 checks this).
- **Advisory only.** Nothing in motion authority or the stopping assessment reads the
  costmap; both read `/scan` directly.

### Simulation costmap and odometry relay

`practice.launch.py` runs the same costmap in the practice graph, with `use_sim_time`
true, and the `sim_odom_relay` node that gives it `odom` to `base_link`. The relay
subscribes to `/sim/odometry` (Gazebo's measured odometry; pose in
`simulation_motion_reference`) and publishes `odom` to `base_link` on `/tf` and
`nav_msgs/Odometry` on `/odometry/filtered`, the physical EKF's output topic, so A6 can
consume either unchanged. The pose is relative to the first sample (odom starts at the
identity), planar (x, y, yaw; z, roll and pitch are dropped), and stamped with the sample's
sim time. Twist, in `base_link`, and the covariances pass through unchanged (the simulator
reports none). A sample with a non-finite pose or twist is dropped. The sim `odom` is
effectively ground truth: the Gazebo OdometryPublisher has no noise and the relay only
rebases it, so it has no drift or wheel slip and tracking results on it are optimistic
relative to the car's EKF. It never reads `/sim/truth`. The relay lives here beside `sim_adapter`,
the other node that turns simulator topics into the operational graph; `uamc_sim` has no
ROS node. Its core is `OdomRebaser` (`test_odom_rebaser`, ROS-free) and a ROS-level
`test_sim_odom_relay` runs on an isolated ROS domain.

**Odometry error injection (sim-only, off by default).** The relay has five double
parameters, all defaulting to no error: `speed_scale`, `curvature_speed_shortfall`,
`shortfall_curvature_gain`, `yaw_rate_scale` and `yaw_rate_bias_rps`. With none changed the
relay rebases the measured pose exactly as above. With any changed it stops rebasing and
dead-reckons its own pose, from the measured twist after the error is applied, integrating over
the header-stamp interval; `odom` to `base_link` and `/odometry/filtered` then agree with each
other and drift from the Gazebo pose, as the car's `odom` does. The speed is
`v * speed_scale * (1 - curvature_speed_shortfall * min(1, |curvature| * shortfall_curvature_gain))`
with curvature the measured yaw rate over measured speed; the yaw rate is
`wz * yaw_rate_scale + yaw_rate_bias_rps`. The published twist is the perturbed twist. Invalid
values (non-finite, non-positive scales, a shortfall outside [0, 1)) stop the node at start.
It still never reads `/sim/truth`.

`practice.launch.py` takes `odom_error:=none` (the default) or `odom_error:=car_like`; an
unknown name stops the launch before anything is created. `car_like` sets
`curvature_speed_shortfall` 0.13 (`shortfall_curvature_gain` 0.410, so the full shortfall
at a curvature of 2.44 per metre), `yaw_rate_scale` 0.935 and `yaw_rate_bias_rps` 0.002. It is
a fit to the A4 hand measurements ([A4 on the car](../../../docs/wiki/2026-12-09-a4-ekf-on-car.md)):
the encoder read about 13 % short in tight turns and exact in straight lines; the BNO055 read
about 6.5 % low about z, which the EKF corrects, so the scale stands for an uncorrected gyro (a
pessimistic case); 0.002 rad/s is the order of the learned bias. It is not a sim EKF and says
nothing about wheel slip. The Basic course and the Qualification arc (1.5 m radius) are gentle,
so the speed shortfall barely acts and the yaw scale and bias are what a run feels. The launch
records `odom_error` in `session.json` as `{selection, parameters}` (the relay parameters the
preset set; empty for `none`); it writes the session once, so the snapshot and the relay cannot
disagree. `./scripts/test-sim.sh --odom-error NAME` passes the argument to every case. The
physical launch and `physical_vehicle.yaml` are untouched.

### Tracker benchmark

`scripts/tracker_benchmark` (installed beside the scorers) turns one closed simulation
recording (`bag`, `session.json`) into one metrics JSON, and many such JSONs into a markdown
comparison table. It reads `/sim/truth` for scoring only and reuses `score_practice`'s bag
reader, `course_position` and lane-margin helpers.

```bash
tracker_benchmark run <evidence>/qual/nominal/<timestamp-id> -o benchmark.json
tracker_benchmark compare run1.json run2.json ... -o comparison.md
```

`run` records the tracker and `odom_error` from `session.json` (null for an older session),
completion time and outcome (first status with a run id to the result), cross-track error
against the course centreline (RMS and max, by `course_position`), the minimum lane margin
(the scorer's lower bound, over the scorer's window), steering-rate and steering-jerk RMS from
`/drive/request`, `saturated_ticks` (`|steering|` at `max_steering`), `cannot_track_ticks`
(distinct `/mission/status` stamps whose reason starts "Cannot track"; the Basic course does
not surface that reason, so it reads 0 there) and, when `/odometry/filtered` was recorded, the
final and maximum `odom` position error and final heading error against truth. The `odom`
frame is placed at the relay's rebase origin, the first `/sim/odometry` pose. The Basic bypass
(status phase `bypass`) is left out of every lane-following metric, because the bypass has a
tracker of its own (`bypass_tracker` in the JSON). It gets metrics of its own, over the requests
and statuses inside the bypass window: `bypass_entered`, `bypass_completed` (mission left the
bypass for a phase that is not a fault), `bypass_steering_rate_rms_rad_s`,
`bypass_steering_jerk_rms_rad_s2`, `bypass_saturated_ticks`, `bypass_request_ticks` and
`bypass_cannot_track_ticks`. Cross-track error against the bypass reference is not measured. The lane margin of the baseline is a few
millimetres, so compare trackers by cross-track error, not by the scorer's pass flag.

`compare` groups runs by suite, case, tracker, odometry and bypass tracker and prints the mean and sample
standard deviation over the repeats, with the completed and scorer-pass counts.

`./scripts/benchmark-trackers.sh` runs one arm through `test-sim.sh` and keeps each run:

```bash
./scripts/benchmark-trackers.sh --out /tmp/bench --incremental --tracker rpp --odom-error car_like --mode quick --repeat 3
./scripts/benchmark-trackers.sh --out /tmp/bench --incremental --tracker rpp --mode all   # clean, every case
./scripts/benchmark-trackers.sh --out /tmp/bench --incremental --tracker rpp --bypass-tracker rpp --mode quick --repeat 3
```

`--bypass-tracker` selects the Basic bypass tracker too; that arm's directory is
`<out>/<tracker>-<odom>-bypass-<name>`.

Each run lands in `<out>/<tracker>-<odom>/<mode>-<k>/<suite>/<case>/` (with `-bypass-<name>` after the odometry name when `--bypass-tracker` is given) with `benchmark.json`
beside `score.json`, and `<out>/comparison.md` is rewritten from every `benchmark.json`
(directories ending `-failed` are skipped; rename a failed run's directory before the rerun).
Run arms one after another; each drives a live simulation.

The costmap's layer and window tunables are the physical profile's `local_costmap` group,
read from `config/physical_vehicle.yaml` and validated by its rules, so the simulator and
the car run one set; only the footprint differs: the simulation profile's
`footprint_front`, `footprint_rear` and `footprint_half_width` (read-only for this
purpose). Both are recorded in `session.json` as `local_costmap`, `local_costmap_source`
(the physical profile revision) and `costmap_footprint`. The costmap is not started with
`lidar:=false`. The costmap's topics are not in `RECORD_TOPICS`; the relay's `/odometry/filtered`
is, as an optional topic, so `session_monitor` does not require it, and the recording also gains
the `/tf` odom edge. The nominal Qualification
smoke checks that `/local_costmap/costmap` arrives in `odom` with a lethal cell for the
in-path obstacle. The simulated scan plane is 0.215 m above `base_link`, inside the
-0.1 to 2.0 m height window.

## Physical sensors launch

`physical_sensors.launch.py` runs the car's sensors with no drive path: the
sensor bridge, one static TF owner, the [wheel-plus-IMU EKF](#wheel-plus-imu-ekf), the
LiDAR driver, a stale-scan watchdog and the [local costmap](#local-costmap). Run it on the Pi with the DRIVE ESP32 firmware (or the sensors-only build) and drive power
isolated; the bridge never writes, so the firmware gets no command and holds neutral.

```bash
ros2 launch uamc_bringup physical_sensors.launch.py
```

The only arguments are `profile` (default
`config/physical_vehicle.yaml`) and `record_root` (default
`~/.local/state/uamc/sensors`). `profile` selects a whole profile file, which is
validated and snapshotted exactly like the default; no other argument overrides a
mount, constant or device. The ROS domain is not an argument: like
`practice.launch.py`, the launch reads `ROS_DOMAIN_ID` from the environment (default
78) and validates it with the same helper (canonical decimal 0 to 232; 97 is
rejected as the replay domain).

**Session snapshot rule.** The launch loads and validates the profile first. A
bad profile, domain or missing driver stops it before any directory or child
exists. It then writes `<record_root>/<stamp>-<id>/session.json` (environment
`PhysicalSensors`, session id, source revision, domain and the full validated
profile) and starts every child with settings read back from that snapshot.

**Profile fields** (`uamc_bringup.physical_profile` is strict: unknown, missing
or duplicate keys, wrong types, non-finite numbers and empty or placeholder
`provenance` strings are rejected; the simulator `profile.yaml` is separate):

| Field | Meaning |
| --- | --- |
| `profile_revision` | Recorded in the snapshot. |
| `mounts.imu_link`, `mounts.laser_link`, `mounts.camera_link` | `xyz`, `rpy` of `base_link` to the frame, plus provenance. IMU rpy 0, 0, -pi/2 is measured; IMU xyz (0.150, 0, 0.083) is a rough hand measurement. LiDAR xyz is the inspection estimate; its yaw (pi) is provisional and unverified until the T4 box test. Camera xyz (0.235, 0, 0.163) is the inspection hand estimate; its pitch 0.30 rad is the simulator's assumption and PROVISIONAL until the [camera mount tool](#camera-calibration-tools) replaces it. `camera_link` is body-aligned (x forward, z up, positive pitch nose down). |
| `camera` | `usb_cam` settings: `device` (a plain `/dev/videoN`, never a `/dev/v4l/by-id` link: `usb_cam` resolves that to `/video0`), `width` 640, `height` 480, `pixel_format` (`mjpeg2rgb`), `framerate` (30.0, a request above the camera's real 14 fps), `frame_id` (`camera_optical_frame`), `camera_name` (must match the calibration file) and `calibration_file` (camera_info YAML, absolute or relative to the profile file; written by `camera_intrinsics`). The loader checks only the path's form, so the sensors-only launch needs no camera; `physical_profile.load_camera_calibration(profile, profile_path)` reads the file and refuses a missing, malformed or mismatched one (image size, camera name), and the launch that starts the camera must call it first. |
| `perception` | `lane_perception` parameters on the car: `rear_axle_height` (0.042), `lane_min_brightness` (145, chosen), `paint_center_spacing_m` (0.37), `course_mark_paint` (`white`: the real track's paint; the lane node has no default paint, so the car states it. Passed to the lane node in `practice_parameters`; read once the car's Basic run turns `observe_course_marks` on, T12). |
| `vehicle` | Steering geometry for the physical launch (T6): `wheelbase_m` (0.232), the full-lock radii of the rear-axle middle at the commandable lock, measured under drive at the 750 us firmware span (2026-12-14) `turning_radius_left_m` (0.485) and `turning_radius_right_m` (0.470), `max_steering_rad` (0.446: atan(`wheelbase_m` / the wider radius) = 0.44635 rounded down) and `min_turn_radius_m` (0.486: `wheelbase_m` / tan(`max_steering_rad`) rounded up; the loader enforces both roundings exactly), with provenance. The limit is symmetric and set by the wider left lock (A6-phys D9). The physical launch passes `wheelbase_m` as `wheelbase` and `max_steering_rad` as `max_steering` to mission, authority, the stopping assessment and the adapter; it changes no simulator value. The A2 calibration must span the same range: see [Physical limits and the calibration caps](#physical-limits-and-the-calibration-caps). |
| `actuator` | `calibration_file` (the A2 actuator calibration YAML, relative to the profile file; written by `actuator_fit`, committed after the T10 measurement) and `max_speed_mps` (0.24, chosen: the speed cap the physical launch hands to `vehicle_link` and `motion_authority`), plus provenance. Used by the physical practice launch only. |
| `wheel` | `forward_sign` (-1), `m_per_count` (1.4551e-5) and the chosen `speed_sigma_mps`, `speed_relative_sigma` and `lateral_sigma_mps` (0.05, the `vy = 0` measurement). |
| `imu_noise` | Measured 1-sigma gyro and accel, sensor axes. |
| `imu_calibration` | `gyro_scale`: per-axis gyro scale factor in sensor axes, `[1.0, 1.0, 1.07]`, each in [0.8, 1.25], with provenance (z measured on the car 2026-12-09, x and y chosen). See [Gyro scale](#gyro-scale). |
| `imu_bias` | Standstill gyro bias learning, all chosen: `enabled`, `dwell_s` (1.0), `window_s` (2.0), `rotation_guard_rad_s` (0.02, about 1.1 °/s), `blend` (0.2), `standstill_max_delta_counts` (1), `standstill_max_net_counts` (2), `max_wheel_gap_s` (0.05). See [Gyro bias learning](#gyro-bias-learning); the provenance gives the reasoning. |
| `localization` | EKF tunables, all chosen starting values tuned on the car in A4 T4: `frequency` (50), `sensor_timeout` (0.1), `two_d_mode`, `predict_to_current_time`, `dynamic_process_noise_covariance`, `print_diagnostics`, the output `odometry_topic` (`/odometry/filtered`; the input topics are fixed in code), `wheel_queue_size`, `imu_queue_size`, and the 15-value diagonals `process_noise_covariance` and `initial_estimate_covariance` (finite, non-negative; state order x y z roll pitch yaw vx vy vz vroll vpitch vyaw ax ay az). The topic must be absolute, valid for ROS and not an input topic. See [Wheel-plus-IMU EKF](#wheel-plus-imu-ekf). |
| `footprint` | `front`, `rear`, `left`, `right`: positive distances in metres from `base_link` to each side of the car outline (0.281, 0.049, 0.1025, 0.1025; measured 2026-12-09, about 1.5 cm error), each at most 1 m. See [Local costmap](#local-costmap). |
| `local_costmap` | Costmap tunables, all chosen starting values checked on the car in A5 T5: `width_m` and `height_m` (integers, 6), `resolution_m` (0.05), `update_frequency_hz` (5), `publish_frequency_hz` (2), `transform_tolerance_s` (0.3), `footprint_padding_m` (0.02), `obstacle_max_range_m` (3.0), `raytrace_max_range_m` (3.5), `obstacle_min_range_m` and `raytrace_min_range_m` (0.15, the C1 minimum range; each below its max), `expected_update_rate_s` (0.3), `inflation_radius_m` (0.25), `cost_scaling_factor` (8). B7: the window, `obstacle_max_range_m` and `raytrace_max_range_m` were widened (3 m, 2.5, 3.0) for the route bypass; not re-checked on the car. See [Local costmap](#local-costmap). |
| `serial` | `esp32`, `lidar` as `/dev/serial/by-id/` paths and `esp32_baud`. |
| `bridge` | Chosen link settings: `stale_timeout_ms`, `max_line_bytes`, `reopen_interval_ms`, `settle_ms`. |
| `lidar` | `enabled`, `baud`, `scan_mode`, `angle_compensate`, `frame_id` (`laser_link`). |
| `scan_stale_timeout_s` | Age at which the watchdog reports ERROR. |

**Static TF.** `robot_state_publisher` (node `static_tf`) is the single owner of
`base_link` to `imu_link`, `laser_link` and `camera_link`, and of `camera_link` to the
REP 103 optical frame `camera_optical_frame` (the frame the camera image and `lane_perception`
use), from a URDF generated from the snapshot. Do not start another publisher for these
frames. This launch publishes the camera frames but does not start the camera driver; the
physical practice launch (T6) does, with the profile's `camera` and `perception` groups.

**EKF.** `robot_localization`'s `ekf_node` (node name `ekf_filter_node`) is listed after
`static_tf` (launch starts the children together; the filter waits for the transform by
itself), with or without the LiDAR. See [Wheel-plus-IMU EKF](#wheel-plus-imu-ekf).

**Local costmap.** `nav2_costmap_2d`'s standalone node (name `local_costmap`, namespace
`/local_costmap`) is started only with `lidar.enabled: true`, after `ekf_filter_node`. See
[Local costmap](#local-costmap).

**Pi driver sources.** `ros2_ws/pi-drivers.repos` pins two drivers that the Pi builds from
source into the workspace overlay; neither is part of the clean Jazzy check. `rplidar_ros` is not a
package dependency at all. `usb_cam` is pinned at upstream commit `501af3d` (PR #338) because the
Jazzy apt release 0.8.1 stamps every image early by a random 0 to 1 s (its
`get_epoch_time_shift_us()` divides microseconds by 1000; measured lag on the car 276 ms and
762 ms on two starts, against 37 ms with the fix), and mission treats a lane observation older
than `sensor_timeout_s` as stale. Once a `usb_cam` release contains the fix, drop the entry and
use the apt package again. `ros-jazzy-usb-cam` is still installed (by `rosdep`) for its
dependencies, but the overlay build is the one that runs, and `pi-setup.sh` fails its check if
`usb_cam` resolves to `/opt/ros/jazzy`. On the Pi, import and build beside the workspace:

```bash
cd ros2_ws
mkdir -p src/external                      # gitignored; vcs import fails without it
vcs import src/external < pi-drivers.repos
git -C src/external/rplidar_ros apply --unidiff-zero --ignore-space-change - < driver-patches/rplidar-c1-scan.patch
colcon build --packages-select rplidar_ros usb_cam uamc_bringup
```

The C1 patch matches compensated scan angles to the bin spacing and publishes
missing or zero-distance samples as NaN. Multiple returns in one bin keep the
nearest range. Stopping assessment checks the driver’s range limits and can
still report unobserved portions of the swept footprint.

With `lidar.enabled: true` and the driver missing, the launch fails at the start
with a message naming `rplidar_ros`. The driver node is respawned every 2 s
because it exits when the device is busy or not yet enumerated at startup. The
driver publishes `/scan` in `laser_link` with host-time stamps; its 0 rad axis
points at the device's rear, which the profile's yaw handles.

**Scan watchdog.** The driver goes silent, not dead, after an unplug. The
`scan_watchdog` node (started only when `lidar.enabled` is true) reports the
`diagnostic_updater` status `scan_watchdog: scan topic status` at 1 Hz. It merges a
`FrequencyStatus` (floor `1 / scan_stale_timeout_s` Hz) with `scan_receipt_age_s`
(steady-clock age at receipt): WARN before the first scan, OK while fresh, ERROR
when older than `scan_stale_timeout_s` or never received. On ERROR, check the USB connection and restart the sensors launch (stop it, then
launch again).

The launch's domain is set for its children only. It does not set
`ROS_AUTOMATIC_DISCOVERY_RANGE`.

### On the Pi

The ESP32 and LiDAR are on the Pi, so the sensors launch runs there, in a ROS
Jazzy container.

**Code.** The repository is public. Clone it on the Pi once
(`git clone https://github.com/jellotheman/uamc-dinoco-car.git ~/uamc-dinoco-car`, then `git checkout A3`). After that,
push from WSL and run `git pull` on the Pi; code reaches the Pi no other way.

**Container.** Created once on 2026-12-08 with the device paths from
`config/physical_vehicle.yaml`:

```bash
docker create --name uamc-jazzy --network host --ipc host \
  --user 1000:1000 --group-add 20 --restart unless-stopped \
  -e HOME=/home/dinoco123 \
  -v /home/dinoco123/uamc-container-home:/home/dinoco123 \
  -v /home/dinoco123/uamc-dinoco-car:/home/dinoco123/uamc-dinoco-car \
  -w /home/dinoco123/uamc-dinoco-car \
  --device /dev/serial/by-id/usb-1a86_USB_Single_Serial_5B15011164-if00:/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B15011164-if00 \
  --device /dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_7650a6319731f1119a5c875f30d20014-if00-port0:/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_7650a6319731f1119a5c875f30d20014-if00-port0 \
  ros:jazzy-ros-base sleep infinity
docker start uamc-jazzy
```

The container runs as the Pi user (uid 1000, group 20 `dialout` for the serial
ports) with a writable `HOME` on the Pi, so build output in the mounted
checkout is not root-owned. Devices bind when the container is created: after
replugging the ESP32 or LiDAR, run `docker restart uamc-jazzy`.

**Dependencies and build.** Install as root, build as the Pi user:

```bash
docker exec -u 0 uamc-jazzy bash -c 'apt-get update && apt-get install -y python3-vcstool python3-colcon-common-extensions python3-rosdep git'
docker exec -u 0 uamc-jazzy bash -c 'source /opt/ros/jazzy/setup.bash && rosdep init; rosdep update; cd /home/dinoco123/uamc-dinoco-car/ros2_ws && rosdep install --from-paths src --ignore-src -y'
docker exec uamc-jazzy bash -c 'source /opt/ros/jazzy/setup.bash && cd ros2_ws && mkdir -p src/external && vcs import src/external < pi-drivers.repos && colcon build --symlink-install'
```

`rosdep install` takes about 6 minutes the first time; the build about 5
minutes on the Pi. (`rosdep update` as the Pi user may also be needed for its
own cache.)

**Run.**

```bash
docker exec -it uamc-jazzy bash -c 'source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && ros2 launch uamc_bringup physical_sensors.launch.py'
```

Other shells must use the same `ROS_DOMAIN_ID` (default 78) to see the topics.

**Known behaviour.**

- Opening the port does not reset the ESP32, so no `READY` banner arrives and
  the diagnostics show firmware `unknown` until a banner is seen.
- A forward jump of the ESP32 clock larger than 1 s between accepted frames counts as a
  `resync`: the clock mapper and all baselines restart, no gap or missing frames are
  counted, and nothing publishes until the clock is learned again.
- The first line after opening may be partial; it is not counted as a CRC
  reject, and the first frame only sets the sequence baseline.
- `rplidar_node` takes more than 5 s to stop on SIGINT; the launch escalates to
  SIGTERM and exits cleanly.

## Physical practice launch

`practice.launch.py` runs the whole driving graph on the car when `environment:=physical` is given.
The default stays `environment:=simulation`, and every simulator argument and result is unchanged.

```bash
ros2 launch uamc_bringup practice.launch.py environment:=physical task:=qualification \
    [tracker:=lane_steering|rpp] [headless:=true] [physical_profile:=/path/to/profile.yaml]
```

Run it on the Pi in the ROS container (see [On the Pi](#on-the-pi)), with the drive firmware on the
ESP32. `task:=qualification` (or `obstacle_stop`) is the only task; the session's task is
`obstacle_stop` in both environments. `tracker:=rpp` runs the `rpp_car` entry of
[`trackers.yaml`](#trackers); `lane_steering` is unchanged. `physical_profile` (default
`config/physical_vehicle.yaml`) selects a whole profile file, as `profile` does for the sensors launch. The
profile is validated and snapshotted into the session first, and every child reads its settings
back from that snapshot, not from the launch arguments. ROS domain 97 stays reserved for replay.

**What starts** (no simulator node does): `vehicle_link` (the only owner of the ESP32 serial port, drive
firmware `DRIVE`), `robot_state_publisher` (static TF including the camera), the
[EKF](#wheel-plus-imu-ekf), `scan_watchdog`, `rplidar_node`, the [A5 local costmap](#local-costmap) (it
runs and is recorded; nothing steers from it), `usb_cam_node_exe` (namespace `camera`, with the camera
calibration as `camera_info_url` and frame `camera_optical_frame`), `lane_perception` (the profile's
`perception` group), the stopping assessment (the physical footprint), the mission
(`required_diagnostics` are `vehicle_link: imu topic status` and `vehicle_link: wheel topic
status`), `motion_authority` bound to `/physical/backend` and `/feedback/motion` with the car's
`max_steering` and the practice speed limits, `session_monitor`, the operator view (not with
`headless:=true`) and the recorder. Everything runs on wall time. If `vehicle_link` exits, the launch shuts down.

**Refusals.** Each one stops the launch with a message before any node starts or any session
directory is written:

| Request | Why |
| --- | --- |
| `task:=basic_heat`, or any other task | Basic Heat on the car is Increment 3 (D8). |
| `odom_error:=` anything but none, `bypass_tracker:=`, `detector:=true`, `observation:=true`, Basic options (including `marks:=`), `camera:=false` or `lidar:=false` | Simulation-only arguments; the car has the real camera and LiDAR. |
| A camera calibration that is missing, malformed, or for another image size or camera name | `load_camera_calibration`; `camera_intrinsics` writes it. |
| A missing actuator calibration, or one the C++ loader or its caps check refuses for the profile's `max_speed_mps` and the car's `max_steering` | Run through the installed `calibration_check`. If the measured steering lock is below the car's `vehicle.max_steering_rad` (0.446), the message says to lower `vehicle.max_steering_rad` and `vehicle.min_turn_radius_m` together; the check has no tolerance. The 750 us span is provisional: the stock S2090S servo's pulse rating is not published, so the span was verified on the car (no binding at either lock, wheels lifted) rather than against a datasheet. |
| A practice cruise speed below the calibration's minimum moving speed | The car would never move. |
| `rplidar_ros` or `usb_cam` not installed, or `lidar.enabled` false | Missing driver. |
| A second session in the same ROS domain, domain 97, or an invalid domain | As in the simulator. |

**What is recorded.** The session directory holds `session.json` (see below), copies of the profile's
camera and actuator calibration files (`camera_calibration.yaml`, `actuator_calibration.yaml`,
checked against their SHA-256 before the children start), `tracker_lane.yaml` for `rpp`, and the bag. The bag
has the perception, mission, authority and session topics, `/feedback/motion`, the physical
topics (`/imu/data_raw`, `/wheel/twist`, `/wheel/encoder`, `/diagnostics`, `/physical/backend`), the
camera topics, `/scan`, `/tf`, `/odometry/filtered` and `/local_costmap/costmap`; it has no `/clock`
and no `/sim/*`.

`session.json` for a physical session has `environment: "Physical"`, `profile_revision`, the whole
`profile`, `calibration` (path, SHA-256 and check result for the profile, camera file and actuator file,
the camera name and image size), `trackers`, `limits` and the node `parameters`. A simulator
session's content is unchanged. The scorers (`score_practice`, `score_basic`, `tracker_benchmark`) need `/sim/truth`, so they refuse a
physical session with the message "Physical session is not scored"; judge a car run from the recorded topics
and the tape. [Replay](#isolated-replay) still plays a physical session back, with the physical
topics added to the played list, and the operator view labels it Physical.

Passing the launch tests proves the assembly, the refusals and the recorded content, not that
the car is ready to drive: see the [A6-phys decisions](../../../docs/wiki/2026-12-10-a6-phys-decisions.md) for the on-car steps.

### Car probe

`car_probe` is a headless health probe that replaces the ad-hoc probes of A3 to A5. Run it while the
launch (or the sensors launch) is up, in the same container and ROS domain:

```bash
ros2 run uamc_bringup car_probe --seconds 20 --out probe.json [--strict] [--preflight] [--process TEXT]
./scripts/car-probe.sh [--seconds N] [--domain ID] [--out FILE] [--strict] [--dry-run]   # on the Pi host
```

For the window it reports, as JSON (schema `uamc-car-probe/1`), per stream (`/imu/data_raw`,
`/wheel/twist`, `/scan`, `/camera/image_raw`, `/camera/camera_info`, `/feedback/motion`,
`/diagnostics`, `/perception/lane`, `/mission/status`, `/physical/backend`, `/odometry/filtered`,
`/authority/status`, `/session/recorder`, `/session/setup`, `/perception/stopping`,
`/authority/register_run/_service_event`) the message count and rate,
the lag from header stamp to receipt (min, p50, p95, max in ms), stamp and receipt gaps, stamp regressions
and time since the last message; the `/feedback/motion` valid and invalid counts with reasons;
every `vehicle_link` diagnostic's levels seen and last values; the lane observation's validity and
reasons; the mission's last phase and reason; and the CPU (percent of one core) and memory of the
graph's processes from `/proc`, system load, free memory and SoC temperature. It subscribes best
effort, so it never disturbs a publisher. Lags use the Pi's clock for receipt, so they include any
offset of the stamp source. `--strict` exits 3 if a required stream (IMU, wheel, scan, camera, motion
feedback) was silent or a diagnostic was ERROR or STALE. `test_car_probe.py` checks it against
synthetic publishers in ROS domain 91.

**Peak source age.** Each stream also reports `peak_source_age_ms`: how old the stream's previous
header stamp was just before the probe received a later message, and how old the last stamp was
at the final window boundary. It is the exact maximum of those receipt-minus-previous-stamp
differences, not the sum of the lag and gap maxima (those peaks need not coincide), so a stream
that stalls mid-window shows the true age a consumer faced at its staled instant. It is
probe-side: the probe's own receipt times on the Pi's clock stand in for every consumer's, so it
is what a consumer drawing from the stream could have seen, not what any one consumer saw.

**Full-graph context.** The probe also listens passively to `/authority/status`,
`/session/recorder`, `/session/setup` and `/perception/stopping`, and reports the last of each:
the authority's ready/armed/permission/fault flags with its revision, identity (session, arm and
run ids) and revocation record (`revoked_run_id`, `revoked_outcome`, `revoked_reason`, enough to
correlate manual Arm/Start/Stop attempts); the recorder's readiness and reason; the stopping
assessment's coverage (reported exactly as UNKNOWN, CLEAR or OCCUPIED; UNKNOWN stays UNKNOWN and
is never relaxed); and the session's environment, task, profile and revision -- as the session
monitor advertises them, not a verification of the installed SHA. `session` is `null` when no
setup was seen. A bounded `timeline` (at most 200 entries, oldest dropped) records each state
transition with the probe's receipt time: authority changes (identity, reason, revocations),
mission phase and outcome, recorder readiness, backend readiness, stopping coverage, the first
session setup and every register reply. Register events come from
`/authority/register_run/_service_event` (the service introspection the launch also records), so
the report shows the authority's exact reply to each registration the probe saw, including its
rejection reason. A rejection that happens *before* registration -- a `run_control` CLI-local
refusal, or the mission refusing to submit the task -- never reaches the service, so the probe
cannot see it; read the tool's own output, the bag's other service events (`/authority/arm`,
`/mission/drive_practice/_action/...`) and the logs for those.

**`--preflight` (opt-in).** For the supervised pre-arm check of T11, `--preflight` exits 3 for
everything `--strict` checks *plus*: one of the full graph's status topics not publishing (the
authority, recorder, session setup and stopping assessment exist only in the full physical
practice graph, so against `physical_sensors.launch.py` -- which runs none of them -- it stays a
sensors check: use `--strict` there), any sampled authority status not Ready, faulted, or armed,
or any sampled recorder status not ready. Start the probe once the launch has settled; a good
last sample does not erase a readiness drop. `CLEAR` stopping distances of positive infinity
are recorded as JSON `null`. All
observations are passive: the probe never publishes, calls a service, arms or clears anything,
and it adds no clearance overrides. Run it in a second Pi shell while the launch is up and the
car is disarmed, with drive power isolated or the cutoff pressed; see the
[commissioning runbook](../../../docs/guides/car-commissioning.md#t11--qualification-on-the-track)
for the supervised procedure. `scripts/car-probe.sh` has not gained a `--preflight` flag yet, so
on the Pi host run the probe through `docker exec` (or add the flag when convenient); the
command is the `ros2 run uamc_bringup car_probe --preflight` line above, in the container shell.

### Pi scripts

`scripts/pi-setup.sh` (on the Pi host; `--dry-run` prints every command) installs the workspace
dependencies in the container with `rosdep` (which pulls `ros-jazzy-nav2-controller`,
`ros-jazzy-nav2-regulated-pure-pursuit-controller` and `ros-jazzy-usb-cam`, all declared in `package.xml`),
imports `ros2_ws/pi-drivers.repos` on every run (`rplidar_ros`, and `usb_cam` at the pinned fix commit; an
existing clone is moved to the pinned commit), builds with `MAKEFLAGS=-j2` and `--executor sequential` (a Pi 5 neither runs out of memory nor
throttles), compiles through `ccache` (installed in step 1; the cache is `/home/dinoco123/.cache/ccache`, capped at 5 GB, in the
container home that is a host directory, so it survives a recreated container; `--no-ccache` builds without it, and a build with
ccache stops with a clear message if ccache is missing from the container), and prints a check list: the `apt-cache policy` of those three packages (the apt `ros-jazzy-usb-cam` only supplies dependencies), that the ROS packages resolve
(`usb_cam` must resolve to `ros2_ws/install`; `/opt/ros/jazzy` is the apt build with the timestamp bug and fails),
`ccache -s` (hit and miss counts), `ls -l /dev/serial/by-id /dev/v4l/by-id` on the host and in the container, whether `/dev/video0` in the
container is the webcam's by-id node, and whether the two calibration files exist. `--check-only` prints
only the list. `test_pi_scripts.py` checks both scripts with a fake `docker`.

**The webcam in the container.** `usb_cam` cannot open a `/dev/v4l/by-id` link, so the profile names
`/dev/video0` and the container maps the webcam's stable node to that name. Add to `docker create` (or `docker run`):

```bash
--device /dev/v4l/by-id/usb-<camera id>-video-index0:/dev/video0 --group-add video
```

(`ls -l /dev/v4l/by-id` on the Pi shows the id; the `index0` node is the video capture node.)
A container's devices bind when it is created, so an existing `uamc-jazzy` must be recreated. That
destroys no data: the home (`~/uamc-container-home`, mounted as `/home/dinoco123`) and the checkout are host
directories. Only the packages `rosdep` installed live in the container's own layer, and they are kept by committing
the container first:

```bash
docker stop uamc-jazzy
docker commit uamc-jazzy uamc-jazzy:configured     # keeps the apt packages (about 380; 6 minutes to reinstall)
docker rm uamc-jazzy
# then the docker create command of "On the Pi", with --device ...:/dev/video0 --group-add video
# added and `uamc-jazzy:configured` in place of `ros:jazzy-ros-base`
docker start uamc-jazzy
./scripts/pi-setup.sh --check-only
```

Skipping the commit is also safe: `./scripts/pi-setup.sh` reinstalls everything.

## Camera calibration tools

Three Python scripts calibrate the car's camera offline. They need only `python3`, OpenCV
(`cv2`), numpy and PyYAML (the package declares them as `exec_depend`s, so
`rosdep install` provides them); only `camera_capture` also needs a sourced ROS 2 environment. They live
in `scripts/`, are installed with the package, and run either way:

```bash
ros2 run uamc_bringup camera_capture --output DIR        # in the ROS environment
python3 ros2_ws/src/uamc_bringup/scripts/camera_intrinsics IMAGE_DIR   # from a checkout, no ROS
```

The target is the TechFest start board: 7 x 6 squares of 5 cm, so 6 x 5 inner corners
(35 x 30 cm), printed flat on white paper with a margin. The step-by-step procedure at the car
is a separate runbook; this is the command reference. The camera must be running at the
profile's 640 x 480 mode: a calibration is valid only for the mode it was taken in.

**`camera_capture`** subscribes to `/camera/image_raw` and `/camera/camera_info` (override with
`--image-topic`, `--info-topic`) and saves each frame as `frame-NNNN.png` in `--output`, with no
window. Press Enter to save the latest frame (`q` then Enter, or Ctrl-C, finishes), or give
`--every SECONDS` to save automatically; `--count N` stops after N frames. It refuses a frame older
than `--max-frame-age` (1 s). Each saved frame is checked for the board and the line says
`board found` or `board NOT found, retake` (`--no-board-check` turns that off). `capture.json`
beside the frames keeps the image size, the last `camera_info` and each frame's stamp and result;
rerunning into the same directory continues the numbering.

**`camera_intrinsics IMAGE_DIR`** finds the 6 x 5 corners in every `png`, `jpg` or `bmp` in the
directory (sector-based detector, classic detector as fallback, sub-pixel refinement) and fits a
plumb-bob model with `cv2.calibrateCamera` (k3 fixed at 0 unless `--free-k3`). It writes
`IMAGE_DIR/camera_calibration.yaml`, the camera_info file `usb_cam` reads and `lane_perception`
projects through (`--output` to place it, `--camera-name`, default `uamc_camera`, must match the
profile's `camera.camera_name`), and `camera_calibration.json` (images used, per-view RMS, `fx fy
cx cy`, `D`, coverage, board tilt, warnings; `--report`). `--debug-dir DIR` saves the photos with
the corners drawn. It **rejects** the run, writes no YAML and exits 1 if fewer than `--min-views`
(10) photos have the board, the images differ in size, the overall RMS reprojection error is
above `--max-rms` (1.0 px; a good 640 x 480 calibration fits its corners to a few tenths of a
pixel, and 1 px of intrinsics error is already centimetres on the ground at 1 m), `fx` and `fy`
differ by more than 10%, `fx` is implausible for the image width or the principal point is more
than 20% from the centre. The report names the three worst photos so they can be retaken.
Warnings (not rejections) say the corners cover less than 70% of the frame or fewer than three
views have the board tilted more than 15 degrees. The YAML's projection matrix is `K` padded with
a zero column: `lane_perception` uses `P` when `D` is zero and `K` otherwise, so the two agree.

**`camera_mount IMAGE --intrinsics YAML --near-edge-x M [--center-y M] [--six-square-side
across|along]`** takes one photo of the board lying flat on the floor and the intrinsics file
and solves the camera pose in `base_link` with `solvePnP`, the 30 corners placed on the floor
plane `z = -rear_axle_height` (`--rear-axle-height`, default 0.042). Measure to the **edge of the
printed squares**, not the paper: `--near-edge-x` is the distance forward from the rear-axle
centre to the board's near edge, `--center-y` the board centre's offset to the left of the car
(negative right), and the board's sides must be parallel to the car's axes. `across` (the
default) means the 6-square (30 cm) side lies across the car and the 7-square (35 cm) side runs
away from it; `along` is the other way round. The detector's start corner and direction are not
trusted: all four layouts are solved and only the one that puts the camera above the floor
looking within 45 degrees of forward is kept. It prints the pose, the values for
`mounts.camera_link` in the profile (`xyz` with `z` relative to `base_link`, and `rpy` of the
body-aligned frame; paste them and rewrite the provenance), the equivalent
`base_link` to `camera_optical_frame` transform, and a comparison with the hand estimates (235 mm
ahead, centred, 205 mm above the floor, pitched 15 to 30 degrees down; differences beyond 4 cm
forward, 3 cm sideways or in height, or a pitch outside 10 to 35 degrees are flagged, not rejected). It exits 1, with a reason, when the board is
not found, the image size differs from the intrinsics, no physical pose fits, two do, or the
reprojection RMS is above `--max-rms` (1.5 px). `--report FILE` writes JSON; `--debug-image FILE`
draws detected (green) and fitted (red) corners. The floor plane alone fixes height, pitch and
roll; forward offset, lateral offset and yaw are only as good as the tape measurements (5 mm of
board placement is 5 mm of `x`), so take a second photo with the board somewhere else and
compare the two reports.

The tests (`camera_tools_test`, `camera_scripts_test`, `camera_calibration_test`) render the board
through a known distorted camera and check that intrinsics and mount are recovered, that corrupt
inputs are rejected, and run the three scripts end to end (`camera_scripts_test` runs on an isolated ROS domain).

## Launch checks and simulation smoke tests

The registered Ament checks require no archived recordings. In `uamc_bringup`,
`test_physical_adapter` (GoogleTest) covers strict v1 calibration loading and
mapping, ESP32 framing and Round 5 CRC-16/CCITT-FALSE line classification,
adapter state-machine and watchdog checks, and real Linux PTY serial transport
behavior with scripted backpressure, a short write, and controller reset.
`effective_session_test` checks configuration rejection, agreement between
saved settings and simulator artifacts for conflicting include inputs, and read-only
replay action assembly and rejection paths using synthetic metadata.
`course_task_setup_test` pins, for every task and scenario case of a `course:=intermediate` session, the spawn and start, the route, the mission's parking bay, the matcher's dead-reckoning gap and the truth observer's case parameters against `test/data/course_task_setup.json` (written from the launch before its per-task setup moved into tables: the registry's `route` flag and `start_id`, the manifest's per-task block, and `CASE_SETUP` in `practice.launch.py`). `effective_session_test` also checks the sim-only `course:=intermediate` launch: the generated world holds the course models, the `sim_light_scheduler` and `truth_observer` nodes get their snapshot, manifest, world index and session files, the spawn pose is the manifest's start, the default scene starts neither, and the combined course session records the truth observer block, the declared start and the observation topics (and the physical launch refuses a course). `basic_effective_session_test` checks Basic variant rendering and validation;
`physical_profile_test` and `physical_sensors_launch_test` check strict profile loading (including the `camera`, `perception`, `localization`, `footprint` and `local_costmap` groups) and launch assembly (snapshot first, TF, EKF parameters and remap, costmap parameters, domain, missing driver); `ekf_synthetic_test` runs the installed `robot_localization` `ekf_node` with the parameters and remapping the launch's `plan()` hands to it and the static TF from the URDF `plan()` hands to `static_tf` (both through the snapshot path), feeds it best-effort synthetic `/imu/data_raw` (sensor axes through the yaw -pi/2 mount) and `/wheel/twist` (forward speed plus `vy = 0`), and checks standstill, a 20 s standstill whose pose and twist covariances must stay bounded, a 1 m/s straight line and left and right circles against the analytic path at the odometry stamp, plus frames, the `odom` to `base_link` `/tf` edge, covariances, no `map` frame and best-effort delivery (about 40 s). It forces the ROS domain the isolated test runner picked for the run (86 when run by hand) and localhost discovery for itself and its children, whatever the environment says, and it fails (it does not skip) if `robot_localization` is not installed; `costmap_synthetic_test` (about 12 s) runs the installed `nav2_costmap_2d` node with the launch's parameter dict against a synthetic `/scan` and `odom` to `base_link`, and fails (it does not skip) if nav2 is not installed; `test_odom_rebaser` (ROS-free) and `test_sim_odom_relay` check the simulation odometry relay, including dropping non-finite samples and the off-by-default error injection (speed scale, curvature shortfall, yaw-rate scale and bias, each by its integrated pose); `test_scan_watchdog` checks stale-scan diagnostics; `test_sensor_bridge_node` runs the bridge against a PTY (shared `test/pty_pair.hpp`), including the corrected gyro output and bias diagnostics; `test_sensor_bridge_core` covers the bias learner and the gyro scale; `archive_test` checks type/hash validation and in-memory CDR decoding.
`basic_score_test` exercises offline scorer checks (including the Basic events), `scorer_core_test`
checks the scorer core (event keying, the result format, reading a synthetic course-session bag,
`score_course`, no task name in the scorers), and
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
(`./scripts/test-scorer-compat.sh --archive-root DIR --baseline FILE`; the script refuses without both, or
`UAMC_ARCHIVE_ROOT` and `UAMC_SCORER_BASELINE`) only when changing offline scorers or
archived `.msg` schemas. The baseline was recaptured at `67fca6c` because `1a8d2c1` added the
`resumed_backlog_late_s` limit to the reports; 13 of 13 archived cases match under the current scorers. The simulator launch assembly checks run through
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

Add `--require-decision-records` for a recording made by the current launch (what
`scripts/test-replay.sh` does for the recording it generates): the check then fails if the
bag lacks `/mission/decision_record`. Older archives predate the topic, so the default
accepts their absence.

Run the two commands sequentially, only when domain 97 is unused. For
`--live`, set `ROS_DOMAIN_ID` to an unused live domain (default 78). The
destination must not exist. The probe writes `replay.log` and, on success,
`check.json` with the replay clock publisher and sample counts, historical
command and valid recomputation counts, recorded service-event and publisher
counts, observed mission history, and (for a recording that carries
`/mission/decision_record`, from T4) `recorded_decision_records` and
`replayed_decision_records`; the probe asserts the replayed records carry the
recording's session and name a handler and a path owner. `--live` adds `live.log`, a live recording and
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

### Shell run control

With the practice launch running and the same ROS domain and workspace sourced,
`ros2 run uamc_bringup run_control arm`, `start`, `stop`, or `reset` sends one
request. Start submits the `obstacle_stop` task using the current arm ID. The
command exits nonzero on refusal or timeout. See the [car commissioning runbook](../../../docs/guides/car-commissioning.md#t11--qualification-on-the-track) for the physical procedure.

## Route readiness and run limits (B10, simulation only)

Route `session.json` records `capability_providers`, selected from the graph,
and `run_limits` with seconds and clock bases. Truth is a simulation rehearsal
provider, not perception evidence. The camera adapter's signal envelope must be
current; zones and bays still come from truth. Authority checks raw image
freshness independently from B8 lane fallback. It does not require a visible
landmark, green signal, clear zone or free bay to arm. No new physical task is
admitted. Old sessions without `run_limits` merely have no recorded setting.

Example simulation route with an optional steady deadline and ROS-time wait cap:

```bash
ros2 launch uamc_bringup practice.launch.py task:=parking course:=intermediate obstacle:=absent run_deadline_s:=120 route_hold_give_up_s:=75
```

`run_deadline_s` defaults to 0 (off), `route_hold_give_up_s` to 75; either may
be zero to disable and must be finite 0–3600. Overrides are refused for Basic,
Qualification and physical launch. Expiry is FAULTED, not completion or Stop;
a neutral authorization must be followed by measured standstill. Actual event
timing and camera latency on the car remain unconfirmed.
