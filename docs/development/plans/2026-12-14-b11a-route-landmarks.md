# B11a route landmarks and observation ownership plan

2026-12-14. Step **B11 (GP), part a**, of the [post-T12
plan](2026-12-13-post-t12-task-architecture.md). Sources: [scenario
trace](../reviews/2026-12-13-scenario-trace.md) S-3/S-9,
[IF-STATE/IF-OBSERVATIONS](../../design/interface-control.md), REQ-RUN-02/03 and
REQ-ROUTE-01 in the [requirements](../../design/system-requirements.md), and
[B10](2026-12-14-b10-run-limits-and-readiness.md). Inspected at `a664bff` plus B10
commits through `0e5ac49`.

**Sequencing.** Branch `b11a-route-landmarks` from `increment-3` **after B10 merges**,
then [B11b](2026-12-14-b11b-route-occupancy.md) from `increment-3` **after B11a
merges**. A implements/test-proves the landmark adapter and ownership seam without
changing practice assembly; B switches on the complete graph, implements occupancy and
qualifies B10 providers. This keeps launch, recorder, authority and sim churn in B
alone. B can be reverted as a series leaving the inert A module; revert B before A,
not through it. A1–A3 were approved for B11a before implementation. B11b owns activation.

**Simulation only.** The implementations are reusable; the worker runs no Gazebo or
physical launch. C3/C5 (real props, intrinsics/mount and detector latency/CPU) feed
B12 calibration/validation, not this step's physical readiness. Keep B8 lane/stop-bar
policies, B9 finish, B10 raw camera and all non-route behavior unchanged.

## What already exists (do not rebuild)

- `observation_node` consumes reliable `/perception/detections`
  (`vision_msgs/msg/Detection2DArray`), exact-stamp buffered `/camera/image_raw`,
  `/camera/camera_info`, and nearby `/scan`. The detector is `object_detector`;
  `detector_params` selects its NCNN artifacts (`model_param`, `model_bin`,
  `class_names_file`; 416×320, 7 Hz, 2 threads in the checked-in YAML). A silent/idle
  detector is not an empty processed frame. `ObservationPipeline` votes on 3/5
  sign/light and 2/3 object frames and uses `place_by_known_size` for the 0.06 m sign
  face; `CameraGeometry`, `project_to_pixel` and `pixel_ray` already share the
  calibrated optical model for P (pinhole) or K+D (distorted).
- `ObservationNode` publishes `/perception/signs`, `/perception/signals`,
  `/perception/objects` (`SignObservation`, `SignalObservation`, `ObjectObservation`)
  with detection image acquisition stamp, `base_link`, `SOURCE_CAMERA`,
  `source_id=observation_node`. `RouteBinding::route_s` deliberately only accepts
  LOCALISED or DEAD_RECKONING; `LandmarkBinder::bind_next_sign` is a *display*
  association, not an independent ranged landmark. `bind_next_signal` fills the
  existing movement IDs. Do not relax those consumers for bootstrap.
- `CourseMatcher` listens to `/perception/landmarks` (`LandmarkEvent`), starts on new
  `/authority/status` Arm, then predicts from `/odometry/filtered` and publishes
  `/localization/route_progress` (`RouteProgress`) and `map → odom`.
  `RouteLocalizer::snap` uses ID, acquisition-time history and measured `ahead_m`, not
  `along_route_valid`; sign/bay snaps correct longitudinal position only. A rejected
  first snap can mark LOST. B10 allows Ready before localisation, not Start. Lane
  `landmark_events()` is the separate Basic-white writer via `publish_landmarks`; the
  course truth writer already redirects when that lane writer is enabled.
- The nine sign classes include `parking` (sign, **not** a bay). `CourseSnapshot`
  already holds sign anchor positions, parking bay poses/dimensions and landmark IDs;
  `ArcLengthPath::s_of_edge_offset` carries passes. The sim meshes put signs beside
  the anchor (`course_world.py::_sign`, `SIDE_OFFSET_M`); do not derive a range from
  the anchor or read the sim world index from perception.

## Problem and decision

There is no ranged landmark writer on the car graph; simply using the next sign's
overlay position to generate an event makes the estimator prove itself. Simply using
today's cursor stalls at ACQUIRING. The same bug appears in occupancy/signals if a new
independent publisher replaces a latest-message snapshot (S-9).

**One owner, not one writer per sensor.** The route observation adapter is an opt-in
implementation inside the existing `observation_node` (`route_observations`, default
false). The owner receives stamped camera/scan observations and produces one coherent
typed snapshot per periodic topic or discrete landmark events, never relaying
independently published partial public snapshots. New producers later (Wi-Fi lights,
LiDAR occupancy, another landmark detector) supply private inputs to this owner or
replace it as a whole behind the same interface. No speculative fuser node, generic
bus or second observations package. B11b owns the launch exclusivity and B10 endpoint
checks; the only new publisher in A is the opt-in landmark publisher. For future
fusion, key by zone/bay/landmark ID or `(signal_id,movement_id)`, enforce individual
source age and coverage before combining; conflicts cannot turn into Clear/Free/Green;
no last-arrival replacement. The current light adapter is reused, not licensed to
associate several visible heads on an unproven layout.

| Mode | `/perception/zones` | `/perception/bays` | `/perception/signals` | `/perception/landmarks` |
| --- | --- | --- | --- | --- |
| Ordinary Qualification or Basic | Basic: `stopping_assessment`; Qualification: none | none | none (optional observation mode: `observation_node`) | Basic-white: `lane_perception`; otherwise none |
| Intermediate route with standard truth | `truth_observer` | `truth_observer` | `truth_observer` | `truth_observer` |
| Intermediate hybrid diagnostic (`observation:=true`, truth on) | `truth_observer` | `truth_observer` | `observation_node` | `truth_observer` |
| B11b Intermediate real detector, truth off | `observation_node` | `observation_node` | `observation_node` | `observation_node` |

A separately configured Basic camera-landmark writer still follows the existing
Basic/course selection guard; none of B11's route observation endpoints are added
there. No remapped truth observation may be subscribed to by a driving node in the
truth-off graph.

**Measured landmark interface.** Use route progress as a search prior, not a
measurement. Use fresh matching-revision ACQUIRING progress **only** for landmark
candidates after Arm, separately from normal `route_s`; use the image-stamped
`base_link ← map` transform, not latest TF or simulator pose. First event must be a
confirmed ranged detection (e.g. the `crosswalk` sign `sign_crosswalk_junction_south`,
verify visibility from `start_route` in T0), never a timer or start declaration alone.
During travel allow valid LOCALISED/DEAD_RECKONING candidates but not LOST, and refuse
stale stamps, pre-arm frames, mismatched route/revision or transforms, no history,
non-finite data, and ambiguous identities. Use the same route files as the matcher.
Existing snap gates, direction, authority and `route_camera_stop_lines=false` stay
intact.

## Decisions needed

| Item | Proposed default to confirm before any B11 implementation |
| --- | --- |
| A1 ownership | One opt-in `observation_node` for route landmarks/signals/zones/bays, no public per-sensor writers, no generic fuser; keep Basic-white and sim truth graphs as alternatives. Two serial branches with activation in B only. |
| A2 bootstrap and association | ACQUIRING only as a post-Arm search prior; sign class plus a unique geometric association, keep existing 3/5 voting, use a conservative 0.25 m longitudinal residual and 0.45 m lateral bound with one unambiguous pass, existing 3.0/0.5 m search window; reject other candidates, not a wider snap gate; retain `route_progress_max_age_s=1.0` for the prior and require acquisition no more than 0.50 s old and after Arm. Validate actual start and inter-sighting gaps, no synthetic Start. |
| A3 bay landmarks | Measure painted bay geometry with the calibrated camera (not `parking` sign relabeling); fit at least both side lines and one end, reject ambiguous adjacent bays; provisional 0.10 m dimensional fit and 0.20 m centre association, at least two consecutive same-ID fits, no substitution of overlay pose for measurement. Keep bay-finish policy unchanged. |

## Rules

| Ticket | Kind | Check |
| --- | --- | --- |
| T0 | Evidence | Green base, inspect files, camera/model and bootstrap sightline; no commit. |
| T1 | Opt-in behavior | Measured sign landmark, arm/age/association tests first. |
| T2 | Opt-in behavior | Painted-bay adapter, matcher contract and the branch's one gate. |
| T3 | Docs | Diff check only. |

- Red-first targeted CTest/gtest (a missing new declaration may fail to compile); one
  commit per ticket after green, explicit paths, no push. No scorer/session/launch
  schema change here: no ~22 s B1 rescore. One incremental `--packages-above` gate at
  T2; full clean gate stays B14. `UAMC_BUILD_JOBS=2`, `--ctest-jobs 2`, one shared
  machine build slot. Every build/test via `run-logged.sh`; no watchers. Rerun a
  failing shard alone once; record only identical base failures or reproduced known
  flakes (see post-T12/B10 records). Never rerun the whole gate for one shard.
- **Stop and report** unexpected base reds, no usable bootstrap candidate or landmark
  gap exceeding the current limit, need for a new model class/overlay geometry or
  changed snap/authority/speed/Basic/physical behavior, unsafe misplaced/duplicate
  landmarks, unclear Bay registration semantics, or file-list growth. Do not fiddle
  with tolerances to save a run. User-approved policy goes in the decisions log, not
  an implementer guess.
- **Relaxation.** Use deliberately separated synthetic good/bad poses and injected
  stamps; in sim record small geometry/timing margins rather than treating a near-edge
  measurement as a new bug. Wrong feature, pre-arm snap, unproven Start or a lost
  landmark stream is not a margin.
- Fallback per ticket below. Each commit uses `Co-Authored-By: GPT 6.1 Terra
  <noreply@openai.com>`. Use `codebase-design` (deep module behind the typed
  observations), `tdd`, `diagnosing-bugs` as needed and `writing-for-agents`; verify
  Jazzy TF availability/stamp semantics before coding.

## T0. Pin base and commands (no commit)

Status: [x] — checkpoint `d212546`, branch `b11a-route-landmarks`, no T0 commit.
Evidence: `~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B11a/T0-notes.txt`.
Logs under `~/.local/state/uamc/runs/`: `1208-B11a-T0-build.log`,
`1223-B11a-T0-perception.log`, `1223-B11a-T0-matcher.log`, `1223-B11a-T0-base.log`
(all passed). Static projection only: `sign_crosswalk_junction_south` about 30 × 28 px,
fully in frame from `start_route`. Projected sign visibility (route metres): crosswalk
south 0.00–0.40, roundabout 318 4.65–7.20, crosswalk east 16.40–19.90, parking bays
22.05–25.05. The roundabout-to-crosswalk-east anchor gap is 12.65 m; projected
latest-to-latest is 12.70 m against the 13 m limit (0.30 m margin). No bay counted.
Occlusion, timing, confirmation and association can reduce the margin; B11b still
needs a detector-in-loop check. T0 identified the verified local model but did not
build the NCNN backend; its lack of pedestrian/car examples is not a B11a blocker.

Record root, branch/status, B10 merge checkpoint and the exact versions
of both plans. Check `git diff a664bff..0e5ac49 -- ros2_ws/src/uamc_task
ros2_ws/src/uamc_authority ros2_ws/src/uamc_bringup/launch/practice.launch.py` against
merged code. Identify the verified
[model](../../wiki/2026-12-13-verified-detector-training.md), NCNN install prefix and
detector YAML (model is local, no commit); use an existing B1/T8 frame or static
projection of the course snapshot, start pose, camera intrinsics/extrinsics and sign
mesh dimensions to verify whether first sign is in frame, facing and size-eligible.
Estimate route gaps using only landmarks B11 will actually produce, not all overlay
entries. Record the candidate and failure if absent. The historic verified model has
no pedestrian/car training examples; see B11b T0. No build or run on someone else's
worktree.

```bash
export UAMC_BUILD_JOBS=2
RUNS="$HOME/.local/state/uamc/runs"
EVID="$HOME/.local/state/uamc/rewrite-delivery/increment-03-evidence/B11a"
mkdir -p "$RUNS" "$EVID"
STEP=B11a
log() { local tag=$1; shift; ./scripts/run-logged.sh "$RUNS/$(date +%H%M)-$STEP-$tag.log" "$@"; }
log T0-build ./scripts/test-ros.sh --incremental --build-only --ctest-jobs 2
# Set WS from the "Incremental output:" line; retain this install all branch.
INSTALL="$WS/install"
# test-ros.sh package filters select tests, not builds. Use focused colcon after T0.
build() { local tag=$1; shift; log "$tag-build" bash -ec '
  source /opt/ros/jazzy/setup.bash; source "$1/install/local_setup.bash";
  W=$1; shift; export MAKEFLAGS=-j2;
  if [[ -n ${UAMC_NCNN_PREFIX:-} ]]; then export CMAKE_PREFIX_PATH="$UAMC_NCNN_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"; fi;
  colcon --log-base "$W/log" build --base-paths ros2_ws/src --build-base "$W/build" \
    --install-base "$W/install" --executor sequential --packages-select "$@" --cmake-args -DBUILD_TESTING=ON' \
    _ "$WS" "$@"; }
check() { log "$1" bash -ec 'source /opt/ros/jazzy/setup.bash; source "$1/local_setup.bash";
  ctest --test-dir "$2/build/$3" -R "$4" -LE car --no-tests=error --output-on-failure -j2' _ "$INSTALL" "$WS" "$2" "$3"; }
check T0-perception uamc_perception '^(landmark_events_test|observation_node_test)$'
check T0-matcher uamc_localization '^course_matcher_node_test$'
check T0-base uamc_bringup '^(route_reference_config_test|physical_practice_launch_test)$'
```

Fallback: do not start off a new red or unusable bootstrap; send base log and
image/projection evidence. Keep original truth rehearsal.

## T1. Measured sign landmark events after Arm (S-3, S-9)

Status: [x] — `05046d7`. Red: `1232-B11a-T1-red-build.log` (new measured sign query
not declared yet), `1233-B11a-T1-red-matcher.log` (camera cutoff/replay assertions).
The perception build red prevented a standalone red run of its new binder test.
Green: `1248-B11a-T1-green-build.log`, `1248-B11a-T1-green-matcher.log`,
`1248-B11a-T1-green-perception-final.log`. `1234-B11a-T1-green-build.log` was
interrupted. `1248-B11a-T1-green-perception.log` caught a boundary-valued ambiguity
fixture and a truncated executable; `1248-B11a-T1-green-perception-retest.log` caught
an incomplete install copy. The fixture was moved away from the tolerance boundary
and interrupted build artifacts recovered in `1248-B11a-T1-green-relink.log` and
`1248-B11a-T1-green-reinstall.log`. Diff check passed. Simulation-only evidence.

Files under `ros2_ws/src/`:
`uamc_perception/src/{landmark_events,observation_node,route_binding}.{hpp,cpp}`,
`uamc_perception/test/test_{landmark_events,observation_node}.cpp`,
`uamc_localization/src/course_matcher_node.{hpp,cpp}`,
`uamc_localization/test/test_course_matcher_node.cpp`.

**Tests first.** `landmark_events_test`: exact ID, body relative geometry and variance
from a placed sign when the map prior is perturbed; two plausible same-class passes,
wrong class/side, missed confirmation, out-of-window pass, wrong frame, future/old
sample refuse. `observation_node_test`: no public landmark endpoint when off; when on,
a matching image/TF and post-Arm ACQUIRING candidate produces `KIND_SIGN`; missing
geometry/duplicate or old stamp/no Arm does not; other sign/signal/object layouts are
unchanged. `course_matcher_node_test`: camera event before Arm/new-arm acquisition
cutoff cannot snap; measured after-Arm `KIND_SIGN` moves ACQUIRING → LOCALISED; no
correction after replay of the same camera event; truth fixture remains unchanged.

**Edit.** Extend `RouteBinding` with a landmark-only acquisition query (fresh, finite
progress, revision and route matched, with the declared route ID default `route`
shared with matcher). Use post-Arm image plus exact TF, independent of uninitialised
latest frames. Extend existing `LandmarkBinder` with a measured query: filter on
kind/type, visits in the search window and residuals in route-forward/lateral
coordinates, require unique plausible pass. Use
`SignSeen.placement.ahead_m/left_m/variance_m2`, not polar range as `ahead_m`, add
model uncertainty through current beside-lane handling, keep display association
separate. Publish `LandmarkEvent` with ID, OBSERVED, `base_link`, image stamp, camera
provenance and input stamp, finite forward/lateral/positive variance,
`ahead_valid=true`, `along_route_valid=false`; do not fabricate crossing/line yaw or
refresh one stamp. Allow fresh repeat sightings for Arm and correction, at most one
event per ID/image. Refuse a detected candidate if geometry is out of the agreed gate
rather than forwarding it as a first snap. In matcher, protect the camera path with an
arm cutoff from status acquisition time (validate nonzero timestamp;
`start_on_arm=false` preserves its explicit standalone start), frame/finite/range
checks, acquisition age ≤0.50 s and advancing stamp per camera landmark ID; clear that
state at Arm. Give transform buffering time to catch up on later frames rather than
falling back to latest. No wire changes.

```bash
build T1-red uamc_perception uamc_localization
check T1-red-perception uamc_perception '^(landmark_events_test|observation_node_test)$'
check T1-red-matcher uamc_localization '^course_matcher_node_test$'
build T1-green uamc_perception uamc_localization && check T1-green-perception uamc_perception '^(landmark_events_test|observation_node_test)$'
check T1-green-matcher uamc_localization '^(course_matcher_node_test|route_localizer_test)$'
git diff --check
```

Fallback: leave `route_observations=false` or revert T1 (with T2 if dependent); never
publish synthetic landmarks. Commit `perception: produce measured route sign landmarks
after Arm (B11a T1)`.

## T2. Measured bay landmarks (S-3)

Status: [x] — `67db577`. Red: `1250-B11a-T2-red-build.log` (new fitter header absent),
`1251-B11a-T2-red-perception.log` (no bay event; fitter test not yet compiled).
Green: `1253-B11a-T2-green-build.log`, `1254-B11a-T2-green-matcher.log`,
`1254-B11a-T2-green-rebuild.log`, `1254-B11a-T2-green-perception-final.log`.
`1254-B11a-T2-green-perception.log` caught the crop fixture painting over pixels
rather than reducing the calibrated field of view; the rerun used an actual crop.
Gate: `1255-B11a-T2-gate.log`, 2444 tests, 0 failures/errors, 5 skipped; no shard retry.
Diff check passed. Simulation-only evidence; no Gazebo session was run for B11a.

Files under `ros2_ws/src/`:
`uamc_perception/src/bay_landmarks.{hpp,cpp}` (new),
`uamc_perception/src/{landmark_events,observation_node}.{hpp,cpp}`,
`uamc_perception/test/test_bay_landmarks.cpp` (new),
`uamc_perception/test/test_observation_node.cpp`, `uamc_perception/CMakeLists.txt`,
`uamc_localization/test/test_course_matcher_node.cpp`.

**Tests first.** New `bay_landmarks_test`: rendered calibrated line fixture at two
poses; measured centre moves with paint rather than overlay prior; missing end,
adjacent fit ambiguity, cropped/occluded lines, stale/missing geometry, parked
object's box and parking sign alone cannot produce a bay. Node test: post-Arm matching
confirmed bay yields `KIND_BAY` on the *same* endpoint, not a `BayObservation` or
second writer. Matcher test: sign then bay both accepted on their correct visits; no
fabricated lateral correction.

**Edit.** Hide image fitting behind one `measure_bay_landmarks` query with image,
calibrated body camera, and eligible overlay bay ROIs projected from their course
poses at acquisition. Reuse lens math to project the floor into the image. The floor
is `z = -rear_axle_height_m` in `base_link`, whose origin is the rear axle centre
(`z = 0` refers to the world floor). The observation parameter `rear_axle_height`
is finite and nonnegative, defaults to the sim profile's 0.052 m, and is also tested
at 0.042 m. Find bright finite line segments in the ROI (OpenCV threshold/line fit, then metric consistency
for parallel sides and an end near perpendicular). Infer centre from measured rails
and measured end plus known length; do not accept a guessed unobserved end. Reject
poor dimensional fit, wrong side, ambiguity or insufficient consecutive fits; derive
`ahead_m` and lateral position from measured centre and a conservative variance (not
below sign measurement floor), then use same event/publication rules and `Bay`
association. Bay *availability* and independent rear check are not inferred from
paint. After a missing or skipped image, reset fit persistence; no per-bay previous
frame re-stamping.

```bash
build T2-red uamc_perception uamc_localization
check T2-red uamc_perception '^(bay_landmarks_test|observation_node_test)$'
build T2-green uamc_perception uamc_localization && check T2-green uamc_perception '^(bay_landmarks_test|observation_node_test)$'
check T2-green-matcher uamc_localization '^course_matcher_node_test$'
log T2-gate ./scripts/test-ros.sh --incremental "$WS" --ctest-jobs 2 --packages-above uamc_perception uamc_localization
git diff --check
```

Fallback: revert just painted-bay fit (keep sign module inactive); S-3 remains partial
and B11b must not claim a proven bay landmark. Commit `perception: measure painted bay
landmarks for the course matcher (B11a T2)`.

## T3. Document the seam

Status: [x] — `166f0b6`, diff check passed. B11b T4 must pass
`effective.profile['rear_axle_height']`; B12 must pass `perception['rear_axle_height']`
(0.042 m). No launch wiring or live evidence in B11a.

Files: `ros2_ws/src/uamc_perception/README.md`,
`ros2_ws/src/uamc_localization/README.md`,
`docs/wiki/2026-12-10-increment-03-decisions.md`. Document measured vs associated
geometry, Arm cutoff, ambiguity, single-owner seam, inactive status and where B12
needs C3/C5. `git diff --check`. Fallback: revert docs along with the corresponding
runtime revert. Commit `docs: record route landmark ownership and bootstrap (B11a
T3)`.

## After merge and close (coordinator)

No standalone Gazebo run: no assembly change, so a truth rehearsal would not prove
these adapters. The only live landmark and ownership acceptance is B11b's
detector-in-loop run on its merged install. Tick A tickets with commits, exact
red/green and gate logs, evidence/known reds, candidate first sightline and gaps.
Review and merge A before B starts; if A is incomplete keep it disabled and do not
mark S-3/S-9 closed.
