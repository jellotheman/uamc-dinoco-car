# B11b route occupancy and detector-in-loop plan

2026-12-14. Step **B11 (GP), part b**, of the [post-T12 task-architecture
plan](2026-12-13-post-t12-task-architecture.md);
[B11a](2026-12-14-b11a-route-landmarks.md) defines the observation owner and landmark
implementation. Sources: [scenario trace](../reviews/2026-12-13-scenario-trace.md)
S-4/S-5/S-6/S-9/S-29, [B9a](2026-12-14-b9a-crosswalk-rule.md),
[B10](2026-12-14-b10-run-limits-and-readiness.md), [T11 rear re-check
carry](../../wiki/2026-12-10-increment-03-decisions.md#implementation-log),
[IF-OBSERVATIONS/IF-RUN](../../design/interface-control.md), REQ-BASIC-02,
REQ-ROUTE-02–05 and REQ-SAFE-04. Inspected at `a664bff` and B10 implementation through
`0e5ac49` (not just B10's prose).

**Sequencing.** Start `b11b-route-occupancy` from `increment-3` only after B10 **and**
B11a have merged. B11a is unchanged and inactive if this series is reverted. Implement
occupancy and the car guard before launch activation, put every
launch/record/qualification change together at T4 and leave the truth rehearsal as
default. B12 must not enable physical routed bypass before the guard evidence below
and physical qualification; B15 owns following, speed/track estimation, predictive
gaps and overtaking.

**Sim only.** No Gazebo for implementers, no physical launch, profiles, firmware,
actuation or speed changes. The coordinator runs the cases after merge. C3/C5 physical
data still feed B12: real props/markings, calibrated lens/mount, rear LiDAR
visibility, usable range, detector/scan alignment and Pi latency/CPU. No simulation
run changes the tagged car checkout or proves physical readiness.

## What already exists (do not rebuild)

- Camera owner, exact inputs, voting and landmark bootstrap are in A.
  `ObservationPipeline::process` already separates `pedestrian` and `obstacle_car`,
  bearing-gates LiDAR clusters (`place_by_lidar`) and reports unplaced confirmed
  detections as strings; `ObjectObservation` currently omits those objects, stamps the
  image, names camera provenance plus scan input stamps and sets
  `ObjectInstance.velocity_valid=false`. Absence of a placed object is **not** absence
  of a contact. The [verified
  model](../../wiki/2026-12-13-verified-detector-training.md) has **zero
  pedestrian/car examples in the dataset**; class names in YAML are not model
  qualification.
- `zone_observation` (`uamc_mission/include/uamc_mission/signal_observations.hpp`)
  requires exact coverage 1 for Clear; a positive-confidence Occupied with coverage >0
  remains Occupied. `bay_observations` currently requires exact 1 for both
  Free/Occupied. `SignalHandler` checks the exit separately from signal color; B9a
  `YieldHandler` already caches a qualifying view in the crosswalk release window,
  then enforces measured full-stop and no intervening Occupied. Truth saw
  `cw_east_road` only partly from its hold. Do not change its window, B9's broadened
  polygons or S-21/Q-2 commitment to make the camera pass.
- `ParkingHandler` remembers a free bay on approach, checks Occupied in positioning,
  then plans its reverse from the fixed bay pose (`practice_mission.cpp` uses overlay
  geometry, not the optional `BayState.pose`). It does **not** enforce a fresh Free at
  standstill before first reverse. T11's forward-camera-only recheck deadlocked. The
  existing scan `uamc_assessment::assess_conflict_region` tests a rectangle against
  ray coverage including occlusion; `assess_reverse` and independent authority
  bay-finish/dwell stay as they are.
- `RouteObstruction::sightings` in `uamc_mission/src/route_obstruction.cpp` subscribes
  only if `route_bypass_refuse_cars` is true. `bypass_car_refusal` already refuses
  missing/stale feed or in-reach CLASS_CAR with invalid velocity, while a current
  empty array currently returns no sightings even if invalid. `CarReach` defaults 2.85
  m ahead × ±0.475 m; guard checks just before bypass departure, not ongoing
  tracking/overtake. Costmap and authority scan are independent. B10 did **not** turn
  it on.
- B10 actual registry has exactly `camera_frames`, `route_landmarks`, `signal_state`,
  `conflict_occupancy`, `bay_occupancy`; Quick/Basic have none. `assemble` flattens
  `session.json.capability_providers` into authority's `capability_providers.<id>`,
  `session_environment=Simulation`. Fixed tokens are `camera`, `truth_observer`,
  `observation_node` (only signals before B11), `oracle`, `missing`.
  `capability_blocker` accepts one root endpoint+expected type on admission, and
  checks 0.50 s envelopes for zones/bays and camera signals; landmarks are events. Raw
  `/camera/image_raw` (0.50 s acquisition and receipt) stays required throughout. T5's
  `run_deadline_s` and `route_hold_give_up_s` remain 0/75 by default for route
  practice.
- `practice.launch.py` has `detector`, `detector_params`, `observation`,
  `observation_params`, `oracle_detections` but **no truth-off argument** at
  `0e5ac49`. Legacy observation runs (including `test-sim.sh observe` oracle and
  configured-model teleports) move truth signs/signals to `/sim/truth_signs` and
  `/sim/truth_signals`; zones/bays/landmarks remain truth. `practice_sim.launch.py`
  starts the truth observer for a course scene; it also starts `light_scheduler` (node
  `sim_light_scheduler`) independently useful for lamp actuation and
  `/sim/signal_truth`. `/sim/truth` still comes from the simulator, and
  `/sim/route_truth` currently from the truth observer. `roundabout_events.py` uses
  the latter for the actual exit; do not substitute estimated
  `/localization/route_progress` or skip the score.

## Problem and decision

**S-4/S-5, no false clear from a blind patch.** `observation_node` gets one small
occupancy module accepting a calibrated, stamped detector frame (placed and unresolved
hits), time-aligned scan and acquisition-time transforms and immutable course regions.
It returns one snapshot keyed by existing zone IDs. Do not infer a clear zone from no
detections. For each crosswalk (including both kerb extensions), bound exit,
ring-entry patch, and stop-line conflict area, measure camera visible area by
intersecting its metric polygon with the calibrated usable frustum (optical depth,
horizontal **and** vertical pixel bounds, fixed detector usable range and visible
object height); test ground/contact and object-height endpoints, not just centre
bearing. Correct for distortion using the existing camera model; render-independent
conservative subdivision may reject uncertain boundary cells. The visible fraction has
the **whole overlay polygon as denominator**, including kerbs. Use the full polygon to
match occupied objects; classed pedestrian/car or other obstacle scan contact in the
region can veto even partial visibility. Qualified scan rays may cover
out-of-frustum/occluded areas only if they really observe the region at the same
acquisition epoch and can see the target class at scan height. For B11's rectangular
course patches require existing `assess_conflict_region` on the whole rectangle for
Clear, even at geometric camera coverage 1 (a clear view still needs occlusion
evidence); do not rasterize arbitrary course polygons with an enclosing rectangle and
call it the same region. Unknown geometry is refused, not quietly narrowed. Publish
actual camera fraction for camera-partial Unknown (0 when unusable); scan
certification may elevate coverage to 1 only on proven full-region clear. No
visible∩polygon-as-denominator trick, baked 1, time-union of old scans, scan counts
without free rays or allow-clear percentage. Placed Occupied dominates partial/clear;
unresolved camera boxes whose bearing could hit the region block Clear even if the
scan sees nothing. Out-of-FOV and out-of-range are distinct from object absence. Bound
unswept false negatives by sensor qualifications; don't claim prediction of cross
traffic outside the declared patches. Explicitly diagnose geometric lane hold/release
windows before changing any policy.

**S-6, see free twice.** The one `/perception/bays` owner uses the real scan,
including rear/side rays, `map ← scan_frame` at the scan stamp and the named overlay
rectangle. The bay decision uses scan coverage, not absence of camera objects. The
read of Occupied may see only part; Free needs whole rectangle. No initial detector
dependency for the rear scan, no old image re-stamped as rear evidence. Parking still
needs the approach Free; on truth-off only, first reverse requires a current
assigned-bay Free sample acquired **after** the positioning hold starts and no earlier
than the qualifying measured standstill dwell. Incomplete/stale/occupied is
`refused_bay` (B10 give-up eligible), not a reverse then hope. Existing authority rear
swept stopping continues while reversing; do not publish a second reverse-permission
topic or add a new post-entry bay-phase policy.

**S-29, car refusal not an overtake detector.** Reuse the object endpoint and the
guard: carry an unplaced confirmed `CLASS_CAR` as a present hazard with invalid
position (quiet NaNs and `velocity_valid=false`, explicitly documented; ignored
neither by guard nor by zone classification, which uses its original bearing locally).
An unconfirmed current car box makes object absence unusable for departure until
confirmed or gone; put that diagnostic on invalid envelope, not a parsable English
string. Enforce the expected publisher, source/frame, advancing acquisition/receipt
freshness, valid supporting scan/image and unresolved-range behavior before using the
object snapshot. Do not treat zero/unknown velocity as a static sign-off. Fresh
in-view negative evidence plus existing scan/costmap permits the **qualified sim
static-post case only**; this is not proof an arbitrary unknown obstacle is static. No
changing steering or passing geometry and no fallback to disabling the guard on a
vehicle with routed bypass. B12 must establish the same provider quality/range at the
departure pose on the physical sensor combination and a qualified static-obstruction
policy or keep routed bypass off; B15 owns motion evidence. A qualifying artifact is a
release prerequisite, not assumed from the existing model.

## Decisions needed

| Item | Proposed default to confirm before B11 implementation |
| --- | --- |
| B1 coverage/traffic scope | Full safety polygon denominator for every zone, camera visible fraction calculated with calibrated FOV/height/range; conservative scan full-clear complement for current rectangles, occupied veto even on partial view, unresolved bearing veto; no shrinking kerbs or retiming B9. Validate provisional 2.5 m cap and 0.10 m camera clearance target height, use calibrated image bounds and subtract uncertainty rather than loosening hold. Approaching traffic beyond the authored patches/predictive gaps stays unqualified, not S-5 evidence. |
| B2 scan/bay/reverse | Initial and rear scan must cover the named bay, fresh Free after a continuous measured positioning standstill dwell before initial reverse; occupied/unknown hold, no fallback to cached Free, no B9c finish or independent rear arc changes. Retain existing mission evidence age, max 0.20 s image/scan skew (existing `scan_max_skew_s`); time-compensate rather than latest TF. |
| B3 model and guard | Coordinator supplies a real NCNN artifact with disjoint pedestrian/car positives and static negatives plus sign/light regression and measured p95 acquisition-to-observation inside existing age limits. Provisional per-class reference ≥90% recall 0.5–1.5 m, plus explicit hold/guard positives and static-post negative on the actual sim scenes; record sample counts, range and placement failures. Approve separate artifact work if unavailable (do not silently train/retune in GP). Sim guard explicit opt-in after integration evidence; B12 physical guard and positive static policy or no routed bypass. |
| B4 activation and evidence | Opt-in `truth_observer:=false` route sim graph with real detector, scan and observation; default legacy truth and `observe` unchanged. Retain scoring-only route projection and real lamp scheduler, neither may feed driving. One scored nominal, one bounded kerb hold and one bounded car refusal (no scorer changes or sweep). |

## Amendment 1 (coordinator, 2026-12-14, per user decision)

The user approved a pragmatic quick-fix policy for the lack of pedestrian and car
training examples in the checked-in detector model, preserving B11's modular
single-owner seam inside `observation_node`:

1. **Zones (S-4 crosswalks, S-5 ring/junction/conflict) and bays (S-6) use LiDAR
   (`uamc_assessment::assess_conflict_region` on `/scan`)** inside the one
   `observation_node` owner — matching Basic's existing LiDAR crosswalk/intersection
   logic (and B9a's verified S-12 proof that `/scan` hits the kerb pedestrian doll
   within 3.1 mm). Specifically:
   - Full polygon `assess_conflict_region` Clear proves `CLEAR` (`coverage = 1.0`)
     without requiring a pedestrian/car-trained camera detector; partial/occluded
     or missing scan stays `UNKNOWN`.
   - Any LiDAR contact inside the zone polygon marks `OCCUPIED` (even on partial
     visibility).
   - Keep the existing camera-object hook in `observation_node`: if a future model
     emits `pedestrian` or `obstacle_car` detections overlapping a zone, they still
     veto Clear / mark `OCCUPIED` (additive fusion, zero throwaway seam), but
     absence of pedestrian/car classes in the detector model does **not** block T0,
     T1, T4, or After Merge.
   - Because zones in this mode are LiDAR-primary (with optional camera-object veto),
     zones may publish `SOURCE_FUSED` (when camera + scan inputs are aligned) or
     `SOURCE_LIDAR` consistently with the T4 authority envelope check; pick one
     consistent enum (`SOURCE_FUSED` with `source_id="observation_node"` and scan
     reference included is preferred so B10/T4 tokens stay unchanged).
2. **Existing verified sign+signal NCNN model qualifies T0/T4/After Merge:** use the
   checked-in verified sign/light detector YAML and NCNN artifact for signs (S-3)
   and traffic lights (`SignalState`); do **not** block B11b waiting for a retrained
   pedestrian/car model.
3. **Moving cars / S-29 (`route_bypass_refuse_cars`) deferred by user decision
   ("ignore moving cars for now"):**
   - Do **not** build the `detector_car` probe case or enable
     `route_bypass_refuse_cars` in B11b After Merge.
   - Keep T2 focused on **S-6 fresh rear bay re-check** (`route_parking_recheck`,
     100% LiDAR-based); keep existing `route_bypass_refuse_cars` unit behavior
     intact and off by default, carrying S-29 car-class activation to B15 / after
     car-class model training.
4. **After Merge probes updated accordingly:**
   - `kerb_pedestrian` (`truth_observer=false`, real sign+signal detector +
     `observation_node`): verify **LiDAR** detects the static doll inside widened
     `z_cw_junction_south` → `OCCUPIED` → measured standstill short of the line →
     operator Stop (do not require a camera `pedestrian` detection).
   - `intermediate nominal` (`truth_observer=false`, real sign+signal detector +
     `observation_node`, `route_bypass_refuse_cars=false`): full scored Intermediate
     run end-to-end with no truth observer.
   - Omit `detector_car` probe.

Everything else in B11b (single writer per topic S-9, S-6 rear bay LiDAR re-check,
T3 independent `/sim/route_truth`, B10 provider qualification, check-sizing and
relaxation rules, sim-only disclaimer) stands unchanged.

## Rules

| Ticket | Kind | Check |
| --- | --- | --- |
| T0 | Evidence | Pin merged base, model/artifact and one reusable install; no commit. |
| T1 | Opt-in behavior | FOV/scan/object → zone and bay, node behavior red first. |
| T2 | Opt-in behavior | Rear re-check and integrated guard reader test first. |
| T3 | Sim-only evidence module | Independent route truth without truth observations; fast projection tests. |
| T4 | Launch/session schema and probes | Red-first bag-free assembly/admission; one final package-above gate, B1 rescore. |
| T5 | Docs | Diff check only. |

- A's logged check helper/rules are reproduced by reference below. One commit per
  ticket including tests, explicit files, no push, `Co-Authored-By: GPT 6.1 Terra
  <noreply@openai.com>`. Run red first with targeted CTest/gtest/pytest only. T4 only
  gets the ~22 s 22-record B1 rescore because of launch/session schema; no rescore
  merely for C++ changes. Exactly one `--packages-above` gate on T4 before docs (full
  suite at B14). `UAMC_BUILD_JOBS=2`, `--ctest-jobs 2`; one build or Gazebo at any
  time. On failure rerun only the failing shard/case alone once, then fix inside
  ticket or revert it and dependent activation.
- **Stop and report** a missing artifact/NCNN or unexplained detection shortfall;
  first snap unavailable, real FOV/scan blind zone at a required hold/release, or
  arrival before qualified clearance; one wrong authorization (clear from unknown,
  reverse from cached Free or departure past a detected car), writer conflict/remap or
  truth/oracle driving leakage; newly broken base/scoring/check output, need to change
  a `.msg`, override B10 age/deadline policy, change declared routes/paint/kerb
  widths, speeds, stop windows, physical or non-route behavior, or expand named files.
  No raising thresholds to hide a failed proof. The model shortfall can block T4/close
  without blocking unit-tested inactive adapters; explicitly record that partial
  checkpoint, not a simulation pass. Keep the recorder-discovery, EKF and car_like
  ring findings separate, per umbrella; use default `odom_error=none` here.
- **Relaxation.** Geometry tests separate cases by meaningful margins; compare area
  fractions/invariants, not a hair-trigger angle or exact sim time. Log useful
  visibility/clearance/headroom and timing distributions. A small near-miss is
  record-and-report, not a hard bug or grounds to loosen an existing scorer; wrong
  source, true blind release, missing required hold/re-check or incorrect finish is a
  failure. One failed sim rerun alone, report rather than sweeping the suite.

## T0. Baseline and artifact preflight (no commit)

Status: `[x]`. **T0 implemented** (no commit; `bbda271`). Logs `1309-B11b-T0-build.log`,
`1316-B11b-T0-perception.log`, `1316-B11b-T0-matcher.log`, `1317-B11b-T0-base.log`
passed. `B11b/T0-notes.txt` in local evidence pins model/config hashes, 0.4
threshold and `/home/sreer/.local/opt/ncnn` (NCNN 20261211 backend built).
The 300-frame, session-disjoint offline hold-out qualifies sign/light only under
Amendment 1; live inference/publication ages remain unmeasured.

 Read B11a T0 and its green report. Set `STEP=B11b` and `EVID` to the
corresponding B11b evidence directory when copying A's `log/build/check` helpers; use
the newly merged worktree's one incremental install and command from A. Pin the B10
merged commit plus B11a, verify B10 launch/descriptor assumptions and check the same
baseline reds. With the coordinator, record absolute detector YAML,
`.param`/`.bin`/class list digests, ncnn prefix (`UAMC_NCNN_PREFIX` before building),
score thresholds, hold-out identity/split/coverage and inference plus publication
ages; the historical sign/light artifact isn't object qualification. Check T1/T2
synthetic regressions can proceed if the model is late, but **do not schedule T4
activation/After Merge** without an accepted artifact; escalate for the separately
reviewed dataset/training task or leave B11 unclosed. No credentials/weights in Git.
Prepare B10's saved B1 rescore helper and `before` comparison (see T4); no new sim
baseline. Fallback: use original truth practice, not oracle-as-camera.

## T1. Route zones and bay observations in the existing owner (S-4, S-5, S-6)

Status: `[x]`. **T1 implemented** (`6aa7f85`). Red `1318-B11b-T1-red-build.log` (missing new
header), `1319-B11b-T1-red-reader.log` (partial LiDAR Occupied refused). Green
`1327-B11b-T1-green-recovery-build.log`, `1329-B11b-T1-green-fixtures-build.log`,
`1330-B11b-T1-green-perception.log`, `1330-B11b-T1-green-mission.log`. An interrupted
`1320` build left truncated artifacts, recovered on the same install. Synthetic and
endpoint evidence only; no claim of live coverage at the widened release window.

 Files under `ros2_ws/src/`:
`uamc_perception/src/route_occupancy.{hpp,cpp}` and
`uamc_perception/test/test_route_occupancy.cpp` (new);
`uamc_perception/src/{observation_node,observation_pipeline,route_binding}.{hpp,cpp}`,
`uamc_perception/test/test_{observation_node,observation_pipeline}.cpp`,
`uamc_perception/CMakeLists.txt`,
`uamc_mission/include/uamc_mission/signal_observations.hpp`,
`uamc_mission/test/test_signal_observations.cpp`.

**Tests first.** New `route_occupancy_test`: calibrated FOV cuts a widened kerb,
vertical clipping/range and rotated poses, body/scan offset and time alignment,
covered/occluded scans, invalid/unknown TF or ray and unsupported polygon. Widened
east crosswalk: sample real route release-window and hold poses; whole clear may come
from full scan at the hold or a proven view in the window, not from an empty image at
the hold. Occupied doll on the kerb (even partial), object just outside plus
uncertainty, unresolved bearing inside/outside, entering car at bound ring patch,
blocked exit despite green, stop-line conflict occupied and clear. Near/far rear scan
for bays: full free, occupied partial, obscured/incomplete/invalid and wrong bay;
known neighbors cannot clear target. Node test exercises periodic healthy
Unknown/empty versus invalid envelope, scan after camera loses view, duplicate/stale
acquisition, publisher count and stamps. Reader pins partial Occupied only for new
fused bay source; legacy truth/Basic cases unchanged.

**Edit.** Add a query module taking immutable course regions via one route setup,
calibrated frame and distinct original timestamps. Use the snapshot's `crosswalk`,
`roundabout_ring`, `junction_exit`, `junction_conflict` polygons and `parking_bays`;
storage/geometry is producer-local. Map each valid object footprint/range uncertainty
into the region at acquisition (positive overlap or edge-touch is occupied); use
unknown detections' original bearing interval from a typed pipeline result, not
diagnostic text, and current unconfirmed raw pedestrian/car boxes as unresolved rather
than skipping. Use stamped TF scan→map and map→body at the image stamp for motion
compensation before matching a scan cluster to its image bearing (the current scan
points are in the scan-time body frame); reject skew over 0.20 s/future samples, no
latest/untransformed fallback. An empty camera frame without complete qualified scan
stays Unknown even if its geometric coverage is 1; use `assess_conflict_region`
documented invalid/occlusion convention and guarded positive scan contacts, not `+inf`
treated as a hit. Bay follows newest advancing scan stamp using a scan callback,
without requiring a matched camera view at rear. If the scan arrives before its TF,
retain at most one pending scan for a bounded retry at its original stamp, never emit
Free without the matching transform. Bay `pose_valid=false` here: paint observation is
a landmark, and mission already obtains the planned pose. No infer-free from an
unqualified ray, model miss, or empty envelope.

Only opt-in route owner creates `/perception/zones` and `/perception/bays`, fixed
topics, reliable depth 10 like `/perception/signals`. Zone header image stamp
(`base_link`), bay header scan stamp (`base_link`), `SOURCE_FUSED` zones,
`SOURCE_LIDAR` bays (scan-only for the bay decision). Report original stamps in
`SourceRef`; zones report scan when used, bay scan only. A live valid input may
publish all Unknown before Arm or when no transform for a region; missing
calibration/image/scan feed is invalid not a synthetic healthy heartbeat. No periodic
re-stamping. Emit one item per ID. In `bay_observations`, allow partially seen
Occupied only with valid `SOURCE_LIDAR`/`observation_node`; Free still requires
coverage 1. Keep `SignalObservation` camera provenance and existing binding; a
missing/unreadable matched image invalidates its envelope only in route mode (no
visible light remains a valid empty envelope). Basic stays untouched. Record
observability and blockers via existing metadata/reasons, not invented ROS messages.

```bash
build T1-red uamc_perception uamc_mission
check T1-red-perception uamc_perception '^(route_occupancy_test|observation_node_test|observation_pipeline_test)$'
check T1-red-mission uamc_mission '^signal_observations_test$'
build T1-green uamc_perception uamc_mission && check T1-green-perception uamc_perception '^(route_occupancy_test|observation_node_test|observation_pipeline_test)$'
check T1-green-mission uamc_mission '^(signal_observations_test|yield_handler_test|signal_handler_test|parking_handler_test)$'
git diff --check
```

Fallback: revert T1 and no T4 camera graph; Unknown/invalid is a hold, not an
alternate truth publisher. Commit `perception: infer route-zone and bay occupancy from
camera and scan (B11b T1)`.

## T2. Prove rear bay re-check and car guard through the route consumer (S-6, S-29)

Status: `[x]`. **T2 implemented** (`0fab5e1`), S-6 only per Amendment 1. Initial
`1330-B11b-T2-red-build.log` failed to compile the new fixture (also outside its
namespace, corrected before green); no standalone behavioral red claimed.
`1332-B11b-T2-green-fixture-build.log`, `1332-B11b-T2-green-mission.log` passed,
including existing car-guard behavior, unchanged and off. Rear coverage at the
actual hold is unmeasured.

 Files under `ros2_ws/src/`:
`uamc_mission/src/{practice_mission,parking_handler,route_obstruction}.cpp`,
`uamc_mission/src/route_obstruction.hpp`,
`uamc_mission/include/uamc_mission/{parking_handler,route_evidence}.hpp`,
`uamc_mission/test/test_{parking_handler,practice_mission_run,bypass_car_guard}.cpp`,
`uamc_perception/src/observation_node.cpp`,
`uamc_perception/test/test_observation_node.cpp`.

**Tests first.** `parking_handler_test`: approach sees Free, then at positioning after
dwell old Free, stale, Unknown and Occupied all refuse/no reversing path; fresh
scan-stamped Free after dwell begins the existing plan; wrong bay or early stamp
cannot unlock, and moving or missing measured motion interrupts the dwell; flag false
preserves the legacy planner. `observation_node_test`: a confirmed unplaced car isn't
a healthy empty frame; fresh camera with no detections and proper scan evidence still
emits an empty advancing snapshot. A route node integration case in registered
`practice_mission_node_test` uses the existing Start/authority fixture and an
Intermediate route, injected route progress/pose/motion at the real bypass alignment
and appropriately stamped scan/grid to reach departure. Drive the actual subscribed
`/perception/objects` path with a qualifying root endpoint named `observation_node`:
static-post control with current valid empty frame can propose bypass, same fixture
with placed or unplaced `CLASS_CAR` and invalid velocity refuses with
`kCarNotBypassed`, invalid/missing/stale/wrong producer refuses with
`kObjectsMissing`; no `bypass` reference or drive-away in refusal. Verify a duplicate
publisher does not overwrite qualification and flag false leaves behaviors alone. If
the fixture cannot exercise `RouteObstruction`/handler through the actual node, stop
before replacing it with another helper-only test.

**Edit.** Add route-only mission parameter `route_parking_recheck` (default false) to
`ParkingConfig`; keep initial verification, measured dwell, reverse steering and
finish code. Pass the existing `fresh_motion(now_ns)` sample stamp alongside
`RouteEvidence::speed_mps`. In the opt-in positioning phase begin dwell from the first
fresh measured stopped sample acquired on/after the current positioning hold, advance
on measured stamps, and reset on missing or moving evidence. After the configured
`standstill_dwell_ns` require an advancing, fresh Free latest scan result from the
selected bay and B11 producer, acquired no earlier than the end of that dwell (verify
provenance in `practice_mission` on the new mode). Keep original dwell when the flag
is off. Do not gate in reverse/correction once started; authority still vetoes
immediate collision. On missing post-dwell proof give `refused_bay`, e.g. `Waiting for
current rear clearance of the assigned bay`.

When `route_bypass_refuse_cars=true`, `sightings()` requires the sole expected typed
publisher, a valid envelope (`SOURCE_CAMERA`, `source_id=observation_node`,
`base_link`, image and current aligned scan references; current `objects_timeout_s`
stays), and finite values for placed samples. Check graph only at stopped departure,
not each travel tick. Keep the placed CLASS_CAR boolean and current geometry; unplaced
car is positive refusal (existing nonfinite car path, no TF of a missing point), bad
envelope is Unknown. Leave untrusted velocities unqualified; do not introduce an
object tracker. B11 `observation_node` uses advancing acquisition stamps and
invalidates the classification envelope without aligned usable inputs or on unresolved
unconfirmed in-frame car (do not count duplicate frames as new votes); emit unplaced
confirmed cars explicitly in route mode with invalid position and
`velocity_valid=false`. Scope new semantics to the route adapter; no interface fields
change. Do not wire parameters in this ticket.

```bash
build T2-red uamc_perception uamc_mission
check T2-red-mission uamc_mission '^(parking_handler_test|practice_mission_node_test|bypass_car_guard_test)$'
check T2-red-perception uamc_perception '^observation_node_test$'
build T2-green uamc_perception uamc_mission && check T2-green-mission uamc_mission '^(parking_handler_test|practice_mission_node_test|bypass_car_guard_test|route_bypass_test)$'
check T2-green-perception uamc_perception '^observation_node_test$'
git diff --check
```

Fallback: revert rear re-check and/or guard with their activation removed; unresolved
rear validity blocks physical parking and unresolved S-29 blocks physical routed
bypass. Commit `mission: demand live rear bay clearance and qualified car sightings
(B11b T2)`.

## T3. Keep independent scoring route truth without truth observations

Status: `[x]`. **T3 implemented** (`0dc8554`). `1333-B11b-T3-red-build.log` failed for the new
header, `1333-B11b-T3-green-build.log` and `1334-B11b-T3-green.log` passed. Scoring
projection is independent of driving localization.

 Files under `ros2_ws/src/uamc_sim/`:
`include/uamc_sim/route_truth.hpp`, `src/route_truth_node.cpp`,
`test/test_route_truth.cpp` (new); `include/uamc_sim/truth_observer.hpp`,
`src/{truth_observer,truth_observer_node}.cpp`, `CMakeLists.txt`.

**Tests first.** New `route_truth_test`: same pose sequence (including a near-return
and roundabout exit) through shared projection as truth observer; same route edge,
`s`, lateral, heading, source stamps and tie behavior; require nonempty planned route
in dedicated node, invalid/nonadvancing pose does not produce a sample. Keep
`truth_observer_test` green. Bag-free child presence/absence is T4.

**Edit.** Extract route-only projection/tracking and message conversion from
`Observer::observe` and `TruthObserverNode::publish_route_truth` (same route
projection window/reacquire constants, no truth-noise changes) behind
`route_truth.hpp`; reuse for legacy and new `route_truth` executable. New node uses
`uamc_sim_guard` with `session_file`, course route parameters, subscribes only to sim
pose `/sim/truth` (`geometry_msgs/msg/PoseStamped`), publishes only `/sim/route_truth`
(`RouteProgress`, same stamp and `map`), no observation, command or mission publishers
or subscribers. No scorer/topic schema/replay edits; unchanged legacy projection and
scorer results. Wired only in truth-off at T4; `/sim/route_truth` is for
scorer/recorder, never `/localization/route_progress` or a capability provider.

```bash
build T3-red uamc_sim
check T3-red uamc_sim '^route_truth_test$'
build T3-green uamc_sim && check T3-green uamc_sim '^(route_truth_test|truth_observer_test)$'
git diff --check
```

Fallback: revert T3/T4 if this cannot give independent scores; do not substitute
matcher route truth or omit the roundabout verdict. Commit `sim: provide route scoring
truth without truth observations (B11b T3)`.

## T4. Activate one owner and qualify the truth-off graph

Status: `[x]`. **T4 implemented** (`9d54a34`). `1338-B11b-T4-red-launch-focused.log` failed the
new truth-off assertion (full red launch attempt timed out). Focused green
`1340-B11b-T4-green-launch-focused.log`, `1344-B11b-T4-sim-child.log` and
`1344-B11b-T4-authority-fixture.log`; no standalone authority red run. Shell/Python
syntax `1342-B11b-T4-{syntax,python-syntax}.log` passed. The one package-above
gate `1344-B11b-T4-gate.log` ran 2464 tests (five skipped); all but the lane shard
passed. That shard had an exec-format error from the interrupted zero-byte install
copy, then passed after `1354-B11b-T4-recover-install-build.log`,
`1354-B11b-T4-retest-lane.log`. Rescore `1354-B11b-T4-rescore.log`: 22/22 byte-identical
to B10/before. B11a axle-height handoff applied. No car guard switch or car case
added. No Gazebo was run by the implementer.

 Files under `ros2_ws/src/`:
- `uamc_bringup/launch/practice.launch.py`,
  `uamc_bringup/test/test_course_task_setup.py`,
  `uamc_bringup/test/intermediate_smoke.py`;
- `uamc_sim/launch/practice_sim.launch.py`,
  `uamc_sim/uamc_sim/intermediate_scenarios.py`,
  `uamc_sim/test/test_intermediate_scenarios.py`;
- `uamc_authority/src/{motion_authority,motion_authority_checks}.cpp`,
  `uamc_authority/test/test_terminal_continuity.cpp`;
- `scripts/test-sim.sh` (repository root).

**Tests first.** Extend `course_task_setup_test` without editing its historical JSON
matrix: default Quick/Basic, Basic-white, default route truth, hybrid `observe`
real/oracle, and Intermediate truth-off with valid model YAML. Assert resolved
descriptor map equals exact parameters and chosen owner for all four observation
topics; simulator child-node construction with fake launch actions must show no
`truth_observer`, still `route_truth` and `sim_light_scheduler`, both with sim session
path, neither masquerading as a capability; healthy required recorder topics remain
and no absent `/sim/truth_{signs,signals,landmarks}` is required. Refuse truth-off
with detector/observation off, disabled sensor selections
(`camera:=false`/`lidar:=false`), oracle, non-Intermediate task, physical, unsupported
synthetic truth schedule, or overrides of authoritative camera topic names from YAML;
validate before claiming domain/writing settings. Positive test temporary model paths
are **assembly fixtures only**, no accuracy claim. Guard override legal only in
truth-off Intermediate; no registry capabilities or physical switches change. Keep
S-29 probe-only case out of the historical scenario list used to pin legacy truth
rows, and out of `test-sim.sh`'s normal scored cases.

Extend `test_terminal_continuity.cpp`'s route readiness fixtures with exact topic
type/root publisher, fresh valid Unknown or empty `SOURCE_FUSED` zone, `SOURCE_LIDAR`
bay and `SOURCE_CAMERA` signal envelopes from `observation_node`; landmark endpoint
but no event. Ready and Arm allowed without a positive detection; Start refused while
ACQUIRING, accepted only with LOCALISED reference. Mismatched or missing envelopes,
wrong source ID, duplicate writer, wrong type, stale frames or idle detector must fail
admission. Sim truth continues to qualify only Simulation, oracle never. Unit fixture
may exercise real provider descriptors in a non-actuating Physical authority test but
does not qualify physical launch. Preserve B10 time/clock/timeouts and existing Basic
join.

**Edit.** Declare `truth_observer` default `true` in `practice.launch.py` and
`route_bypass_refuse_cars` default `false`, both string booleans with choices.
Explicit supported driving proof settings are `task:=intermediate course:=intermediate
obstacle:=absent camera:=true lidar:=true detector:=true observation:=true
detector_params:=<absolute YAML> oracle_detections:=false truth_observer:=false`; add
`route_bypass_refuse_cars:=true` for qualified guard probes. Apply
`require_detector_model` before side effects for this mode; reject overrides of
canonical input/output topics on `object_detector`/`observation_node` (including
launch-owned route params or `route_observations`) in truth-off YAML; keep B10
non-oracle behavior for default/hybrid runs. `route_observations=true` to
`observation_node` only in truth-off, same `course_binding` plus matcher route
identity. Enable `route_parking_recheck=true` there only. Record the guard boolean in
the new mode and pass it to mission only there. Make `settings['intermediate_case']`
independent of `truth_observer` configuration; record `truth_observer.enabled=false`
with no fabricated parameter/topic list; mark `observation.topics` for actual camera
adapter outputs and empty `truth_reference_topics`. When combined settings say false,
simulator launch does not even construct `truth_observer` or its process-exit handler;
construct `route_truth` with the same planned manifest and guard, and keep scheduler
outside the observer conditional. Standalone simulator and `observe` keep current
defaults. Record chosen model config/digests in B11 evidence; never claim
qualification merely from the YAML filename.

| B10 capability | Effective token in truth-off | Topic / ROS type suffix | Envelope check at Ready/Arm/Start |
| --- | --- | --- | --- |
| `camera_frames` | `camera` | `/camera/image_raw` / `sensor_msgs/msg/Image` | B10 unchanged, active too |
| `route_landmarks` | `observation_node` | `/perception/landmarks` / `LandmarkEvent` | endpoint only |
| `signal_state` | `observation_node` | `/perception/signals` / `SignalObservation` | `SOURCE_CAMERA`, `observation_node` |
| `conflict_occupancy` | `observation_node` | `/perception/zones` / `ZoneObservation` | `SOURCE_FUSED`, `observation_node` |
| `bay_occupancy` | `observation_node` | `/perception/bays` / `BayObservation` | `SOURCE_LIDAR`, `observation_node` |

  All four typed messages are `uamc_interfaces/msg/*`; use existing B10
  `capability_providers.<id>` and `session_environment=Simulation`. In authority
  permit `observation_node` for those four closed capabilities, check `meta.valid` and
  descriptor-specific source ID/enum in existing callbacks (legacy truth retains
  SOURCE_TRUTH); no new generic free-form binding, event heartbeat or active DDS
  polling. Admission does not prove perception coverage. The legacy truth and mixed
  graphs keep their current mappings and Basic-white remap. Keep recorder groups and
  existing replay/archives: truth-off has `/sim/truth`, `/sim/signal_truth`,
  `/sim/route_truth` and the four canonical route streams plus `/perception/objects`
  and detections; no relocated truth observations. No subscribers in the driving graph
  to the new score-only route truth. Session monitor must not await omitted reference
  publishers or force a first landmark event before Arm. Do not allow an empty
  envelope from an idle detector to pass via fake timer.

**Probes.** Extend `scripts/test-sim.sh` with `--no-truth-observer` (new) only for
Intermediate with `--detector PARAMS --observation`, translating to
`truth_observer=false`, and `--route-bypass-refuse-cars` valid only with that option,
translating to `route_bypass_refuse_cars=true`; no change to `observe` or other case
lists. Extend `IntermediateProbe` to verify selected graph from live publisher
endpoint info and session settings, post-Arm CAMERA landmark snap
(`correction_landmark_id`, `snaps_accepted` and matched event stamp), healthy expected
zone/bay/source and car evidence, required successful signal/clearance/parking
transitions, plus reason for refusal. Log comparable acquisition and observed
transition timestamps in `check.json`; trace signed measured speed with existing
standstill limits. In the truth-off `kerb_pedestrian` probe, require a camera
pedestrian detection with placement overlapping the widened region, fused OCCUPIED and
measured hold short of the line. Do **not** use the observer's scheduled clear time to
release: the B9 doll remains a static physical prop. Stop with a single CANCELLED
result after sustained measured hold (probe only). Add separate probe-only
`detector_car` case in `intermediate_scenarios` (e.g. `DETECTOR_CASES` separate from
existing `CASES`), allowed in `CASE_SETUP` for truth-off guard only: replace the
nominal route post with one existing parked-car prop of manifest parking dimensions at
its nominal obstruction pose in the legal bypass stretch, no return blocker.
`test_intermediate_scenarios.py` pins exact replacement, unchanged route and
neighbors, and no fabricated truth classification. Require real camera CLASS_CAR +
trigger scan, guard reason `kCarNotBypassed`, no bypass path or permission through the
hold, then Stop and neutral with one CANCELLED; an ordinary costmap block alone is not
a pass. Use unchanged scorer for nominal; direct smoke command for both intentionally
incomplete runs. Do not expose probe-only car case as scored.

### Check

```bash
check T4-red-launch uamc_bringup '^course_task_setup_test$'
check T4-red-sim uamc_sim '^intermediate_scenarios_test$'
build T4-red uamc_authority
check T4-red-auth uamc_authority '^test_terminal_continuity(_shard[0-9]+)?$'
log T4-syntax bash -n scripts/test-sim.sh
log T4-gate ./scripts/test-ros.sh --incremental "$WS" --ctest-jobs 2 \
  --packages-above uamc_perception uamc_localization uamc_mission uamc_authority uamc_sim uamc_bringup
# B10's saved B1-recording helper, retarget the source to this worktree as in B10 T0.
B10="$HOME/.local/state/uamc/rewrite-delivery/increment-03-evidence/B10"
sed "s|^src=.*|src=$PWD/ros2_ws/src/uamc_bringup|" "$B10/rescore.sh" > "$EVID/rescore.sh"
log T4-rescore bash -ec '
  bash "$1/rescore.sh" "$2" "$1/rescored"
  n=0; for f in "$3"/*.json; do
    test -s "$f" && test -s "$1/rescored/${f##*/}" && cmp "$f" "$1/rescored/${f##*/}"
    n=$((n+1)); done
  test "$n" = 22 && test "$(find "$1/rescored" -name "*.json" | wc -l)" = 22
  echo "22/22 same"' _ "$EVID" "$INSTALL" "$B10/before"
git diff --check
```

Fallback: revert T4 (or use original `truth_observer:=true`, guard off, labelled truth
rehearsal only); never enable real observation with truth publishing on the same
canonical topics. If a dependent item is reverted, remove its recorded provider claim
and activation in that revert; B10 should refuse missing required inputs. Commit
`bringup: qualify an exclusive truth-off Intermediate observation graph (B11b T4)`.

## T5. Record what is (and is not) qualified

Status: `[x]`. **T5 implemented** (`19e3cf4`); `git diff --check` passed. No physical evidence.

 Files: `docs/design/interface-control.md`,
`docs/wiki/2026-12-10-increment-03-decisions.md`,
`ros2_ws/src/{uamc_bringup,uamc_sim,uamc_authority,uamc_mission,uamc_perception}/README.md`.
Document measured coverage, rear evidence, exact per-mode topic owners and B10
token/provenance matrix, fixed guard limits, truthful score-only reference, launch
commands/test sizes, model and fixture provenance, open sensor validation and B12/B15
dependencies. No physical promise. `git diff --check`; fallback: revert the matching
docs if their code is reverted. Commit `docs: record the B11 observation and detector
rehearsal contracts (B11b T5)`.

## After merge (coordinator)

Use one merged install (`I`), the log helper above, domain 50 only, serially. Use
`DETECTOR_YAML` from accepted T0 evidence. Amendment 1 controls: leave the car guard off, run the
LiDAR kerb hold/Stop probe, then score nominal. No scorer consumes the intentionally
incomplete kerb probe. `crosswalk` truth schedule and `observe` oracle are not substitute
evidence.

```bash
probe() {
  local scenario=$1; shift
  log "sim-$scenario" env ROS_DOMAIN_ID=50 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    bash -ec 'source /opt/ros/jazzy/setup.bash; source "$1/local_setup.bash";
      shift; python3 ros2_ws/src/uamc_bringup/test/intermediate_smoke.py "$@"' \
    _ "$I" "$scenario" "$EVID/sim-probes" --launch-arg truth_observer=false \
    --launch-arg detector=true --launch-arg "detector_params=$DETECTOR_YAML" \
    --launch-arg observation=true --launch-arg oracle_detections=false "$@"
}
probe kerb_pedestrian
# After the kerb probe passes:
log sim-nominal ./scripts/test-sim.sh intermediate --cases nominal --detector "$DETECTOR_YAML" \
  --observation --no-truth-observer \
  --install-base "$I" --domain 50 --evidence-dir "$EVID/sim-nominal"
log daemon-stop env ROS_DOMAIN_ID=50 bash -ec 'source /opt/ros/jazzy/setup.bash; ros2 daemon stop'
```

| Case | Acceptance and evidence |
| --- | --- |
| `nominal` | One canonical public publisher per topic, B10 map exact; no oracle or truth observation publishers; one accepted post-Arm camera snap and Start, no S-23 lost/dead reckoning; record sign/bay association, fresh signal and exit/ring/conflict Clear, B9 stops with release evidence incl. `z_cw_east_road`, successful static-post bypass with the guard off, and Free after measured positioning dwell before reverse, actual bay fit and B9c finish; one normal action/mission result and unchanged scorer all required checks pass with independent route truth. Report margins, p95 ages and any near misses. |
| `kerb_pedestrian` | A matched LiDAR return hits the doll inside the widened kerb region; OCCUPIED and no entry, measured standstill maintained then operator Stop. This is not a moving-pedestrian clearance test. |

For the recorded cases retain `session.json`, `check.json`, `score.json` where
applicable, model/NCNN config identity and logs, bag/topic counts/source stamps
(including `/sim/route_truth` and raw detector/perception streams). Inspect nominal
with `log nominal-bag env ROS_DOMAIN_ID=50 bash -ec 'source /opt/ros/jazzy/setup.bash;
source "$1/local_setup.bash"; ros2 bag info "$2/bag"' _ "$I" "$REC"` (`REC` from
nominal `check.json`). No live replay suite for this unchanged message/replay schema;
B14 owns wider coverage. Rerun only the failing sim alone if useful, use a fresh
evidence parent; don't rerun all modes to fix a near miss.

## Close

Implementation checks are complete as recorded above; live nominal and kerb proof
remain open for the coordinator after merge. S-29/B15 and C3/C5/B12 evidence
remain open.

Tick each ticket only with its commit, red/green logs, one gate, 22 identity
comparisons and actual probes/limitations. Coordinator review then append a dated B11
record to the post-T12 umbrella with S-3/4/5/6/9/29 dispositions and the B12 starting
checkpoint. Note whether the model really covered both classes and neither speed,
timing, scorer nor car tag changed. If model, sightline, rear coverage, duplicate
ownership, referee rule or route proof is missing, report what was proved and what is
still blocked; **no** car routed bypass/parking on those assumptions. Complete T8/T12
detector-loops only to the extent actually observed; B15 still needs true velocity/gap
evidence and runtime fusion for any second traffic feed.
