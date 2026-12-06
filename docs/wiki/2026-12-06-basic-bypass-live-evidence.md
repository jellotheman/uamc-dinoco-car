# Basic bypass live-evidence fix on 2026-12-06

On 2026-12-06, Chief of Staff workers and the supervisor resolved the
[diagnosed Basic bypass freshness regression](2026-12-06-basic-bypass-freshness-diagnosis.md)
on `v2` based on checkpoint `83c4e60` (with Round 4 launch changes unstaged).
At acceptance, this fix was left unstaged.

## Decisions

- **Separate departure proof from ongoing authorization evidence.**
  `BasicCourse::publish_state` keeps the checked candidate's lane-image
  and scan stamps on `WAIT_BYPASS` and the first `BYPASS` decision (with the
  observed-clear departure reason and reference epoch). Subsequent `BYPASS`
  decisions publish independently current `CourseFeatures` and `LaserScan`
  stamps, attesting to live observation freshness rather than another
  full-path clearance check. No wire fields, topic names, or archive hashes
  changed (`BasicStateV2.msg` comment updated; [interface contract](../design/interface-control.md)).
- **Coherent departure pairing.** `BasicCourse::assess_departure` retains
  bounded recent `lane_history_`, `scan_history_`, and `straight_history_`
  (up to 12 entries each) alongside `course_history_`, selecting the newest
  fresh still lane sample that has an exact-stamp `base_link` `CourseFeatures`
  match and a fresh still `Scan` within `pair_skew_s_` with an exact-stamp
  `OCCUPIED` straight-assessment match. A newer raw scan or newer lane
  realignment still vetoes departure.
- **Immutable checked path with bounded live-frame transform and bypass lookahead.**
  The checked path, alignment, and departure anchor remain fixed. After the
  existing lateral/heading drift checks, `BasicCourse::step` transforms the
  checked lane-frame path into the observed `base_link` frame and tracks the
  supported Basic practice bypass bend with a fixed `0.35 m` lookahead.
  Shared lane and Qualification lookahead (`0.60 m`) and drift/clearance
  bounds were unchanged.

## Evidence

- **Clean Jazzy build and tests:** `./scripts/verify-jazzy.sh` built all
  nine packages and passed **249 Colcon entries, zero errors, failures or
  skips** (`/tmp/uamc-jazzy.LUqIHg3c`, log `/tmp/uamc-basic-final-supervisor/verify-jazzy.log`).
  New deterministic coverage includes `BasicBypassReference` live-pose
  transform invariants (`test_basic_bypass.cpp`), asynchronous
  `lane`/`course_features` departure, newer-scan veto, missing/stale pair
  holds, and first-vs-subsequent `BYPASS` stamps (`test_basic_mission_bypass.cpp`),
  plus sustained-join and exact `"Waiting for matching current Basic state, intent and observations"`
  freeze assertions (`test_terminal_continuity.cpp`).
- **Live Basic simulation and scoring:** Supervisor-run `basic_smoke.py nominal`
  on localhost domain 110 completed at measured standstill (`5.4802 m`
  progress) and passed `score_basic` (`/tmp/uamc-basic-final-supervisor/nominal-score.json`).
  Worker runs on `/tmp/uamc-jazzy.1SCzwG77` also passed `basic_smoke.py nominal`
  (`5.480 m`) and `uncertain` (`crossing:=occluded`, `5.482 m`) with all 29
  `score_basic` checks passing (`/tmp/uamc-basic-live.xVFYWw/`). Earlier
  pre-P1/P2 candidate runs also passed `blocked`, `prohibited`, `stale`,
  `withheld`, and Qualification `nominal`.
- **Archived scorer regression:** `scorer_regression compare` against the
  `83c4e60` baseline passed all **13 archived cases** with identical reports
  (`/tmp/uamc-basic-final-supervisor/scorer-compare.log`).
- **Independent review:** Read-only `google/gemini-4-hydrogen:low` review
  (`0134c572`) returned **PASS** with no remaining issues.

No physical vehicle or firmware changes were performed. Round 5 (Firmware)
was not started.
