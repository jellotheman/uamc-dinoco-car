# B6 repeat visits plan

2026-12-13. Task plan for step **B6** (group G5) of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md),
based on `increment-3` at `f032b03`. Branch `b6-repeat-visits`, worktree
`/home/sreer/projects/uamc-b6`. Sources:
- review [D-2 and §7.3 item 1](../reviews/2026-12-13-increment-03-task-architecture.md);
- [analysis D-2 and D-10](../reviews/2026-12-13-architecture-review-analysis.md);
- [scenario trace](../reviews/2026-12-13-scenario-trace.md), scenario 14 and gaps S-17, S-19 and S-20;
- the post-T12 plan's answer to **Q-3**: "build full per-visit binding now".

B1 to B5 and B3b are merged. This work is sim only: nothing here is car
evidence. Gazebo is not run here. The coordinator runs the sim cases named
under [After merge](#after-merge-coordinator).

**For the implementer.** Every choice is settled here. Do the tickets in
order and copy the names, values, code and commands as written. Where the plan
says "stop and report", do exactly that: do not work around it.

## Problem

A route that passes the same feature twice is handled for its first pass
only, and nothing says so (S-19).

**Mission (`uamc_mission`):**
- `signal_route` and `roundabout_route` (`route_binding.cpp`) keep the
  earliest match.
- `compose_route_sequence` (`practice_mission.cpp`) makes one Signal step and
  one Roundabout step.

**Scorers (`uamc_bringup`):**
- `signal_events.route_binding` uses a `set` of edge pairs, and
  `roundabout_events.route_entry` uses `edge in route`, so a repeated pass
  counts as one.
- `route_events.stop_line_events` and `crosswalk_events.hold_short_crosswalk`
  take `min(passes)`.
- `score_intermediate` gives every pass of a crosswalk the same event ID. The
  ledger raises "recorded twice" on that.

**S-17.** The runner makes steps live one after another. A crosswalk or stop
line inside a bypass stretch would go live only after the bypass step ends.

**S-20.** Every entry of a roundabout yields to the one `ring_zone`. Yet
`z_rb1_ring` "serves entry 318 only". The drivable route `start_route` via
342 to 405 enters rb1 twice: at 318 (s 8.22) and at 342 (s 21.25).

**No current task route passes anything twice.** The B1 `course_view.json`
landmarks show one pass of every landmark. The intermediate bypass stretch
`z_bypass_bottom_road` (s 23.65 to 27.45) holds no feature.

## Decision

These choices are settled.

**Visit and key.**
- A visit is one pass of a feature along the planned route, numbered from 1
  in route order for each feature. The feature is the line ID: the signal's
  stop line, a roundabout entry's yield line, a crosswalk, or a stop line.
- Its key is the bare ID for visit 1 and `<id>@<visit>` for later visits.
  Every current verdict ID therefore stays byte-identical. (`#entry` is
  already in use.)
- The scorer has `scorer_core.visit_key`. Mission bindings carry an
  `int visit`, but mission builds no key strings, because nothing reads them.

**Scorer independence.**
- The scorer derives visits itself from the recorded `planned_route`
  (REQ-DEV-03, analysis D-10).
- The recording format does not change, so older recordings stay readable.
  The rescore proves it.

**Scorer identity rule.**
- A feature passed once (before the finish) gets exactly today's event.
- A feature passed more than once gets:
  - per-visit windows;
  - a `feature_id` field. Evaluators use `feature_id` for geometry, and limit
    the truth to the event's window.

**Which scorers judge per visit.**
- `score_intermediate`, and every scorer's stop line events, judge every
  visit.
- `score_signal` and `score_roundabout` keep T1's guard. They judge one task
  built around one feature.

**S-19** is covered by T1 (refuse), T2 (one handler per visit) and T3 (one
verdict per visit), each proven on the two-pass fixtures.

**Fixtures.** Real graph routes on the practice overlay:

| Name | Start | Via | To | Radius | Use |
| --- | --- | --- | --- | --- | --- |
| `SIGNAL_TWICE` | `start_route` | 318, 333, 261 | 330 | 0.25 | Signal passed twice |
| `RING_TWICE` | `start_ring_318` | 318, 333, 321 | 405 | 0.25 | Entry 318 passed twice |
| `VIA_342` | `start_route` | 342 | 405 | 0.411 | Two entries of rb1: 318 and 342 (T5) |

The first two plan only at 0.25 m. The car's 0.411 m radius refuses them (the
1273→1290 movement at node 245 reaches only 0.2526 m). They are unit and
scorer fixtures only.

Their landmark passes (s, rounded to 0.01) and other facts:

- `SIGNAL_TWICE` (length 27.93, 68 edges):
  - `cw_junction_south` 1.04 and 25.44;
  - `sl_junction_south` 1.41 and 25.81 (movement `tl_junction_to_56` both
    times);
  - `sl_ring_318` 8.22;
  - `sl_junction_north` 17.68;
  - `cw_east_road` 20.65;
  - `sl_bottom_road` 23.33.
- `RING_TWICE` (length 26.83, 67 edges):
  - `sl_ring_318` 1.27 (leaves on exit edge 1361) and 25.67 (leaves on 1439);
  - `sl_junction_north` 10.78;
  - `cw_east_road` 13.70;
  - `sl_bottom_road` 16.38;
  - `cw_junction_south` 18.49;
  - `sl_junction_south` 18.91.
- `VIA_342`:
  - `sl_ring_318` 8.22 (entry edge 1374);
  - `sl_ring_342` 21.25 (entry edge 1366).

**Real route tasks** (the distinct `route` values of
`uamc_bringup/test/data/course_task_setup.json`; all at 0.411):

| Key | Start | Via | To | Signal binding | Roundabout binding |
| --- | --- | --- | --- | --- | --- |
| `signal_junction` | `start_route` | 56 | 330 | `sl_junction_south` 1.41, `tl_junction_to_56`, `z_junction_north_exit` | none |
| `roundabout_405` | `start_ring_318` | 318 | 405 | none | `rb1`, `sl_ring_318` 1.25, `z_rb1_ring`, exit 1439 |
| `roundabout_397` | `start_ring_318` | 318 | 397 | none | same, exit 1430 |
| `roundabout_367` | `start_ring_318` | 318 | 367 | none | same, exit 1400 |
| `parking` | `start_bays` | 230 | 226 | none | none |
| `intermediate` | `start_route` | 318, 333 | 227 | `sl_junction_south` 1.41, as above | `rb1`, `sl_ring_318` 8.22, `z_rb1_ring`, exit 1361 |

"None" means the binder returns empty (C++) or raises today's `found 0`
(Python). If a binder gives something other than this table at the base
commit, stop and report.

## Rules

- **Behaviour changes on new data only.** Stop and report on any of these:
  - any change to a current task's behaviour or verdict, including any rescore
    `DIFF`;
  - a change to `course_task_setup_test`;
  - a change to the qual or basic paths;
  - a change to `basic_events.py`, `practice_events.py`, `score_basic`,
    `score_practice` or an archived `.msg`. (A change there would also require
    `./scripts/test-scorer-compat.sh`. It is not needed otherwise.)
- **One commit per ticket**, in the order T1 to T5, with exactly the files
  listed. Fallback: `git revert <commit>`. The step's fallback is to revert to
  the guard alone: revert T5, T4, T3 and T2, in that order, and keep T1.
- **Red first.** Write the ticket's tests, then run them and see the new ones
  fail. A missing function is a compile or import error, and that counts as
  red. Identity tests pass both before and after the edit.
- **Course revision stays `r2`.** If a test fails because the practice
  overlay's sha256 changed (T5), stop and report.
- **Runs.**
  - Every run goes through `./scripts/run-logged.sh` into
    `~/.local/state/uamc/runs/HHMM-B6-<what>.log`.
  - Run one background task per run, with no watcher or polling loops.
  - Never run Gazebo.
  - Builds use `UAMC_BUILD_JOBS=2`, and gates use `--ctest-jobs 2`.
- **Known red:** `route_reference_config_test`.
- **Known flakes:** record these; do not chase them. Run a failing test alone
  once before calling it real.
  - `ekf_synthetic_test` under load;
  - `test_terminal_continuity` and `mission_authority_contract_test` in the
    parallel pass;
  - Basic `stale` and `prohibited` receipt timing;
  - the authority join blip;
  - the recorder missing the perception topics ("Recorder missing, stale or
    blocked").

  The last three are sim-only.
- Skills: `tdd`. No new library API is used, so Context7 is not needed.
- `EVID=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B6`.

## T0. Install, helper scripts and the identity baseline (no commit)

Status: `[x]` (INSTALL `/home/sreer/.cache/uamc-ros-ws/bebf7e00c0ed/install`; logs `1604-B6-T0-build`, `1611-B6-rescore-before`: `total 22`, no `DIFF` against the B3b merged outputs; helper scripts and `compare.sh` (the compare step as a script) in the evidence folder; no commit)

1. Build this worktree's incremental install before any edit:

   ```bash
   cd /home/sreer/projects/uamc-b6
   UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T0-build.log \
     ./scripts/test-ros.sh --incremental --build-only
   ```

   Set `WS` to the path on the log's `Incremental output:` line, and
   `INSTALL=$WS/install`.

2. Write the rescore script:

   ```bash
   mkdir -p $EVID
   sed 's#/home/sreer/projects/uamc-b3b/#/home/sreer/projects/uamc-b6/#' \
     ~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B3b/rescore.sh > $EVID/rescore.sh
   grep -n 'src=' $EVID/rescore.sh
   ```

   It must print `src=/home/sreer/projects/uamc-b6/ros2_ws/src/uamc_bringup`.
   It has no `set -u`; keep it that way.

3. Write `$EVID/mission-test.sh`. It builds incrementally, then runs gtest
   binaries from the build tree, given as `PKG TEST FILTER` triples:

   ```bash
   #!/bin/bash
   # mission-test.sh WS PKG TEST FILTER [PKG TEST FILTER ...]
   ws=$1; shift
   cd /home/sreer/projects/uamc-b6 || exit 1
   UAMC_BUILD_JOBS=2 ./scripts/test-ros.sh --incremental --build-only || exit 1
   unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH
   source /opt/ros/jazzy/setup.bash; source "$ws/install/local_setup.bash"
   status=0
   while [ $# -ge 3 ]; do
     echo "=== $1/$2 $3"; "$ws/build/$1/$2" --gtest_filter="$3" || status=1; shift 3
   done
   exit $status
   ```

4. Write `$EVID/scorer-pytest.sh`. It runs scorer pytest files from source
   against the install, with no build:

   ```bash
   #!/bin/bash
   # scorer-pytest.sh INSTALL FILE [FILE ...]
   install=$1; shift
   unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
   source /opt/ros/jazzy/setup.bash; source "$install/local_setup.bash"
   export PYTHONPATH=/home/sreer/projects/uamc-b6/ros2_ws/src/uamc_bringup:$PYTHONPATH
   cd /home/sreer/projects/uamc-b6/ros2_ws/src/uamc_bringup/test && python3 -m pytest "$@" -q
   ```

5. Score the baseline:

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-rescore-before.log \
     bash $EVID/rescore.sh "$INSTALL" $EVID/before
   for f in ~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B3b/after-merged/*.json; do
     cmp "$f" $EVID/before/$(basename "$f") || echo "DIFF $(basename "$f")"; done
   ```

   Pass: `total 22`, and no `DIFF`. The baseline is `$EVID/before`.

The **compare step**, used by T1, T3 and T5 (`<T>` is the ticket):

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-<T>-rescore.log bash -c '
  bash "$0/rescore.sh" "$1" "$0/after-$2" && same=0 &&
  for f in "$0"/before/*.json; do
    if cmp -s "$f" "$0/after-$2/$(basename "$f")"; then echo "SAME $(basename "$f")"; same=$((same+1));
    else echo "DIFF $(basename "$f")"; fi; done; echo "total 22 same $same"; [ "$same" = 22 ]' \
  "$EVID" "$INSTALL" <T>
```

Pass: `total 22 same 22`.

## T1. The guard: refuse a second visit (mission and scorer)

Status: `[x]` (`eeae798`; red: the two refuse C++ cases and two refuse pytest cases failed (`1612-B6-T1-red`, `1612-B6-T1-red-b`, `1612-B6-T1-red-py`); green `1613-B6-T1-green`, `1613-B6-T1-green-py` (31 passed); `1613-B6-T1-rescore` total 22 same 22; `1614-B6-T1-mission`: only the known red. Deviation: the real roundabout routes bind at s 1.27, not the table's 1.25 (the base binder gives 1.27, as the plan's own `RING_TWICE` landmark list says), so `TheRealRoundaboutRoutesBindAsBefore` expects 1.27) · Kind: behaviour on new data only.

**Files:**
- `ros2_ws/src/uamc_mission/src/route_binding.cpp`;
- `ros2_ws/src/uamc_mission/test/test_stop_target.cpp`;
- `ros2_ws/src/uamc_mission/test/test_roundabout_handler.cpp`;
- `ros2_ws/src/uamc_bringup/uamc_bringup/signal_events.py`;
- `ros2_ws/src/uamc_bringup/uamc_bringup/roundabout_events.py`;
- new `ros2_ws/src/uamc_bringup/test/route_fixtures.py`;
- `ros2_ws/src/uamc_bringup/test/test_signal_events.py`;
- `ros2_ws/src/uamc_bringup/test/test_roundabout_events.py`;
- `ros2_ws/src/uamc_mission/README.md`;
- `ros2_ws/src/uamc_bringup/README.md`.

### Tests first: C++

1. Add this to `test_stop_target.cpp` and to `test_roundabout_handler.cpp`,
   inside the namespace after `kData`. Both already have `kData` and include
   the course headers.

   ```cpp
   // A route by overlay start, via nodes and end; `radius` is the reference's minimum radius.
   struct Fixture { std::string start; std::vector<std::string> via; std::string to; double radius; };
   const Fixture SIGNAL_TWICE{"start_route", {"318", "333", "261"}, "330", 0.25};
   const Fixture RING_TWICE{"start_ring_318", {"318", "333", "321"}, "405", 0.25};
   // The real route tasks (uamc_bringup/test/data/course_task_setup.json).
   const Fixture SIGNAL_JUNCTION{"start_route", {"56"}, "330", 0.411};
   const Fixture ROUNDABOUT_405{"start_ring_318", {"318"}, "405", 0.411};
   const Fixture ROUNDABOUT_397{"start_ring_318", {"318"}, "397", 0.411};
   const Fixture ROUNDABOUT_367{"start_ring_318", {"318"}, "367", 0.411};
   const Fixture INTERMEDIATE{"start_route", {"318", "333"}, "227", 0.411};

   struct Planned {
     std::shared_ptr<const uamc_course::CourseSnapshot> course;
     std::shared_ptr<const uamc_course::ArcLengthPath> path;
     std::vector<uamc_course::EdgeId> edges;
   };
   Planned plan(const Fixture & f)
   {
     Planned p;
     p.course = uamc_course::CourseSnapshot::build(
       uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"),
       uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml"));
     p.path = uamc_course::plan_route_reference(
       *p.course, f.start, f.via, f.to, uamc_course::ReferenceConfig{f.radius, 0.05}, &p.edges);
     return p;
   }
   // The message of the std::invalid_argument `call` throws, or "" when it throws none.
   template<typename F> std::string refusal(F call)
   {
     try {call();} catch (const std::invalid_argument & e) {return e.what();}
     return "";
   }
   ```

   `ReferenceConfig` is the aggregate `{min_radius_m, spacing_m}`, and
   `NodeId` is `std::string`, so this compiles as written.

2. `test_stop_target.cpp`:

   ```cpp
   TEST(SignalRoute, RefusesARouteThatPassesTheSignalTwice)
   {
     const auto p = plan(SIGNAL_TWICE);
     const auto message = refusal([&] {signal_route(*p.course, *p.path, p.edges);});
     EXPECT_NE(message.find("tl_junction"), std::string::npos) << message;
     EXPECT_NE(message.find("2 times"), std::string::npos) << message;
   }

   TEST(SignalRoute, TheRealSignalRoutesBindAsBefore)
   {
     for (const auto & f : {SIGNAL_JUNCTION, INTERMEDIATE}) {
       const auto p = plan(f);
       const auto signal = signal_route(*p.course, *p.path, p.edges);
       ASSERT_TRUE(signal) << f.start;
       EXPECT_EQ(signal->movement_id, "tl_junction_to_56");
       EXPECT_EQ(signal->exit_zone_id, "z_junction_north_exit");
       EXPECT_NEAR(signal->line.route_s_m, 1.41, 0.01);
     }
   }
   ```

3. `test_roundabout_handler.cpp`:

   ```cpp
   TEST(RoundaboutRoute, RefusesARouteThatEntersTheRoundaboutTwice)
   {
     const auto p = plan(RING_TWICE);
     const auto message = refusal([&] {roundabout_route(*p.course, *p.path, p.edges);});
     EXPECT_NE(message.find("rb1"), std::string::npos) << message;
     EXPECT_NE(message.find("2 times"), std::string::npos) << message;
   }

   TEST(RoundaboutRoute, TheRealRoundaboutRoutesBindAsBefore)
   {
     for (const auto & [f, s] : std::vector<std::pair<Fixture, double>>{
         {ROUNDABOUT_405, 1.25}, {ROUNDABOUT_397, 1.25}, {ROUNDABOUT_367, 1.25}, {INTERMEDIATE, 8.22}}) {
       const auto p = plan(f);
       const auto ring = roundabout_route(*p.course, *p.path, p.edges);
       ASSERT_TRUE(ring) << f.to;
       EXPECT_EQ(ring->roundabout_id, "rb1");
       EXPECT_EQ(ring->ring_zone_id, "z_rb1_ring");
       EXPECT_NEAR(ring->line.route_s_m, s, 0.01);
     }
   }
   ```

   Add `#include <utility>` if it is missing.

### Tests first: Python

1. New `test/route_fixtures.py`. The sibling test modules (`basic_smoke.py`)
   are already imported this way:

   ```python
   """Real practice-overlay routes for scorer tests: the task routes and the two-pass fixtures."""
   import json
   from pathlib import Path

   from ament_index_python.packages import get_package_prefix, get_package_share_path

   from uamc_sim.course_world import export_snapshot

   SIGNAL_TWICE = ('start_route', ['318', '333', '261'], '330')
   RING_TWICE = ('start_ring_318', ['318', '333', '321'], '405')
   VIA_342 = ('start_route', ['342'], '405')
   _SETUP = json.loads((Path(__file__).parent / 'data' / 'course_task_setup.json').read_text())
   # The distinct task routes, keyed as in the B6 plan.
   REAL_ROUTES = {
       'signal_junction': ('start_route', ['56'], '330'),
       'roundabout_405': ('start_ring_318', ['318'], '405'),
       'roundabout_397': ('start_ring_318', ['318'], '397'),
       'roundabout_367': ('start_ring_318', ['318'], '367'),
       'parking': ('start_bays', ['230'], '226'),
       'intermediate': ('start_route', ['318', '333'], '227'),
   }


   def setup_routes():
       """The distinct routes course_task_setup.json holds, as (start, via, to)."""
       return {(r['route']['start'], tuple(r['route']['via']), r['route']['to'])
               for r in _SETUP.values() if 'route' in r}


   def route_snapshot(route, min_radius_m=0.411):
       data = get_package_share_path('uamc_course') / 'data'
       return export_snapshot(data / 'Competition_track_graph.graphml',
                              data / 'practice_intermediate_section_overlay.yaml',
                              Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'),
                              route=route, reference={'min_radius_m': min_radius_m, 'spacing_m': 0.05})
   ```

2. `test_signal_events.py`:

   ```python
   from route_fixtures import REAL_ROUTES, SIGNAL_TWICE, route_snapshot, setup_routes


   def test_the_real_routes_are_the_task_setup_routes():
       assert {(s, tuple(v), t) for s, v, t in REAL_ROUTES.values()} == setup_routes()


   def test_route_binding_refuses_a_route_that_passes_the_signal_twice():
       with pytest.raises(ValueError, match=r'tl_junction.*2 times'):
           signal_events.route_binding(route_snapshot(SIGNAL_TWICE, 0.25))


   @pytest.mark.parametrize('name', sorted(REAL_ROUTES))
   def test_route_binding_is_unchanged_on_every_real_route(name):
       snapshot = route_snapshot(REAL_ROUTES[name])
       if name in ('signal_junction', 'intermediate'):
           assert signal_events.route_binding(snapshot) == (
               'sl_junction_south', 'tl_junction', 'tl_junction_to_56', 'z_junction_north_exit')
       else:
           with pytest.raises(ValueError, match='Expected one signal route binding, found 0'):
               signal_events.route_binding(snapshot)
   ```

   If `test_the_real_routes_are_the_task_setup_routes` fails, the setup file
   holds a route this plan does not know. Stop and report.

3. `test_roundabout_events.py`. Add `import pytest` if it is missing.

   ```python
   from route_fixtures import REAL_ROUTES, RING_TWICE, route_snapshot


   def test_route_entry_refuses_a_route_that_enters_the_roundabout_twice():
       with pytest.raises(ValueError, match=r'rb1.*2 times'):
           roundabout_events.route_entry(route_snapshot(RING_TWICE, 0.25))


   @pytest.mark.parametrize('name', sorted(REAL_ROUTES))
   def test_route_entry_is_unchanged_on_every_real_route(name):
       snapshot = route_snapshot(REAL_ROUTES[name])
       if name.startswith('roundabout') or name == 'intermediate':
           roundabout, entry, line = roundabout_events.route_entry(snapshot)
           assert (roundabout['id'], entry['id'], line) == ('rb1', 'rb1_entry_318', 'sl_ring_318')
       else:
           with pytest.raises(ValueError, match='Expected one roundabout entry on the route, found 0'):
               roundabout_events.route_entry(snapshot)
   ```

   If the file imports the module under another name, use that name.

### Edit

1. In `route_binding.cpp`, in the file's anonymous namespace (create one
   after the includes if there is none):

   ```cpp
   // "1.41, 25.81": route positions for a refusal message.
   std::string format_positions(const std::vector<double> & s)
   {
     std::string out;
     for (const double value : s) {
       char buffer[32];
       std::snprintf(buffer, sizeof(buffer), "%.2f", value);
       out += (out.empty() ? "" : ", ") + std::string(buffer);
     }
     return out;
   }

   const uamc_course::StopLine * find_stop_line(const uamc_course::CourseSnapshot & course, const std::string & id)
   {
     for (const auto & line : course.overlay().stop_lines) {if (line.id == id) {return &line;}}
     return nullptr;
   }

   std::size_t count_pairs(const std::vector<uamc_course::EdgeId> & edges, uamc_course::EdgeId from, uamc_course::EdgeId to)
   {
     std::size_t n = 0;
     for (std::size_t i = 0; i + 1 < edges.size(); ++i) {n += edges[i] == from && edges[i + 1] == to;}
     return n;
   }
   ```

   Add `#include <cstdio>`.

2. At the top of `signal_route`, before `std::optional<SignalRoute> selected;`:

   ```cpp
   for (const auto & signal : course.overlay().signals) {
     const auto * stop_line = find_stop_line(course, signal.stop_line);
     if (!stop_line) {continue;}
     const auto line_s = path.s_of_edge_offset(stop_line->edge, stop_line->offset_m);
     std::size_t movements = 0;
     for (const auto & movement : signal.movements) {
       movements += count_pairs(edges, movement.from_edge, movement.to_edge);
     }
     const std::size_t n = std::max(line_s.size(), movements);
     if (n >= 2) {
       throw std::invalid_argument("Route passes signal '" + signal.id + "' " + std::to_string(n) +
         " times (stop line '" + signal.stop_line + "' at s " + format_positions(line_s) +
         "); a route task binds one visit per signal");
     }
   }
   ```

3. At the top of `roundabout_route`, before `selected`:

   ```cpp
   for (const auto & roundabout : course.overlay().roundabouts) {
     std::size_t n = 0;
     std::vector<double> line_s;
     for (const auto & entry : roundabout.entries) {
       n += static_cast<std::size_t>(std::count(edges.begin(), edges.end(), entry.edge));
       for (const auto & line : course.overlay().stop_lines) {
         if (line.edge != entry.edge) {continue;}
         for (const double s : path.s_of_edge_offset(line.edge, line.offset_m)) {line_s.push_back(s);}
       }
     }
     std::sort(line_s.begin(), line_s.end());
     if (n >= 2) {
       throw std::invalid_argument("Route enters roundabout '" + roundabout.id + "' " + std::to_string(n) +
         " times (yield lines at s " + format_positions(line_s) + "); a route task binds one visit per roundabout");
     }
   }
   ```

4. In `signal_events.py`, `route_binding`, insert before `pairs = set(...)`:

   ```python
   route = snapshot['planned_route']
   steps = list(pairwise(route['edges']))
   passes = {item['id']: sorted(item['s']) for item in route['landmarks']}
   for signal in snapshot['signals']:
       line_s = passes.get(signal['stop_line'], [])
       taken = sum(steps.count((m['from_edge'], m['to_edge'])) for m in signal['movements'])
       n = max(len(line_s), taken)
       if n >= 2:
           raise ValueError(f"Route passes signal '{signal['id']}' {n} times (stop line "
                            f"'{signal['stop_line']}' at s {', '.join(f'{s:.2f}' for s in line_s)}); "
                            'the scorer binds one visit per signal')
   ```

5. In `roundabout_events.py`, `route_entry`, insert after `route = ...`:

   ```python
   passes = {item['id']: sorted(item['s']) for item in snapshot['planned_route']['landmarks']}
   for roundabout in snapshot['roundabouts']:
       edges = [entry['edge'] for entry in roundabout['entries']]
       n = sum(route.count(edge) for edge in edges)
       line_s = sorted(s for line in snapshot['stop_lines'] if line['edge'] in edges
                       for s in passes.get(line['id'], []))
       if n >= 2:
           raise ValueError(f"Route enters roundabout '{roundabout['id']}' {n} times (yield lines at s "
                            f"{', '.join(f'{s:.2f}' for s in line_s)}); the scorer binds one visit per roundabout")
   ```

6. READMEs:
   - `uamc_mission/README.md`, "Route tasks (sim only)": at the end of the
     paragraph that starts "`intermediate` (T12, sim only)", add: "A route
     that passes the same signal or roundabout twice is refused at start,
     naming the feature and its route positions (B6 T1)."
   - `uamc_bringup/README.md`, "Sim-only route tasks": at the end of the first
     paragraph, add: "A route that passes the same signal or roundabout twice
     is refused by the scorer, naming the feature and its route positions (B6
     T1)."

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T1-red.log bash $EVID/mission-test.sh "$WS" \
  uamc_mission stop_target_test 'SignalRoute.*' uamc_mission roundabout_handler_test 'RoundaboutRoute.*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T1-red-py.log bash $EVID/scorer-pytest.sh "$INSTALL" \
  test_signal_events.py test_roundabout_events.py
```

**Red:** the two `Refuses...` C++ tests and the two `refuses` pytest cases
fail; everything else passes.

**Green:** after the edit, run the same two commands with log names
`B6-T1-green` and `B6-T1-green-py`; all pass. Then:
- the compare step with `<T>` = `T1`: `total 22 same 22`;
- `UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T1-mission.log ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2`.
  It includes `uamc_bringup`. Pass: only the known red.

Commit: `feat(mission,bringup): refuse a route that visits a signal or roundabout twice (B6 T1)`.

## T2. One handler per visit (mission)

Status: `[x]` (`393858c`; red: build failed on the missing functions (`1620-B6-T2-red`); green `1621-B6-T2-green` (its 9 named cases); `1622-B6-T2-mission`: only the known red, `practice_mission_node_test` and `course_task_setup_test` pass. Deviation: `test_route_steps.cpp` already had a helper function named `kinds`, so it is renamed `kind_names` to let the plan's `namespace kinds` alias stand) · Kind: behaviour on new data only.

**Files:**
- `ros2_ws/src/uamc_mission/include/uamc_mission/route_binding.hpp`;
- `ros2_ws/src/uamc_mission/src/route_binding.cpp`;
- `ros2_ws/src/uamc_mission/include/uamc_mission/route_steps.hpp`;
- `ros2_ws/src/uamc_mission/src/route_steps.cpp`;
- `ros2_ws/src/uamc_mission/src/practice_mission.cpp`;
- `ros2_ws/src/uamc_mission/CMakeLists.txt`;
- `ros2_ws/src/uamc_mission/test/test_stop_target.cpp`;
- `ros2_ws/src/uamc_mission/test/test_roundabout_handler.cpp`;
- `ros2_ws/src/uamc_mission/test/test_yield_handler.cpp`;
- `ros2_ws/src/uamc_mission/test/test_route_steps.cpp`;
- `ros2_ws/src/uamc_mission/README.md`.

### Interface

In `route_binding.hpp`:
- add `int visit{1};` as the last member of `SignalRoute`, `RoundaboutRoute`,
  `CrosswalkRoute` and `StopLineRoute`, with the comment
  `// 1-based pass of this line along the route, in route order`;
- replace the `signal_route` and `roundabout_route` declarations and comments
  with:

```cpp
// Each pass of the route over a signal's stop line, in route order, bound to the movement taken
// after it and that movement's junction-exit zone. Empty when no signal can be bound (as before,
// also when a movement's exit zone is ambiguous). Throws std::invalid_argument when a pass cannot
// be bound: a line pass without a movement after it, or a movement with no junction-exit zone.
std::vector<SignalRoute> signal_routes(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges);

// Each pass of the route over a roundabout entry's yield line, in route order, bound to the ring
// zone. Empty when the route enters no roundabout with a ring zone.
std::vector<RoundaboutRoute> roundabout_routes(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges);

// The signal visit whose evidence the run reads at `route_s`: the first whose exit the car has not
// cleared, else the last. 0 when there is one visit.
std::size_t signal_visit_at(const std::vector<SignalRoute> & visits, double route_s);

// Pairs each line pass with the movement pass that follows it: movement k lies at or after line
// pass k and before line pass k + 1. Throws std::invalid_argument otherwise (a count or order
// mismatch). Both inputs ascending.
std::vector<std::pair<double, double>> pair_passes(
  const std::vector<double> & line_s, const std::vector<double> & movement_s);
```

`route_steps.hpp`: add `#include "uamc_mission/route_binding.hpp"` and
`#include "uamc_mission/stop_target.hpp"`, and:

```cpp
// The steps of every bound visit of a signal, roundabout, crosswalk and stop line, in that order
// (route_sequence sorts them), each line first held short of the crosswalks a hold at it would
// stand on (`hold_short_of_crosswalks`; the bindings' lines are updated in place). `zone_ids` are
// the zones the yield handlers read, in step order, each once.
struct FeatureSteps
{
  std::vector<RouteStep> steps;
  std::vector<std::string> zone_ids;
};
FeatureSteps feature_steps(
  std::vector<SignalRoute> & signals, std::vector<RoundaboutRoute> & roundabouts,
  std::vector<CrosswalkRoute> & crosswalks, std::vector<StopLineRoute> & stop_lines,
  const std::vector<RouteSpan> & crossings, double reach_m);
```

### Tests first

1. `CMakeLists.txt`: after `target_link_libraries(route_steps_test practice_driving)`, add
   `target_compile_definitions(route_steps_test PRIVATE UAMC_COURSE_DATA_DIR="${uamc_course_DIR}/../data")`.

2. `test_route_steps.cpp`:
   - add the includes `uamc_course/graph.hpp`, `uamc_course/overlay.hpp`,
     `uamc_course/reference.hpp` and `uamc_task/task_definition.hpp`;
   - add `const std::string kData = UAMC_COURSE_DATA_DIR;`;
   - copy T1's `Fixture`, `SIGNAL_TWICE`, `INTERMEDIATE`, `Planned` and
     `plan` block;
   - add the following:

   ```cpp
   constexpr double kReach = 0.15 + 0.30 + 0.22 + 0.10;  // route margin, front, stop target, rear
   namespace kinds = uamc::task::handler_kind;

   std::vector<RouteStep> intermediate_sequence(const Planned & p, std::vector<std::string> * zones)
   {
     auto signals = signal_routes(*p.course, *p.path, p.edges);
     auto rings = roundabout_routes(*p.course, *p.path, p.edges);
     auto crosswalks = crosswalk_routes(*p.course, *p.path);
     auto stops = stop_line_routes(*p.course, *p.path);
     auto built = feature_steps(signals, rings, crosswalks, stops, crosswalk_spans(*p.course, *p.path), kReach);
     *zones = built.zone_ids;
     return route_sequence({kinds::Crosswalk, kinds::Signal, kinds::Roundabout, kinds::Bypass,
       kinds::Parking, kinds::StopLine}, built.steps);
   }

   void expect_steps(const std::vector<RouteStep> & got,
     const std::vector<std::tuple<std::string, std::size_t, double>> & want)
   {
     ASSERT_EQ(got.size(), want.size());
     for (std::size_t i = 0; i < want.size(); ++i) {
       EXPECT_EQ(got[i].kind, std::get<0>(want[i])) << i;
       EXPECT_EQ(got[i].binding, std::get<1>(want[i])) << i;
       EXPECT_NEAR(got[i].s_m, std::get<2>(want[i]), 0.01) << i;
     }
   }

   TEST(FeatureSteps, TheIntermediateRouteComposesTheSameStepsAsBefore)
   {
     std::vector<std::string> zones;
     expect_steps(intermediate_sequence(plan(INTERMEDIATE), &zones), {
       {kinds::Crosswalk, 0, 1.04}, {kinds::Signal, 0, 1.41}, {kinds::Roundabout, 0, 8.22},
       {kinds::StopLine, 0, 17.68}, {kinds::Crosswalk, 1, 20.45}, {kinds::StopLine, 1, 23.13},
       {kinds::Crosswalk, 2, 30.47}});
     EXPECT_EQ(zones, (std::vector<std::string>{"z_rb1_ring", "z_cw_junction_south", "z_cw_east_road",
       "z_cw_bottom_road", "z_junction_north_conflict", "z_bottom_road_conflict"}));
   }

   TEST(FeatureSteps, ATwoPassRouteHasOneStepPerVisitInRouteOrder)
   {
     std::vector<std::string> zones;
     expect_steps(intermediate_sequence(plan(SIGNAL_TWICE), &zones), {
       {kinds::Crosswalk, 0, 1.04}, {kinds::Signal, 0, 1.41}, {kinds::Roundabout, 0, 8.22},
       {kinds::StopLine, 0, 17.68}, {kinds::Crosswalk, 1, 20.65}, {kinds::StopLine, 1, 23.33},
       {kinds::Crosswalk, 2, 25.44}, {kinds::Signal, 1, 25.81}});
     EXPECT_EQ(zones, (std::vector<std::string>{"z_rb1_ring", "z_cw_junction_south", "z_cw_east_road",
       "z_junction_north_conflict", "z_bottom_road_conflict"}));
   }
   ```

   `kinds::X` are `const char *`. The tuple's first element is `std::string`,
   so the literals convert.

3. `test_stop_target.cpp`:
   - Rename every `signal_route(` call to `signal_routes(` and adapt it. In
     `SelectsTheAssignedMovementAndItsExitZoneFromTheRoute` and T1's
     `TheRealSignalRoutesBindAsBefore`, use `const auto all = signal_routes(...);
     ASSERT_EQ(all.size(), 1U); const auto * signal = &all[0];` and keep the
     assertions. Add `EXPECT_EQ(signal->visit, 1);`.
   - Delete T1's `SignalRoute.RefusesARouteThatPassesTheSignalTwice`.
   - Add:

   ```cpp
   TEST(PairPasses, EachLinePassTakesTheFirstMovementAfterIt)
   {
     const auto pairs = pair_passes({1.4, 25.8}, {2.0, 26.4});
     ASSERT_EQ(pairs.size(), 2U);
     EXPECT_EQ(pairs[0], std::make_pair(1.4, 2.0));
     EXPECT_EQ(pairs[1], std::make_pair(25.8, 26.4));
   }

   TEST(PairPasses, ALinePassWithoutAMovementIsRefused)
   {
     EXPECT_THROW(pair_passes({1.4, 25.8}, {2.0}), std::invalid_argument);
     EXPECT_THROW(pair_passes({1.4}, {2.0, 26.4}), std::invalid_argument);
     EXPECT_THROW(pair_passes({1.4, 25.8}, {26.0, 26.4}), std::invalid_argument);  // none after 1.4 before 25.8
   }

   TEST(SignalRoutes, BindsEachPassOfATwoPassRouteInRouteOrder)
   {
     const auto p = plan(SIGNAL_TWICE);
     const auto all = signal_routes(*p.course, *p.path, p.edges);
     ASSERT_EQ(all.size(), 2U);
     EXPECT_EQ(all[0].visit, 1);
     EXPECT_EQ(all[1].visit, 2);
     EXPECT_NEAR(all[0].line.route_s_m, 1.41, 0.01);
     EXPECT_NEAR(all[1].line.route_s_m, 25.81, 0.01);
     for (const auto & visit : all) {
       EXPECT_EQ(visit.signal_id, "tl_junction");
       EXPECT_EQ(visit.movement_id, "tl_junction_to_56");
       EXPECT_EQ(visit.exit_zone_id, "z_junction_north_exit");
     }
     EXPECT_GT(all[1].exit_clear_s_m, 25.81);
   }

   TEST(SignalRoutes, TheVisitReadIsTheFirstNotYetCleared)
   {
     const auto p = plan(SIGNAL_TWICE);
     const auto all = signal_routes(*p.course, *p.path, p.edges);
     ASSERT_EQ(all.size(), 2U);
     EXPECT_EQ(signal_visit_at(all, 1.41), 0U);
     EXPECT_EQ(signal_visit_at(all, all[0].exit_clear_s_m + 0.01), 1U);
     EXPECT_EQ(signal_visit_at(all, 27.9), 1U);
     const std::vector<SignalRoute> one{all[0]};
     EXPECT_EQ(signal_visit_at(one, 0.0), 0U);
     EXPECT_EQ(signal_visit_at(one, 27.9), 0U);
   }
   ```

4. `test_roundabout_handler.cpp`:
   - Rename `roundabout_route(` to `roundabout_routes(`. In the existing test
     and in T1's `TheRealRoundaboutRoutesBindAsBefore`, use
     `const auto all = roundabout_routes(...); ASSERT_EQ(all.size(), 1U);`
     and assert on `all[0]`, plus `EXPECT_EQ(all[0].visit, 1);`. The existing
     "never enters the ring" check becomes `EXPECT_TRUE(roundabout_routes(...).empty())`.
   - Delete T1's `RoundaboutRoute.RefusesARouteThatEntersTheRoundaboutTwice`.
   - Add:

   ```cpp
   TEST(RoundaboutRoutes, BindsEachEntryPassOfATwoPassRouteInRouteOrder)
   {
     const auto p = plan(RING_TWICE);
     const auto all = roundabout_routes(*p.course, *p.path, p.edges);
     ASSERT_EQ(all.size(), 2U);
     EXPECT_EQ(all[0].visit, 1);
     EXPECT_EQ(all[1].visit, 2);
     EXPECT_NEAR(all[0].line.route_s_m, 1.27, 0.01);
     EXPECT_NEAR(all[1].line.route_s_m, 25.67, 0.01);
     for (const auto & visit : all) {
       EXPECT_EQ(visit.roundabout_id, "rb1");
       EXPECT_EQ(visit.ring_zone_id, "z_rb1_ring");
     }
   }
   ```

5. `test_yield_handler.cpp`: copy T1's fixture block, then add:

   ```cpp
   TEST(CrosswalkRoute, EachPassOfARepeatedCrosswalkIsItsOwnVisit)
   {
     const auto p = plan(SIGNAL_TWICE);
     std::vector<std::pair<double, int>> south;
     for (const auto & crossing : crosswalk_routes(*p.course, *p.path)) {
       if (crossing.crosswalk_id == "cw_junction_south") {
         south.emplace_back(crossing.line.route_s_m, crossing.visit);
       } else {
         EXPECT_EQ(crossing.visit, 1) << crossing.crosswalk_id;
       }
     }
     ASSERT_EQ(south.size(), 2U);
     EXPECT_NEAR(south[0].first, 1.04, 0.01);
     EXPECT_EQ(south[0].second, 1);
     EXPECT_NEAR(south[1].first, 25.44, 0.01);
     EXPECT_EQ(south[1].second, 2);
   }
   ```

   If `kData` is declared after the point where the block goes, put the block
   after `kData`.

### Edit

1. `route_binding.cpp`:
   - Keep T1's helpers. Delete T1's two guard loops along with the old
     `signal_route` and `roundabout_route`.
   - Add:

   ```cpp
   std::vector<std::pair<double, double>> pair_passes(
     const std::vector<double> & line_s, const std::vector<double> & movement_s)
   {
     if (line_s.size() != movement_s.size()) {
       throw std::invalid_argument("Signal line passes at s " + format_positions(line_s) +
         " do not match the movements taken at s " + format_positions(movement_s));
     }
     std::vector<std::pair<double, double>> pairs;
     for (std::size_t k = 0; k < line_s.size(); ++k) {
       const bool before_next = k + 1 == line_s.size() || movement_s[k] < line_s[k + 1];
       if (movement_s[k] < line_s[k] || !before_next) {
         throw std::invalid_argument("Signal line pass at s " + format_positions({line_s[k]}) +
           " has no movement after it");
       }
       pairs.emplace_back(line_s[k], movement_s[k]);
     }
     return pairs;
   }

   std::vector<SignalRoute> signal_routes(
     const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
     const std::vector<uamc_course::EdgeId> & edges)
   {
     std::vector<SignalRoute> result;
     for (const auto & signal : course.overlay().signals) {
       const auto first = expected_stop_ahead(course, path, signal.stop_line, 0.0);
       if (!first || first->rule != uamc_course::StopRule::Signal) {continue;}
       const auto * stop_line = find_stop_line(course, signal.stop_line);
       const auto line_s = path.s_of_edge_offset(stop_line->edge, stop_line->offset_m);
       // Each movement pass: where the route enters the movement's outbound edge.
       std::vector<std::pair<double, const uamc_course::SignalMovement *>> taken;
       for (const auto & movement : signal.movements) {
         const auto n = count_pairs(edges, movement.from_edge, movement.to_edge);
         if (n == 0) {continue;}
         const auto to_s = path.s_of_edge_offset(movement.to_edge, 0.0);
         if (to_s.size() != n) {
           throw std::invalid_argument("Route reaches the outbound edge of movement '" + movement.id +
             "' other than through the movement");
         }
         for (const double s : to_s) {taken.emplace_back(s, &movement);}
       }
       if (taken.empty()) {continue;}  // as before: a line passed with no movement taken is not bound
       std::sort(taken.begin(), taken.end(), [](const auto & a, const auto & b) {return a.first < b.first;});
       std::vector<double> movement_s;
       for (const auto & item : taken) {movement_s.push_back(item.first);}
       const auto pairs = pair_passes(line_s, movement_s);
       for (std::size_t k = 0; k < pairs.size(); ++k) {
         const auto & movement = *taken[k].second;
         const auto line = expected_stop_ahead(course, path, signal.stop_line, pairs[k].first);
         if (!line || std::abs(line->route_s_m - pairs[k].first) > 1e-6) {
           throw std::logic_error("expected_stop_ahead did not return the line pass it was given");
         }
         const auto no_exit = std::invalid_argument("Route passes signal '" + signal.id + "' at s " +
           format_positions({line->route_s_m}) + " on movement '" + movement.id +
           "', which has no junction exit zone");
         const uamc_course::Zone * exit = nullptr;
         for (const auto & zone : course.overlay().zones) {
           if (zone.kind != "junction_exit" ||
             std::find(zone.edges.begin(), zone.edges.end(), movement.to_edge) == zone.edges.end())
           {
             continue;
           }
           if (exit) {return {};}  // ambiguous, as before
           exit = &zone;
         }
         if (!exit || exit->polygon.empty()) {throw no_exit;}
         const auto span = std::find_if(path.spans().begin(), path.spans().end(),
           [&](const auto & candidate) {
             return candidate.edge == movement.to_edge && candidate.s_end > line->route_s_m;
           });
         if (span == path.spans().end()) {throw no_exit;}
         double clear_s = span->s_begin;
         for (const auto & point : exit->polygon) {
           clear_s = std::max(clear_s, path.project(point.x, point.y, span->s_begin, span->s_end).s);
         }
         result.push_back(SignalRoute{*line, signal.id, movement.id, exit->id, clear_s, static_cast<int>(k + 1)});
       }
     }
     std::sort(result.begin(), result.end(),
       [](const auto & a, const auto & b) {return a.line.route_s_m < b.line.route_s_m;});
     return result;
   }
   ```

   `uamc_course::SignalMovement` is the movement type (`overlay.hpp`). If the
   `logic_error` fires in a test, stop and report.

   ```cpp
   std::vector<RoundaboutRoute> roundabout_routes(
     const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
     const std::vector<uamc_course::EdgeId> & edges)
   {
     std::vector<RoundaboutRoute> result;
     for (const auto & roundabout : course.overlay().roundabouts) {
       if (roundabout.ring_zone.empty()) {continue;}
       for (const auto & entry : roundabout.entries) {
         if (std::find(edges.begin(), edges.end(), entry.edge) == edges.end()) {continue;}
         for (const auto & stop_line : course.overlay().stop_lines) {
           if (stop_line.edge != entry.edge) {continue;}
           int visit = 0;
           for (const double s : path.s_of_edge_offset(stop_line.edge, stop_line.offset_m)) {
             const auto line = expected_stop_ahead(course, path, stop_line.id, s);
             if (!line || line->rule != uamc_course::StopRule::Yield) {continue;}
             result.push_back(RoundaboutRoute{*line, roundabout.id, roundabout.ring_zone, ++visit});
           }
         }
       }
     }
     std::sort(result.begin(), result.end(),
       [](const auto & a, const auto & b) {return a.line.route_s_m < b.line.route_s_m;});
     return result;
   }

   std::size_t signal_visit_at(const std::vector<SignalRoute> & visits, double route_s)
   {
     for (std::size_t i = 0; i + 1 < visits.size(); ++i) {
       if (route_s < visits[i].exit_clear_s_m) {return i;}
     }
     return visits.empty() ? 0 : visits.size() - 1;
   }
   ```

   - `crosswalk_routes` and `stop_line_routes`: in the loop over
     `s_of_edge_offset` passes, set `visit` to 1 for the first pass of each ID
     and add one per later pass. Use an `int visit = 0;` declared just before
     that inner loop and `++visit` in the push.

2. `route_steps.cpp`: add `feature_steps`. Its body is the four feature loops
   moved from `compose_route_sequence` (`practice_mission.cpp`, the
   `if (signal_binding_)` through the stop line `for`), rewritten as:

   ```cpp
   FeatureSteps feature_steps(
     std::vector<SignalRoute> & signals, std::vector<RoundaboutRoute> & roundabouts,
     std::vector<CrosswalkRoute> & crosswalks, std::vector<StopLineRoute> & stop_lines,
     const std::vector<RouteSpan> & crossings, double reach_m)
   {
     namespace kinds = uamc::task::handler_kind;
     FeatureSteps out;
     const auto hold_short = [&](ExpectedStop & line) {
         line = hold_short_of_crosswalks(line, crossings, reach_m);
         return line.hold_s_m();
       };
     const auto zone = [&](const std::string & id) {
         if (std::find(out.zone_ids.begin(), out.zone_ids.end(), id) == out.zone_ids.end()) {
           out.zone_ids.push_back(id);
         }
       };
     for (std::size_t i = 0; i < signals.size(); ++i) {
       const double hold_s = hold_short(signals[i].line);
       out.steps.push_back({kinds::Signal, i, signals[i].line.route_s_m, hold_s});
     }
     for (std::size_t i = 0; i < roundabouts.size(); ++i) {
       const double hold_s = hold_short(roundabouts[i].line);
       out.steps.push_back({kinds::Roundabout, i, roundabouts[i].line.route_s_m, hold_s});
       zone(roundabouts[i].ring_zone_id);
     }
     for (std::size_t i = 0; i < crosswalks.size(); ++i) {
       const double hold_s = hold_short(crosswalks[i].line);
       out.steps.push_back({kinds::Crosswalk, i, crosswalks[i].line.route_s_m, hold_s});
       zone(crosswalks[i].zone_id);
     }
     for (std::size_t i = 0; i < stop_lines.size(); ++i) {
       const double hold_s = hold_short(stop_lines[i].line);
       out.steps.push_back({kinds::StopLine, i, stop_lines[i].line.route_s_m, hold_s});
       zone(stop_lines[i].zone_id);
     }
     return out;
   }
   ```

   Add the includes `<algorithm>` and `uamc_task/task_definition.hpp`.

3. `practice_mission.cpp`:
   - The members (near line 1279):
     `std::vector<SignalRoute> signal_bindings_;` and
     `std::vector<RoundaboutRoute> roundabout_bindings_;` replace the two
     `std::optional` members.
   - The constructor (near line 132):
     `signal_bindings_ = signal_routes(...)` and
     `roundabout_bindings_ = roundabout_routes(...)`. The refusal condition
     becomes `(signal_rules && signal_bindings_.empty()) || (roundabout_rules
     && roundabout_bindings_.empty())`, with the message unchanged.
   - `compose_route_sequence`: replace the four feature blocks with:

     ```cpp
     auto features = feature_steps(signal_bindings_, roundabout_bindings_, crosswalk_bindings_,
       stop_line_bindings_, crosswalks, reach_m);
     std::vector<RouteStep> steps = std::move(features.steps);
     yield_zone_ids_ = std::move(features.zone_ids);
     ```

     Delete the `hold_short` lambda there, and keep `crosswalks` and
     `reach_m`. The Bypass, Parking and RouteFinish blocks stay as they are.
   - The factory (near lines 695 and 711): in the Roundabout branch use
     `const auto & ring = roundabout_bindings_.at(route_sequence_[step].binding);`
     and `ring.line` and `ring.ring_zone_id`. In the Signal branch use
     `const auto & bound = signal_bindings_.at(route_sequence_[step].binding);`
     and `bound.line` and `bound.exit_clear_s_m`.
   - `drive_route` (near line 1002):

     ```cpp
     if (!signal_bindings_.empty() && signals_.value && zones_.value) {
       const auto & bound =
         signal_bindings_[signal_visit_at(signal_bindings_, cursor ? cursor->route_s_m : 0.0)];
       const auto signal = signal_observations(*signals_.value, *zones_.value,
         bound.signal_id, bound.movement_id, bound.exit_zone_id);
     ```

     The four `evidence.` assignments are unchanged. If `cursor` is not in
     scope there, stop and report.
   - Any other `signal_binding_` or `roundabout_binding_` use: grep for both
     names. Every remaining use must be one of the above; if not, stop and
     report.

4. README, "Route tasks (sim only)":
   - Replace T1's sentence with: "Every pass of a signal, roundabout entry,
     crosswalk or stop line is its own visit, with its own binding and handler,
     in route order (B6). The run reads the signal evidence of the first visit
     whose exit is not yet cleared. A pass that cannot be bound is refused at
     start, named with its route position."
   - In the same paragraph, `signal_route` and `roundabout_route` become
     `signal_routes` and `roundabout_routes`.

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T2-red.log bash $EVID/mission-test.sh "$WS" \
  uamc_mission stop_target_test 'PairPasses.*:SignalRoute*' \
  uamc_mission roundabout_handler_test 'RoundaboutRoute*' \
  uamc_mission yield_handler_test 'CrosswalkRoute.*' \
  uamc_mission route_steps_test 'FeatureSteps.*'
```

**Red:** the build fails (missing functions).

**Green:** after the edit, run the same command as `B6-T2-green`; all pass.
Then run
`UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T2-mission.log ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2`.
Pass: only the known red. `practice_mission_node_test` and
`course_task_setup_test` must pass.

There is no rescore, because no scorer changes. The scorer still refuses a
repeat (T1) until T3. That is expected.

Commit: `feat(mission): one binding and one handler per visit of a signal or roundabout (B6 T2)`.

## T3. One verdict per visit (scorers)

Status: `[x]` (`9aeaa9c`; red: 22 new cases failed (`1627-B6-T3-red`); green `1628-B6-T3-green` 122 passed; `1628-B6-T3-rescore` total 22 same 22; `1629-B6-T3-bringup`: only the known red, `course_task_setup_test` passes) · Kind: behaviour on new data only, identity-checked by the
rescore.

**Files:**
- `ros2_ws/src/uamc_bringup/uamc_bringup/`: `scorer_core.py`,
  `signal_events.py`, `roundabout_events.py`, `route_events.py`,
  `crosswalk_events.py`;
- `ros2_ws/src/uamc_bringup/scripts/score_intermediate`;
- `ros2_ws/src/uamc_bringup/test/`: `test_scorer_core.py`,
  `test_signal_events.py`, `test_roundabout_events.py`,
  `test_route_events.py`, `test_crosswalk_events.py`;
- `ros2_ws/src/uamc_bringup/README.md`.

### Tests first

1. `test_scorer_core.py`:

   ```python
   def test_the_first_visit_keeps_the_feature_id_and_later_ones_are_numbered():
       assert core.visit_key('sl', 1) == 'sl'
       assert core.visit_key('sl', 2) == 'sl@2'
   ```

   Use the module alias the file already uses for `scorer_core`.

2. `test_signal_events.py`:

   ```python
   def test_route_bindings_bind_each_pass_of_a_two_pass_route():
       found = signal_events.route_bindings(route_snapshot(SIGNAL_TWICE, 0.25))
       assert [b['key'] for b in found] == ['sl_junction_south', 'sl_junction_south@2']
       assert [b['visit'] for b in found] == [1, 2]
       assert [b['movement_id'] for b in found] == ['tl_junction_to_56'] * 2
       assert found[0]['s'] == pytest.approx(1.41, abs=0.01)
       assert found[1]['s'] == pytest.approx(25.81, abs=0.01)


   @pytest.mark.parametrize('name', sorted(REAL_ROUTES))
   def test_route_bindings_on_every_real_route_are_one_visit_as_before(name):
       snapshot = route_snapshot(REAL_ROUTES[name])
       if name in ('signal_junction', 'intermediate'):
           (only,) = signal_events.route_bindings(snapshot)
           assert (only['line_id'], only['signal_id'], only['movement_id'], only['exit_zone_id']) == \
               signal_events.route_binding(snapshot)
           assert (only['key'], only['visit']) == ('sl_junction_south', 1)
       else:
           with pytest.raises(ValueError, match='Expected one signal route binding, found 0'):
               signal_events.route_bindings(snapshot)


   def test_a_later_visit_is_judged_only_in_its_own_window():
       # The car crossed the line (y 1) once, at t 2, and the recording ends: visit 2's window
       # [3, 5] holds no truth, so the missing second pass fails.
       crossed = recording([truth(1.0, 0.5), truth(2.0, 0.9)])
       later = {'id': 'line@2', 'feature_id': 'line', 'kind': 'signal_junction', 'cross_required': True,
                'start_s': 3.0, 'result_s': 5.0}
       verdict = core.evaluate_events([later], crossed).verdict()
       assert verdict['events']['line@2']['checks']['front_crossed'] is False
       first = {'id': 'line', 'kind': 'signal_junction', 'cross_required': True}
       assert core.evaluate_events([first], crossed).verdict()['events']['line']['checks']['front_crossed']
   ```

3. `test_roundabout_events.py`:

   ```python
   def test_route_entries_bind_each_entry_pass_with_its_own_exit():
       found = roundabout_events.route_entries(route_snapshot(RING_TWICE, 0.25))
       assert [e['key'] for e in found] == ['sl_ring_318', 'sl_ring_318@2']
       assert [e['exit_edge'] for e in found] == [1361, 1439]
       assert [e['zone_id'] for e in found] == ['z_rb1_ring'] * 2
       assert found[1]['s'] == pytest.approx(25.67, abs=0.01)


   @pytest.mark.parametrize('name', sorted(REAL_ROUTES))
   def test_route_entries_on_every_real_route_are_one_visit_as_before(name):
       snapshot = route_snapshot(REAL_ROUTES[name])
       if name.startswith('roundabout') or name == 'intermediate':
           (only,) = roundabout_events.route_entries(snapshot)
           roundabout, entry, line = roundabout_events.route_entry(snapshot)
           assert (only['roundabout']['id'], only['entry']['id'], only['line_id'], only['visit']) == \
               (roundabout['id'], entry['id'], line, 1)
           assert only['exit_edge'] == {'roundabout_405': 1439, 'roundabout_397': 1430,
                                        'roundabout_367': 1400, 'intermediate': 1361}[name]
       else:
           with pytest.raises(ValueError, match='Expected one roundabout entry on the route, found 0'):
               roundabout_events.route_entries(snapshot)


   def test_a_later_visit_on_the_wrong_exit_fails_and_the_first_still_passes():
       truth = [pose(t / 2, 0.25 * (t / 2)) for t in range(0, 41)]
       edges = [edge(0.5, '1374'), edge(3.9, '1361'), edge(10.5, '1374'), edge(13.9, '1361')]
       recording = line_recording(truth, [zones(1.9, 1), zones(11.9, 1)], edges)
       first = event(id='line', feature_id='line', crossed_s=2.0, start_s=0.0, result_s=10.0,
                     exit_edge=1361, other_exit_edges=[1439, 1430, 1400])
       second = event(id='line@2', feature_id='line', crossed_s=12.0, start_s=10.0, result_s=20.0,
                      exit_edge=1439, other_exit_edges=[1361, 1430, 1400])
       verdict = core.evaluate_events([first, second], recording).verdict()['events']
       assert verdict['line']['checks']['left_on_assigned_exit'] is True
       assert verdict['line@2']['checks']['left_on_assigned_exit'] is False
   ```

   `/sim/route_truth` edge IDs are strings in this file's helpers, and
   `exit_edge` is compared as `str`. Keep the helpers' types.

4. `test_route_events.py`:

   ```python
   def test_visit_windows_split_the_run_at_each_later_pass():
       rec = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 21)]))
       assert events.visit_windows(rec, [3.0], 0.0, 20.0) == [(0.0, 20.0)]
       assert events.visit_windows(rec, [3.0, 8.0], 0.0, 20.0) == [(0.0, 12), (12, 20.0)]
       short = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 11)]))
       assert events.visit_windows(short, [3.0, 8.0], 0.0, 20.0) == [(0.0, 20.0), (20.0, 20.0)]


   def test_each_pass_of_a_repeated_stop_line_is_its_own_event():
       rec = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 21)]))
       rec.scene['snapshot']['planned_route']['landmarks'] = [{'id': 'sl', 's': [3.0, 8.0]}]
       found = events.stop_line_events(rec, {'start_s': 0.0, 'result_s': 20.0})
       assert [(e['id'], e['feature_id'], e['start_s'], e['result_s'], e['route_s_m']) for e in found] == [
           ('sl', 'sl', 2, 8, 3.0), ('sl@2', 'sl', 12, 18, 8.0)]


   def test_a_line_passed_once_keeps_todays_event():
       rec = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 21)]))
       rec.scene['snapshot']['planned_route']['landmarks'] = [{'id': 'sl', 's': [5.0]}]
       (only,) = events.stop_line_events(rec, {'start_s': 0.0, 'result_s': 20.0})
       assert only['id'] == 'sl' and 'feature_id' not in only


   def test_a_stop_line_beyond_the_finish_is_not_an_event():
       rec = recording(drive([(t, 0.0, 0.5 * t) for t in range(0, 21)]))
       rec.scene['snapshot']['planned_route']['landmarks'] = [{'id': 'sl', 's': [3.0, 8.0]}]
       found = events.stop_line_events(rec, {'start_s': 0.0, 'result_s': 20.0}, finish_s=5.0)
       assert [e['id'] for e in found] == ['sl'] and 'feature_id' not in found[0]


   def test_score_intermediate_lists_every_visit_in_route_order():
       from route_fixtures import SIGNAL_TWICE, route_snapshot
       scorer = intermediate_scorer()
       snapshot = route_snapshot(SIGNAL_TWICE, 0.25)
       rows = [(round(s, 2), kind, key, visit) for s, kind, key, _, visit in
               scorer.route_visit_events(snapshot, snapshot['planned_route']['length_m'])]
       assert rows == [
           (1.04, 'route_crosswalk', 'cw_junction_south', 1), (1.41, 'signal_junction', 'sl_junction_south', 1),
           (8.22, 'roundabout', 'sl_ring_318', 1), (17.68, 'route_stop_line', 'sl_junction_north', 1),
           (20.65, 'route_crosswalk', 'cw_east_road', 1), (23.33, 'route_stop_line', 'sl_bottom_road', 1),
           (25.44, 'route_crosswalk', 'cw_junction_south@2', 2),
           (25.81, 'signal_junction', 'sl_junction_south@2', 2)]
       assert [row[2] for row in scorer.route_visit_events(snapshot, 20.0)] == [
           'cw_junction_south', 'sl_junction_south', 'sl_ring_318', 'sl_junction_north']
   ```

5. `test_crosswalk_events.py`:

   ```python
   def test_the_hold_short_crosswalk_of_a_later_pass_is_found_at_that_pass():
       snapshot = {'planned_route': {'landmarks': [{'id': 'line', 's': [1.43, 9.43]}, {'id': 'late', 's': [9.04]}]},
                   'crosswalks': [{'id': 'late', 'length_m': 0.35}]}
       assert events.hold_short_crosswalk(snapshot, 'line', REACH, s=9.43) == 'late'
       assert events.hold_short_crosswalk(snapshot, 'line', REACH) is None
   ```

### Edit

1. `scorer_core.py`, next to `route_rules`:

   ```python
   def visit_key(feature_id, visit):
       """The ledger key of one visit (1-based pass along the planned route) of a course feature: its
       overlay ID for the first visit, so a route that passes each feature once keeps its keys, and
       `<id>@<visit>` for each later one."""
       return feature_id if visit == 1 else f'{feature_id}@{visit}'
   ```

2. `signal_events.py`. Import `visit_key` from `scorer_core`, then add after
   `route_binding`:

   ```python
   def route_bindings(snapshot):
       """Each pass of the planned route over a signal's stop line, in route order, bound to the
       movement taken after it and its junction exit zone: dicts with key, visit, line_id, signal_id,
       movement_id, exit_zone_id and s. Line passes and movement passes are paired in route order."""
       route = snapshot['planned_route']
       steps = list(pairwise(route['edges']))
       passes = {item['id']: sorted(item['s']) for item in route['landmarks']}
       found = []
       for signal in snapshot['signals']:
           line_s = passes.get(signal['stop_line'], [])
           taken = [movement for pair in steps for movement in signal['movements']
                    if pair == (movement['from_edge'], movement['to_edge'])]
           if not line_s or not taken:
               continue
           if len(line_s) != len(taken):
               raise ValueError(f"Signal '{signal['id']}': stop line passes at s "
                                f"{', '.join(f'{s:.2f}' for s in line_s)} do not match {len(taken)} movements taken")
           for visit, (s, movement) in enumerate(zip(line_s, taken), 1):
               zones = [zone for zone in snapshot['zones']
                        if zone['kind'] == 'junction_exit' and movement['to_edge'] in zone['edges']]
               if len(zones) != 1:
                   raise ValueError(f'Expected one signal route binding, found {len(zones)}')
               found.append({'key': visit_key(signal['stop_line'], visit), 'visit': visit,
                             'line_id': signal['stop_line'], 'signal_id': signal['id'],
                             'movement_id': movement['id'], 'exit_zone_id': zones[0]['id'], 's': s})
       if not found:
           raise ValueError('Expected one signal route binding, found 0')
       return sorted(found, key=lambda binding: binding['s'])
   ```

   In `signal_junction`:
   - after `event_id = event['id']`, add
     `feature = event.get('feature_id', event_id)`;
   - use `feature` in `recording.scene['index']['stop_lines'][...]`;
   - after `truth = sorted(...)`, add:

   ```python
   if 'feature_id' in event:
       truth = [s for s in truth if event.get('start_s', -math.inf) <= s[0] <= event.get('result_s', math.inf)]
   ```

3. `roundabout_events.py`. Import `visit_key` from `scorer_core`, then add
   after `route_entry`:

   ```python
   def route_entries(snapshot):
       """Each pass of the planned route over a roundabout entry's yield line, in route order: dicts
       with key, visit (per yield line), roundabout, entry, line_id, zone_id, exit_edge (the first ring
       exit after that entry), other_exit_edges and s."""
       route = snapshot['planned_route']['edges']
       passes = {item['id']: sorted(item['s']) for item in snapshot['planned_route']['landmarks']}
       found = []
       for roundabout in snapshot['roundabouts']:
           exits = [port['edge'] for port in roundabout['exits']]
           for entry in roundabout['entries']:
               indices = [index for index, edge in enumerate(route) if edge == entry['edge']]
               if not indices:
                   continue
               lines = [line['id'] for line in snapshot['stop_lines']
                        if line['edge'] == entry['edge'] and line['kind'] == 'yield']
               if len(lines) != 1:
                   raise ValueError(f'Expected one yield line on the entry edge, found {len(lines)}')
               line_s = passes.get(lines[0], [])
               if len(line_s) != len(indices):
                   raise ValueError(f"Entry '{entry['id']}' is driven {len(indices)} times but its yield line "
                                    f"is passed {len(line_s)} times")
               for visit, (index, s) in enumerate(zip(indices, line_s), 1):
                   taken = next((edge for edge in route[index + 1:] if edge in exits), None)
                   if taken is None:
                       raise ValueError('The planned route leaves the ring on no exit')
                   found.append({'key': visit_key(lines[0], visit), 'visit': visit, 'roundabout': roundabout,
                                 'entry': entry, 'line_id': lines[0], 'zone_id': roundabout['ring_zone'],
                                 'exit_edge': taken, 'other_exit_edges': [e for e in exits if e != taken], 's': s})
       if not found:
           raise ValueError('Expected one roundabout entry on the route, found 0')
       return sorted(found, key=lambda item: item['s'])
   ```

   `roundabout` evaluator: no change. It passes the event to
   `signal_junction`, which now reads `feature_id`.

4. `route_events.py`:
   - Import `visit_key`.
   - Add `visit_windows` after `route_times`:

   ```python
   def visit_windows(recording, passes, start_s, result_s):
       """(start_s, result_s) of each visit of a feature passed at the route positions `passes`
       (ascending): visit 1 starts with the run, each later one when the car is STOP_LINE_BEFORE_M
       before it (an empty window at the run's end if the car never got there), and each ends where
       the next begins."""
       if len(passes) < 2:
           return [(start_s, result_s)]
       times = route_times(recording, [s - STOP_LINE_BEFORE_M for s in passes[1:]])
       starts = [start_s] + [result_s if t is None else min(max(t, start_s), result_s) for t in times]
       return list(zip(starts, starts[1:] + [result_s]))
   ```

   - Move `STOP_LINE_BEFORE_M` and `STOP_LINE_AFTER_M` above `visit_windows`
     if they are defined below it.
   - Rewrite `stop_line_events`. It keeps today's per-pass narrowing, now for
     every pass:

   ```python
   def stop_line_events(recording, common, finish_s=None):
       """One `route_stop_line` event per pass of a `kind: stop` line on the planned route before
       `finish_s` (all when None), in route order, keyed by visit (`visit_key`), each with the run's
       common fields narrowed to the time the car is at that pass, its route position `route_s_m`,
       and the crosswalk edge its hold stays short of, if any. A line passed more than once also
       carries `feature_id`."""
       snapshot = recording.scene['snapshot']
       passes = {item['id']: sorted(item['s']) for item in snapshot['planned_route']['landmarks']}
       rows = []
       for line in snapshot['stop_lines']:
           if line['kind'] != 'stop' or line['id'] not in passes:
               continue
           kept = [s for s in passes[line['id']] if finish_s is None or s < finish_s]
           rows += [(s, visit, len(kept), line) for visit, s in enumerate(kept, 1)]
       rows.sort(key=lambda row: row[0])
       before = route_times(recording, [s - STOP_LINE_BEFORE_M for s, *_ in rows])
       after = route_times(recording, [s + STOP_LINE_AFTER_M for s, *_ in rows])
       events = []
       for (s, visit, count, line), begin, end in zip(rows, before, after):
           event = {**common, 'id': visit_key(line['id'], visit), 'kind': 'route_stop_line',
                    'zone_id': line['zone'], 'route_s_m': s}
           if count > 1:
               event['feature_id'] = line['id']
           event['start_s'] = max(common['start_s'], begin if begin is not None else common['start_s'])
           event['result_s'] = min(common['result_s'], end if end is not None else common['result_s'])
           hold_line = crosswalk_events.hold_line(recording, line['id'], s)
           if hold_line:
               event['hold_line_pose'] = hold_line
           events.append(event)
       return events
   ```

   The old function sorted `(min_s, line)` tuples. On real data each line has
   one pass, so the order is the same.

   - `route_stop_line`: after `event_id = event['id']`, add
     `feature = event.get('feature_id', event_id)`. Use `feature` for the
     `stop_lines` index lookup and as `first_crossing`'s `line_id` argument.

5. `crosswalk_events.py`:
   - `hold_short_crosswalk(snapshot, line_id, reach, s=None)`: replace
     `point, found = min(passes[line_id]), None` with
     `point, found = (min(passes[line_id]) if s is None else s), None`.
   - `hold_line(recording, line_id, s=None)`: pass `s` through.
   - `route_crosswalk`:
     - add `feature = event.get('feature_id', event_id)` and use it for
       `recording.scene['index']['crosswalks'][...]` and `first_crossing`'s
       `line_id`;
     - after `truth = sorted(...)`, add the same `'feature_id' in event`
       window filter as in `signal_junction`.

6. `score_intermediate`:
   - Import `visit_key` from `scorer_core` and `Counter` from `collections`.
   - Add after `crosswalks_before`:

   ```python
   def route_visit_events(snapshot, finish_s):
       """(s, kind, key, feature_id, visit) of every visit before `finish_s` of a crosswalk, the signal,
       a roundabout entry's yield line and a stop line, in route order."""
       passes = {item['id']: sorted(item['s']) for item in snapshot['planned_route']['landmarks']}
       entry_edges = {entry['edge'] for roundabout in snapshot['roundabouts'] for entry in roundabout['entries']}
       features = [(crosswalk['id'], 'route_crosswalk') for crosswalk in snapshot['crosswalks']]
       features += [(signal['stop_line'], 'signal_junction') for signal in snapshot['signals']]
       features += [(line['id'], 'roundabout') for line in snapshot['stop_lines']
                    if line['kind'] == 'yield' and line['edge'] in entry_edges]
       features += [(line['id'], 'route_stop_line') for line in snapshot['stop_lines'] if line['kind'] == 'stop']
       rows = [(s, kind, visit_key(feature, visit), feature, visit) for feature, kind in features
               for visit, s in enumerate((s for s in passes.get(feature, []) if s < finish_s), 1)]
       return sorted(rows)
   ```

   - In `score`, make these changes:

     a. `passes = {...}` and `bay_id = ...` move up to just after `common`.
        Then add:

     ```python
     finish_s = min(passes[bay_id])
     plan = route_visit_events(snapshot, finish_s)
     repeated = {feature for _, _, _, feature, visit in plan if visit > 1}
     ```

     b. The signal: replace
        `line_id, signal_id, movement_id, exit_zone_id = signal_events.route_binding(snapshot)`
        with:

     ```python
     signals = [b for b in signal_events.route_bindings(snapshot) if b['s'] < finish_s]
     first_signal = signals[0]
     line_id, signal_id, movement_id, exit_zone_id = (
         first_signal['line_id'], first_signal['signal_id'], first_signal['movement_id'],
         first_signal['exit_zone_id'])
     ```

        After the `signal` dict and its `hold_line_pose` lines, add:

     ```python
     later = []
     if line_id in repeated:
         windows = route_events.visit_windows(recording, [b['s'] for b in signals], begin, end)
         signal.update(feature_id=line_id, start_s=windows[0][0], result_s=windows[0][1])
         for bound, (w_begin, w_end) in zip(signals[1:], windows[1:]):
             visit = {**common, 'id': bound['key'], 'feature_id': line_id, 'kind': 'signal_junction',
                      'case': 'green', 'signal_id': bound['signal_id'], 'movement_id': bound['movement_id'],
                      'exit_zone_id': bound['exit_zone_id'], 'cross_required': True,
                      'start_s': w_begin, 'result_s': w_end}
             short_of = crosswalk_events.hold_short_crosswalk(snapshot, line_id, reach, s=bound['s'])
             if short_of:
                 visit['hold_line_pose'] = crosswalk_events.near_edge(scene['index']['crosswalks'][short_of])
             later.append(visit)
     ```

     c. The roundabout: replace
        `roundabout, _, entry_line = roundabout_events.route_entry(snapshot)`
        with:

     ```python
     entries = [e for e in roundabout_events.route_entries(snapshot) if e['s'] < finish_s]
     roundabout, entry_line = entries[0]['roundabout'], entries[0]['line_id']
     ```

        Keep `route_exit` and the `ring` dict as they are. After `ring`, add:

     ```python
     if entry_line in repeated:
         windows = route_events.visit_windows(recording, [e['s'] for e in entries], begin, end)
         ring.update(feature_id=entry_line, result_s=windows[0][1])
         for entry, (w_begin, w_end) in zip(entries[1:], windows[1:]):
             later.append({**common, 'id': entry['key'], 'feature_id': entry_line, 'kind': 'roundabout',
                           'case': 'empty', 'start_s': w_begin, 'result_s': w_end,
                           'ring_zone_id': entry['zone_id'], 'exit_edge': entry['exit_edge'],
                           'other_exit_edges': entry['other_exit_edges'], 'cross_required': True,
                           'crossed_s': signal_events.first_crossing(recording, entry_line, w_begin, w_end)})
     ```

     d. Stop lines: `stops = route_events.stop_line_events(recording, common, finish_s=finish_s)`.
        In `stop_crossed`, replace `min(passes[stop['id']])` with
        `stop['route_s_m']`, and `stop['id']` (the `first_crossing` argument)
        with `stop.get('feature_id', stop['id'])`.

     e. Crosswalks: replace the loop header and the `event = ...` line with:

     ```python
     crossing_visits = Counter()
     crossing_list = crosswalks_before(snapshot, finish_s)
     for s, crosswalk_id, zone_id in crossing_list:
         crossing_visits[crosswalk_id] += 1
         visit = crossing_visits[crosswalk_id]
         event = {**common, 'id': visit_key(crosswalk_id, visit), 'kind': 'route_crosswalk', 'zone_id': zone_id}
     ```

        Keep the body. Change the two case conditions to
        `... and crosswalk_id == manifest['intermediate']['crosswalk'] and visit == 1`
        and `... and crosswalk_id == signal_short_of and visit == 1`. At the
        end of the body, before `crosswalks.append(event)`, add:

     ```python
     if crosswalk_id in repeated:
         own = [p for p, c, _ in crossing_list if c == crosswalk_id]
         w_begin, w_end = route_events.visit_windows(recording, own, begin, end)[visit - 1]
         event.update(feature_id=crosswalk_id, start_s=max(event.get('start_s', begin), w_begin),
                      result_s=min(event.get('result_s', end), w_end))
     ```

     f. `evaluate_events([*crosswalks, *stops, signal, ring, *later, obstruction, parking], ...)`.

     `junction_checks(signal, ...)` stays on visit 1.

7. README, "Sim-only route tasks". Replace T1's scorer sentence with:
   "`score_intermediate` and every scorer's stop line events judge each visit
   of a feature on the route (B6). The first visit keeps the feature's ID and
   later ones are `<id>@<n>`. A feature passed more than once is judged in
   per-visit time windows. `score_signal` and `score_roundabout` still refuse
   a route that passes their signal or roundabout twice."

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T3-red.log bash $EVID/scorer-pytest.sh "$INSTALL" \
  test_scorer_core.py test_signal_events.py test_roundabout_events.py test_route_events.py test_crosswalk_events.py
```

**Red:** the new tests fail.

**Green:** after the edit, the same command as `B6-T3-green` passes. Then:
- the compare step with `<T>` = `T3`: `total 22 same 22`;
- `UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T3-bringup.log ./scripts/test-ros.sh --incremental --packages-above uamc_bringup --ctest-jobs 2`.
  Pass: only the known red, and `course_task_setup_test` passes.

Commit: `feat(bringup): one scored verdict per visit, keyed <id>@<n> after the first (B6 T3)`.

## T4. S-17: refuse a crossing inside a bypass stretch (mission)

Status: `[x]` (`3ae1621`; red: build failed on the missing function (`1633-B6-T4-red`); green `1634-B6-T4-green` (4 cases); `1635-B6-T4-mission`: only the known red) · Kind: behaviour on new data only.

**Files:**
- `ros2_ws/src/uamc_mission/include/uamc_mission/route_bypass.hpp`;
- `ros2_ws/src/uamc_mission/src/route_bypass.cpp`;
- `ros2_ws/src/uamc_mission/src/practice_mission.cpp`;
- `ros2_ws/src/uamc_mission/test/test_route_bypass.cpp`;
- `ros2_ws/src/uamc_mission/README.md`.

The rule covers Signal, Roundabout, Crosswalk and StopLine steps. The trace
names crosswalks and stop lines, and a signal or roundabout line inside a
stretch has the same defect, at no extra cost.

### Interface

Add to `route_bypass.hpp` (include `uamc_mission/route_steps.hpp`):

```cpp
// Throws std::invalid_argument when a signal, roundabout, crosswalk or stop line step's line
// (`s_m`) or stop point (`hold_s_m`) lies within a bypass stretch [begin_s_m, end_s_m]. The runner
// makes steps live one after another, so it would not be live while the bypass is (S-17).
void refuse_crossings_in_bypass(
  const std::vector<RouteStep> & steps, const std::vector<BypassStretch> & stretches);
```

### Tests first

Add to `test_route_bypass.cpp` (include `uamc_mission/route_steps.hpp` and
`uamc_task/task_definition.hpp`):

```cpp
namespace kinds = uamc::task::handler_kind;

TEST(RouteBypassGuard, ACrosswalkInsideAStretchIsRefused)
{
  const std::vector<BypassStretch> stretches{{"z_stretch", 4.0, 6.0}};
  try {
    refuse_crossings_in_bypass({{kinds::Crosswalk, 0, 5.0}}, stretches);
    FAIL() << "not refused";
  } catch (const std::invalid_argument & e) {
    const std::string message = e.what();
    EXPECT_NE(message.find("z_stretch"), std::string::npos) << message;
    EXPECT_NE(message.find("5.00"), std::string::npos) << message;
  }
}

TEST(RouteBypassGuard, AStopLineWhoseHoldPointIsInsideAStretchIsRefused)
{
  RouteStep stop{kinds::StopLine, 0, 6.5};
  stop.hold_s_m = 5.9;
  EXPECT_THROW(refuse_crossings_in_bypass({stop}, {{"z_stretch", 4.0, 6.0}}), std::invalid_argument);
}

TEST(RouteBypassGuard, FeaturesOutsideEveryStretchAndTheManeuversThemselvesPass)
{
  const std::vector<BypassStretch> stretches{{"z_bypass_bottom_road", 23.65, 27.45}};
  EXPECT_NO_THROW(refuse_crossings_in_bypass({{kinds::StopLine, 1, 23.13}, {kinds::Bypass, 0, 23.65},
    {kinds::Parking, 0, 27.0}, {kinds::Crosswalk, 2, 30.47}}, stretches));
}
```

`TEST(RouteBypassGuard, TheIntermediateRouteHasNoCrossingInItsStretch)`:
1. Plan `start_route` via `{"318", "333"}` to `"227"` with
   `ReferenceConfig{0.411, 0.05}` and edges, using this file's course loader.
2. Build `signal_routes`, `roundabout_routes`, `crosswalk_routes` and
   `stop_line_routes`.
3. Call `feature_steps(..., crosswalk_spans(*course, *path), 0.77)`.
4. Call `stretches = bypass_stretches(*course, *path)`, then
   `ASSERT_EQ(stretches.size(), 1U)`.
5. Then `EXPECT_NO_THROW(refuse_crossings_in_bypass(built.steps, stretches))`.

### Edit

1. Add to `route_bypass.cpp` (include `uamc_task/task_definition.hpp`,
   `<cstdio>`):

   ```cpp
   void refuse_crossings_in_bypass(
     const std::vector<RouteStep> & steps, const std::vector<BypassStretch> & stretches)
   {
     namespace kinds = uamc::task::handler_kind;
     for (const auto & step : steps) {
       if (step.kind != kinds::Signal && step.kind != kinds::Roundabout && step.kind != kinds::Crosswalk &&
         step.kind != kinds::StopLine)
       {
         continue;
       }
       for (const auto & stretch : stretches) {
         const auto inside = [&](double s) {return s >= stretch.begin_s_m && s <= stretch.end_s_m;};
         if (!inside(step.s_m) && !inside(step.hold_s_m.value_or(step.s_m))) {continue;}
         char where[96];
         std::snprintf(where, sizeof(where), " at s %.2f lies inside bypass stretch '", step.s_m);
         char span[64];
         std::snprintf(span, sizeof(span), "' [%.2f, %.2f]", stretch.begin_s_m, stretch.end_s_m);
         throw std::invalid_argument(step.kind + std::string(" step ") + std::to_string(step.binding) + where +
           stretch.zone_id + span);
       }
     }
   }
   ```

2. `practice_mission.cpp`, `compose_route_sequence`, last line: replace
   `route_sequence_ = route_sequence(listed, std::move(steps));` with:

   ```cpp
   route_sequence_ = route_sequence(listed, std::move(steps));
   refuse_crossings_in_bypass(route_sequence_, bypass_stretches_);
   ```

   The constructor calls `setup_route_bypass()`, which fills
   `bypass_stretches_`, before `compose_route_sequence()`, so the stretches are
   ready. A task without a bypass has none, and the call refuses nothing.

3. README, "Route tasks": at the end of the "Never stop on a crosswalk"
   paragraph, add: "Mission also refuses a route whose signal, roundabout,
   crosswalk or stop line (line or stop point) lies inside a bypass stretch:
   its handler could not be live while the bypass is (B6, S-17)."

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T4-red.log bash $EVID/mission-test.sh "$WS" \
  uamc_mission route_bypass_test 'RouteBypassGuard.*'
```

**Red:** the build fails.

**Green:** after the edit, the same command as `B6-T4-green` passes. Then run
`UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T4-mission.log ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2`.
Pass: only the known red.

There is no rescore, and the scorer needs nothing: a refused route records no
run.

Finding for the coordinator, out of scope: a repeated pass of a bypass
stretch is already refused by `bypass_stretches`, but with the unclear
message "does not follow the route".

Commit: `feat(mission): refuse a crossing or stop line inside a bypass stretch (B6 T4, S-17)`.

## T5. S-20: a ring zone per roundabout entry (course, mission, scorer)

Status: `[x]` (`5fe20bf`; red: the course test build failed on the missing `zone` member and two pytest cases failed (`1640-B6-T5-red`, `1640-B6-T5-red-py`); green `1641-B6-T5-green`, `1644-B6-T5-green-py` (26 passed); `1644-B6-T5-rescore` total 22 same 22; `1645-B6-T5-course`: only the known red, `roundabout_scenarios_test` and `course_task_setup_test` pass; the overlay revision stays r2) · Kind: behaviour on new data only.

`VIA_342` binds two visits after T2. Both use `z_rb1_ring`, which is wrong for
entry 342. After T5 that route is refused. The real routes use only entry 318,
and they bind as before.

**Files:**
- `ros2_ws/src/uamc_course/include/uamc_course/overlay.hpp`;
- `ros2_ws/src/uamc_course/src/overlay.cpp`;
- `ros2_ws/src/uamc_course/src/snapshot.cpp`;
- `ros2_ws/src/uamc_course/src/snapshot_json.cpp`;
- `ros2_ws/src/uamc_course/test/test_course.cpp`;
- `ros2_ws/src/uamc_course/test/test_snapshot_json.cpp`;
- `ros2_ws/src/uamc_course/test/data/practice_intermediate_section_overlay.yaml`;
- `ros2_ws/src/uamc_course/README.md`;
- `ros2_ws/src/uamc_mission/src/route_binding.cpp`;
- `ros2_ws/src/uamc_mission/test/test_roundabout_handler.cpp`;
- `ros2_ws/src/uamc_bringup/uamc_bringup/roundabout_events.py`;
- `ros2_ws/src/uamc_bringup/test/test_roundabout_events.py`;
- `ros2_ws/src/uamc_mission/README.md`;
- `ros2_ws/src/uamc_bringup/README.md`.

**The rule.**
- A roundabout entry may name its own `zone`.
- If any entry of a roundabout names one, each entry yields to its own zone
  only. An entry without one is refused if the route drives it.
- Otherwise `ring_zone` serves every entry, as today.
- `ring_zone` stays, because the bypass keep-out and the sim manifest read it.
- The snapshot JSON writes an entry's `zone` only when it is set, so a
  snapshot without entry zones is byte-identical to today's.

### Tests first

1. `test_course.cpp`:

   ```cpp
   TEST(OverlayRules, ARoundaboutEntryMayNameItsOwnZone)
   {
     const auto overlay = overlay_from(
       "zones:\n  - {id: z, kind: roundabout_ring, polygon: [[0, 0], [1, 0], [1, 1]]}\n"
       "roundabouts:\n  - {id: rb, ring_edges: [1362], entries: [{id: en, edge: 1366, zone: z}, {id: en2, edge: 1370}]}\n");
     ASSERT_EQ(overlay.roundabouts.size(), 1U);
     EXPECT_EQ(overlay.roundabouts[0].entries[0].zone, "z");
     EXPECT_EQ(overlay.roundabouts[0].entries[1].zone, "");
   }

   TEST(OverlayValidation, AnEntryZoneThatIsNoZoneIsRefused)
   {
     const auto overlay = overlay_from(
       "roundabouts:\n  - {id: rb, ring_edges: [1362], entries: [{id: en, edge: 1366, zone: nozone}]}\n");
     EXPECT_TRUE(has_code(issues_of_build(real_graph(), overlay), "overlay.unknown_ref"));
   }
   ```

   `overlay_from` adds the `course:` header itself, and parsing does not
   validate references, so `ARoundaboutEntryMayNameItsOwnZone` needs nothing
   more. In `Overlay.PracticeSectionLoadsAndResolves`, after the `entries`
   size line, add:

   ```cpp
   EXPECT_EQ(overlay.roundabouts[0].entries[0].zone, "");             // rb1_entry_342
   EXPECT_EQ(overlay.roundabouts[0].entries[1].zone, "");             // rb1_entry_398
   EXPECT_EQ(overlay.roundabouts[0].entries[2].zone, "z_rb1_ring");   // rb1_entry_318
   ```

2. `test_snapshot_json.cpp`:

   ```cpp
   TEST(SnapshotJson, WritesAnEntryZoneOnlyWhenTheEntryNamesOne)
   {
     const std::string json = snapshot_to_json(*practice_course());
     EXPECT_NE(json.find("\"id\":\"rb1_entry_318\",\"edge\":1374,\"zone\":\"z_rb1_ring\""), std::string::npos);
     EXPECT_NE(json.find("\"id\":\"rb1_entry_342\",\"edge\":1366}"), std::string::npos);
   }
   ```

3. `test_roundabout_handler.cpp`: add the fixture
   `const Fixture VIA_342{"start_route", {"342"}, "405", 0.411};`, then:

   ```cpp
   TEST(RoundaboutRoutes, AnEntryWithoutItsOwnZoneIsRefusedWhenAnotherHasOne)
   {
     const auto p = plan(VIA_342);
     const auto message = refusal([&] {roundabout_routes(*p.course, *p.path, p.edges);});
     EXPECT_NE(message.find("rb1_entry_342"), std::string::npos) << message;
   }
   ```

   `RoundaboutRoutes.TheRealRoundaboutRoutesBindAsBefore` (T1/T2) stays and
   must pass.

4. `test_roundabout_events.py`:

   ```python
   import copy

   from route_fixtures import VIA_342


   def with_entry_zones(snapshot, zones):
       changed = copy.deepcopy(snapshot)
       for entry in changed['roundabouts'][0]['entries']:
           if entry['id'] in zones:
               entry['zone'] = zones[entry['id']]
           else:
               entry.pop('zone', None)
       return changed


   def test_an_entry_zone_is_used_when_the_roundabout_names_one():
       snapshot = with_entry_zones(route_snapshot(REAL_ROUTES['roundabout_405']), {'rb1_entry_318': 'z_other'})
       assert roundabout_events.route_entries(snapshot)[0]['zone_id'] == 'z_other'


   def test_an_older_recording_without_entry_zones_uses_the_ring_zone():
       snapshot = with_entry_zones(route_snapshot(REAL_ROUTES['roundabout_405']), {})
       assert roundabout_events.route_entries(snapshot)[0]['zone_id'] == 'z_rb1_ring'


   def test_an_entry_without_a_zone_beside_one_that_has_one_is_refused():
       with pytest.raises(ValueError, match='rb1_entry_342'):
           roundabout_events.route_entries(route_snapshot(VIA_342))
   ```

   The last test reads the installed overlay. It fails before the course edit,
   and passes once T5's overlay is built into the install.

### Edit

1. `overlay.hpp`, `RoundaboutPort`: add
   `std::string zone;  ///< entries only: the zone this entry yields to; empty: the roundabout's ring_zone`.

2. `overlay.cpp`, the roundabouts block: replace the port line
   `if (!reader.map_with_keys(p, ppath, {"id", "edge"})) {continue;}` with:

   ```cpp
   const bool entry = std::string(key) == "entries";
   const bool keys_ok = entry ? reader.map_with_keys(p, ppath, {"id", "edge", "zone"}) :
     reader.map_with_keys(p, ppath, {"id", "edge"});
   if (!keys_ok) {continue;}
   ```

   (`map_with_keys` takes an `std::initializer_list<const char *>`, so there
   are two calls.) After `reader.required(p, "edge", ppath, port.edge);`, add
   `if (entry) {reader.optional(p, "zone", ppath, port.zone);}`.

3. `snapshot.cpp`: in the roundabouts loop, replace the entries line with:

   ```cpp
   for (const auto & p : r.entries) {
     check_edge(p.edge, what + " entry '" + p.id + "'");
     if (!p.zone.empty() && !zones.count(p.zone)) {
       problem("overlay.unknown_ref", what + " entry '" + p.id + "' refers to zone '" + p.zone +
         "', which is not defined");
     }
   }
   ```

4. `snapshot_json.cpp`: split the entries lambda from the exits lambda:

   ```cpp
   list(j, "entries", r.entries, [&](const RoundaboutPort & p) {
       j.field("id", p.id).field("edge", static_cast<int>(p.edge));
       if (!p.zone.empty()) {j.field("zone", p.zone);}
     });
   ```

5. The practice overlay:
   - change `- {id: rb1_entry_318, edge: 1374}` to
     `- {id: rb1_entry_318, edge: 1374, zone: z_rb1_ring}`;
   - change the comment above `z_rb1_ring` to: "The patch serves entry 318
     only (that entry names it; entries 342 and 398 name no zone, so a route
     through them is refused) and lies on the upstream side of that entry,
     where circulating traffic comes from.";
   - do not change `revision`.

6. `route_binding.cpp`, `roundabout_routes`. Replace
   `if (roundabout.ring_zone.empty()) {continue;}` and the zone used in the
   push with:

   ```cpp
   const bool own = std::any_of(roundabout.entries.begin(), roundabout.entries.end(),
     [](const auto & entry) {return !entry.zone.empty();});
   if (!own && roundabout.ring_zone.empty()) {continue;}
   ```

   Inside the entry loop, after the `edges` check:

   ```cpp
   const std::string zone = own ? entry.zone : roundabout.ring_zone;
   if (zone.empty()) {
     throw std::invalid_argument("Route enters roundabout '" + roundabout.id + "' at entry '" + entry.id +
       "', which names no zone");
   }
   ```

   The push uses `zone` in place of `roundabout.ring_zone`.

7. `roundabout_events.route_entries`. At the top of the roundabout loop:

   ```python
   own = any(entry.get('zone') for entry in roundabout['entries'])
   ```

   After `if not indices: continue`:

   ```python
   zone = entry.get('zone') if own else roundabout['ring_zone']
   if own and not zone:
       raise ValueError(f"Route enters roundabout '{roundabout['id']}' at entry '{entry['id']}', "
                        'which names no zone')
   ```

   The appended dict uses `'zone_id': zone`.

   `score_roundabout.binding` and `score_intermediate`'s visit-1 `ring` keep
   `roundabout['ring_zone']`. They judge entry 318, whose zone is the same,
   so the rescore stays identical.

8. READMEs:
   - `uamc_course`, in its overlay field list: "A roundabout entry may name
     its own `zone`. When any entry of a roundabout does, each entry yields
     only to its own zone, and an entry without one cannot be driven by a
     route task. Otherwise `ring_zone` serves every entry (B6, S-20)."
   - `uamc_mission`, "Route tasks": "A roundabout entry yields to its own
     overlay zone when the roundabout's entries name zones (B6, S-20)."
   - `uamc_bringup`, "Sim-only route tasks": "The scorer reads an entry's
     `zone` the same way, and falls back to `ring_zone` for older recordings."

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T5-red.log bash $EVID/mission-test.sh "$WS" \
  uamc_course course_test 'OverlayRules.ARoundaboutEntryMayNameItsOwnZone:OverlayValidation.AnEntryZoneThatIsNoZoneIsRefused:Overlay.PracticeSectionLoadsAndResolves' \
  uamc_course snapshot_json_test 'SnapshotJson.WritesAnEntryZoneOnlyWhenTheEntryNamesOne' \
  uamc_mission roundabout_handler_test 'RoundaboutRoute*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T5-red-py.log bash $EVID/scorer-pytest.sh "$INSTALL" \
  test_roundabout_events.py
```

**Red:** the course build fails (no `zone` member), and the new pytest cases
fail.

**Green:** after the edit, run the same two commands as `B6-T5-green` and
`B6-T5-green-py`; all pass. The `mission-test.sh` build installs the new
overlay before pytest runs. Then:
- the compare step with `<T>` = `T5`: `total 22 same 22`;
- `UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B6-T5-course.log ./scripts/test-ros.sh --incremental --packages-above uamc_course --ctest-jobs 2`.
  Pass: only the known red. `test_roundabout_scenarios.py` (`uamc_sim`) and
  `course_task_setup_test` must pass.

Commit: `feat(course,mission,bringup): a ring zone per roundabout entry (B6 T5, S-20)`.

## Limits (record, do not fix)

- **No drivable repeat of the same line exists on the practice section.**
  - `SIGNAL_TWICE` and `RING_TWICE` need a 0.25 m radius.
  - `VIA_342` is drivable, but it enters through two different lines, and T5
    refuses it until entry 342 has its own zone polygon. That polygon is
    overlay data, not part of B6.
  - Per-visit handling is therefore proven by unit and scorer cases, not by
    Gazebo. The full course is where a drivable repeat appears.
- **The finish cut differs:** mission cuts at the parking step (inspect point
  plus front), the scorer at the bay landmark. This is unchanged, and no
  feature lies between them.
- **`HandlerProposal.feature_id`** is never set by mission. Filling it with
  `<id>@<n>` is a one-line option for the coordinator.
- **A repeated bypass stretch** is refused with an unclear message (T4).

## After merge (coordinator)

- **Rescore the 22 B1 recordings** on the merged `increment-3`. Use a copy of
  `$EVID/rescore.sh` with `src` pointed at that checkout. Its `before` is
  `$EVID/before`. Pass: 22 same.
- **Three sim cases**, one at a time, domain 50, on one incremental install
  of the merged branch:
  1. `./scripts/test-sim.sh intermediate --cases nominal`. Every kind runs
     through the per-visit code with one visit each: `feature_steps`, the
     vector factories, `signal_visit_at`, `refuse_crossings_in_bypass` on the
     real stretch, the entry zone from T5, and `score_intermediate`'s new
     event plan. Only a live run shows that the node starts and drives the
     same steps. Pass: the same checks pass as in the B1 nominal verdict, and
     no verdict ID contains `@`.
  2. `./scripts/test-sim.sh roundabout --cases wait`. The occupied ring hold
     reads the zone bound through `rb1_entry_318`'s own `zone`. Only an
     occupied ring shows that the bound zone is the one the observer fills.
     Pass: `ring_occupied_while_held` and `entered_after_ring_cleared` pass.
  3. `./scripts/test-sim.sh signal --cases red_green`. Signal evidence now
     comes through `signal_visit_at`. A red that turns green shows that it
     follows the bound visit over time. Pass: as B1's `red_green`.
- **No `qual` or `basic`.** No Qualification or Basic file changes, and their
  7 outputs are byte-identical in every rescore. B14 runs every mode.
- `test-scorer-compat.sh`: not needed (see Rules).

## Close

The implementer ticks each ticket and records here its commit ID, its red and
green log names, and its rescore result. Report to the coordinator, including
the T4 finding. The coordinator appends the B6 record to the post-T12 plan.

Recorded 2026-12-13 by the implementer. All of T1 to T5 are done: commits
`eeae798`, `393858c`, `9aeaa9c`, `3ae1621`, `5fe20bf`. Evidence:
`~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B6/` (`before`,
`after-T1`, `after-T3`, `after-T5`); logs `~/.local/state/uamc/runs/*B6*`. No
flakes and no stops. The rescore of the 22 B1 recordings was 22 identical
after T1, T3 and T5.

The T4 finding for the coordinator, as the plan says: a repeated pass of a
bypass stretch is already refused by `bypass_stretches`, but with the unclear
message "does not follow the route".

Two deviations from the plan text, both in tests only:
1. The real roundabout routes bind at s 1.27, not 1.25 (T1, above).
2. `test_route_steps.cpp`'s `kinds` helper function is renamed `kind_names` (T2).
