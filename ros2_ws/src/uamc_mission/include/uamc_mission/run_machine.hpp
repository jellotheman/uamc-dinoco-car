#ifndef UAMC_MISSION__RUN_MACHINE_HPP_
#define UAMC_MISSION__RUN_MACHINE_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

#include "uamc_mission/task_policy.hpp"

namespace uamc
{
// Where the run is on its route: an edge and the distance along it. Mission does not estimate
// it (the route tracker, T5, does); this is only what the behaviour layer reads. A task with no
// route (Qualification, Basic) has `on_route == false` and `progress_m` carries the integrated
// rear-axle travel instead.
struct RouteCursor
{
  bool on_route{false};
  std::uint16_t edge_id{0};
  // Position of `edge_id` in the route's edge list.
  std::size_t index{0};
  double s_m{0.0};
  double progress_m{0.0};
};

// The route cursor: consumes route progress (edge, s) against the planned edge list and refuses
// anything that is not a step forward along the route. Picking a branch is a lookup at the
// cursor, not a state.
class RouteCursorTracker
{
public:
  // Back to the start of the route (or of route-less progress); the planned edges stay.
  void restart() {cursor_ = {};}
  void clear();
  void set_route(std::vector<std::uint16_t> edges);
  bool has_route() const {return !edges_.empty();}

  // Route-less progress: the arc length driven since the run started.
  void observe_progress(double progress_m);
  // A route progress report. The edge must be the current one or a later one in the route (the
  // first match at or after the cursor), and `s_m` must be finite, not negative, and must not
  // fall back within the same edge. Returns false and leaves the cursor unchanged otherwise.
  bool observe_route(std::uint16_t edge_id, double s_m);

  const RouteCursor & cursor() const {return cursor_;}

private:
  std::vector<std::uint16_t> edges_;
  RouteCursor cursor_;
};

// The run lifecycle as the behaviour layer sees it. The admission, registration and terminal
// requests stay with the action server and the terminal driver; this only follows what the
// task's decisions say, so a recording and the tests can state where a run is.
enum class RunState {Idle, Driving, Holding, Finishing, Faulted, Ended};

const char * to_string(RunState state);

class RunMachine
{
public:
  RunState state() const {return state_;}
  RouteCursorTracker & route() {return route_;}
  const RouteCursorTracker & route() const {return route_;}

  // A run was admitted: Driving, with the cursor back at the start of the route.
  void start();
  // The task's decision for this tick. A Fault is sticky until `end`; Finish stays Finishing
  // (a pending finish is re-evaluated until authority revokes).
  void observe(TaskState decision);
  // Authority revoked the run: Ended until the next `start`.
  void end();
  bool active() const;

private:
  RunState state_{RunState::Idle};
  RouteCursorTracker route_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__RUN_MACHINE_HPP_
