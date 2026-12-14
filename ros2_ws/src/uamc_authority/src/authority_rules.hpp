#ifndef UAMC_AUTHORITY__AUTHORITY_RULES_HPP_
#define UAMC_AUTHORITY__AUTHORITY_RULES_HPP_

// Task-neutral rules of motion authority that need no node: how a task state may follow the
// previous one (epoch order), when reverse may be requested, and which reference sources are
// current. The node applies them; test_authority_rules.cpp pins them.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "uamc_interfaces/msg/drive_intent_v2.hpp"
#include "uamc_interfaces/msg/task_state.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_perception/sample.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc::authority
{
using TaskState = uamc_interfaces::msg::TaskState;

inline std::optional<SteadyClock::time_point> run_deadline_at(
  SteadyClock::time_point started_at, double duration_s)
{
  if (duration_s == 0.0) {return std::nullopt;}
  auto duration = std::chrono::duration_cast<SteadyClock::duration>(std::chrono::duration<double>(duration_s));
  duration = std::max(duration, SteadyClock::duration{1});
  return started_at + duration;
}

// D-8 (B9): the bay finish, judged by authority from its own pose: every corner of the footprint
// at least `min_clearance_m` inside the bay's lines, and the heading within `max_heading_rad` of the
// bay's parked heading. The bay pose is its centre; the car pose is the rear axle.
struct BayArea {double x; double y; double yaw; double length_m; double width_m;};
struct CarFootprint {double front_m; double rear_m; double half_width_m;};

inline bool bay_pose_proven(
  double x, double y, double yaw, const BayArea & bay, const CarFootprint & car,
  double min_clearance_m, double max_heading_rad)
{
  for (const double value : {x, y, yaw, bay.x, bay.y, bay.yaw, bay.length_m, bay.width_m,
      car.front_m, car.rear_m, car.half_width_m, min_clearance_m, max_heading_rad}) {
    if (!std::isfinite(value)) {return false;}
  }
  if (bay.length_m <= 0.0 || bay.width_m <= 0.0) {return false;}
  const double h = std::remainder(yaw - bay.yaw, 2.0 * std::acos(-1.0));
  if (std::abs(h) > max_heading_rad) {return false;}
  const double c = std::cos(bay.yaw), s = std::sin(bay.yaw);
  const double dx = x - bay.x, dy = y - bay.y;
  const double u0 = c * dx + s * dy, v0 = -s * dx + c * dy;
  const double ch = std::cos(h), sh = std::sin(h);
  for (const double f : {car.front_m, -car.rear_m}) {
    for (const double w : {car.half_width_m, -car.half_width_m}) {
      const double u = u0 + ch * f - sh * w, v = v0 + sh * f + ch * w;
      if (bay.length_m / 2.0 - std::abs(u) < min_clearance_m ||
        bay.width_m / 2.0 - std::abs(v) < min_clearance_m) {return false;}
    }
  }
  return true;
}

// Completion needs the matcher's current, post-epoch position near the declared route end.
// The caller independently validates the route binding and joins its stamp to authority history.
inline bool route_end_proven(
  const uamc_interfaces::msg::RouteProgress & progress, double length_m, double tolerance_m,
  int64_t now_ns, double timeout_s, int64_t epoch_ns)
{
  return progress.status == uamc_interfaces::msg::RouteProgress::LOCALISED &&
    std::isfinite(length_m) && length_m > 0.0 && std::isfinite(tolerance_m) &&
    tolerance_m > 0.0 && tolerance_m <= length_m && std::isfinite(progress.route_s_m) &&
    progress.route_s_m >= length_m - tolerance_m && progress.route_s_m <= length_m &&
    stamp_ns(progress.header.stamp) >= epoch_ns &&
    current_stamp(progress.header.stamp, now_ns, timeout_s);
}

// The intent that joins the task state of `state_stamp`. Mission publishes the intent just before
// the state, so a tick of authority can see the next intent while the state is still the last one.
// That tick uses the intent that matched this state, if it is still current and the newer intent is
// not a hold (a newer hold applies at once), and never at a higher speed cap than the newer one
// allows. Otherwise there is none.
inline std::optional<uamc_interfaces::msg::DriveIntentV2> joined_intent(
  const uamc::Sample<uamc_interfaces::msg::DriveIntentV2> & latest,
  const uamc::Sample<uamc_interfaces::msg::DriveIntentV2> & previous,
  const builtin_interfaces::msg::Time & state_stamp, int64_t ros_now, double limit)
{
  if (!latest.value) {
    return std::nullopt;
  }
  if (stamp_ns(latest.stamp) == stamp_ns(state_stamp)) {
    return latest.value;
  }
  if (!previous.current(ros_now, limit) || stamp_ns(previous.stamp) != stamp_ns(state_stamp) ||
    latest.value->hold)
  {
    return std::nullopt;
  }
  auto joined = *previous.value;
  joined.speed_cap_mps = std::min(joined.speed_cap_mps, latest.value->speed_cap_mps);
  return joined;
}

enum class StateOrder {Reject, SameEpoch, NewEpoch};

// Judges `next` against the last accepted state of the same run (null for the first). Freshness
// and run identity are the caller's. Progress never falls, in any epoch. Within one epoch the
// handler, phase and hold may not change; a later epoch may change them, because a roundabout
// re-yield or a retry revisits a phase, but it must begin after the previous state was made,
// and an epoch never goes down. A task that must restart progress (a revisit that re-measures
// distance) needs an explicit flag in TaskState for authority to read; a higher epoch alone
// does not excuse a fall. `phase_id` has no upper bound here: its range belongs to the task,
// and `state` (bounded above) is the generic guard.
inline StateOrder order_task_state(const TaskState * previous, const TaskState & next)
{
  const auto stamp = stamp_ns(next.header.stamp);
  const auto since = stamp_ns(next.epoch_since);
  if (next.header.frame_id != "base_link" || next.state > TaskState::STATE_FAULT ||
    !std::isfinite(next.progress_m) || next.progress_m < 0.0 || !(since > 0 && since <= stamp))
  {
    return StateOrder::Reject;
  }
  if (!previous) {
    return StateOrder::NewEpoch;
  }
  const auto last = stamp_ns(previous->header.stamp);
  if (stamp <= last || next.epoch < previous->epoch || next.progress_m < previous->progress_m) {
    return StateOrder::Reject;
  }
  if (next.epoch == previous->epoch) {
    const bool unchanged = since == stamp_ns(previous->epoch_since) &&
      next.handler == previous->handler && next.phase_id == previous->phase_id &&
      next.hold == previous->hold;
    return unchanged ? StateOrder::SameEpoch : StateOrder::Reject;
  }
  return since > last ? StateOrder::NewEpoch : StateOrder::Reject;
}

// Negative speed needs both the task's definition and the live state to allow it.
inline bool reverse_permitted(const uamc::task::TaskDefinition & task, const TaskState * state)
{
  return task.reverse_allowed && state != nullptr && state->reverse_allowed;
}

// Keeps the stamps of the last 32 distinct, increasing deliveries.
inline void remember(std::deque<int64_t> & history, int64_t stamp)
{
  if (history.empty() || stamp > history.back()) {
    history.push_back(stamp);
    if (history.size() > 32) {
      history.pop_front();
    }
  }
}

// One stamped input that may steer the vehicle (the lane today; a course reference inside a
// junction, roundabout or bay later), with the stamps of its recent valid deliveries.
struct ReferenceInput
{
  std::string label;
  uamc::Sample<bool> sample;
  std::deque<int64_t> history;

  void remember(int64_t stamp) {uamc::authority::remember(history, stamp);}
  bool has(const uamc::Time & stamp) const
  {
    for (const auto item : history) {
      if (item == stamp_ns(stamp)) {return true;}
    }
    return false;
  }
  bool current(int64_t ros_now, double limit) const
  {
    return sample.current(ros_now, limit) && sample.value.value_or(false);
  }
};

// The reference sources a task declares. The run needs at least one of them current; a request
// is bound to the source it names, which must itself be current when the request is used.
class ReferenceSources
{
public:
  ReferenceInput & declare(uamc::task::Source source, const std::string & label)
  {
    auto & input = inputs_[source];
    input.label = label;
    return input;
  }
  ReferenceInput * find(uamc::task::Source source)
  {
    const auto item = inputs_.find(source);
    return item == inputs_.end() ? nullptr : &item->second;
  }
  const ReferenceInput * find(uamc::task::Source source) const
  {
    const auto item = inputs_.find(source);
    return item == inputs_.end() ? nullptr : &item->second;
  }
  // A request's `source` string, parsed at this ROS boundary; null when unknown or undeclared.
  const ReferenceInput * find(const std::string & name) const
  {
    const auto source = uamc::task::parse_source(name);
    return source ? find(*source) : nullptr;
  }
  bool any_current(int64_t ros_now, double limit) const
  {
    for (const auto & item : inputs_) {
      if (item.second.current(ros_now, limit)) {return true;}
    }
    return false;
  }
  // Why no source is current, naming every declared source.
  std::string missing_reason() const
  {
    std::string labels;
    for (const auto & item : inputs_) {
      labels += (labels.empty() ? "" : " or ") + item.second.label;
    }
    return labels + " observation missing, invalid or stale";
  }
  // A source the run needs current on its own (the course reference of a route task), whatever
  // else is current. Must be declared first.
  void require(uamc::task::Source source) {required_.push_back(source);}
  // Every required source current, and at least one source current.
  bool usable(int64_t ros_now, double limit) const
  {
    for (const auto source : required_) {
      const auto * input = find(source);
      if (!input || !input->current(ros_now, limit)) {return false;}
    }
    return any_current(ros_now, limit);
  }
  // Why the run is not usable: the first required source that is not current, by its label;
  // otherwise `missing_reason()`.
  std::string blocking_reason(int64_t ros_now, double limit) const
  {
    for (const auto source : required_) {
      const auto * input = find(source);
      if (!input || !input->current(ros_now, limit)) {
        return (input ? input->label : std::string("Required reference")) +
               " observation missing, invalid or stale";
      }
    }
    return missing_reason();
  }

private:
  std::vector<uamc::task::Source> required_;
  std::map<uamc::task::Source, ReferenceInput> inputs_;
};
}  // namespace uamc::authority

#endif  // UAMC_AUTHORITY__AUTHORITY_RULES_HPP_
