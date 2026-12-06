#include "motion_authority_node.hpp"

#include <algorithm>
#include <cmath>
#include <type_traits>

namespace uamc::authority
{
bool MotionAuthority::contains(const std::deque<int64_t> & history, const Time & stamp)
{
  return std::find(history.begin(), history.end(), stamp_ns(stamp)) != history.end();
}

bool MotionAuthority::source_gap(const Time & previous, const Time & next, double max_gap)
{
  return (stamp_ns(next) - stamp_ns(previous)) * 1e-9 > max_gap;
}

void MotionAuthority::receive_backend(const Backend & message)
{
  const auto ros_now = now().nanoseconds();
  if (is_armed() && message.backend_session_id != current_backend_session_id()) {
    if (stamp_ns(message.header.stamp) > stamp_ns(backend_.stamp) &&
      current_stamp(message.header.stamp, ros_now, sensor_timeout_))
    {
      mark_backend_session_changed();
      invalidate_finish_dwell();
    }
    return;
  }
  const bool same_source = backend_.value &&
    backend_.value->backend_session_id == message.backend_session_id;
  update_readiness(backend_, message, same_source, sensor_timeout_);
}

void MotionAuthority::receive_recorder(const Recorder & message)
{
  const bool same_source = recorder_.value && recorder_.value->path == message.path;
  if (!is_armed() || same_source) {
    update_readiness(recorder_, message, same_source, 1.0);
  }
}

template<typename Message>
void MotionAuthority::update_readiness(
  Sample<Message> & sample, const Message & message, bool same_source, double timeout)
{
  if (same_source && !message.ready && message.header.stamp == sample.stamp) {
    // A readiness loss can arrive while ROS time is paused. Keep its original
    // source and receipt ages and require a newer stamp to restore readiness.
    sample.value->ready = false;
    invalidate_finish_dwell();
    return;
  }
  if (same_source && !sample.value->ready && message.ready &&
    !current_stamp(message.header.stamp, now().nanoseconds(), timeout))
  {
    return;
  }
  update_finish_input(sample, message, message.header.stamp, timeout);
}

void MotionAuthority::receive_intent(const Intent & message)
{
  if (!std::isfinite(message.speed_cap_mps) || message.speed_cap_mps < 0.0 ||
    !current_stamp(message.header.stamp, now().nanoseconds(), command_timeout_))
  {
    if (matches_run_identity(message.identity)) {
      invalidate_finish_dwell();
    }
    return;
  }
  const auto wall = SteadyClock::now();
  if (auto * reserved = std::get_if<Reserved>(&phase_);
    reserved && matches_reservation_identity(message.identity) && wall < reserved->deadline)
  {
    Active active;
    active.arm_id = std::move(reserved->arm_id);
    active.run_id = std::move(reserved->run_id);
    active.backend_session_id = std::move(reserved->backend_session_id);
    active.backend_session_changed = reserved->backend_session_changed;
    active.activated_at = wall;
    active.basic_state = std::move(reserved->basic_state);
    phase_ = std::move(active);
    ++revision_;
  }
  if (auto * active = std::get_if<Active>(&phase_); active && matches_run_identity(message.identity)) {
    update_finish_input(active->intent, message, message.header.stamp, command_timeout_);
  }
}

void MotionAuthority::receive_basic_state(const BasicState & message)
{
  Sample<BasicState> * basic_state = nullptr;
  if (auto * active = std::get_if<Active>(&phase_); active && matches_run_identity(message.identity)) {
    basic_state = &active->basic_state;
  } else if (auto * reserved = std::get_if<Reserved>(&phase_);
    reserved && matches_reservation_identity(message.identity))
  {
    basic_state = &reserved->basic_state;
  }
  if (!basic_state) {
    return;
  }
  const auto stamp = stamp_ns(message.header.stamp);
  const auto reference = stamp_ns(message.reference_since);
  const auto previous = stamp_ns(basic_state->stamp);
  if (stamp <= previous || !current_stamp(message.header.stamp, now().nanoseconds(), command_timeout_) ||
    message.header.frame_id != "base_link" || message.phase > BasicState::FAULT ||
    !std::isfinite(message.progress_m) || message.progress_m < 0.0 ||
    !(reference > 0 && reference <= stamp))
  {
    return;
  }
  if (basic_state->value) {
    const auto & old = *basic_state->value;
    const bool changed = old.phase != message.phase || old.hold != message.hold;
    const bool new_epoch = old.reference_since != message.reference_since;
    if ((changed && !new_epoch) || (new_epoch && reference <= previous) ||
      message.phase < old.phase || message.progress_m < old.progress_m)
    {
      return;
    }
    if (new_epoch) {
      if (auto * active = std::get_if<Active>(&phase_)) {
        active->finish_hold_since.reset();
      }
      invalidate_finish_dwell();
    }
  }
  update_finish_input(*basic_state, message, message.header.stamp, command_timeout_);
}

bool MotionAuthority::basic_state_current(const Active & active, int64_t ros_now) const
{
  return active.basic_state.current(ros_now, command_timeout_) &&
    matches_run_identity(active.basic_state.value->identity) &&
    current_stamp(active.basic_state.value->camera_source.stamp, ros_now, sensor_timeout_) &&
    current_stamp(active.basic_state.value->scan_source.stamp, ros_now, sensor_timeout_);
}

bool MotionAuthority::basic_intent_joined(const Active & active, int64_t ros_now) const
{
  if (!basic_state_current(active, ros_now) || !active.intent.current(ros_now, command_timeout_)) {
    return false;
  }
  const auto & state = *active.basic_state.value;
  return active.basic_state.stamp == active.intent.stamp && state.hold == active.intent.value->hold &&
    contains(course_history_, state.camera_source.stamp) && contains(scan_history_, state.scan_source.stamp);
}

void MotionAuthority::await_basic_join(
  Active & active, SteadyClock::time_point wall, int64_t ros_now, const std::string & reason)
{
  if (!active.basic_unmatched_since) {
    active.basic_unmatched_since = wall;
  }
  if (wall - *active.basic_unmatched_since > std::chrono::duration<double>(command_timeout_)) {
    revoke(Outcome::FAULTED, reason);
    output(0.0, 0.0, reason);
    return;
  }
  output(0.0, 0.0, reason, basic_finish_hold(active, ros_now));
}

bool MotionAuthority::request_in_basic_epoch(const Active & active, const Request & request) const
{
  const auto stamp = stamp_ns(request.command.header.stamp);
  return stamp >= stamp_ns(active.basic_state.value->reference_since) &&
    stamp <= stamp_ns(active.basic_state.stamp);
}

void MotionAuthority::receive_request(Request::ConstSharedPtr message)
{
  auto * active = std::get_if<Active>(&phase_);
  const auto & command = message->command;
  if (!active || !matches_run_identity(message->identity) || message->source != "lane_tracker" ||
    command.header.frame_id != "base_link" || !std::isfinite(command.drive.speed) ||
    !std::isfinite(command.drive.steering_angle) || command.drive.speed < 0 ||
    std::abs(command.drive.steering_angle) > max_steering_ + 1e-6 ||
    !current_stamp(command.header.stamp, now().nanoseconds(), command_timeout_))
  {
    return;
  }
  if (!active->requests.empty() &&
    stamp_ns(command.header.stamp) <= stamp_ns(active->requests.back().value->command.header.stamp))
  {
    return;
  }

  const auto ros_now = now().nanoseconds();
  recheck_finish_dwell(ros_now);
  active->requests.push_back({std::move(message), SteadyClock::now()});
  if (active->requests.size() > 16) {
    active->requests.pop_front();
  }
  recheck_finish_dwell(ros_now);
  observe_candidate_sources();
}

void MotionAuthority::receive_assessment(const Assessment & message)
{
  if (message.identity.session_id != session_id_) {
    return;
  }
  if (auto * active = std::get_if<Active>(&phase_); active && matches_run_identity(message.identity)) {
    if (message.header.frame_id != "base_link") {
      invalidate_finish_dwell();
      return;
    }
    if (active->candidate.value &&
      stamp_ns(message.request_source.stamp) > stamp_ns(active->candidate.stamp) &&
      source_gap(active->candidate.value->header.stamp, message.header.stamp, sensor_timeout_))
    {
      invalidate_finish_dwell();
    }
    update_finish_input(active->candidate, message, message.request_source.stamp, command_timeout_);
    observe_candidate_sources();
  } else if (message.identity.run_id.empty() && message.identity.arm_id.empty() &&
    message.header.frame_id == "base_link")
  {
    starting_.update(message, message.header.stamp);
  }
}

double MotionAuthority::stopping_distance(double speed) const
{
  return margin_ + speed * command_timeout_ + speed * speed / (2.0 * deceleration_);
}

bool MotionAuthority::has_motion(int64_t ros_now) const
{
  return motion_.current(ros_now, sensor_timeout_) && valid_motion(*motion_.value);
}

bool MotionAuthority::valid_motion(const Motion & motion) const
{
  return motion.valid && std::isfinite(motion.speed_mps) && motion.speed_mps >= 0.0 &&
    motion.header.frame_id == "base_link" && backend_.value &&
    motion.backend_session_id == backend_.value->backend_session_id;
}

std::string MotionAuthority::blocker(int64_t ros_now, bool check_starting) const
{
  if (clock_reset_) {
    return "Simulation clock rolled back. Relaunch to establish a new session";
  }
  if (ros_now <= 0 || SteadyClock::now() - clock_advanced_ > std::chrono::duration<double>(clock_timeout_)) {
    return "Simulation clock missing or paused";
  }
  if (!lane_.current(ros_now, sensor_timeout_) || !lane_.value.value_or(false)) {
    return "Lane observation missing, invalid or stale";
  }
  if (!scan_.current(ros_now, sensor_timeout_) || !scan_.value.value_or(false)) {
    return "Scan missing, invalid or stale";
  }
  if (basic_ && (!course_.current(ros_now, sensor_timeout_) ||
    !course_.value->valid || course_.value->header.frame_id != "base_link"))
  {
    return "Basic course observation missing, invalid or stale";
  }
  if (check_starting && (!starting_.current(ros_now, sensor_timeout_) ||
    !contains(scan_history_, starting_.stamp) || starting_.value->coverage == Assessment::UNKNOWN))
  {
    return "Scan assessment missing or unknown";
  }
  const bool backend_session_changed = std::visit([](const auto & phase) {
    using T = std::decay_t<decltype(phase)>;
    if constexpr (std::is_same_v<T, Armed> || std::is_same_v<T, Reserved> || std::is_same_v<T, Active>) {
      return phase.backend_session_changed;
    }
    return false;
  }, phase_);
  if (backend_session_changed) {
    return "Simulator backend session changed";
  }
  if (!backend_.current(ros_now, sensor_timeout_) || !backend_.value->ready ||
    backend_.value->backend_session_id.empty())
  {
    return "Simulator backend missing, stale or blocked";
  }
  if (!has_motion(ros_now)) {
    return "Simulated motion observation missing, invalid or stale";
  }
  if (!recorder_.current(ros_now, 1.0) || !recorder_.value->ready) {
    return "Recorder missing, stale or blocked";
  }
  return {};
}

void MotionAuthority::tick()
{
  const auto wall = SteadyClock::now();
  const auto ros_now = now().nanoseconds();
  recheck_finish_dwell(ros_now);
  const double dt = std::clamp((ros_now - clock_ros_) * 1e-9, 0.0, 0.05);
  if (ros_now < clock_ros_) {
    clock_reset_ = true;
  }
  if (ros_now > clock_ros_) {
    clock_advanced_ = wall;
  }
  clock_ros_ = ros_now;
  const std::string blocked = blocker(ros_now, !is_active());
  ready_ = blocked.empty();
  if (is_armed() && (!blocked.empty() ||
    current_backend_session_id() != backend_.value->backend_session_id))
  {
    revoke(Outcome::FAULTED, blocked.empty() ? "Simulator backend session changed" : blocked);
  }
  if (const auto * reserved = std::get_if<Reserved>(&phase_);
    reserved && wall >= reserved->deadline)
  {
    const std::string reason = "Start reservation expired without mission intent";
    revoke(Outcome::CANCELLED, reason);
    output(0.0, 0.0, reason);
    return;
  }
  if (!is_armed() && backend_.value) {
    backend_session_id_ = backend_.value->backend_session_id;
  }
  if (is_reserved()) {
    output(0.0, 0.0, "Start reserved, waiting for mission intent");
    return;
  }
  if (!is_active()) {
    const auto * faulted = std::get_if<Faulted>(&phase_);
    const std::string reason = faulted ? faulted->reason :
      blocked.empty() ? (is_armed() ? "Armed and waiting for Start" : "Ready, disarmed") : blocked;
    output(0.0, 0.0, reason);
    return;
  }
  authorize_run(ros_now, wall, dt);
}

const MotionAuthority::PendingRequest * MotionAuthority::find_request(
  const Active & active, const Time & stamp) const
{
  const auto item = std::find_if(active.requests.crbegin(), active.requests.crend(),
    [&](const auto & pending) {
      return pending.value->command.header.stamp == stamp;
    });
  return item == active.requests.crend() ? nullptr : &*item;
}

bool MotionAuthority::request_current(
  const PendingRequest & request, int64_t ros_now, SteadyClock::time_point wall) const
{
  return wall - request.received <= std::chrono::duration<double>(command_timeout_) &&
    current_stamp(request.value->lane_source.stamp, ros_now, sensor_timeout_);
}

const Request * MotionAuthority::request_for(
  const Active & active, const Assessment & assessment,
  int64_t ros_now, SteadyClock::time_point wall) const
{
  const auto * item = find_request(active, assessment.request_source.stamp);
  if (!item || !request_current(*item, ros_now, wall) ||
    !contains(lane_history_, item->value->lane_source.stamp) ||
    !contains(scan_history_, assessment.header.stamp))
  {
    return nullptr;
  }
  return item->value.get();
}

void MotionAuthority::observe_candidate_sources()
{
  auto * active = std::get_if<Active>(&phase_);
  if (!active || !active->unmatched_since) {
    return;
  }
  const auto ros_now = now().nanoseconds();
  if (active->candidate.current(ros_now, command_timeout_) &&
    current_stamp(active->candidate.value->header.stamp, ros_now, sensor_timeout_) &&
    request_for(*active, *active->candidate.value, ros_now, SteadyClock::now()))
  {
    active->unmatched_since.reset();
  }
}

bool MotionAuthority::matches_assessment(const Request & request, const Assessment & assessment)
{
  return request.lane_source.stamp == assessment.lane_source.stamp &&
    assessment.steering_rad == request.command.drive.steering_angle;
}

bool MotionAuthority::covers_stopping_distance(const Assessment & assessment, double needed)
{
  const bool observed = assessment.coverage == Assessment::CLEAR ||
    (assessment.coverage == Assessment::OCCUPIED &&
    std::isfinite(assessment.contact_travel_m) && assessment.contact_travel_m >= 0.0);
  return observed && std::isfinite(assessment.horizon_m) && assessment.horizon_m >= needed;
}

void MotionAuthority::authorize_run(int64_t ros_now, SteadyClock::time_point wall, double dt)
{
  auto * active = std::get_if<Active>(&phase_);
  if (!active) {
    return;
  }
  if (!active->intent.current(ros_now, command_timeout_)) {
    missing_after_activation(*active, "Mission intent missing or expired");
    return;
  }
  if (basic_ && active->basic_state.current(ros_now, command_timeout_) &&
    active->basic_state.value->phase == BasicState::FAULT)
  {
    const auto reason = active->basic_state.value->reason;
    revoke(Outcome::FAULTED, reason);
    output(0.0, 0.0, reason);
    return;
  }
  if (basic_ && !basic_intent_joined(*active, ros_now)) {
    await_basic_join(*active, wall, ros_now,
      "Waiting for matching current Basic state, intent and observations");
    return;
  }
  if (!active->candidate.current(ros_now, command_timeout_) ||
    !current_stamp(active->candidate.value->header.stamp, ros_now, sensor_timeout_))
  {
    missing_after_activation(*active, "Request-bound scan assessment missing or expired");
    return;
  }
  const auto & assessment = *active->candidate.value;
  const auto * matched_request = request_for(*active, assessment, ros_now, wall);
  if (!matched_request) {
    // Cross-topic delivery may expose a matched assessment before its source.
    if (!active->unmatched_since) {
      active->unmatched_since = wall;
    }
    const std::string waiting = "Assessment cannot be associated with current request, scan and lane";
    if (wall - *active->unmatched_since > std::chrono::duration<double>(command_timeout_)) {
      revoke(Outcome::FAULTED, waiting);
      output(0.0, 0.0, waiting);
      return;
    }
    // The neutral output continues a present hold while its new sources join.
    output(0.0, 0.0, waiting,
      basic_ ? basic_finish_hold(*active, ros_now) :
      active->finish_hold_since && active->intent.value->hold);
    return;
  }
  active->unmatched_since.reset();
  const auto & request = *matched_request;
  if (basic_ && (!request_in_basic_epoch(*active, request) ||
    (active->intent.value->hold && request.command.drive.speed != 0.0)))
  {
    await_basic_join(*active, wall, ros_now,
      "Waiting for a request within the active Basic reference");
    return;
  }
  active->basic_unmatched_since.reset();
  if (basic_ && active->intent.value->hold && matches_assessment(request, assessment)) {
    // Live regional uncertainty is compatible with neutral. Propulsion and
    // completion still require qualified exact-request stopping coverage.
    output(0.0, 0.0, "Mission hold", basic_finish_hold(*active, ros_now));
    return;
  }
  const bool occupied = assessment.coverage == Assessment::OCCUPIED;
  const double steering = request.command.drive.steering_angle;
  const double needed = stopping_distance(motion_.value->speed_mps);
  if (!matches_assessment(request, assessment) || !covers_stopping_distance(assessment, needed)) {
    revoke(Outcome::FAULTED, "Scan corridor unknown: " + assessment.reason);
    output(0.0, 0.0, revoked_reason_);
    return;
  }
  if (active->intent.value->hold || (occupied && assessment.contact_travel_m <= needed)) {
    output(0.0, 0.0,
      active->intent.value->hold ? "Mission hold" : "Obstacle veto in stopping envelope",
      active->intent.value->hold);
    return;
  }

  const double permitted_cap = std::min({
    max_speed_, active->intent.value->speed_cap_mps, double{request.command.drive.speed},
    braking_speed(occupied ? assessment.contact_travel_m : assessment.horizon_m)
  });
  const double speed = std::min(permitted_cap, speed_ + acceleration_ * dt);
  output(speed, std::clamp(steering, -max_steering_, max_steering_), "Run authorized");
}

double MotionAuthority::braking_speed(double distance) const
{
  const double delay = deceleration_ * command_timeout_;
  return std::max(0.0, std::sqrt(delay * delay +
    2.0 * deceleration_ * std::max(0.0, distance - margin_)) - delay);
}

void MotionAuthority::missing_after_activation(const Active & active, const std::string & reason)
{
  if (SteadyClock::now() - active.activated_at > std::chrono::duration<double>(command_timeout_)) {
    revoke(Outcome::FAULTED, reason);
  }
  output(0.0, 0.0, reason);
}
}  // namespace uamc::authority
