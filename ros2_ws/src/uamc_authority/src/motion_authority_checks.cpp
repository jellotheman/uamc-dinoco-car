#include "motion_authority_node.hpp"

#include <algorithm>
#include <cmath>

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

template<typename Message>
bool MotionAuthority::matches_run(const Message & message) const
{
  return !state_.identity.run_id.empty() && message.identity.session_id == state_.identity.session_id &&
    message.identity.arm_id == state_.identity.arm_id && message.identity.run_id == state_.identity.run_id;
}

template<typename Message>
bool MotionAuthority::matches_reservation(const Message & message) const
{
  return !pending_run_id_.empty() && message.identity.session_id == state_.identity.session_id &&
    message.identity.arm_id == state_.identity.arm_id && message.identity.run_id == pending_run_id_;
}

void MotionAuthority::receive_backend(const Backend & message)
{
  const auto ros_now = now().nanoseconds();
  if (state_.armed && message.backend_session_id != state_.backend_session_id) {
    if (stamp_ns(message.header.stamp) > stamp_ns(backend_.stamp) &&
      current_stamp(message.header.stamp, ros_now, sensor_timeout_))
    {
      backend_session_changed_ = true;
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
  if (!state_.armed || same_source) {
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
    if (matches_run(message)) {
      invalidate_finish_dwell();
    }
    return;
  }
  const auto wall = SteadyClock::now();
  if (matches_reservation(message) && wall < reservation_deadline_) {
    state_.identity.run_id.swap(pending_run_id_);
    activated_at_ = wall;
    ++state_.revision;
  }
  if (matches_run(message)) {
    update_finish_input(intent_, message, message.header.stamp, command_timeout_);
  }
}

void MotionAuthority::receive_basic_state(const BasicState & message)
{
  const auto stamp = stamp_ns(message.header.stamp);
  const auto reference = stamp_ns(message.reference_since);
  const auto previous = stamp_ns(basic_state_.stamp);
  if ((!matches_run(message) && !matches_reservation(message)) || stamp <= previous ||
    !current_stamp(message.header.stamp, now().nanoseconds(), command_timeout_) ||
    message.header.frame_id != "base_link" || message.phase > BasicState::FAULT ||
    !std::isfinite(message.progress_m) || message.progress_m < 0.0 ||
    !(reference > 0 && reference <= stamp))
  {
    return;
  }
  if (basic_state_.value) {
    const auto & old = *basic_state_.value;
    const bool changed = old.phase != message.phase || old.hold != message.hold;
    const bool new_epoch = old.reference_since != message.reference_since;
    if ((changed && !new_epoch) || (new_epoch && reference <= previous) ||
      message.phase < old.phase || message.progress_m < old.progress_m)
    {
      return;
    }
    if (new_epoch) {
      finish_hold_since_.reset();
      invalidate_finish_dwell();
    }
  }
  update_finish_input(basic_state_, message, message.header.stamp, command_timeout_);
}

bool MotionAuthority::basic_state_current(int64_t ros_now) const
{
  return basic_state_.current(ros_now, command_timeout_) && matches_run(*basic_state_.value) &&
    current_stamp(basic_state_.value->camera_source.stamp, ros_now, sensor_timeout_) &&
    current_stamp(basic_state_.value->scan_source.stamp, ros_now, sensor_timeout_);
}

bool MotionAuthority::basic_intent_joined(int64_t ros_now) const
{
  if (!basic_state_current(ros_now) || !intent_.current(ros_now, command_timeout_)) {
    return false;
  }
  const auto & state = *basic_state_.value;
  return basic_state_.stamp == intent_.stamp && state.hold == intent_.value->hold &&
    contains(course_history_, state.camera_source.stamp) && contains(scan_history_, state.scan_source.stamp);
}

void MotionAuthority::await_basic_join(
  SteadyClock::time_point wall, int64_t ros_now, const std::string & reason)
{
  if (!basic_unmatched_since_) {
    basic_unmatched_since_ = wall;
  }
  if (wall - *basic_unmatched_since_ > std::chrono::duration<double>(command_timeout_)) {
    revoke(Outcome::FAULTED, reason);
    output(0.0, 0.0, reason);
    return;
  }
  output(0.0, 0.0, reason, basic_finish_hold(ros_now));
}

bool MotionAuthority::request_in_basic_epoch(const Request & request) const
{
  const auto stamp = stamp_ns(request.command.header.stamp);
  return stamp >= stamp_ns(basic_state_.value->reference_since) && stamp <= stamp_ns(basic_state_.stamp);
}

void MotionAuthority::receive_request(Request::ConstSharedPtr message)
{
  const auto & command = message->command;
  if (!matches_run(*message) || message->source != "lane_tracker" ||
    command.header.frame_id != "base_link" || !std::isfinite(command.drive.speed) ||
    !std::isfinite(command.drive.steering_angle) || command.drive.speed < 0 ||
    std::abs(command.drive.steering_angle) > max_steering_ + 1e-6 ||
    !current_stamp(command.header.stamp, now().nanoseconds(), command_timeout_))
  {
    return;
  }
  if (requests_.empty() ||
    stamp_ns(command.header.stamp) > stamp_ns(requests_.back().value->command.header.stamp))
  {
    const auto ros_now = now().nanoseconds();
    recheck_finish_dwell(ros_now);
    requests_.push_back({std::move(message), SteadyClock::now()});
    if (requests_.size() > 16) {
      requests_.pop_front();
    }
    recheck_finish_dwell(ros_now);
    observe_candidate_sources();
  }
}

void MotionAuthority::receive_assessment(const Assessment & message)
{
  if (message.identity.session_id != state_.identity.session_id) {
    return;
  }
  if (matches_run(message)) {
    if (message.header.frame_id != "base_link") {
      invalidate_finish_dwell();
      return;
    }
    if (candidate_.value &&
      stamp_ns(message.request_source.stamp) > stamp_ns(candidate_.stamp) &&
      source_gap(candidate_.value->header.stamp, message.header.stamp, sensor_timeout_))
    {
      invalidate_finish_dwell();
    }
    update_finish_input(candidate_, message, message.request_source.stamp, command_timeout_);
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
  if (backend_session_changed_) {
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
  const std::string blocked = blocker(ros_now, state_.identity.run_id.empty());
  state_.ready = blocked.empty();
  if (state_.armed && (!blocked.empty() ||
    state_.backend_session_id != backend_.value->backend_session_id))
  {
    revoke(Outcome::FAULTED, blocked.empty() ? "Simulator backend session changed" : blocked);
  }
  if (!pending_run_id_.empty() && wall >= reservation_deadline_) {
    const std::string reason = "Start reservation expired without mission intent";
    revoke(Outcome::CANCELLED, reason);
    output(0.0, 0.0, reason);
    return;
  }
  if (!state_.armed && backend_.value) {
    state_.backend_session_id = backend_.value->backend_session_id;
  }
  if (!pending_run_id_.empty()) {
    output(0.0, 0.0, "Start reserved, waiting for mission intent");
    return;
  }
  if (state_.identity.run_id.empty()) {
    const std::string reason = state_.faulted ? fault_reason_ :
      blocked.empty() ? (state_.armed ? "Armed and waiting for Start" : "Ready, disarmed") : blocked;
    output(0.0, 0.0, reason);
    return;
  }
  authorize_run(ros_now, wall, dt);
}

const MotionAuthority::PendingRequest * MotionAuthority::find_request(const Time & stamp) const
{
  const auto item = std::find_if(requests_.crbegin(), requests_.crend(), [&](const auto & pending) {
    return pending.value->command.header.stamp == stamp;
  });
  return item == requests_.crend() ? nullptr : &*item;
}

bool MotionAuthority::request_current(
  const PendingRequest & request, int64_t ros_now, SteadyClock::time_point wall) const
{
  return wall - request.received <= std::chrono::duration<double>(command_timeout_) &&
    current_stamp(request.value->lane_source.stamp, ros_now, sensor_timeout_);
}

const Request * MotionAuthority::request_for(
  const Assessment & assessment, int64_t ros_now, SteadyClock::time_point wall) const
{
  const auto * item = find_request(assessment.request_source.stamp);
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
  if (!unmatched_since_) {
    return;
  }
  const auto ros_now = now().nanoseconds();
  if (candidate_.current(ros_now, command_timeout_) &&
    current_stamp(candidate_.value->header.stamp, ros_now, sensor_timeout_) &&
    request_for(*candidate_.value, ros_now, SteadyClock::now()))
  {
    unmatched_since_.reset();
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
  if (!intent_.current(ros_now, command_timeout_)) {
    missing_after_activation("Mission intent missing or expired");
    return;
  }
  if (basic_ && basic_state_.current(ros_now, command_timeout_) &&
    basic_state_.value->phase == BasicState::FAULT)
  {
    const auto reason = basic_state_.value->reason;
    revoke(Outcome::FAULTED, reason);
    output(0.0, 0.0, reason);
    return;
  }
  if (basic_ && !basic_intent_joined(ros_now)) {
    await_basic_join(wall, ros_now, "Waiting for matching current Basic state, intent and observations");
    return;
  }
  if (!candidate_.current(ros_now, command_timeout_) ||
    !current_stamp(candidate_.value->header.stamp, ros_now, sensor_timeout_))
  {
    missing_after_activation("Request-bound scan assessment missing or expired");
    return;
  }
  const auto & assessment = *candidate_.value;
  const auto * matched_request = request_for(assessment, ros_now, wall);
  if (!matched_request) {
    // Cross-topic delivery may expose a matched assessment before its source.
    if (!unmatched_since_) {
      unmatched_since_ = wall;
    }
    const std::string waiting = "Assessment cannot be associated with current request, scan and lane";
    if (wall - *unmatched_since_ > std::chrono::duration<double>(command_timeout_)) {
      revoke(Outcome::FAULTED, waiting);
      output(0.0, 0.0, waiting);
      return;
    }
    // The neutral output continues a present hold while its new sources join.
    output(0.0, 0.0, waiting,
      basic_ ? basic_finish_hold(ros_now) : finish_hold_since_ && intent_.value->hold);
    return;
  }
  unmatched_since_.reset();
  const auto & request = *matched_request;
  if (basic_ && (!request_in_basic_epoch(request) ||
    (intent_.value->hold && request.command.drive.speed != 0.0)))
  {
    await_basic_join(wall, ros_now, "Waiting for a request within the active Basic reference");
    return;
  }
  basic_unmatched_since_.reset();
  if (basic_ && intent_.value->hold && matches_assessment(request, assessment)) {
    // Live regional uncertainty is compatible with neutral. Propulsion and
    // completion still require qualified exact-request stopping coverage.
    output(0.0, 0.0, "Mission hold", basic_finish_hold(ros_now));
    return;
  }
  const bool occupied = assessment.coverage == Assessment::OCCUPIED;
  const double steering = request.command.drive.steering_angle;
  const double needed = stopping_distance(motion_.value->speed_mps);
  if (!matches_assessment(request, assessment) || !covers_stopping_distance(assessment, needed)) {
    revoke(Outcome::FAULTED, "Scan corridor unknown: " + assessment.reason);
    output(0.0, 0.0, state_.revoked_reason);
    return;
  }
  if (intent_.value->hold || (occupied && assessment.contact_travel_m <= needed)) {
    output(0.0, 0.0, intent_.value->hold ? "Mission hold" : "Obstacle veto in stopping envelope",
      intent_.value->hold);
    return;
  }

  const double permitted_cap = std::min({
    max_speed_, intent_.value->speed_cap_mps, double{request.command.drive.speed},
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

void MotionAuthority::missing_after_activation(const std::string & reason)
{
  if (SteadyClock::now() - activated_at_ > std::chrono::duration<double>(command_timeout_)) {
    revoke(Outcome::FAULTED, reason);
  }
  output(0.0, 0.0, reason);
}
}  // namespace uamc::authority
