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
  if (matches_reservation_identity(message.identity) && expire_run_deadline(wall)) {return;}
  if (auto * reserved = std::get_if<Reserved>(&phase_);
    reserved && matches_reservation_identity(message.identity) && wall < reserved->deadline)
  {
    Active active;
    active.arm_id = std::move(reserved->arm_id);
    active.run_id = std::move(reserved->run_id);
    active.backend_session_id = std::move(reserved->backend_session_id);
    active.backend_session_changed = reserved->backend_session_changed;
    active.activated_at = wall;
    active.run_deadline = reserved->run_deadline;
    active.task_state = std::move(reserved->task_state);
    phase_ = std::move(active);
    ++revision_;
  }
  if (auto * active = std::get_if<Active>(&phase_); active && matches_run_identity(message.identity)) {
    if (stamp_ns(message.header.stamp) > stamp_ns(active->intent.stamp)) {
      active->previous_intent = active->intent;
    }
    update_finish_input(active->intent, message, message.header.stamp, command_timeout_);
  }
}

void MotionAuthority::receive_task_state(const TaskState & message)
{
  Sample<TaskState> * task_state = nullptr;
  if (auto * active = std::get_if<Active>(&phase_); active && matches_run_identity(message.identity)) {
    task_state = &active->task_state;
  } else if (auto * reserved = std::get_if<Reserved>(&phase_);
    reserved && matches_reservation_identity(message.identity))
  {
    task_state = &reserved->task_state;
  }
  if (!task_state ||
    !current_stamp(message.header.stamp, now().nanoseconds(), command_timeout_))
  {
    return;
  }
  const auto order = order_task_state(task_state->value ? &*task_state->value : nullptr, message);
  if (order == StateOrder::Reject) {
    return;
  }
  if (order == StateOrder::NewEpoch && task_state->value) {
    if (auto * active = std::get_if<Active>(&phase_)) {
      active->finish_hold_since.reset();
    }
    invalidate_finish_dwell();
  }
  update_finish_input(*task_state, message, message.header.stamp, command_timeout_);
}

const std::deque<int64_t> * MotionAuthority::source_history(uamc::task::Source source) const
{
  switch (source) {
    case uamc::task::Source::Camera: return &course_history_;
    case uamc::task::Source::Scan: return &scan_history_;
    case uamc::task::Source::LaneTracker:
    case uamc::task::Source::CourseReference: break;
  }
  const auto * reference = references_.find(source);
  return reference ? &reference->history : nullptr;
}

bool MotionAuthority::task_state_current(const Active & active, int64_t ros_now) const
{
  if (!active.task_state.current(ros_now, command_timeout_) ||
    !matches_run_identity(active.task_state.value->identity))
  {
    return false;
  }
  // Every source the task joins must be named by the state and be fresh.
  for (const auto source : task_->state_sources) {
    const auto & sources = active.task_state.value->sources;
    const std::string name = uamc::task::to_string(source);
    const auto item = std::find_if(sources.begin(), sources.end(),
      [&](const auto & named) {return named.name == name;});
    if (item == sources.end() || !current_stamp(item->source.stamp, ros_now, sensor_timeout_)) {
      return false;
    }
  }
  return true;
}

std::optional<Intent> MotionAuthority::joined_intent(const Active & active, int64_t ros_now) const
{
  if (!active.task_state.value) {
    return std::nullopt;
  }
  return uamc::authority::joined_intent(
    active.intent, active.previous_intent, active.task_state.stamp, ros_now, command_timeout_);
}

bool MotionAuthority::task_intent_joined(const Active & active, int64_t ros_now) const
{
  if (!task_state_current(active, ros_now) || !active.intent.current(ros_now, command_timeout_)) {
    return false;
  }
  const auto & state = *active.task_state.value;
  const auto intent = joined_intent(active, ros_now);
  if (!intent || state.hold != intent->hold) {
    return false;
  }
  for (const auto source : task_->state_sources) {
    const std::string name = uamc::task::to_string(source);
    const auto item = std::find_if(state.sources.begin(), state.sources.end(),
      [&](const auto & named) {return named.name == name;});
    const auto * history = source_history(source);
    if (!history || !contains(*history, item->source.stamp)) {
      return false;
    }
  }
  return true;
}

void MotionAuthority::await_task_join(
  Active & active, SteadyClock::time_point wall, int64_t ros_now, const std::string & reason)
{
  if (!active.state_unmatched_since) {
    active.state_unmatched_since = wall;
  }
  if (wall - *active.state_unmatched_since > std::chrono::duration<double>(command_timeout_)) {
    revoke(Outcome::FAULTED, reason);
    output(0.0, 0.0, reason);
    return;
  }
  output(0.0, 0.0, reason, finish_awaited(active, ros_now));
}

bool MotionAuthority::request_in_epoch(const Active & active, const Request & request) const
{
  const auto stamp = stamp_ns(request.command.header.stamp);
  return stamp >= stamp_ns(active.task_state.value->epoch_since) &&
    stamp <= stamp_ns(active.task_state.stamp);
}

void MotionAuthority::receive_request(Request::ConstSharedPtr message)
{
  auto * active = std::get_if<Active>(&phase_);
  const auto & command = message->command;
  if (!active || !matches_run_identity(message->identity) ||
    !request_reference(*message) ||
    command.header.frame_id != "base_link" || !std::isfinite(command.drive.speed) ||
    !std::isfinite(command.drive.steering_angle) ||
    (command.drive.speed < 0 &&
    !reverse_permitted(*task_, active->task_state.value ? &*active->task_state.value : nullptr)) ||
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

std::string MotionAuthority::capability_blocker(int64_t ros_now, bool check_starting) const
{
  using C = uamc::task::Capability;
  for (const auto capability : task_->capabilities) {
    const auto & provider = capability_providers_.at(capability);
    const std::string prefix = std::string("Required capability ") + uamc::task::to_string(capability) + ": ";
    const bool camera = capability == C::CameraFrames;
    const bool observation = capability == C::SignalState && provider == "observation_node";
    if ((camera && provider != "camera") || (!camera && provider != "truth_observer" && !observation)) {
      return prefix + "unqualified provider " + provider;
    }
    if (provider == "truth_observer" && session_environment_ != "Simulation") {
      return prefix + "truth provider requires Simulation";
    }
    if (camera) {
      if (!camera_frame_.current(ros_now, 0.50) || !camera_frame_.value.value_or(false)) {
        return "Route camera image missing, invalid or stale";
      }
      continue;
    }
    if (!check_starting) {continue;}
    const char * topic = nullptr;
    const char * type = nullptr;
    const Sample<bool> * envelope = nullptr;
    switch (capability) {
      case C::RouteLandmarks:
        topic = "/perception/landmarks"; type = "uamc_interfaces/msg/LandmarkEvent"; break;
      case C::SignalState:
        topic = "/perception/signals"; type = "uamc_interfaces/msg/SignalObservation";
        if (observation) {envelope = &signal_envelope_;} break;
      case C::ConflictOccupancy:
        topic = "/perception/zones"; type = "uamc_interfaces/msg/ZoneObservation";
        envelope = &zone_envelope_; break;
      case C::BayOccupancy:
        topic = "/perception/bays"; type = "uamc_interfaces/msg/BayObservation";
        envelope = &bay_envelope_; break;
      case C::CameraFrames: break;
    }
    const auto endpoints = get_publishers_info_by_topic(topic);
    if (endpoints.size() != 1 || endpoints[0].node_name() != provider ||
      endpoints[0].node_namespace() != "/" || endpoints[0].topic_type() != type)
    {
      return prefix + "missing, duplicate or mismatched publisher";
    }
    if (envelope && (!envelope->current(ros_now, 0.50) || !envelope->value.value_or(false))) {
      return prefix + "missing, invalid or stale envelope";
    }
  }
  return {};
}

std::string MotionAuthority::blocker(int64_t ros_now, bool check_starting) const
{
  if (clock_reset_) {
    return "Simulation clock rolled back. Relaunch to establish a new session";
  }
  if (ros_now <= 0 || SteadyClock::now() - clock_advanced_ > std::chrono::duration<double>(clock_timeout_)) {
    return "Simulation clock missing or paused";
  }
  if (const auto capability = capability_blocker(ros_now, check_starting); !capability.empty()) {
    return capability;
  }
  const bool route_bootstrap = route_ && !is_active() && !is_reserved() &&
    route_feed_.current(ros_now, sensor_timeout_) && route_feed_.value.value_or(false);
  if (!references_.usable(ros_now, sensor_timeout_) && !route_bootstrap) {
    return references_.blocking_reason(ros_now, sensor_timeout_);
  }
  if (!scan_.current(ros_now, sensor_timeout_) || !scan_.value.value_or(false)) {
    return "Scan missing, invalid or stale";
  }
  if (needs_course_ && (!course_.current(ros_now, sensor_timeout_) ||
    !course_.value->valid || course_.value->header.frame_id != "base_link"))
  {
    return task_->title + " course observation missing, invalid or stale";
  }
  if (check_starting && (!starting_.current(ros_now, sensor_timeout_) ||
    !contains(scan_history_, starting_.stamp) ||
    (starting_.value->coverage == Assessment::UNKNOWN &&
    !allows_unobserved_corridor(*starting_.value, stopping_distance(0.0)))))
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

bool MotionAuthority::expire_run_deadline(SteadyClock::time_point wall)
{
  const auto * reserved = std::get_if<Reserved>(&phase_);
  const auto * active = std::get_if<Active>(&phase_);
  const auto deadline = reserved ? reserved->run_deadline : active ? active->run_deadline : std::nullopt;
  if (!deadline || wall < *deadline) {return false;}
  revoke(Outcome::FAULTED, "Run deadline expired");
  output(0.0, 0.0, revoked_reason_);
  return true;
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
  if (expire_run_deadline(wall)) {return;}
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

// The declared reference the request names (parsed from `DriveRequestV2.source`); null for an
// unknown or undeclared source.
const ReferenceInput * MotionAuthority::request_reference(const Request & request) const
{
  const auto source = uamc::task::parse_source(request.source);
  return source && task_->has_reference_source(*source) ? references_.find(*source) : nullptr;
}

bool MotionAuthority::request_current(
  const PendingRequest & request, int64_t ros_now, SteadyClock::time_point wall) const
{
  // `lane_source` is the request's reference-source stamp, whichever source it names (the field
  // name predates the other sources; renaming it would break archived recordings).
  return wall - request.received <= std::chrono::duration<double>(command_timeout_) &&
    request_reference(*request.value) &&
    current_stamp(request.value->lane_source.stamp, ros_now, sensor_timeout_);
}

const Request * MotionAuthority::request_for(
  const Active & active, const Assessment & assessment,
  int64_t ros_now, SteadyClock::time_point wall) const
{
  const auto * item = find_request(active, assessment.request_source.stamp);
  if (!item || !request_current(*item, ros_now, wall) ||
    !request_reference(*item->value)->has(item->value->lane_source.stamp) ||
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

bool MotionAuthority::allows_unobserved_corridor(const Assessment & assessment, double needed) const
{
  return allow_unobserved_stopping_corridor_ && assessment.coverage == Assessment::UNKNOWN &&
    std::isfinite(assessment.horizon_m) && assessment.horizon_m >= needed;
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
  if (needs_task_state_ && active->task_state.current(ros_now, command_timeout_) &&
    active->task_state.value->state == TaskState::STATE_FAULT)
  {
    const auto reason = active->task_state.value->reason;
    revoke(Outcome::FAULTED, reason);
    output(0.0, 0.0, reason);
    return;
  }
  if (needs_task_state_ && !task_intent_joined(*active, ros_now)) {
    await_task_join(*active, wall, ros_now,
      "Waiting for matching current " + task_->title + " state, intent and observations");
    return;
  }
  // The intent this tick acts on: for a task with a state, the one joined to that state.
  const auto joined = needs_task_state_ ? joined_intent(*active, ros_now) : std::nullopt;
  if (needs_task_state_ && !joined) {
    await_task_join(*active, wall, ros_now,
      "Waiting for matching current " + task_->title + " state, intent and observations");
    return;
  }
  const Intent & intent = joined ? *joined : *active->intent.value;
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
      needs_task_state_ ? finish_awaited(*active, ros_now) :
      active->finish_hold_since && intent.hold);
    return;
  }
  active->unmatched_since.reset();
  const auto & request = *matched_request;
  if (needs_task_state_ && (!request_in_epoch(*active, request) ||
    (intent.hold && request.command.drive.speed != 0.0)))
  {
    await_task_join(*active, wall, ros_now,
      "Waiting for a request within the active " + task_->title + " reference");
    return;
  }
  active->state_unmatched_since.reset();
  if (needs_task_state_ && intent.hold && matches_assessment(request, assessment)) {
    // Live regional uncertainty is compatible with neutral. Propulsion and
    // completion still require qualified exact-request stopping coverage.
    output(0.0, 0.0, "Mission hold", finish_awaited(*active, ros_now));
    return;
  }
  // Reverse reaches here only when the task and its state allow it (receive_request). It is
  // judged exactly like forward travel, by magnitude: the assessment for a reverse request
  // sweeps the rear arc (stopping_assessment), matched to this request by stamp and steering.
  const bool backward = request.command.drive.speed < 0.0;
  const bool occupied = assessment.coverage == Assessment::OCCUPIED;
  const double steering = request.command.drive.steering_angle;
  const double needed = stopping_distance(motion_.value->speed_mps);
  const bool unobserved = allows_unobserved_corridor(assessment, needed);
  if (!matches_assessment(request, assessment) ||
    (!unobserved && !covers_stopping_distance(assessment, needed)))
  {
    revoke(Outcome::FAULTED, "Scan corridor unknown: " + assessment.reason);
    output(0.0, 0.0, revoked_reason_);
    return;
  }
  if (intent.hold || (occupied && assessment.contact_travel_m <= needed)) {
    output(0.0, 0.0,
      intent.hold ? "Mission hold" : "Obstacle veto in stopping envelope",
      intent.hold);
    return;
  }

  const double permitted_cap = std::min({
    max_speed_, intent.speed_cap_mps, std::abs(double{request.command.drive.speed}),
    braking_speed(occupied ? assessment.contact_travel_m : assessment.horizon_m)
  });
  // The direction changes only through a measured standstill: a car still rolling the other way
  // is brought to neutral first, and a reverse never starts from a moving car.
  if ((backward && speed_ > 0.0) || (!backward && speed_ < 0.0) ||
    (backward && speed_ == 0.0 && motion_.value->speed_mps > standstill_speed_))
  {
    output(0.0, 0.0, "Direction change waits for measured standstill");
    return;
  }
  const double magnitude = std::min(permitted_cap, std::abs(speed_) + acceleration_ * dt);
  output(backward ? -magnitude : magnitude, std::clamp(steering, -max_steering_, max_steering_),
    unobserved ? "Commissioning: scan corridor unknown: " + assessment.reason : "Run authorized");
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
