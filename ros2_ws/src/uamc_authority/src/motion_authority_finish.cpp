#include "motion_authority_node.hpp"

#include <cmath>

namespace uamc::authority
{
bool MotionAuthority::finish_awaited(const Active & active, int64_t ros_now) const
{
  return task_state_current(active, ros_now) &&
    active.task_state.value->finish_status != TaskState::FINISH_NOT_REACHED &&
    active.task_state.value->hold &&
    active.intent.current(ros_now, command_timeout_) && active.intent.value->hold;
}

bool MotionAuthority::finish_marker(const Active & active, int64_t ros_now) const
{
  const auto & rule = finish_rule_;
  if (!finish_awaited(active, ros_now) || !course_.current(ros_now, sensor_timeout_) ||
    stamp_ns(course_.stamp) < stamp_ns(active.task_state.value->epoch_since))
  {
    return false;
  }
  const auto & camera = *course_.value;
  const double yaw = camera.finish_yaw_rad;
  const double distance = camera.finish_distance_m * std::cos(yaw) +
    camera.finish_lateral_m * std::sin(yaw);
  return camera.valid && camera.finish_observed && camera.header.frame_id == "base_link" &&
    std::abs(yaw) <= rule.max_yaw_rad && rule.contains(distance);
}

bool MotionAuthority::finish_route(const Active & active, int64_t ros_now) const
{
  const auto * reference = references_.find(uamc::task::Source::CourseReference);
  return route_ && reference && finish_awaited(active, ros_now) &&
    route_progress_.current(ros_now, sensor_timeout_) && reference->current(ros_now, sensor_timeout_) &&
    route_progress_.stamp == reference->sample.stamp && reference->has(route_progress_.stamp) &&
    route_end_proven(*route_progress_.value, route_->path->length(), route_finish_tolerance_m_,
      ros_now, sensor_timeout_, stamp_ns(active.task_state.value->epoch_since));
}

bool MotionAuthority::finish_bay(const Active & active, int64_t ros_now) const
{
  if (!bay_ || !transforms_ || !finish_awaited(active, ros_now)) {return false;}
  try {
    const auto tf = transforms_->lookupTransform("map", "base_link", tf2::TimePointZero);
    const auto & q = tf.transform.rotation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return current_stamp(tf.header.stamp, ros_now, sensor_timeout_) &&
      stamp_ns(tf.header.stamp) >= stamp_ns(active.task_state.value->epoch_since) &&
      bay_pose_proven(tf.transform.translation.x, tf.transform.translation.y, yaw, *bay_, car_,
        finish_rule_.bay_min_clearance_m, finish_rule_.bay_max_heading_rad);
  } catch (const tf2::TransformException &) {
    return false;
  }
}

void MotionAuthority::receive_motion(const Motion & message)
{
  const auto ros_now = now().nanoseconds();
  const auto stamp = stamp_ns(message.header.stamp);
  const auto previous = stamp_ns(motion_.stamp);
  if (!valid_motion(message) || message.speed_mps > standstill_speed_ ||
    source_gap(motion_.stamp, message.header.stamp, sensor_timeout_) ||
    !current_stamp(message.header.stamp, ros_now, sensor_timeout_))
  {
    invalidate_finish_dwell();
  }
  recheck_finish_dwell(ros_now);
  motion_.update(message, message.header.stamp);
  auto * active = std::get_if<Active>(&phase_);
  if (!active || stamp <= previous || !active->finish_hold_since ||
    stamp <= *active->finish_hold_since || check_finish_evidence(ros_now) == FinishEvidence::Invalid)
  {
    return;
  }

  if (!active->finish_dwell_since) {
    active->finish_dwell_since = stamp;
  }
  if (!active->finish_dwell_complete &&
    (stamp - *active->finish_dwell_since) * 1e-9 >= standstill_dwell_)
  {
    active->finish_dwell_complete = true;
    // Bind COMPLETE to this qualified interval. Routine renewals keep its revision.
    ++revision_;
  }
}

void MotionAuthority::invalidate_finish_dwell()
{
  auto * active = std::get_if<Active>(&phase_);
  if (!active) {
    return;
  }
  active->finish_dwell_since.reset();
  active->proven_finish = Sample<Assessment>{};
  if (active->finish_dwell_complete) {
    active->finish_dwell_complete = false;
    ++revision_;
  }
}

void MotionAuthority::recheck_finish_dwell(int64_t ros_now)
{
  if (const auto * active = std::get_if<Active>(&phase_); active && active->finish_dwell_since) {
    check_finish_evidence(ros_now);
  }
}

MotionAuthority::FinishEvidence MotionAuthority::finish_assessment(
  const Active & active, const Sample<Assessment> & sample, int64_t ros_now) const
{
  if (!sample.current(ros_now, command_timeout_)) {
    return FinishEvidence::Invalid;
  }

  const auto & assessment = *sample.value;
  const double needed = stopping_distance(motion_.value->speed_mps);
  if (!current_stamp(assessment.header.stamp, ros_now, sensor_timeout_) ||
    !current_stamp(assessment.lane_source.stamp, ros_now, sensor_timeout_) ||
    !covers_stopping_distance(assessment, needed))
  {
    return FinishEvidence::Invalid;
  }

  switch (finish_rule_.kind) {
    case uamc::task::FinishKind::RouteEnd:
    case uamc::task::FinishKind::BayPose:
    case uamc::task::FinishKind::MarkerBand:
      // The marker, route end or bay pose is judged independently (finish_marker, finish_route,
      // finish_bay); the scan must leave room to stop.
      if (assessment.coverage == Assessment::OCCUPIED && assessment.contact_travel_m <= needed) {
        return FinishEvidence::Invalid;
      }
      break;
    case uamc::task::FinishKind::ObstacleBand:
      if (assessment.coverage != Assessment::OCCUPIED ||
        !finish_rule_.contains(assessment.nearest_separation_m))
      {
        return FinishEvidence::Invalid;
      }
      break;
  }

  const auto * item = find_request(active, assessment.request_source.stamp);
  if (needs_task_state_ &&
    stamp_ns(assessment.request_source.stamp) < stamp_ns(active.task_state.value->epoch_since))
  {
    return FinishEvidence::Invalid;
  }
  if (needs_task_state_ &&
    stamp_ns(assessment.request_source.stamp) > stamp_ns(active.task_state.stamp))
  {
    return FinishEvidence::AwaitingSources;
  }
  if (item && (!request_current(*item, ros_now, SteadyClock::now()) ||
    item->value->command.drive.speed != 0.0 || !matches_assessment(*item->value, assessment)))
  {
    return FinishEvidence::Invalid;
  }
  if (!item || !request_reference(*item->value) ||
    !request_reference(*item->value)->has(assessment.lane_source.stamp) ||
    !contains(scan_history_, assessment.header.stamp))
  {
    return FinishEvidence::AwaitingSources;
  }
  return FinishEvidence::Qualified;
}

MotionAuthority::FinishEvidence MotionAuthority::check_finish_evidence(int64_t ros_now)
{
  auto * active = std::get_if<Active>(&phase_);
  if (active && active->finish_hold_since && ros_now >= clock_ros_ && blocker(ros_now, false).empty() &&
    active->backend_session_id == backend_.value->backend_session_id &&
    motion_.value->speed_mps <= standstill_speed_ && active->intent.current(ros_now, command_timeout_) &&
    active->intent.value->hold && active->intent.value->speed_cap_mps == 0.0 && speed_ == 0.0 &&
    !active->requests.empty() && active->requests.back().value->command.drive.speed == 0.0 &&
    (finish_rule_.kind != uamc::task::FinishKind::MarkerBand || finish_marker(*active, ros_now)) &&
    (finish_rule_.kind != uamc::task::FinishKind::RouteEnd || finish_route(*active, ros_now)) &&
    (finish_rule_.kind != uamc::task::FinishKind::BayPose || finish_bay(*active, ros_now)))
  {
    const auto latest = finish_assessment(*active, active->candidate, ros_now);
    if (latest == FinishEvidence::Qualified) {
      if (active->proven_finish.stamp != active->candidate.stamp) {
        active->proven_finish = active->candidate;
      }
      return !needs_task_state_ || task_intent_joined(*active, ros_now) ?
        latest : FinishEvidence::AwaitingSources;
    }
    // A healthy renewal can arrive ahead of its request, lane or scan. While
    // they join, only an unexpired proven pair can sustain an existing dwell.
    if (latest == FinishEvidence::AwaitingSources && active->finish_dwell_since &&
      finish_assessment(*active, active->proven_finish, ros_now) == FinishEvidence::Qualified)
    {
      return latest;
    }
  }

  invalidate_finish_dwell();
  return FinishEvidence::Invalid;
}

void MotionAuthority::terminal_service(const uamc_interfaces::msg::RunIdentity & identity, uint64_t revision,
  const std::string & reason, bool complete, Reply & reply)
{
  if (current_session(identity.session_id, reply)) {
    if (complete && matches_run_identity(identity) && expire_run_deadline(SteadyClock::now())) {
      reply.reason = revoked_reason_;
      finish_reply(reply);
      return;
    }
    const auto evidence = complete ? check_finish_evidence(now().nanoseconds()) : FinishEvidence::Invalid;
    const auto * active = std::get_if<Active>(&phase_);
    if (!active || !matches_run_identity(identity)) {
      reply.reason = "Run is no longer active";
    } else if (complete && revision != revision_) {
      reply.reason = "Authority revision is obsolete";
    } else if (complete && (!active->finish_dwell_complete || evidence != FinishEvidence::Qualified)) {
      reply.reason = finish_rule_.kind == uamc::task::FinishKind::MarkerBand ?
        "Finish requires the current marker and continuous measured standstill" :
        finish_rule_.kind == uamc::task::FinishKind::RouteEnd ?
        "Finish requires current route-end evidence and continuous measured standstill" :
        finish_rule_.kind == uamc::task::FinishKind::BayPose ?
        "Finish requires the bay pose measured in the bay and continuous measured standstill" :
        "Finish requires a current obstacle and continuous measured standstill";
    } else {
      revoke(complete ? Outcome::COMPLETED : Outcome::FAULTED, reason);
      reply.accepted = true;
      reply.reason = revoked_reason_;
      output(0.0, 0.0, reply.reason);
    }
  }
  finish_reply(reply);
}
}  // namespace uamc::authority
