#include "motion_authority_node.hpp"

#include <cmath>

namespace uamc::authority
{
bool MotionAuthority::basic_finish_hold(int64_t ros_now) const
{
  return basic_state_current(ros_now) && basic_state_.value->phase == BasicState::STOP_AT_FINISH &&
    basic_state_.value->hold && intent_.current(ros_now, command_timeout_) && intent_.value->hold;
}

bool MotionAuthority::basic_finish_marker(int64_t ros_now) const
{
  if (!basic_finish_hold(ros_now) || !course_.current(ros_now, sensor_timeout_) ||
    stamp_ns(course_.stamp) < stamp_ns(basic_state_.value->reference_since))
  {
    return false;
  }
  const auto & camera = *course_.value;
  const double yaw = camera.finish_yaw_rad;
  const double distance = camera.finish_distance_m * std::cos(yaw) +
    camera.finish_lateral_m * std::sin(yaw);
  return camera.valid && camera.finish_observed && camera.header.frame_id == "base_link" &&
    std::abs(yaw) <= 0.35 && distance >= finish_near_ && distance <= finish_far_;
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
  if (stamp <= previous || !finish_hold_since_ || stamp <= *finish_hold_since_ ||
    check_finish_evidence(ros_now) == FinishEvidence::Invalid)
  {
    return;
  }

  if (!finish_dwell_since_) {
    finish_dwell_since_ = stamp;
  }
  if (!finish_dwell_complete_ && (stamp - *finish_dwell_since_) * 1e-9 >= standstill_dwell_) {
    finish_dwell_complete_ = true;
    // Bind COMPLETE to this qualified interval. Routine renewals keep its revision.
    ++state_.revision;
  }
}

void MotionAuthority::invalidate_finish_dwell()
{
  finish_dwell_since_.reset();
  proven_finish_ = Sample<Assessment>{};
  if (finish_dwell_complete_) {
    finish_dwell_complete_ = false;
    ++state_.revision;
  }
}

void MotionAuthority::recheck_finish_dwell(int64_t ros_now)
{
  if (finish_dwell_since_) {
    check_finish_evidence(ros_now);
  }
}

MotionAuthority::FinishEvidence MotionAuthority::finish_assessment(const Sample<Assessment> & sample, int64_t ros_now) const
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

  if (basic_) {
    if (assessment.coverage == Assessment::OCCUPIED && assessment.contact_travel_m <= needed) {
      return FinishEvidence::Invalid;
    }
  } else if (assessment.coverage != Assessment::OCCUPIED ||
    !(assessment.nearest_separation_m >= stop_near_ &&
    assessment.nearest_separation_m <= stop_far_))
  {
    return FinishEvidence::Invalid;
  }

  const auto * item = find_request(assessment.request_source.stamp);
  if (basic_ && stamp_ns(assessment.request_source.stamp) < stamp_ns(basic_state_.value->reference_since)) {
    return FinishEvidence::Invalid;
  }
  if (basic_ && stamp_ns(assessment.request_source.stamp) > stamp_ns(basic_state_.stamp)) {
    return FinishEvidence::AwaitingSources;
  }
  if (item && (!request_current(*item, ros_now, SteadyClock::now()) ||
    item->value->command.drive.speed != 0.0 || !matches_assessment(*item->value, assessment)))
  {
    return FinishEvidence::Invalid;
  }
  if (!item || !contains(lane_history_, assessment.lane_source.stamp) ||
    !contains(scan_history_, assessment.header.stamp))
  {
    return FinishEvidence::AwaitingSources;
  }
  return FinishEvidence::Qualified;
}

MotionAuthority::FinishEvidence MotionAuthority::check_finish_evidence(int64_t ros_now)
{
  if (finish_hold_since_ && ros_now >= clock_ros_ && blocker(ros_now, false).empty() &&
    state_.backend_session_id == backend_.value->backend_session_id &&
    motion_.value->speed_mps <= standstill_speed_ && intent_.current(ros_now, command_timeout_) &&
    intent_.value->hold && intent_.value->speed_cap_mps == 0.0 && speed_ == 0.0 &&
    !requests_.empty() && requests_.back().value->command.drive.speed == 0.0 &&
    (!basic_ || basic_finish_marker(ros_now)))
  {
    const auto latest = finish_assessment(candidate_, ros_now);
    if (latest == FinishEvidence::Qualified) {
      if (proven_finish_.stamp != candidate_.stamp) {
        proven_finish_ = candidate_;
      }
      return !basic_ || basic_intent_joined(ros_now) ? latest : FinishEvidence::AwaitingSources;
    }
    // A healthy renewal can arrive ahead of its request, lane or scan. While
    // they join, only an unexpired proven pair can sustain an existing dwell.
    if (latest == FinishEvidence::AwaitingSources && finish_dwell_since_ &&
      finish_assessment(proven_finish_, ros_now) == FinishEvidence::Qualified)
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
    const auto evidence = complete ? check_finish_evidence(now().nanoseconds()) : FinishEvidence::Invalid;
    if (!matches_run_identity(identity)) {
      reply.reason = "Run is no longer active";
    } else if (complete && revision != state_.revision) {
      reply.reason = "Authority revision is obsolete";
    } else if (complete && (!finish_dwell_complete_ || evidence != FinishEvidence::Qualified)) {
      reply.reason = basic_ ? "Finish requires the current marker and continuous measured standstill" :
        "Finish requires a current obstacle and continuous measured standstill";
    } else {
      revoke(complete ? Outcome::COMPLETED : Outcome::FAULTED, reason);
      reply.accepted = true;
      reply.reason = state_.revoked_reason;
      output(0.0, 0.0, reply.reason);
    }
  }
  finish_reply(reply);
}
}  // namespace uamc::authority
