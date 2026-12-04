#include "motion_authority.hpp"
#include "motion_authority_node.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>

namespace uamc::authority
{
using namespace std::chrono_literals;

namespace
{
void remember(std::deque<int64_t> & history, int64_t stamp)
{
  if (history.empty() || stamp > history.back()) {
    history.push_back(stamp);
    if (history.size() > 32) {
      history.pop_front();
    }
  }
}
}  // namespace

MotionAuthority::MotionAuthority(const rclcpp::NodeOptions & options)
: Node("motion_authority", options)
{
  state_.identity.session_id = declare_parameter("session_id", std::string{});
  state_.revision = 1;
  max_speed_ = declare_parameter("max_speed", 0.24);
  max_steering_ = declare_parameter("max_steering", 0.5);
  acceleration_ = declare_parameter("max_acceleration", 0.55);
  deceleration_ = declare_parameter("max_deceleration", 1.0);
  sensor_timeout_ = declare_parameter("sensor_timeout_s", 0.35);
  command_timeout_ = declare_parameter("command_timeout_s", 0.2);
  clock_timeout_ = declare_parameter("clock_timeout_s", 0.2);
  margin_ = declare_parameter("stop_margin_m", 0.12);
  standstill_speed_ = declare_parameter("standstill_speed_mps", 0.015);
  standstill_dwell_ = declare_parameter("standstill_dwell_s", 0.45);
  stop_near_ = declare_parameter("stop_near_m", 0.12);
  stop_far_ = declare_parameter("stop_far_m", 0.32);
  const double positive_limits[] = {
    max_speed_, max_steering_, acceleration_, deceleration_, sensor_timeout_,
    command_timeout_, clock_timeout_, margin_, standstill_speed_, standstill_dwell_,
    stop_near_, stop_far_
  };
  if (state_.identity.session_id.empty() ||
    !std::all_of(std::begin(positive_limits), std::end(positive_limits),
      [](double limit) {return std::isfinite(limit) && limit > 0.0;}) ||
    max_steering_ >= 1.4 || stop_far_ <= stop_near_)
  {
    throw std::invalid_argument("Invalid simulated motion authority profile or session");
  }

  const auto task = declare_parameter("task", std::string("obstacle_stop"));
  basic_ = task == "basic_heat";
  if (basic_) {
    finish_near_ = declare_parameter("basic_finish_marker_distance_min_m", 0.44);
    finish_far_ = declare_parameter("basic_finish_marker_distance_max_m", 0.62);
    const double front = declare_parameter("footprint_front", 0.30);
    if (!(front > 0.0 && front < finish_near_ && finish_near_ < finish_far_ &&
      finish_far_ <= 0.65))
    {
      throw std::invalid_argument("Invalid Basic finish band");
    }
    basic_sub_ = create_subscription<BasicState>("/mission/basic_state", 10,
      [this](const BasicState & message) {receive_basic_state(message);});
    course_sub_ = create_subscription<CourseFeatures>("/perception/course_features", 5,
      [this](const CourseFeatures & message) {
        update_finish_input(course_, message, message.header.stamp, sensor_timeout_);
        if (course_.stamp == message.header.stamp && message.valid &&
          message.header.frame_id == "base_link")
        {
          remember(course_history_, stamp_ns(message.header.stamp));
        }
      });
  } else if (task != "obstacle_stop") {
    throw std::invalid_argument("Unknown practice task");
  }

  authorized_ = create_publisher<Authorized>("/drive/authorized", rclcpp::QoS(1));
  status_ = create_publisher<AuthorityStatus>("/authority/status", 10);
  lane_sub_ = create_subscription<Lane>("/perception/lane", 5, [this](const Lane & message) {
    update_finish_input(lane_, message.valid && message.path.header.frame_id == "base_link",
      message.path.header.stamp, sensor_timeout_);
    if (lane_.stamp == message.path.header.stamp && lane_.value.value_or(false)) {
      remember(lane_history_, stamp_ns(message.path.header.stamp));
      observe_candidate_sources();
    }
  });
  scan_sub_ = create_subscription<Scan>("/scan", rclcpp::SensorDataQoS(),
    [this](const Scan & message) {
      update_finish_input(scan_, !message.ranges.empty(), message.header.stamp, sensor_timeout_);
      if (scan_.stamp == message.header.stamp && scan_.value.value_or(false)) {
        remember(scan_history_, stamp_ns(message.header.stamp));
        observe_candidate_sources();
      }
    });
  backend_sub_ = create_subscription<Backend>("/sim/backend", 5,
    [this](const Backend & message) {receive_backend(message);});
  motion_sub_ = create_subscription<Motion>("/feedback/motion", 5,
    [this](const Motion & message) {receive_motion(message);});
  recorder_sub_ = create_subscription<Recorder>("/session/recorder", 5,
    [this](const Recorder & message) {receive_recorder(message);});
  intent_sub_ = create_subscription<Intent>("/mission/intent", 5,
    [this](const Intent & message) {receive_intent(message);});
  request_sub_ = create_subscription<Request>("/drive/request", 5,
    [this](Request::ConstSharedPtr message) {receive_request(std::move(message));});
  assessment_sub_ = create_subscription<Assessment>("/perception/stopping", 10,
    [this](Assessment::ConstSharedPtr message) {receive_assessment(*message);});
  arm_authority_ = create_service<ArmAuthority>("/authority/arm",
    [this](const ArmAuthority::Request::SharedPtr request, ArmAuthority::Response::SharedPtr response) {
      arm_service(request->session_id, request->expected_revision, true, response->reply);
    });
  arm_authority_->configure_introspection(get_clock(), rclcpp::ServicesQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);
  reset_authority_ = create_service<ResetAuthority>("/authority/reset",
    [this](const ResetAuthority::Request::SharedPtr request, ResetAuthority::Response::SharedPtr response) {
      arm_service(request->session_id, request->expected_revision, false, response->reply);
    });
  reset_authority_->configure_introspection(get_clock(), rclcpp::ServicesQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);
  stop_authority_ = create_service<StopAuthority>("/authority/stop",
    [this](const StopAuthority::Request::SharedPtr request, StopAuthority::Response::SharedPtr response) {
      stop_service(request->session_id, response->reply);
    });
  stop_authority_->configure_introspection(get_clock(), rclcpp::ServicesQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);
  register_run_ = create_service<RegisterRun>("/authority/register_run",
    [this](const RegisterRun::Request::SharedPtr request, RegisterRun::Response::SharedPtr response) {
      register_service(request->identity, response->reply);
    });
  register_run_->configure_introspection(get_clock(), rclcpp::ServicesQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);
  cancel_run_ = create_service<CancelRun>("/authority/cancel_run",
    [this](const CancelRun::Request::SharedPtr request, CancelRun::Response::SharedPtr response) {
      cancel_service(request->identity, response->reply);
    });
  cancel_run_->configure_introspection(get_clock(), rclcpp::ServicesQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);
  complete_run_ = create_service<CompleteRun>("/authority/complete_run",
    [this](const CompleteRun::Request::SharedPtr request, CompleteRun::Response::SharedPtr response) {
      terminal_service(request->identity, request->expected_revision, request->reason, true, response->reply);
    });
  complete_run_->configure_introspection(get_clock(), rclcpp::ServicesQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);
  fault_run_ = create_service<FaultRun>("/authority/fault_run",
    [this](const FaultRun::Request::SharedPtr request, FaultRun::Response::SharedPtr response) {
      terminal_service(request->identity, 0, request->reason, false, response->reply);
    });
  fault_run_->configure_introspection(get_clock(), rclcpp::ServicesQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);
  rcl_jump_threshold_t jump{};
  jump.on_clock_change = true;
  jump.min_backward.nanoseconds = -1;
  clock_jump_ = get_clock()->create_jump_callback(
    nullptr, [this](const rcl_time_jump_t &) {clock_reset_ = true;}, jump);
  timer_ = create_wall_timer(20ms, [this]() {tick();});
}

void MotionAuthority::revoke(uint8_t outcome, const std::string & reason)
{
  if (!state_.identity.run_id.empty() || !pending_run_id_.empty()) {
    state_.revoked_run_id = state_.identity.run_id.empty() ? pending_run_id_ : state_.identity.run_id;
    state_.revoked_outcome = outcome;
    state_.revoked_reason = reason;
  }
  if (outcome == Outcome::FAULTED) {
    state_.faulted = true;
    fault_reason_ = reason;
  }
  state_.armed = false;
  state_.identity.run_id.clear();
  pending_run_id_.clear();
  state_.identity.arm_id.clear();
  ++state_.revision;
  finish_dwell_complete_ = false;
  invalidate_finish_dwell();
  finish_hold_since_.reset();
  backend_session_changed_ = false;
  intent_ = Sample<Intent>{};
  basic_state_ = Sample<BasicState>{};
  basic_unmatched_since_.reset();
  candidate_ = Sample<Assessment>{};
  requests_.clear();
  unmatched_since_.reset();
}

void MotionAuthority::output(double speed, double steering, const std::string & reason, bool mission_hold)
{
  const auto time = now();
  if (!mission_hold) {
    finish_hold_since_.reset();
    invalidate_finish_dwell();
  } else if (!finish_hold_since_) {
    finish_hold_since_ = time.nanoseconds();
  }
  speed_ = speed;
  state_.permitted = speed > 0.0;
  state_.reason = reason;
  state_.header.stamp = time;
  Authorized message;
  message.command.header.stamp = state_.header.stamp;
  message.command.header.frame_id = "base_link";
  message.command.drive.speed = speed;
  message.command.drive.steering_angle = speed > 0.0 ? steering : 0.0;
  message.backend_session_id = state_.backend_session_id;
  message.identity.session_id = state_.identity.session_id;
  message.identity.arm_id = state_.identity.arm_id;
  message.identity.run_id = state_.identity.run_id;
  message.sequence = ++sequence_;
  authorized_->publish(message);
  status_->publish(state_);
}

bool MotionAuthority::current_session(const std::string & session, Reply & reply)
{
  if (session == state_.identity.session_id) {return true;}
  reply.reason = "Authority session no longer current";
  return false;
}

void MotionAuthority::finish_reply(Reply & reply)
{
  reply.session_id = state_.identity.session_id;
  reply.revision = state_.revision;
  reply.arm_id = state_.identity.arm_id;
}

void MotionAuthority::arm_service(const std::string & session, uint64_t revision, bool arm, Reply & reply)
{
  if (!current_session(session, reply)) {finish_reply(reply); return;}
  const auto ros_now = now().nanoseconds();
  const std::string blocked = blocker(ros_now, true);
  if (revision != state_.revision) {
    reply.reason = "Authority revision is obsolete";
  } else if (state_.armed || (arm && state_.faulted) || (!arm && !state_.faulted)) {
    reply.reason = "Operation not available in current authority state";
  } else if (!blocked.empty()) {
    reply.reason = blocked;
  } else if (motion_.value->speed_mps > standstill_speed_) {
    reply.reason = "Measured standstill required";
  } else {
    ++state_.revision;
    state_.faulted = false;
    fault_reason_.clear();
    state_.ready = true;
    state_.armed = arm;
    state_.backend_session_id = backend_.value->backend_session_id;
    if (arm) {
      state_.identity.arm_id = state_.identity.session_id + "-" + std::to_string(state_.revision);
    }
    reply.accepted = true;
    reply.reason = arm ? "Armed and waiting for Start" : "Reset, disarmed";
    output(0.0, 0.0, reply.reason);
  }
  finish_reply(reply);
}

void MotionAuthority::stop_service(const std::string & session, Reply & reply)
{
  if (current_session(session, reply)) {
    revoke(Outcome::CANCELLED, "Operator Stop");
    reply.accepted = true;
    reply.reason = "Stop accepted";
    output(0.0, 0.0, state_.faulted ? fault_reason_ : reply.reason);
  }
  finish_reply(reply);
}

void MotionAuthority::cancel_service(const uamc_interfaces::msg::RunIdentity & identity, Reply & reply)
{
  if (current_session(identity.session_id, reply)) {
    if (!matches_run_identity(identity) && !matches_reservation_identity(identity)) {
      reply.reason = "Cancellation targets an obsolete run";
    } else {
      revoke(Outcome::CANCELLED, "Action cancellation");
      reply.accepted = true;
      reply.reason = "Stop accepted";
      output(0.0, 0.0, state_.faulted ? fault_reason_ : reply.reason);
    }
  }
  finish_reply(reply);
}

bool MotionAuthority::matches_run_identity(const uamc_interfaces::msg::RunIdentity & identity) const
{
  return !state_.identity.run_id.empty() && identity == state_.identity;
}

bool MotionAuthority::matches_reservation_identity(const uamc_interfaces::msg::RunIdentity & identity) const
{
  return !pending_run_id_.empty() && identity.session_id == state_.identity.session_id &&
    identity.arm_id == state_.identity.arm_id && identity.run_id == pending_run_id_;
}

void MotionAuthority::register_service(const uamc_interfaces::msg::RunIdentity & identity, Reply & reply)
{
  if (current_session(identity.session_id, reply)) {
    const auto ros_now = now().nanoseconds();
    const std::string blocked = blocker(ros_now, true);
    if (!state_.armed || state_.faulted || !state_.identity.run_id.empty() || !pending_run_id_.empty() ||
      identity.arm_id != state_.identity.arm_id || identity.run_id.empty()) {
      reply.reason = "Start requires a current unused arm";
    } else if (!blocked.empty() || motion_.value->speed_mps > standstill_speed_) {
      reply.reason = blocked.empty() ? "Measured standstill required to Start" : blocked;
    } else {
      pending_run_id_ = identity.run_id;
      reservation_deadline_ = SteadyClock::now() + std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::duration<double>(2.0 * command_timeout_));
      ++state_.revision;
      reply.accepted = true;
      reply.reason = "Start reserved, waiting for mission intent";
      output(0.0, 0.0, reply.reason);
    }
  }
  finish_reply(reply);
}
}  // namespace uamc::authority

namespace uamc
{
std::shared_ptr<rclcpp::Node> make_motion_authority(const rclcpp::NodeOptions & options)
{
  return std::make_shared<authority::MotionAuthority>(options);
}
}  // namespace uamc
