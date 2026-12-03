#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status.hpp"
#include "uamc_interfaces/msg/authorized_drive.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"
#include "uamc_interfaces/msg/drive_intent.hpp"
#include "uamc_interfaces/msg/drive_request.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/recorder_status.hpp"
#include "uamc_interfaces/msg/stopping_assessment.hpp"
#include "uamc_interfaces/srv/change_authority.hpp"
#include "uamc_perception/sample.hpp"

namespace uamc
{
using namespace std::chrono_literals;
using AuthorityStatus = uamc_interfaces::msg::AuthorityStatus;
using Authorized = uamc_interfaces::msg::AuthorizedDrive;
using Backend = uamc_interfaces::msg::BackendStatus;
using Intent = uamc_interfaces::msg::DriveIntent;
using Lane = uamc_interfaces::msg::LaneObservation;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Recorder = uamc_interfaces::msg::RecorderStatus;
using Request = uamc_interfaces::msg::DriveRequest;
using Scan = sensor_msgs::msg::LaserScan;
using Assessment = uamc_interfaces::msg::StoppingAssessment;
using Control = uamc_interfaces::srv::ChangeAuthority;
using Outcome = uamc_interfaces::action::DrivePractice::Result;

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

bool contains(const std::deque<int64_t> & history, const Time & stamp)
{
  return std::find(history.begin(), history.end(), stamp_ns(stamp)) != history.end();
}
}  // namespace

class MotionAuthority : public rclcpp::Node
{
public:
  MotionAuthority() : Node("motion_authority")
  {
    state_.session_id = declare_parameter("session_id", std::string{});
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
    stop_near_ = declare_parameter("stop_near_m", 0.12);
    stop_far_ = declare_parameter("stop_far_m", 0.32);
    const double positive_limits[] = {
      max_speed_, max_steering_, acceleration_, deceleration_, sensor_timeout_,
      command_timeout_, clock_timeout_, margin_, standstill_speed_, stop_near_, stop_far_
    };
    if (state_.session_id.empty() ||
      !std::all_of(std::begin(positive_limits), std::end(positive_limits),
        [](double limit) {return std::isfinite(limit) && limit > 0.0;}) ||
      max_steering_ >= 1.4 || stop_far_ <= stop_near_)
    {
      throw std::invalid_argument("Invalid simulated motion authority profile or session");
    }

    authorized_ = create_publisher<Authorized>("/drive/authorized", rclcpp::QoS(1));
    status_ = create_publisher<AuthorityStatus>("/authority/status", 10);
    lane_sub_ = create_subscription<Lane>("/perception/lane", 5, [this](const Lane & message) {
      lane_.update(message.valid && message.path.header.frame_id == "base_link",
        message.path.header.stamp);
      if (lane_.stamp == message.path.header.stamp && lane_.value.value_or(false)) {
        remember(lane_history_, stamp_ns(message.path.header.stamp));
      }
    });
    scan_sub_ = create_subscription<Scan>("/scan", rclcpp::SensorDataQoS(),
      [this](const Scan & message) {
        scan_.update(!message.ranges.empty(), message.header.stamp);
        if (scan_.stamp == message.header.stamp && scan_.value.value_or(false)) {
          remember(scan_history_, stamp_ns(message.header.stamp));
        }
      });
    backend_sub_ = create_subscription<Backend>("/sim/backend", 5, [this](const Backend & message) {
      backend_.update(message, message.header.stamp);
    });
    motion_sub_ = create_subscription<Motion>("/feedback/motion", 5, [this](const Motion & message) {
      motion_.update(message, message.header.stamp);
    });
    recorder_sub_ = create_subscription<Recorder>("/session/recorder", 5,
      [this](const Recorder & message) {recorder_.update(message, message.header.stamp);});
    intent_sub_ = create_subscription<Intent>("/mission/intent", 5,
      [this](const Intent & message) {receive_intent(message);});
    request_sub_ = create_subscription<Request>("/drive/request", 5,
      [this](Request::ConstSharedPtr message) {receive_request(std::move(message));});
    assessment_sub_ = create_subscription<Assessment>("/perception/stopping", 10,
      [this](Assessment::ConstSharedPtr message) {receive_assessment(*message);});
    control_ = create_service<Control>("/authority/control",
      [this](const Control::Request::SharedPtr request, Control::Response::SharedPtr reply) {
        handle(*request, *reply);
      });
    control_->configure_introspection(
      get_clock(), rclcpp::ServicesQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);
    timer_ = create_wall_timer(20ms, [this]() {tick();});
  }

private:
  template<typename Message>
  bool matches_run(const Message & message) const
  {
    return !state_.run_id.empty() && message.session_id == state_.session_id &&
      message.arm_id == state_.arm_id && message.run_id == state_.run_id;
  }

  template<typename Message>
  bool matches_reservation(const Message & message) const
  {
    return !pending_run_id_.empty() && message.session_id == state_.session_id &&
      message.arm_id == state_.arm_id && message.run_id == pending_run_id_;
  }

  void receive_intent(const Intent & message)
  {
    if (!std::isfinite(message.speed_cap_mps) || message.speed_cap_mps < 0.0 ||
      !current_stamp(message.header.stamp, now().nanoseconds(), command_timeout_))
    {
      return;
    }
    const auto wall = SteadyClock::now();
    if (matches_reservation(message) && wall < reservation_deadline_) {
      state_.run_id.swap(pending_run_id_);
      activated_at_ = wall;
      ++state_.revision;
    }
    if (matches_run(message)) {
      intent_.update(message, message.header.stamp);
    }
  }

  void receive_request(Request::ConstSharedPtr message)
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
      requests_.push_back({std::move(message), SteadyClock::now()});
      if (requests_.size() > 16) {
        requests_.pop_front();
      }
    }
  }

  void receive_assessment(const Assessment & message)
  {
    if (message.session_id != state_.session_id || message.header.frame_id != "base_link") {
      return;
    }
    if (message.run_id.empty() && message.arm_id.empty()) {
      starting_.update(message, message.header.stamp);
    } else if (matches_run(message)) {
      candidate_.update(message, message.request_stamp);
    }
  }

  double stopping_distance(double speed) const
  {
    return margin_ + speed * command_timeout_ + speed * speed / (2.0 * deceleration_);
  }

  bool has_motion(int64_t ros_now) const
  {
    return motion_.current(ros_now, sensor_timeout_) && motion_.value->valid &&
      std::isfinite(motion_.value->speed_mps) && motion_.value->speed_mps >= 0.0 &&
      motion_.value->header.frame_id == "base_link" && backend_.value &&
      motion_.value->backend_session_id == backend_.value->backend_session_id;
  }

  std::string blocker(int64_t ros_now, bool check_starting) const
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
    if (check_starting && (!starting_.current(ros_now, sensor_timeout_) ||
      !contains(scan_history_, starting_.stamp) || starting_.value->coverage == Assessment::UNKNOWN))
    {
      return "Scan assessment missing or unknown";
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

  void tick()
  {
    const auto wall = SteadyClock::now();
    const auto ros_now = now().nanoseconds();
    const double dt = std::clamp((ros_now - clock_ros_) * 1e-9, 0.0, 0.05);
    if (ros_now < clock_ros_) {
      clock_reset_ = true;
    }
    if (ros_now > clock_ros_) {
      clock_advanced_ = wall;
    }
    clock_ros_ = ros_now;
    const std::string blocked = blocker(ros_now, state_.run_id.empty());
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
    if (state_.run_id.empty()) {
      const std::string reason = state_.faulted ? fault_reason_ :
        blocked.empty() ? (state_.armed ? "Armed and waiting for Start" : "Ready, disarmed") : blocked;
      output(0.0, 0.0, reason);
      return;
    }
    authorize_run(ros_now, wall, dt);
  }

  const Request * request_for(
    const Assessment & assessment, int64_t ros_now, SteadyClock::time_point wall) const
  {
    const auto item = std::find_if(requests_.crbegin(), requests_.crend(), [&](const auto & pending) {
      return pending.value->command.header.stamp == assessment.request_stamp;
    });
    if (item == requests_.crend() ||
      wall - item->received > std::chrono::duration<double>(command_timeout_) ||
      !current_stamp(item->value->lane_stamp, ros_now, sensor_timeout_) ||
      !contains(lane_history_, item->value->lane_stamp) ||
      !contains(scan_history_, assessment.header.stamp))
    {
      return nullptr;
    }
    return item->value.get();
  }

  static bool covers_stopping_distance(
    const Assessment & assessment, const Request & request, double needed)
  {
    const bool observed = assessment.coverage == Assessment::CLEAR ||
      (assessment.coverage == Assessment::OCCUPIED &&
      std::isfinite(assessment.contact_travel_m) && assessment.contact_travel_m >= 0.0);
    return observed && request.lane_stamp == assessment.lane_stamp &&
      assessment.steering_rad == request.command.drive.steering_angle &&
      std::isfinite(assessment.horizon_m) && assessment.horizon_m >= needed;
  }

  void authorize_run(int64_t ros_now, SteadyClock::time_point wall, double dt)
  {
    if (!intent_.current(ros_now, command_timeout_)) {
      missing_after_activation("Mission intent missing or expired");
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
      }
      output(0.0, 0.0, waiting);
      return;
    }
    unmatched_since_.reset();
    const auto & request = *matched_request;
    const bool occupied = assessment.coverage == Assessment::OCCUPIED;
    const double steering = request.command.drive.steering_angle;
    const double needed = stopping_distance(motion_.value->speed_mps);
    if (!covers_stopping_distance(assessment, request, needed)) {
      revoke(Outcome::FAULTED, "Scan corridor unknown: " + assessment.reason);
      output(0.0, 0.0, state_.revoked_reason);
      return;
    }
    if (intent_.value->hold || (occupied && assessment.contact_travel_m <= needed)) {
      output(0.0, 0.0, intent_.value->hold ? "Mission hold" : "Obstacle veto in stopping envelope");
      return;
    }

    const double permitted_cap = std::min({
      max_speed_, intent_.value->speed_cap_mps, double{request.command.drive.speed},
      braking_speed(occupied ? assessment.contact_travel_m : assessment.horizon_m)
    });
    const double speed = std::min(permitted_cap, speed_ + acceleration_ * dt);
    output(speed, std::clamp(steering, -max_steering_, max_steering_), "Run authorized");
  }

  double braking_speed(double distance) const
  {
    const double delay = deceleration_ * command_timeout_;
    return std::max(0.0, std::sqrt(delay * delay +
      2.0 * deceleration_ * std::max(0.0, distance - margin_)) - delay);
  }

  void missing_after_activation(const std::string & reason)
  {
    if (SteadyClock::now() - activated_at_ > std::chrono::duration<double>(command_timeout_)) {
      revoke(Outcome::FAULTED, reason);
    }
    output(0.0, 0.0, reason);
  }

  void revoke(uint8_t outcome, const std::string & reason)
  {
    if (!state_.run_id.empty() || !pending_run_id_.empty()) {
      state_.revoked_run_id = state_.run_id.empty() ? pending_run_id_ : state_.run_id;
      state_.revoked_outcome = outcome;
      state_.revoked_reason = reason;
    }
    if (outcome == Outcome::FAULTED) {
      state_.faulted = true;
      fault_reason_ = reason;
    }
    state_.armed = false;
    state_.run_id.clear();
    pending_run_id_.clear();
    state_.arm_id.clear();
    ++state_.revision;
    intent_ = Sample<Intent>{};
    candidate_ = Sample<Assessment>{};
    requests_.clear();
    unmatched_since_.reset();
  }

  void output(double speed, double steering, const std::string & reason)
  {
    speed_ = speed;
    state_.permitted = speed > 0.0;
    state_.reason = reason;
    state_.header.stamp = now();
    Authorized message;
    message.command.header.stamp = state_.header.stamp;
    message.command.header.frame_id = "base_link";
    message.command.drive.speed = speed;
    message.command.drive.steering_angle = speed > 0.0 ? steering : 0.0;
    message.backend_session_id = state_.backend_session_id;
    message.session_id = state_.session_id;
    message.arm_id = state_.arm_id;
    message.run_id = state_.run_id;
    message.sequence = ++sequence_;
    authorized_->publish(message);
    status_->publish(state_);
  }

  void handle(const Control::Request & request, Control::Response & reply)
  {
    if (request.session_id != state_.session_id) {
      reply.reason = "Authority session no longer current";
    } else {
      handle_current(request, reply);
    }
    reply.session_id = state_.session_id;
    reply.revision = state_.revision;
    reply.arm_id = state_.arm_id;
  }

  void arm_or_reset(const Control::Request & request, Control::Response & reply, int64_t ros_now)
  {
    const bool arm = request.operation == Control::Request::ARM;
    const std::string blocked = blocker(ros_now, true);
    if (request.revision != state_.revision) {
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
        state_.arm_id = state_.session_id + "-" + std::to_string(state_.revision);
      }
      reply.accepted = true;
      reply.reason = arm ? "Armed and waiting for Start" : "Reset, disarmed";
      output(0.0, 0.0, reply.reason);
    }
  }

  bool terminal_evidence_current(int64_t ros_now) const
  {
    // Recheck independent inputs at revocation, including changes that
    // arrived after mission sent its completion request.
    if (!blocker(ros_now, false).empty() || motion_.value->speed_mps > standstill_speed_ ||
      !intent_.current(ros_now, command_timeout_) || !intent_.value->hold || speed_ != 0.0 ||
      !candidate_.current(ros_now, command_timeout_) ||
      !current_stamp(candidate_.value->header.stamp, ros_now, sensor_timeout_))
    {
      return false;
    }
    const auto & assessment = *candidate_.value;
    const auto * request = request_for(assessment, ros_now, SteadyClock::now());
    return request && request->command.drive.speed == 0.0 &&
      covers_stopping_distance(assessment, *request, stopping_distance(motion_.value->speed_mps)) &&
      assessment.coverage == Assessment::OCCUPIED &&
      assessment.nearest_separation_m >= stop_near_ &&
      assessment.nearest_separation_m <= stop_far_;
  }

  void handle_current(const Control::Request & request, Control::Response & reply)
  {
    const auto ros_now = now().nanoseconds();
    switch (request.operation) {
      case Control::Request::ARM:
      case Control::Request::RESET:
        arm_or_reset(request, reply, ros_now);
        break;
      case Control::Request::STOP:
        if (!request.run_id.empty() && !matches_run(request) && !matches_reservation(request)) {
          reply.reason = "Cancellation targets an obsolete run";
          break;
        }
        revoke(Outcome::CANCELLED, request.run_id.empty() ? "Operator Stop" : "Action cancellation");
        reply.accepted = true;
        reply.reason = "Stop accepted";
        output(0.0, 0.0, state_.faulted ? fault_reason_ : reply.reason);
        break;
      case Control::Request::REGISTER: {
        const std::string blocked = blocker(ros_now, true);
        if (!state_.armed || state_.faulted || !state_.run_id.empty() || !pending_run_id_.empty() ||
          request.arm_id != state_.arm_id || request.run_id.empty())
        {
          reply.reason = "Start requires a current unused arm";
        } else if (!blocked.empty() || motion_.value->speed_mps > standstill_speed_) {
          reply.reason = blocked.empty() ? "Measured standstill required to Start" : blocked;
        } else {
          pending_run_id_ = request.run_id;
          reservation_deadline_ = SteadyClock::now() +
            std::chrono::duration_cast<SteadyClock::duration>(
              std::chrono::duration<double>(2.0 * command_timeout_));
          ++state_.revision;
          reply.accepted = true;
          reply.reason = "Start reserved, waiting for mission intent";
          output(0.0, 0.0, reply.reason);
        }
        break;
      }
      case Control::Request::COMPLETE:
      case Control::Request::FAULT: {
        const bool complete = request.operation == Control::Request::COMPLETE;
        if (!matches_run(request)) {
          reply.reason = "Run is no longer active";
        } else if (complete && !terminal_evidence_current(ros_now)) {
          reply.reason = "Finish requires a current obstacle, measured standstill and neutral authority";
        } else {
          revoke(complete ? Outcome::COMPLETED : Outcome::FAULTED, request.reason);
          reply.accepted = true;
          reply.reason = state_.revoked_reason;
          output(0.0, 0.0, reply.reason);
        }
        break;
      }
      default:
        reply.reason = "Unsupported authority operation";
    }
  }

  struct PendingRequest
  {
    Request::ConstSharedPtr value;
    SteadyClock::time_point received;
  };

  AuthorityStatus state_;
  uint64_t sequence_{};
  int64_t clock_ros_{};
  bool clock_reset_{false};
  SteadyClock::time_point clock_advanced_{};
  std::string pending_run_id_;
  SteadyClock::time_point reservation_deadline_{};
  SteadyClock::time_point activated_at_{};
  std::optional<SteadyClock::time_point> unmatched_since_;
  double speed_{};
  double max_speed_{};
  double max_steering_{};
  double acceleration_{};
  double deceleration_{};
  double sensor_timeout_{};
  double command_timeout_{};
  double clock_timeout_{};
  double margin_{};
  double standstill_speed_{};
  double stop_near_{};
  double stop_far_{};
  std::string fault_reason_;
  Sample<bool> lane_;
  Sample<bool> scan_;
  std::deque<int64_t> lane_history_;
  std::deque<int64_t> scan_history_;
  Sample<Backend> backend_;
  Sample<Motion> motion_;
  Sample<Recorder> recorder_;
  Sample<Intent> intent_;
  Sample<Assessment> starting_;
  Sample<Assessment> candidate_;
  std::deque<PendingRequest> requests_;

  rclcpp::Subscription<Lane>::SharedPtr lane_sub_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Subscription<Backend>::SharedPtr backend_sub_;
  rclcpp::Subscription<Motion>::SharedPtr motion_sub_;
  rclcpp::Subscription<Recorder>::SharedPtr recorder_sub_;
  rclcpp::Subscription<Intent>::SharedPtr intent_sub_;
  rclcpp::Subscription<Request>::SharedPtr request_sub_;
  rclcpp::Subscription<Assessment>::SharedPtr assessment_sub_;
  rclcpp::Publisher<AuthorityStatus>::SharedPtr status_;
  rclcpp::Publisher<Authorized>::SharedPtr authorized_;
  rclcpp::Service<Control>::SharedPtr control_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace uamc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uamc::MotionAuthority>());
  rclcpp::shutdown();
  return 0;
}
