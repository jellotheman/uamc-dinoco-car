#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>

#include "motion_authority.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"
#include "uamc_interfaces/msg/basic_state_v2.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/drive_intent_v2.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/recorder_status.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/srv/arm_authority.hpp"
#include "uamc_interfaces/srv/reset_authority.hpp"
#include "uamc_interfaces/srv/stop_authority.hpp"
#include "uamc_interfaces/srv/register_run.hpp"
#include "uamc_interfaces/srv/cancel_run.hpp"
#include "uamc_interfaces/srv/complete_run.hpp"
#include "uamc_interfaces/srv/fault_run.hpp"
#include "uamc_perception/sample.hpp"

namespace uamc
{
using namespace std::chrono_literals;
using AuthorityStatus = uamc_interfaces::msg::AuthorityStatusV2;
using Authorized = uamc_interfaces::msg::AuthorizedDriveV2;
using Backend = uamc_interfaces::msg::BackendStatus;
using BasicState = uamc_interfaces::msg::BasicStateV2;
using CourseFeatures = uamc_interfaces::msg::CourseFeatures;
using Intent = uamc_interfaces::msg::DriveIntentV2;
using Lane = uamc_interfaces::msg::LaneObservation;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Recorder = uamc_interfaces::msg::RecorderStatus;
using Request = uamc_interfaces::msg::DriveRequestV2;
using Scan = sensor_msgs::msg::LaserScan;
using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
using ArmAuthority = uamc_interfaces::srv::ArmAuthority;
using ResetAuthority = uamc_interfaces::srv::ResetAuthority;
using StopAuthority = uamc_interfaces::srv::StopAuthority;
using RegisterRun = uamc_interfaces::srv::RegisterRun;
using CancelRun = uamc_interfaces::srv::CancelRun;
using CompleteRun = uamc_interfaces::srv::CompleteRun;
using FaultRun = uamc_interfaces::srv::FaultRun;
using Reply = uamc_interfaces::msg::AuthorityReply;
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

bool source_gap(const Time & previous, const Time & next, double max_gap)
{
  return (stamp_ns(next) - stamp_ns(previous)) * 1e-9 > max_gap;
}
}  // namespace

class MotionAuthority : public rclcpp::Node
{
public:
  explicit MotionAuthority(const rclcpp::NodeOptions & options)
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

private:
  enum class FinishEvidence {Invalid, AwaitingSources, Qualified};

  struct PendingRequest
  {
    Request::ConstSharedPtr value;
    SteadyClock::time_point received;
  };

  template<typename Message>
  bool matches_run(const Message & message) const
  {
    return !state_.identity.run_id.empty() && message.identity.session_id == state_.identity.session_id &&
      message.identity.arm_id == state_.identity.arm_id && message.identity.run_id == state_.identity.run_id;
  }

  template<typename Message>
  bool matches_reservation(const Message & message) const
  {
    return !pending_run_id_.empty() && message.identity.session_id == state_.identity.session_id &&
      message.identity.arm_id == state_.identity.arm_id && message.identity.run_id == pending_run_id_;
  }

  void receive_backend(const Backend & message)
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

  void receive_recorder(const Recorder & message)
  {
    const bool same_source = recorder_.value && recorder_.value->path == message.path;
    if (!state_.armed || same_source) {
      update_readiness(recorder_, message, same_source, 1.0);
    }
  }

  template<typename Message>
  void update_readiness(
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

  void receive_intent(const Intent & message)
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

  void receive_basic_state(const BasicState & message)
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

  bool basic_state_current(int64_t ros_now) const
  {
    return basic_state_.current(ros_now, command_timeout_) && matches_run(*basic_state_.value) &&
      current_stamp(basic_state_.value->camera_source.stamp, ros_now, sensor_timeout_) &&
      current_stamp(basic_state_.value->scan_source.stamp, ros_now, sensor_timeout_);
  }

  bool basic_intent_joined(int64_t ros_now) const
  {
    if (!basic_state_current(ros_now) || !intent_.current(ros_now, command_timeout_)) {
      return false;
    }
    const auto & state = *basic_state_.value;
    return basic_state_.stamp == intent_.stamp && state.hold == intent_.value->hold &&
      contains(course_history_, state.camera_source.stamp) && contains(scan_history_, state.scan_source.stamp);
  }

  bool basic_finish_hold(int64_t ros_now) const
  {
    return basic_state_current(ros_now) && basic_state_.value->phase == BasicState::STOP_AT_FINISH &&
      basic_state_.value->hold && intent_.current(ros_now, command_timeout_) && intent_.value->hold;
  }

  bool basic_finish_marker(int64_t ros_now) const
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

  void await_basic_join(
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

  bool request_in_basic_epoch(const Request & request) const
  {
    const auto stamp = stamp_ns(request.command.header.stamp);
    return stamp >= stamp_ns(basic_state_.value->reference_since) && stamp <= stamp_ns(basic_state_.stamp);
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

  void receive_assessment(const Assessment & message)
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

  double stopping_distance(double speed) const
  {
    return margin_ + speed * command_timeout_ + speed * speed / (2.0 * deceleration_);
  }

  bool has_motion(int64_t ros_now) const
  {
    return motion_.current(ros_now, sensor_timeout_) && valid_motion(*motion_.value);
  }

  bool valid_motion(const Motion & motion) const
  {
    return motion.valid && std::isfinite(motion.speed_mps) && motion.speed_mps >= 0.0 &&
      motion.header.frame_id == "base_link" && backend_.value &&
      motion.backend_session_id == backend_.value->backend_session_id;
  }

  void receive_motion(const Motion & message)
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

  void invalidate_finish_dwell()
  {
    finish_dwell_since_.reset();
    proven_finish_ = Sample<Assessment>{};
    if (finish_dwell_complete_) {
      finish_dwell_complete_ = false;
      ++state_.revision;
    }
  }

  void recheck_finish_dwell(int64_t ros_now)
  {
    if (finish_dwell_since_) {
      check_finish_evidence(ros_now);
    }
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

  template<typename Message>
  void update_finish_input(
    Sample<Message> & sample, Message message, const Time & stamp, double max_gap)
  {
    const auto ros_now = now().nanoseconds();
    if (source_gap(sample.stamp, stamp, max_gap)) {
      invalidate_finish_dwell();
    }
    // Recheck before renewal to detect expired evidence and after it to catch
    // invalidating deliveries even if another sample restores it before tick.
    recheck_finish_dwell(ros_now);
    sample.update(std::move(message), stamp);
    recheck_finish_dwell(ros_now);
  }

  void tick()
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

  const PendingRequest * find_request(const Time & stamp) const
  {
    const auto item = std::find_if(requests_.crbegin(), requests_.crend(), [&](const auto & pending) {
      return pending.value->command.header.stamp == stamp;
    });
    return item == requests_.crend() ? nullptr : &*item;
  }

  bool request_current(
    const PendingRequest & request, int64_t ros_now, SteadyClock::time_point wall) const
  {
    return wall - request.received <= std::chrono::duration<double>(command_timeout_) &&
      current_stamp(request.value->lane_source.stamp, ros_now, sensor_timeout_);
  }

  const Request * request_for(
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

  void observe_candidate_sources()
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

  static bool matches_assessment(const Request & request, const Assessment & assessment)
  {
    return request.lane_source.stamp == assessment.lane_source.stamp &&
      assessment.steering_rad == request.command.drive.steering_angle;
  }

  static bool covers_stopping_distance(const Assessment & assessment, double needed)
  {
    const bool observed = assessment.coverage == Assessment::CLEAR ||
      (assessment.coverage == Assessment::OCCUPIED &&
      std::isfinite(assessment.contact_travel_m) && assessment.contact_travel_m >= 0.0);
    return observed && std::isfinite(assessment.horizon_m) && assessment.horizon_m >= needed;
  }

  void authorize_run(int64_t ros_now, SteadyClock::time_point wall, double dt)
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

  void output(double speed, double steering, const std::string & reason, bool mission_hold = false)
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

  bool current_session(const std::string & session, Reply & reply)
  {
    if (session == state_.identity.session_id) {return true;}
    reply.reason = "Authority session no longer current";
    return false;
  }

  void finish_reply(Reply & reply)
  {
    reply.session_id = state_.identity.session_id;
    reply.revision = state_.revision;
    reply.arm_id = state_.identity.arm_id;
  }

  void arm_service(const std::string & session, uint64_t revision, bool arm, Reply & reply)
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

  FinishEvidence finish_assessment(const Sample<Assessment> & sample, int64_t ros_now) const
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

  FinishEvidence check_finish_evidence(int64_t ros_now)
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

  void stop_service(const std::string & session, Reply & reply)
  {
    if (current_session(session, reply)) {
      revoke(Outcome::CANCELLED, "Operator Stop");
      reply.accepted = true;
      reply.reason = "Stop accepted";
      output(0.0, 0.0, state_.faulted ? fault_reason_ : reply.reason);
    }
    finish_reply(reply);
  }

  void cancel_service(const uamc_interfaces::msg::RunIdentity & identity, Reply & reply)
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

  bool matches_run_identity(const uamc_interfaces::msg::RunIdentity & identity) const
  {
    return !state_.identity.run_id.empty() && identity == state_.identity;
  }
  bool matches_reservation_identity(const uamc_interfaces::msg::RunIdentity & identity) const
  {
    return !pending_run_id_.empty() && identity.session_id == state_.identity.session_id &&
      identity.arm_id == state_.identity.arm_id && identity.run_id == pending_run_id_;
  }

  void register_service(const uamc_interfaces::msg::RunIdentity & identity, Reply & reply)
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

  void terminal_service(const uamc_interfaces::msg::RunIdentity & identity, uint64_t revision,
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

  AuthorityStatus state_;
  uint64_t sequence_{};
  int64_t clock_ros_{};
  std::atomic<bool> clock_reset_{false};
  bool backend_session_changed_{false};
  bool basic_{false};
  SteadyClock::time_point clock_advanced_{};
  std::string pending_run_id_;
  SteadyClock::time_point reservation_deadline_{};
  SteadyClock::time_point activated_at_{};
  std::optional<SteadyClock::time_point> unmatched_since_;
  std::optional<SteadyClock::time_point> basic_unmatched_since_;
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
  double standstill_dwell_{};
  std::optional<int64_t> finish_hold_since_;
  std::optional<int64_t> finish_dwell_since_;
  bool finish_dwell_complete_{false};
  double stop_near_{};
  double stop_far_{};
  double finish_near_{};
  double finish_far_{};
  std::string fault_reason_;
  Sample<bool> lane_;
  Sample<bool> scan_;
  std::deque<int64_t> lane_history_;
  std::deque<int64_t> scan_history_;
  std::deque<int64_t> course_history_;
  Sample<Backend> backend_;
  Sample<Motion> motion_;
  Sample<Recorder> recorder_;
  Sample<Intent> intent_;
  Sample<BasicState> basic_state_;
  Sample<CourseFeatures> course_;
  Sample<Assessment> starting_;
  Sample<Assessment> candidate_;
  Sample<Assessment> proven_finish_;
  std::deque<PendingRequest> requests_;

  rclcpp::Subscription<Lane>::SharedPtr lane_sub_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Subscription<Backend>::SharedPtr backend_sub_;
  rclcpp::Subscription<Motion>::SharedPtr motion_sub_;
  rclcpp::Subscription<Recorder>::SharedPtr recorder_sub_;
  rclcpp::Subscription<Intent>::SharedPtr intent_sub_;
  rclcpp::Subscription<BasicState>::SharedPtr basic_sub_;
  rclcpp::Subscription<CourseFeatures>::SharedPtr course_sub_;
  rclcpp::Subscription<Request>::SharedPtr request_sub_;
  rclcpp::Subscription<Assessment>::SharedPtr assessment_sub_;
  rclcpp::Publisher<AuthorityStatus>::SharedPtr status_;
  rclcpp::Publisher<Authorized>::SharedPtr authorized_;
  rclcpp::Service<ArmAuthority>::SharedPtr arm_authority_;
  rclcpp::Service<ResetAuthority>::SharedPtr reset_authority_;
  rclcpp::Service<StopAuthority>::SharedPtr stop_authority_;
  rclcpp::Service<RegisterRun>::SharedPtr register_run_;
  rclcpp::Service<CancelRun>::SharedPtr cancel_run_;
  rclcpp::Service<CompleteRun>::SharedPtr complete_run_;
  rclcpp::Service<FaultRun>::SharedPtr fault_run_;
  rclcpp::JumpHandler::SharedPtr clock_jump_;
  rclcpp::TimerBase::SharedPtr timer_;
};
std::shared_ptr<rclcpp::Node> make_motion_authority(const rclcpp::NodeOptions & options)
{
  return std::make_shared<MotionAuthority>(options);
}
}  // namespace uamc
