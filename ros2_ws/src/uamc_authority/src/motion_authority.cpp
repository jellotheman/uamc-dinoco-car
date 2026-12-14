#include "motion_authority.hpp"
#include "motion_authority_node.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <type_traits>

namespace uamc::authority
{
using namespace std::chrono_literals;


MotionAuthority::MotionAuthority(const rclcpp::NodeOptions & options)
: Node("motion_authority", options)
{
  session_id_ = declare_parameter("session_id", std::string{});
  const auto control_period_ms = declare_parameter<int64_t>("control_period_ms", 20);
  if (control_period_ms < 20 || control_period_ms > 50) {
    throw std::invalid_argument("control_period_ms must be between 20 and 50");
  }
  max_speed_ = declare_parameter("max_speed", 0.24);
  max_steering_ = declare_parameter<double>("max_steering");
  acceleration_ = declare_parameter("max_acceleration", 0.55);
  deceleration_ = declare_parameter("max_deceleration", 1.0);
  sensor_timeout_ = declare_parameter("sensor_timeout_s", 0.35);
  command_timeout_ = declare_parameter("command_timeout_s", 0.2);
  run_deadline_s_ = declare_parameter("run_deadline_s", 0.0);
  if (!std::isfinite(run_deadline_s_) || run_deadline_s_ < 0.0 || run_deadline_s_ > 3600.0) {
    throw std::invalid_argument("Invalid run_deadline_s");
  }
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
  if (session_id_.empty() ||
    !std::all_of(std::begin(positive_limits), std::end(positive_limits),
      [](double limit) {return std::isfinite(limit) && limit > 0.0;}) ||
    max_steering_ >= 1.4 || stop_far_ <= stop_near_)
  {
    throw std::invalid_argument("Invalid simulated motion authority profile or session");
  }

  const auto task_id = declare_parameter("task", std::string("obstacle_stop"));
  task_ = uamc::task::find_task(task_id);
  if (!task_) {
    throw std::invalid_argument("Unknown practice task");
  }
  if (!task_->capabilities.empty()) {
    session_environment_ = declare_parameter("session_environment", std::string("Physical"));
    for (const auto capability : task_->capabilities) {
      capability_providers_[capability] = declare_parameter(
        std::string("capability_providers.") + uamc::task::to_string(capability), std::string("missing"));
    }
    using C = uamc::task::Capability;
    if (capability_providers_.count(C::CameraFrames)) {
      camera_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/image_raw", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Image & image) {
          if (!current_stamp(image.header.stamp, now().nanoseconds(), 0.50)) {return;}
          const bool valid = !image.header.frame_id.empty() && !image.encoding.empty() &&
            image.height > 0 && image.width > 0 && image.step > 0 &&
            static_cast<uint64_t>(image.height) * image.step == image.data.size();
          camera_frame_.update(valid, image.header.stamp);
        });
    }
    if (capability_providers_.count(C::SignalState)) {
      signal_envelope_sub_ = create_subscription<uamc_interfaces::msg::SignalObservation>(
        "/perception/signals", 10, [this](const uamc_interfaces::msg::SignalObservation & message) {
          if (current_stamp(message.header.stamp, now().nanoseconds(), 0.50)) {
            signal_envelope_.update(message.meta.valid && message.meta.source ==
              uamc_interfaces::msg::ObservationMeta::SOURCE_CAMERA &&
              message.meta.source_id == "observation_node", message.header.stamp);
          }
        });
    }
    if (capability_providers_.count(C::ConflictOccupancy)) {
      zone_envelope_sub_ = create_subscription<uamc_interfaces::msg::ZoneObservation>(
        "/perception/zones", 10, [this](const uamc_interfaces::msg::ZoneObservation & message) {
          if (current_stamp(message.header.stamp, now().nanoseconds(), 0.50)) {
            using Meta = uamc_interfaces::msg::ObservationMeta;
            const auto & provider = capability_providers_.at(C::ConflictOccupancy);
            const auto source = provider == "observation_node" ? Meta::SOURCE_FUSED : Meta::SOURCE_TRUTH;
            zone_envelope_.update(message.meta.valid && message.meta.source == source &&
              message.meta.source_id == provider, message.header.stamp);
          }
        });
    }
    if (capability_providers_.count(C::BayOccupancy)) {
      bay_envelope_sub_ = create_subscription<uamc_interfaces::msg::BayObservation>(
        "/perception/bays", 10, [this](const uamc_interfaces::msg::BayObservation & message) {
          if (current_stamp(message.header.stamp, now().nanoseconds(), 0.50)) {
            using Meta = uamc_interfaces::msg::ObservationMeta;
            const auto & provider = capability_providers_.at(C::BayOccupancy);
            const auto source = provider == "observation_node" ? Meta::SOURCE_LIDAR : Meta::SOURCE_TRUTH;
            bay_envelope_.update(message.meta.valid && message.meta.source == source &&
              message.meta.source_id == provider, message.header.stamp);
          }
        });
    }
  }
  allow_unobserved_stopping_corridor_ = declare_parameter("allow_unobserved_stopping_corridor", false);
  if (allow_unobserved_stopping_corridor_ && task_->id != "obstacle_stop") {
    throw std::invalid_argument("Unobserved stopping corridor override requires Qualification");
  }
  // A task that lists TaskState sources is gated on its TaskState; one with course marks on the
  // course features. The scan and the reference sources are required of every task.
  needs_task_state_ = !task_->state_sources.empty();
  needs_course_ = task_->course_marks;
  const auto & finish = task_->finish;
  if (!finish.near_param.empty()) {
    // The parameter may already be declared as a profile limit (the Qualification band).
    finish_near_ = has_parameter(finish.near_param) ? get_parameter(finish.near_param).as_double() :
      declare_parameter(finish.near_param, finish.near_m);
    finish_far_ = has_parameter(finish.far_param) ? get_parameter(finish.far_param).as_double() :
      declare_parameter(finish.far_param, finish.far_m);
  } else {
    finish_near_ = finish.near_m;
    finish_far_ = finish.far_m;
  }
  finish_rule_ = finish;
  finish_rule_.near_m = finish_near_;
  finish_rule_.far_m = finish_far_;
  if (finish.kind == uamc::task::FinishKind::MarkerBand) {
    const double front = declare_parameter<double>("footprint_front");
    if (!(front > 0.0 && front < finish_near_ && finish_near_ < finish_far_ &&
      finish_far_ <= 0.65))
    {
      throw std::invalid_argument("Invalid Basic finish band");
    }
  }
  if (needs_task_state_) {
    task_state_sub_ = create_subscription<TaskState>("/mission/task_state", 10,
      [this](const TaskState & message) {receive_task_state(message);});
  }
  if (needs_course_) {
    course_sub_ = create_subscription<CourseFeatures>("/perception/course_features", 5,
      [this](const CourseFeatures & message) {
        update_finish_input(course_, message, message.header.stamp, sensor_timeout_);
        if (course_.stamp == message.header.stamp && message.valid &&
          message.header.frame_id == "base_link")
        {
          remember(course_history_, stamp_ns(message.header.stamp));
        }
      });
  }

  authorized_ = create_publisher<Authorized>("/drive/authorized", rclcpp::QoS(1));
  status_ = create_publisher<AuthorityStatus>("/authority/status", 10);
  for (const auto source : task_->reference_sources) {
    if (source == uamc::task::Source::LaneTracker) {
      references_.declare(source, "Lane");
    } else if (source == uamc::task::Source::CourseReference) {
      const auto setup = uamc_course::declare_route_setup(*this);
      if (!setup) {throw std::invalid_argument("Course reference requires a route");}
      route_ = uamc_course::build_course_route(*setup);
      route_id_ = declare_parameter("route_id", std::string("route"));
      route_finish_tolerance_m_ = declare_parameter("route_finish_tolerance_m", 0.20);
      if (!std::isfinite(route_finish_tolerance_m_) || route_finish_tolerance_m_ <= 0.0 ||
        route_finish_tolerance_m_ >= route_->path->length()) {
        throw std::invalid_argument("Invalid route finish tolerance");
      }
      if (route_id_.empty()) {throw std::invalid_argument("Course route ID is empty");}
      references_.declare(source, "Course reference");
      references_.require(source);
      route_sub_ = create_subscription<uamc_interfaces::msg::RouteProgress>(
        "/localization/route_progress", 5,
        [this](const uamc_interfaces::msg::RouteProgress & message) {
          using Progress = uamc_interfaces::msg::RouteProgress;
          const bool bound = message.header.frame_id == "map" &&
            message.course_revision == route_->course->revision() && message.route_id == route_id_;
          const auto position = std::isfinite(message.route_s_m) && message.route_s_m >= 0.0 &&
            message.route_s_m <= route_->path->length() ?
            route_->path->edge_offset_of_s(message.route_s_m) : std::nullopt;
          const bool usable = bound && message.status == Progress::LOCALISED && position &&
            std::to_string(position->first) == message.edge_id && std::isfinite(message.s_m) &&
            std::abs(position->second - message.s_m) < 1e-6;
          const bool feed = bound && (usable || message.status == Progress::UNINITIALISED ||
            message.status == Progress::ACQUIRING);
          const auto ros_now = now().nanoseconds();
          if (source_gap(route_progress_.stamp, message.header.stamp, sensor_timeout_)) {
            invalidate_finish_dwell();
          }
          recheck_finish_dwell(ros_now);
          auto & input = *references_.find(uamc::task::Source::CourseReference);
          route_progress_.update(message, message.header.stamp);
          route_feed_.update(feed, message.header.stamp);
          input.sample.update(usable, message.header.stamp);
          const bool accepted = input.sample.stamp == message.header.stamp &&
            input.sample.value.value_or(false);
          if (accepted) {input.remember(stamp_ns(message.header.stamp));}
          recheck_finish_dwell(ros_now);
          if (accepted) {observe_candidate_sources();}
        });
    } else {
      throw std::invalid_argument(
        std::string("Unsupported reference source: ") + uamc::task::to_string(source));
    }
  }
  if (finish_rule_.kind == uamc::task::FinishKind::BayPose) {
    // D-8 (B9): a bay finish is proven here, from the bay the session names and the car's own pose.
    const auto bay_id = declare_parameter<std::string>("parking_bay", "");
    if (!route_) {
      throw std::invalid_argument("A bay finish needs the session's parking bay on the course");
    }
    const auto & bays = route_->course->overlay().parking_bays;
    const auto found = std::find_if(bays.begin(), bays.end(),
      [&](const auto & bay) {return bay.id == bay_id;});
    if (found == bays.end()) {
      throw std::invalid_argument("A bay finish needs the session's parking bay on the course");
    }
    bay_ = BayArea{found->x, found->y, found->yaw_rad, found->length_m, found->width_m};
    car_ = {declare_parameter<double>("footprint_front"), declare_parameter<double>("footprint_rear"),
      declare_parameter<double>("footprint_half_width")};
    transforms_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*transforms_, this, false);
  }
  if (references_.find(uamc::task::Source::LaneTracker)) {
    lane_sub_ = create_subscription<Lane>("/perception/lane", 5, [this](const Lane & message) {
      auto & lane = *references_.find(uamc::task::Source::LaneTracker);
      update_finish_input(lane.sample, message.valid && message.path.header.frame_id == "base_link",
        message.path.header.stamp, sensor_timeout_);
      if (lane.sample.stamp == message.path.header.stamp && lane.sample.value.value_or(false)) {
        lane.remember(stamp_ns(message.path.header.stamp));
        observe_candidate_sources();
      }
    });
  }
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
  timer_ = create_wall_timer(std::chrono::milliseconds(control_period_ms), [this]() {tick();});
}

std::string MotionAuthority::current_arm_id() const
{
  return std::visit([](const auto & phase) -> std::string {
    using T = std::decay_t<decltype(phase)>;
    if constexpr (std::is_same_v<T, Armed> || std::is_same_v<T, Reserved> || std::is_same_v<T, Active>) {
      return phase.arm_id;
    }
    return {};
  }, phase_);
}

std::string MotionAuthority::current_run_id() const
{
  if (const auto * active = std::get_if<Active>(&phase_)) {
    return active->run_id;
  }
  return {};
}

const std::string & MotionAuthority::current_backend_session_id() const
{
  return std::visit([this](const auto & phase) -> const std::string & {
    using T = std::decay_t<decltype(phase)>;
    if constexpr (std::is_same_v<T, Armed> || std::is_same_v<T, Reserved> || std::is_same_v<T, Active>) {
      return phase.backend_session_id;
    } else {
      return backend_session_id_;
    }
  }, phase_);
}

void MotionAuthority::mark_backend_session_changed()
{
  std::visit([](auto & phase) {
    using T = std::decay_t<decltype(phase)>;
    if constexpr (std::is_same_v<T, Armed> || std::is_same_v<T, Reserved> || std::is_same_v<T, Active>) {
      phase.backend_session_changed = true;
    }
  }, phase_);
}

AuthorityStatus MotionAuthority::build_status(
  const rclcpp::Time & stamp, bool permitted, const std::string & reason) const
{
  AuthorityStatus status;
  status.header.stamp = stamp;
  status.identity.session_id = session_id_;
  status.identity.arm_id = current_arm_id();
  status.identity.run_id = current_run_id();
  status.revision = revision_;
  status.backend_session_id = current_backend_session_id();
  status.ready = ready_;
  status.armed = is_armed();
  status.permitted = permitted;
  status.faulted = is_faulted();
  status.reason = reason;
  status.revoked_run_id = revoked_run_id_;
  status.revoked_outcome = revoked_outcome_;
  status.revoked_reason = revoked_reason_;
  return status;
}

void MotionAuthority::revoke(uint8_t outcome, const std::string & reason)
{
  if (const auto * reserved = std::get_if<Reserved>(&phase_)) {
    revoked_run_id_ = reserved->run_id;
    revoked_outcome_ = outcome;
    revoked_reason_ = reason;
    backend_session_id_ = reserved->backend_session_id;
  } else if (const auto * active = std::get_if<Active>(&phase_)) {
    revoked_run_id_ = active->run_id;
    revoked_outcome_ = outcome;
    revoked_reason_ = reason;
    backend_session_id_ = active->backend_session_id;
  } else if (const auto * armed = std::get_if<Armed>(&phase_)) {
    backend_session_id_ = armed->backend_session_id;
  }

  if (outcome == Outcome::FAULTED) {
    phase_ = Faulted{reason};
  } else if (!is_faulted()) {
    phase_ = Disarmed{};
  }
  ++revision_;
}

void MotionAuthority::output(double speed, double steering, const std::string & reason, bool mission_hold)
{
  const auto time = now();
  if (auto * active = std::get_if<Active>(&phase_)) {
    if (!mission_hold) {
      active->finish_hold_since.reset();
      invalidate_finish_dwell();
    } else if (!active->finish_hold_since) {
      active->finish_hold_since = time.nanoseconds();
    }
  }
  speed_ = speed;
  const auto status = build_status(time, speed != 0.0, reason);
  Authorized message;
  message.command.header.stamp = status.header.stamp;
  message.command.header.frame_id = "base_link";
  message.command.drive.speed = speed;
  message.command.drive.steering_angle = speed != 0.0 ? steering : 0.0;
  message.backend_session_id = status.backend_session_id;
  message.identity = status.identity;
  message.sequence = ++sequence_;
  authorized_->publish(message);
  status_->publish(status);
}

bool MotionAuthority::current_session(const std::string & session, Reply & reply)
{
  if (session == session_id_) {return true;}
  reply.reason = "Authority session no longer current";
  return false;
}

void MotionAuthority::finish_reply(Reply & reply)
{
  reply.session_id = session_id_;
  reply.revision = revision_;
  reply.arm_id = current_arm_id();
}

void MotionAuthority::arm_service(const std::string & session, uint64_t revision, bool arm, Reply & reply)
{
  if (!current_session(session, reply)) {finish_reply(reply); return;}
  const auto ros_now = now().nanoseconds();
  const std::string blocked = blocker(ros_now, true);
  const bool valid_phase = arm ? is_disarmed() : is_faulted();
  if (revision != revision_) {
    reply.reason = "Authority revision is obsolete";
  } else if (!valid_phase) {
    reply.reason = "Operation not available in current authority state";
  } else if (!blocked.empty()) {
    reply.reason = blocked;
  } else if (motion_.value->speed_mps > standstill_speed_) {
    reply.reason = "Measured standstill required";
  } else {
    ++revision_;
    ready_ = true;
    backend_session_id_ = backend_.value->backend_session_id;
    if (arm) {
      phase_ = Armed{session_id_ + "-" + std::to_string(revision_), backend_session_id_, false};
    } else {
      phase_ = Disarmed{};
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
    const auto * faulted = std::get_if<Faulted>(&phase_);
    output(0.0, 0.0, faulted ? faulted->reason : reply.reason);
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
      const auto * faulted = std::get_if<Faulted>(&phase_);
      output(0.0, 0.0, faulted ? faulted->reason : reply.reason);
    }
  }
  finish_reply(reply);
}

bool MotionAuthority::matches_run_identity(const uamc_interfaces::msg::RunIdentity & identity) const
{
  const auto * active = std::get_if<Active>(&phase_);
  return active && !active->run_id.empty() &&
    identity.session_id == session_id_ &&
    identity.arm_id == active->arm_id &&
    identity.run_id == active->run_id;
}

bool MotionAuthority::matches_reservation_identity(const uamc_interfaces::msg::RunIdentity & identity) const
{
  const auto * reserved = std::get_if<Reserved>(&phase_);
  return reserved && !reserved->run_id.empty() &&
    identity.session_id == session_id_ &&
    identity.arm_id == reserved->arm_id &&
    identity.run_id == reserved->run_id;
}

void MotionAuthority::register_service(const uamc_interfaces::msg::RunIdentity & identity, Reply & reply)
{
  if (current_session(identity.session_id, reply)) {
    const auto ros_now = now().nanoseconds();
    const std::string blocked = blocker(ros_now, true);
    auto * armed = std::get_if<Armed>(&phase_);
    if (!armed || identity.arm_id != armed->arm_id || identity.run_id.empty()) {
      reply.reason = "Start requires a current unused arm";
    } else if (route_ && !references_.find(uamc::task::Source::CourseReference)->current(
        ros_now, sensor_timeout_)) {
      reply.reason = "Course reference is not localised";
    } else if (!blocked.empty() || motion_.value->speed_mps > standstill_speed_) {
      reply.reason = blocked.empty() ? "Measured standstill required to Start" : blocked;
    } else {
      Reserved reserved;
      reserved.arm_id = std::move(armed->arm_id);
      reserved.run_id = identity.run_id;
      reserved.backend_session_id = std::move(armed->backend_session_id);
      reserved.backend_session_changed = armed->backend_session_changed;
      const auto wall = SteadyClock::now();
      reserved.deadline = wall + std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::duration<double>(2.0 * command_timeout_));
      reserved.run_deadline = run_deadline_at(wall, run_deadline_s_);
      phase_ = std::move(reserved);
      ++revision_;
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
