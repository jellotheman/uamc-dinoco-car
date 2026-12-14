#include "uamc_mission/practice_mission.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "basic_course.hpp"
#include "task_state_publisher.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/drive_intent_v2.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/bay_observation.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_course/course_route.hpp"
#include "uamc_course/speed_spans.hpp"
#include "uamc_mission/speed_zone_handler.hpp"
#include "uamc_mission/crosswalk_route.hpp"
#include "uamc_mission/maneuver_path.hpp"
#include "uamc_mission/parking_handler.hpp"
#include "uamc_mission/roundabout_handler.hpp"
#include "uamc_mission/route_bypass.hpp"
#include "uamc_mission/route_hold_give_up.hpp"
#include "uamc_mission/route_lane_source.hpp"
#include "uamc_mission/route_steps.hpp"
#include "uamc_mission/route_steering.hpp"
#include "route_obstruction.hpp"
#include "uamc_mission/signal_handler.hpp"
#include "uamc_mission/signal_observations.hpp"
#include "uamc_mission/route_progress_cursor.hpp"
#include "uamc_mission/task_runner.hpp"
#include "uamc_interfaces/msg/mission_status_v2.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/srv/register_run.hpp"
#include "uamc_interfaces/msg/task_state.hpp"
#include "uamc_interfaces/srv/cancel_run.hpp"
#include "uamc_interfaces/srv/complete_run.hpp"
#include "uamc_interfaces/srv/fault_run.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "uamc_assessment/angle.hpp"
#include "uamc_mission/body_reference.hpp"
#include "uamc_mission/diagnostic_trust.hpp"
#include "uamc_mission/reference_adapter.hpp"
#include "uamc_mission/steering_hold.hpp"
#include "uamc_tracking/tracker.hpp"
#include "uamc_mission/course_context.hpp"
#include "uamc_mission/qualification_policy.hpp"
#include "uamc_task/task_definition.hpp"
#include "uamc_perception/sample.hpp"
#include "uamc_mission/terminal_driver.hpp"

namespace uamc
{
using namespace std::chrono_literals;
using Drive = uamc_interfaces::action::DrivePractice;
using Authority = uamc_interfaces::msg::AuthorityStatusV2;
using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
using Register = uamc_interfaces::srv::RegisterRun;
using Cancel = uamc_interfaces::srv::CancelRun;
using Complete = uamc_interfaces::srv::CompleteRun;
using Fault = uamc_interfaces::srv::FaultRun;
using Lane = uamc_interfaces::msg::LaneObservation;
using Intent = uamc_interfaces::msg::DriveIntentV2;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Request = uamc_interfaces::msg::DriveRequestV2;
using Status = uamc_interfaces::msg::MissionStatusV2;
using TaskStateMsg = uamc_interfaces::msg::TaskState;
using GoalHandle = rclcpp_action::ServerGoalHandle<Drive>;

// How far an image stamp may lead the newest odom -> base_link transform (about 1.5 odometry
// periods) and still be placed with that transform.
constexpr std::int64_t ODOM_LEAD_TOLERANCE_NS = 50'000'000;
// The Basic bypass bend is shorter than the shared lane lookahead (0.60 m), so its tracker has a
// lookahead of its own.
constexpr double BYPASS_LOOKAHEAD_M = 0.35;

// Heading about +z of a unit quaternion.
double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return uamc_assessment::yaw_from_quaternion(q.x, q.y, q.z, q.w);
}

class PracticeMission : public rclcpp::Node
{
public:
  PracticeMission(const rclcpp::NodeOptions & options, CourseContext course)
  : Node("practice_mission", options), course_(std::move(course))
  {
    state_.identity.session_id = declare_parameter("session_id", std::string{});
    state_.task = declare_parameter("task", std::string("obstacle_stop"));
    // Everything that differs by task comes from its definition: which handlers run, and
    // through them which course policy and whether there is a bypass.
    task_ = uamc::task::find_task(state_.task);
    if (!task_) {
      throw std::invalid_argument("Unknown practice task");
    }
    namespace kinds = uamc::task::handler_kind;
    const bool qualification_rules = task_->has_handler(kinds::ObstacleStop);
    const bool signal_rules = task_->has_handler(kinds::Signal);
    // The route tasks (signal, roundabout, parking and the Intermediate run that composes them) drive
    // the course reference with their own handlers.
    const bool parking_rules = task_->has_handler(kinds::Parking);
    const bool roundabout_rules = task_->has_handler(kinds::Roundabout);
    const bool route_rules = signal_rules || roundabout_rules || parking_rules;
    // Basic's own bypass (and stop line) policy; a route task's bypass is the route's (T12).
    const bool course_rules = task_->has_handler(kinds::StopLine) ||
      (task_->has_handler(kinds::Bypass) && !route_rules);
    if (static_cast<int>(qualification_rules) + static_cast<int>(course_rules) +
      static_cast<int>(route_rules) != 1) {
      throw std::invalid_argument("Practice task handlers match neither course policy");
    }
    const bool has_bypass = task_->has_handler(kinds::Bypass);
    if (route_rules) {
      const auto setup = uamc_course::declare_route_setup(*this);
      if (!setup) {throw std::invalid_argument("Route task requires a course route");}
      route_ = uamc_course::build_course_route(*setup);
      route_id_ = declare_parameter("route_id", std::string("route"));
      // Each kind the task lists binds to its features on the route, from the snapshot.
      if (signal_rules) {
        signal_bindings_ = signal_routes(*route_->course, *route_->path, route_->edges);
      }
      if (roundabout_rules) {
        roundabout_bindings_ = roundabout_routes(*route_->course, *route_->path, route_->edges);
      }
      if (task_->has_handler(kinds::Crosswalk)) {
        crosswalk_bindings_ = crosswalk_routes(*route_->course, *route_->path);
      }
      // A stop line on the route is honoured by every route task (no kind is listed for it).
      stop_line_bindings_ = stop_line_routes(*route_->course, *route_->path);
      if (route_id_.empty() || (signal_rules && signal_bindings_.empty()) ||
        (roundabout_rules && roundabout_bindings_.empty()))
      {
        throw std::invalid_argument(
          "Route task route has no unambiguous signal and exit, or roundabout yield line and ring");
      }
      course_ = CourseContext(route_->course);
    }
    // One publisher of the task state and the decision record for either task.
    task_states_.emplace(*this, task_->id, course_);
    state_.phase = "idle";
    state_.reason = "Waiting for Arm and Start";
    tracking_config_.name = "lane";
    tracking_config_.wheelbase_m = declare_parameter<double>("wheelbase");
    tracking_config_.lookahead_m = declare_parameter("lookahead_m", 0.60);
    const auto tracker_class = declare_parameter("tracker", std::string("uamc_tracking/PurePursuitTracker"));
    tracking_config_.parameters_file = declare_parameter("tracker_parameters_file", std::string{});
    max_speed_mps_ = declare_parameter("max_speed", 0.24);
    drive_limits_.cruise_speed_mps = declare_parameter("cruise_speed_mps", 0.16);
    tracking_config_.max_steering_rad = declare_parameter<double>("max_steering");
    timeout_ = declare_parameter("sensor_timeout_s", 0.35);
    // The Nav2 host's costmap activates in the background in about 2.5 s; 10 s is four times that
    // and still short of the costmap's own 30 s transform wait, so a host that never comes up
    // faults the run in a few seconds, not at zero speed for half a minute.
    startup_hold_s_ = declare_parameter("tracker_startup_hold_s", 10.0);
    tracking_config_.max_reference_age_s = timeout_;
    drive_limits_.stop_target_m = declare_parameter("stop_target_m", 0.22);
    drive_limits_.stop_near_m = declare_parameter("stop_near_m", 0.12);
    drive_limits_.stop_far_m = declare_parameter("stop_far_m", 0.32);
    drive_limits_.standstill_speed_mps = declare_parameter("standstill_speed_mps", 0.015);
    drive_limits_.standstill_dwell_s = declare_parameter("standstill_dwell_s", 0.45);
    const double positive_limits[] = {
      tracking_config_.wheelbase_m, tracking_config_.lookahead_m, max_speed_mps_,
      drive_limits_.cruise_speed_mps, tracking_config_.max_steering_rad, timeout_,
      drive_limits_.stop_near_m, drive_limits_.stop_target_m,
      drive_limits_.stop_far_m, drive_limits_.standstill_speed_mps,
      drive_limits_.standstill_dwell_s, startup_hold_s_
    };
    if (state_.identity.session_id.empty() ||
      !std::all_of(std::begin(positive_limits), std::end(positive_limits),
        [](double limit) {return std::isfinite(limit) && limit > 0.0;}) ||
      drive_limits_.cruise_speed_mps > max_speed_mps_ ||
      tracking_config_.max_steering_rad >= 1.4 ||
      drive_limits_.stop_target_m <= drive_limits_.stop_near_m ||
      drive_limits_.stop_far_m <= drive_limits_.stop_target_m)
    {
      throw std::invalid_argument("Invalid simulated mission profile or session");
    }

    // The Basic bypass is a selection of its own, with its own instance (named `bypass`, so a host
    // runs as /tracker/bypass) and lookahead. Qualification has no bypass and loads none.
    const auto bypass_class = declare_parameter("bypass_tracker", std::string("uamc_tracking/PurePursuitTracker"));
    auto bypass_config = tracking_config_;
    bypass_config.name = "bypass";
    bypass_config.lookahead_m = BYPASS_LOOKAHEAD_M;
    bypass_config.parameters_file = declare_parameter("bypass_tracker_parameters_file", std::string{});

    tracker_ = load_tracker(tracker_class, tracking_config_);
    if (has_bypass) {
      bypass_tracker_ = load_tracker(bypass_class, bypass_config);
    }
    // One transform buffer serves every odom-frame tracker; a body-frame tracker never reads it.
    OdomFromBodyLookup lookup;
    if (route_rules || tracker_->reference_frame() == ReferenceFrame::Odom ||
      (bypass_tracker_ && bypass_tracker_->reference_frame() == ReferenceFrame::Odom))
    {
      transforms_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      // The route tasks read transforms on the mission's executor; other tasks keep their own thread.
      listener_ = route_rules ?
        std::make_unique<tf2_ros::TransformListener>(*transforms_, this, false) :
        std::make_unique<tf2_ros::TransformListener>(*transforms_);
      lookup = [this](std::int64_t stamp_ns) {return odom_from_body(stamp_ns);};
    }
    adapter_.emplace(tracker_->reference_frame(), timeout_, lookup);
    if (route_rules) {
      route_hold_give_up_s_ = declare_parameter("route_hold_give_up_s", 0.0);
      if (!std::isfinite(route_hold_give_up_s_) || route_hold_give_up_s_ < 0.0 ||
        route_hold_give_up_s_ > 3600.0) {
        throw std::invalid_argument("Invalid route_hold_give_up_s");
      }
      route_finish_tolerance_m_ = declare_parameter("route_finish_tolerance_m", 0.20);
      // The route rules come from the session (uamc_bringup/config/route_rules.yaml), no code default.
      crosswalk_release_window_m_ = declare_parameter<double>("crosswalk_release_window_m");
      // Q-1 (B9): every route crosswalk stops first, from the session rules.
      crosswalk_full_stop_ = declare_parameter<bool>("crosswalk_full_stop");
      footprint_front_m_ = declare_parameter<double>("footprint_front");
      footprint_rear_m_ = declare_parameter<double>("footprint_rear");
      footprint_half_width_m_ = declare_parameter<double>("footprint_half_width");
      if (!std::isfinite(footprint_front_m_) || footprint_front_m_ <= 0.0 ||
        !std::isfinite(footprint_rear_m_) || footprint_rear_m_ <= 0.0 ||
        !std::isfinite(route_finish_tolerance_m_) || route_finish_tolerance_m_ <= 0.0 ||
        route_finish_tolerance_m_ >= route_->path->length()) {
        throw std::invalid_argument("Invalid route task footprint");
      }
      if (!std::isfinite(crosswalk_release_window_m_) || crosswalk_release_window_m_ <= 0.0) {
        throw std::invalid_argument("Invalid crosswalk release window");
      }
      stop_target_limits_.route_margin_m = declare_parameter<double>("route_margin_m");
      if (!std::isfinite(stop_target_limits_.route_margin_m) || stop_target_limits_.route_margin_m < 0.0) {
        throw std::invalid_argument("Invalid route margin");
      }
      // S-22: off until the stop-bar answer (D10) and a course-bar producer; no launch sets it.
      stop_target_limits_.route_camera_lines = declare_parameter("route_camera_stop_lines", false);
      if (stop_target_limits_.route_camera_lines) {
        course_features_sub_ = create_subscription<uamc_interfaces::msg::CourseFeatures>(
          "/perception/course_features", 5,
          [this](const uamc_interfaces::msg::CourseFeatures & message) {
            course_features_.update(message, message.header.stamp);
          });
      }
      lane_limits_.max_age_s = declare_parameter<double>("route_lane_max_age_s");
      lane_limits_.entry_margin_m = declare_parameter<double>("route_lane_entry_margin_m");
      lane_limits_.exit_margin_m = declare_parameter<double>("route_lane_exit_margin_m");
      if (!(lane_limits_.max_age_s > 0.0 && lane_limits_.max_age_s < timeout_)) {
        throw std::invalid_argument("route_lane_max_age_s must be above 0 and below sensor_timeout_s");
      }
      // B8: the lane camera steers inside the route's lane spans, for a task that declares it.
      if (task_->has_reference_source(uamc::task::Source::LaneTracker)) {
        lane_spans_ = uamc_course::lane_spans(*route_->course, *route_->path);
      }
      // B9 (S-18): every route task resolves speed spans from the route, independent of lane camera.
      speed_spans_ = uamc_course::speed_spans(*route_->course, *route_->path);
      if (parking_rules) {
        setup_parking();
      }
      if (has_bypass) {
        setup_route_bypass();
      }
      compose_route_sequence();
      route_sub_ = create_subscription<uamc_interfaces::msg::RouteProgress>(
        "/localization/route_progress", 5,
        [this](const uamc_interfaces::msg::RouteProgress & message) {
          route_progress_.update(message, message.header.stamp);
        });
      if (parking_rules) {
        bays_sub_ = create_subscription<uamc_interfaces::msg::BayObservation>(
          "/perception/bays", 5,
          [this](const uamc_interfaces::msg::BayObservation & message) {
            bays_.update(message, message.header.stamp);
          });
      }
      if (signal_rules) {
        signal_sub_ = create_subscription<uamc_interfaces::msg::SignalObservation>(
          "/perception/signals", 5,
          [this](const uamc_interfaces::msg::SignalObservation & message) {
            signals_.update(message, message.header.stamp);
          });
      }
      zones_sub_ = create_subscription<uamc_interfaces::msg::ZoneObservation>(
        "/perception/zones", 5,
        [this](const uamc_interfaces::msg::ZoneObservation & message) {
          zones_.update(message, message.header.stamp);
        });
    }
    if (has_bypass) {
      bypass_adapter_.emplace(bypass_tracker_->reference_frame(), timeout_, lookup);
    }
    if (course_rules) {
      basic_course_ = std::make_unique<BasicCourse>(
        *this, tracking_config_,
        [this](const Lane::ConstSharedPtr & message) {
          // Body-frame trackers keep judging the lane against its own stamp,
          // as before; an odom-frame tracker needs the real time.
          const auto stamp = stamp_ns(message->path.header.stamp);
          return track_lane(*message, stamp,
            tracker_->reference_frame() == ReferenceFrame::Body ? stamp : now().nanoseconds());
        },
        BasicCourse::BypassTracking{
          [this](const std::vector<BypassTrackingPoint> & points, std::int64_t now_ns) {
            // Re-anchored to the vehicle frame as of now: stamped now.
            std::vector<BodyPoint> body;
            body.reserve(points.size());
            for (const auto & point : points) {
              body.push_back({point.x, point.y});
            }
            return track_reference(*bypass_tracker_, *bypass_adapter_, body, now_ns, now_ns);
          },
          bypass_tracker_->reference_frame() == ReferenceFrame::Odom},
        drive_limits_, timeout_, *task_, course_, *task_states_);
    }

    intents_ = create_publisher<Intent>("/mission/intent", 5);
    requests_ = create_publisher<Request>("/drive/request", 5);
    statuses_ = create_publisher<Status>("/mission/status", 10);
    results_ = create_publisher<Status>("/mission/result", rclcpp::QoS(10).transient_local());

    // Latest odometry only matters to an odom-frame tracker; a body-frame
    // tracker never reads it, so its absence changes nothing.
    odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", 10,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {odometry_ = message;});
    // The sensor-health gate for odometry trust (off unless configured, so the sim never
    // subscribes). Statuses are matched by exact name, so any publisher's naming works.
    const auto required = declare_parameter("required_diagnostics", std::vector<std::string>{});
    diagnostics_max_age_s_ = declare_parameter("diagnostics_max_age_s", 3.0);
    diagnostic_trust_.emplace(required, diagnostics_max_age_s_);
    if (diagnostic_trust_->enabled()) {
      diagnostics_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10,
        [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
          const auto received_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
          for (const auto & status : message->status) {
            diagnostic_trust_->observe(status.name, status.level, received_ns);
          }
        });
    }
    lane_sub_ = create_subscription<Lane>("/perception/lane", 5, [this](Lane::ConstSharedPtr message) {
      lane_.update(message, message->path.header.stamp);
      if (basic_course_ && lane_.value == message) {
        basic_course_->observe_lane(message);
      }
    });
    assessment_sub_ = create_subscription<Assessment>("/perception/stopping", 10,
      [this](const Assessment & message) {
        if (basic_course_ && message.identity.session_id == state_.identity.session_id) {
          basic_course_->observe_straight(message);
        }
        if (goal_ && message.identity.session_id == state_.identity.session_id &&
          message.identity.arm_id == state_.identity.arm_id && message.identity.run_id == state_.identity.run_id)
        {
          assessment_.update(message, message.request_source.stamp);
        }
      });
    motion_sub_ = create_subscription<Motion>("/feedback/motion", 10,
      [this](const Motion & message) {observe_motion(message);});
    authority_sub_ = create_subscription<Authority>("/authority/status", 10,
      [this](const Authority & message) {
        if (message.identity.session_id == state_.identity.session_id &&
          (!authority_ || message.revision >= authority_->revision)) {
          authority_ = message;
        }
      });

    // The bounded registration wait is specific to Start. Its authority
    // reply must arrive before goal admission. The reply callback runs on
    // another executor thread, and the independent Stop remains available.
    control_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    register_ = create_client<Register>("/authority/register_run", rclcpp::ServicesQoS(), control_group_);
    cancel_ = create_client<Cancel>("/authority/cancel_run", rclcpp::ServicesQoS(), control_group_);
    complete_ = create_client<Complete>("/authority/complete_run", rclcpp::ServicesQoS(), control_group_);
    fault_ = create_client<Fault>("/authority/fault_run", rclcpp::ServicesQoS(), control_group_);
    action_ = rclcpp_action::create_server<Drive>(
      this, "/mission/drive_practice",
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Drive::Goal> goal) {
        return admit(uuid, *goal);
      },
      [this](const std::shared_ptr<GoalHandle> goal) {
        if (goal != goal_ || !terminal_driver_->can_request() || !cancel_->service_is_ready()) {
          return rclcpp_action::CancelResponse::REJECT;
        }
        request_terminal(Terminal::Cancel, "Action cancellation");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> goal) {
        goal_ = goal;
        tick();
      });
    timer_ = create_wall_timer(30ms, [this]() {tick();});
  }

private:
  // The route task's handler sequence: each bound feature where it lies on the route, up to the
  // task's finish (`route_sequence`), and the zones the yield handlers read.
  void compose_route_sequence()
  {
    namespace kinds = uamc::task::handler_kind;
    // No hold may leave the car on a crosswalk: every line is held short of the crosswalks a hold at
    // it would stand on (T12 rules). The reach is how far behind its stop point a holding car can be.
    const auto crosswalks = crosswalk_spans(*route_->course, *route_->path);
    const double reach_m = stop_target_limits_.route_margin_m + footprint_front_m_ +
      drive_limits_.stop_target_m + footprint_rear_m_;
    auto features = feature_steps(signal_bindings_, roundabout_bindings_, crosswalk_bindings_,
      stop_line_bindings_, crosswalks, reach_m);
    std::vector<RouteStep> steps = std::move(features.steps);
    yield_zone_ids_ = std::move(features.zone_ids);
    for (std::size_t i = 0; i < bypass_stretches_.size(); ++i) {
      steps.push_back({kinds::Bypass, i, bypass_stretches_[i].begin_s_m});
    }
    if (parking_binding_) {
      // Where the parking handler begins: the front bumper by which the bay must have been seen.
      const double inspect_m = parking_binding_->inspect_s_m + footprint_front_m_;
      steps.push_back({kinds::Parking, 0, inspect_m});
      // The run ends parked, so no crosswalk beyond the bay is yielded to: none may lie where the
      // car drives forward past the bay to begin reversing.
      for (const auto & crossing : crosswalk_bindings_) {
        if (crossing.line.route_s_m > inspect_m &&
          crossing.line.route_s_m <= parking_binding_->start_s_m + footprint_front_m_)
        {
          throw std::invalid_argument(
            "Crosswalk '" + crossing.crosswalk_id + "' lies on the parking maneuver's approach");
        }
      }
    }
    if (task_->has_handler(kinds::RouteFinish)) {
      steps.push_back({kinds::RouteFinish, 0, route_->path->length()});
    }
    auto listed = task_->handlers;
    listed.push_back(kinds::StopLine);  // stop lines on the route are honoured by every route task
    route_sequence_ = route_sequence(listed, std::move(steps));
    refuse_crossings_in_bypass(route_sequence_, bypass_stretches_);
  }

  // The route's obstruction bypass (T12): the stretches of the route where an obstruction may be
  // passed, the same bypass geometry Basic uses, and the scan side that checks it.
  void setup_route_bypass()
  {
    bypass_stretches_ = bypass_stretches(*route_->course, *route_->path);
    if (bypass_stretches_.empty()) {
      throw std::invalid_argument("Route task lists a bypass but its route has no bypass stretch");
    }
    BypassGeometry geometry;
    geometry.offset_m = declare_parameter<double>("route_bypass_offset_m");
    geometry.length_m = declare_parameter<double>("route_bypass_length_m");
    geometry.shift_out_end_m = declare_parameter<double>("route_bypass_shift_out_end_m");
    geometry.return_start_m = declare_parameter<double>("route_bypass_return_start_m");
    geometry.side = course_.bypass_side();
    route_bypass_config_.cruise_mps = drive_limits_.cruise_speed_mps;
    route_bypass_config_.hold_distance_m = declare_parameter<double>("route_bypass_hold_distance_m");
    RouteObstruction::Config config;
    config.geometry = geometry;
    config.footprint = {footprint_front_m_, footprint_rear_m_, footprint_half_width_m_};
    config.max_curvature = std::tan(tracking_config_.max_steering_rad) / tracking_config_.wheelbase_m;
    config.horizon_m = declare_parameter("route_bypass_horizon_m", config.horizon_m);
    config.aligned_lateral_m = declare_parameter<double>("route_bypass_aligned_lateral_m");
    config.departure_contact_m = route_bypass_config_.hold_distance_m + 0.10;
    config.sensor_timeout_s = timeout_;
    config.costmap_topic = declare_parameter("route_bypass_costmap_topic", config.costmap_topic);
    config.costmap_timeout_s =
      declare_parameter("route_bypass_costmap_timeout_s", config.costmap_timeout_s);
    config.refuse_cars = declare_parameter("route_bypass_refuse_cars", false);
    config.car_reach = {geometry.length_m + config.footprint.front,
      std::abs(geometry.offset_m) + config.footprint.half_width + 0.25,
      drive_limits_.standstill_speed_mps};
    config.standstill_speed_mps = drive_limits_.standstill_speed_mps;
    config.keep_out = bypass_keep_out(*route_->course);
    if (!(route_bypass_config_.hold_distance_m > 0.0) || !std::isfinite(config.aligned_lateral_m) ||
      !(config.aligned_lateral_m > 0.0) || !(config.horizon_m > config.departure_contact_m) ||
      !(config.costmap_timeout_s > 0.0) ||
      !BypassReference::make({0.0, 0.0}, config.max_curvature, geometry))
    {
      throw std::invalid_argument("Invalid route bypass geometry or vehicle profile");
    }
    route_obstruction_ = std::make_unique<RouteObstruction>(
      *this, *transforms_, *route_->path, std::move(config),
      [this](const std::vector<BypassTrackingPoint> & points, std::int64_t now_ns, bool tracking) {
        return route_bypass_steering(points, now_ns, tracking);
      });
  }

  // The bypass tracker's steering for the route bypass, as Basic's: an odom-frame tracker may bridge
  // one missed tick while the car drives the bypass.
  std::optional<double> route_bypass_steering(
    const std::vector<BypassTrackingPoint> & points, std::int64_t now_ns, bool tracking)
  {
    const auto tracked = track_maneuver(*bypass_tracker_, *bypass_adapter_,
      maneuver_path(points, now_ns), "no bypass path", now_ns);
    if (tracked.steering) {
      bypass_hold_.record(tracked.steering->steering_rad, now_ns);
      return tracked.steering->steering_rad;
    }
    if (tracking && tracked.failure && bypass_tracker_->reference_frame() == ReferenceFrame::Odom) {
      return bypass_hold_.hold(now_ns, timeout_);
    }
    return std::nullopt;
  }

  // The parking task's assigned bay, maneuver tuning and its own reverse tracker (a pure pursuit
  // with a short lookahead; the reverse path is mirrored for it, see `maneuver_path.hpp`).
  void setup_parking()
  {
    const auto bay_id = declare_parameter("parking_bay", std::string{});
    parking_config_.route_parking_recheck = declare_parameter("route_parking_recheck", false);
    parking_config_.footprint = {footprint_front_m_, footprint_rear_m_,
      footprint_half_width_m_};
    // The finish criteria are the task definition's, the same ones the offline scorer reads.
    parking_config_.finish_clearance_m = task_->finish.bay_min_clearance_m;
    parking_config_.finish_heading_rad = task_->finish.bay_max_heading_rad;
    auto & tuning = parking_config_.tuning;
    tuning.radius_m = declare_parameter("parking_radius_m", tuning.radius_m);
    tuning.tail_m = declare_parameter("parking_tail_m", tuning.tail_m);
    tuning.start_margin_m = declare_parameter("parking_start_margin_m", tuning.start_margin_m);
    tuning.look_m = declare_parameter("parking_look_m", tuning.look_m);
    parking_config_.cruise_mps = drive_limits_.cruise_speed_mps;
    parking_config_.reverse_mps = declare_parameter("parking_speed_mps", parking_config_.reverse_mps);
    parking_config_.evidence_timeout_ns = static_cast<std::int64_t>(timeout_ * 1e9);
    parking_config_.standstill_dwell_ns =
      static_cast<std::int64_t>(drive_limits_.standstill_dwell_s * 1e9);
    parking_config_.standstill_speed_mps = drive_limits_.standstill_speed_mps;
    const double positive[] = {parking_config_.footprint.half_width_m, tuning.radius_m,
      tuning.tail_m, tuning.look_m, parking_config_.reverse_mps};
    if (bay_id.empty() || !std::all_of(std::begin(positive), std::end(positive),
        [](double value) {return std::isfinite(value) && value > 0.0;}) ||
      !std::isfinite(tuning.start_margin_m) || tuning.start_margin_m < 0.0 ||
      parking_config_.reverse_mps > drive_limits_.cruise_speed_mps)
    {
      throw std::invalid_argument("Invalid parking bay or maneuver parameters");
    }
    parking_binding_ = parking_route(
      *route_->course, *route_->path, bay_id, parking_config_.footprint, tuning);
    if (!parking_binding_) {
      throw std::invalid_argument(
        "The parking bay is unknown, forward-only, or the route does not run along it");
    }
    auto config = tracking_config_;
    config.name = "parking";
    config.lookahead_m = declare_parameter("parking_lookahead_m", 0.25);
    parking_lookahead_m_ = config.lookahead_m;
    config.parameters_file.clear();
    parking_tracker_ = load_tracker("uamc_tracking/PurePursuitTracker", config);
    // Its paths reach it through the one maneuver tracking call (`track_maneuver`).
    parking_adapter_.emplace(parking_tracker_->reference_frame(), timeout_,
      [this](std::int64_t stamp_ns) {return odom_from_body(stamp_ns);});
  }

  std::optional<std::uint64_t> reserve_start(const std::string & arm_id, const std::string & run_id)
  {
    if (!register_->service_is_ready()) {return std::nullopt;}
    auto request = std::make_shared<Register::Request>();
    request->identity.session_id = state_.identity.session_id;
    request->identity.arm_id = arm_id;
    request->identity.run_id = run_id;
    auto response = register_->async_send_request(request);
    if (response.wait_for(180ms) != std::future_status::ready) {
      register_->remove_pending_request(response);
      RCLCPP_WARN(get_logger(), "Start reservation reply timed out for run %s", run_id.c_str());
      return std::nullopt;
    }
    const auto reply = response.get()->reply;
    if (!reply.accepted || reply.session_id != state_.identity.session_id || reply.arm_id != arm_id) {
      return std::nullopt;
    }
    return reply.revision;
  }

  enum class Terminal {Cancel, Complete, Fault};

  struct PendingTerminalRequest
  {
    Terminal operation;
    std::int64_t request_id;
    SteadyClock::time_point deadline;
    // Erase the service-specific future; replies only govern retries.
    std::function<bool()> ready;
    std::function<bool(const std::string &)> accepted;
  };

  template<typename Service>
  void send_terminal(Terminal operation, rclcpp::Client<Service> & client,
    const std::shared_ptr<typename Service::Request> & request)
  {
    const auto deadline = SteadyClock::now() + 180ms;
    auto handle = client.async_send_request(request);
    const auto request_id = handle.request_id;
    auto future = handle.future.share();
    pending_ = PendingTerminalRequest{
      operation, request_id, deadline,
      [future]() {return future.wait_for(0ms) == std::future_status::ready;},
      [future](const std::string & session_id) {
        const auto & reply = future.get()->reply;
        return reply.accepted && reply.session_id == session_id;
      }};
  }

  void remove_pending_terminal()
  {
    if (!pending_) {return;}
    const auto request_id = pending_->request_id;
    switch (pending_->operation) {
      case Terminal::Cancel: cancel_->remove_pending_request(request_id); break;
      case Terminal::Complete: complete_->remove_pending_request(request_id); break;
      case Terminal::Fault: fault_->remove_pending_request(request_id); break;
    }
    pending_.reset();
  }

  void poll_pending_reply()
  {
    if (!pending_) {return;}
    if (pending_->ready()) {
      terminal_driver_->observe_reply(pending_->accepted(state_.identity.session_id));
      pending_.reset();
    } else if (SteadyClock::now() > pending_->deadline) {
      remove_pending_terminal();
      terminal_driver_->observe_reply(false);
    }
  }

  void request_terminal(Terminal operation, const std::string & reason)
  {
    if (operation == Terminal::Complete && (!authority_ ||
      authority_->identity.arm_id != state_.identity.arm_id ||
      authority_->identity.run_id != state_.identity.run_id)) {return;}
    const bool ready = operation == Terminal::Cancel ? cancel_->service_is_ready() :
      operation == Terminal::Complete ? complete_->service_is_ready() : fault_->service_is_ready();
    if (!ready || !terminal_driver_->begin_request()) {return;}
    switch (operation) {
      case Terminal::Cancel: {
        auto request = std::make_shared<Cancel::Request>();
        request->identity = state_.identity;
        send_terminal(operation, *cancel_, request);
        break;
      }
      case Terminal::Complete: {
        auto request = std::make_shared<Complete::Request>();
        request->identity = state_.identity;
        request->expected_revision = authority_->revision;
        request->reason = reason;
        send_terminal(operation, *complete_, request);
        break;
      }
      case Terminal::Fault: {
        auto request = std::make_shared<Fault::Request>();
        request->identity = state_.identity;
        request->reason = reason;
        send_terminal(operation, *fault_, request);
        break;
      }
    }
  }

  rclcpp_action::GoalResponse admit(const rclcpp_action::GoalUUID & uuid, const Drive::Goal & goal)
  {
    if (goal_ || goal.session_id != state_.identity.session_id || goal.task != state_.task ||
      goal.arm_id.empty())
    {
      return rclcpp_action::GoalResponse::REJECT;
    }
    const std::string run = rclcpp_action::to_string(uuid);
    const auto registration_revision = reserve_start(goal.arm_id, run);
    if (!registration_revision) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    state_.identity.run_id = run;
    state_.identity.arm_id = goal.arm_id;
    state_.phase = "driving";
    state_.reason = "Tracking camera lane";
    state_.outcome = 0;
    state_.progress_m = 0.0;
    assessment_ = Sample<Assessment>{};
    recent_motion_ = 0;
    last_speed_ = 0.0;
    tracked_this_run_ = false;
    steering_hold_.reset();
    cannot_track_reason_.clear();
    run_started_ns_ = now().nanoseconds();
    task_states_->start();
    if (basic_course_) {
      basic_course_->start();
    } else if (route_) {
      hold_give_up_.emplace(static_cast<std::int64_t>(route_hold_give_up_s_ * 1e9));
      hold_give_up_reason_.clear();
      // Entry `step` of the route sequence is the handler of that step's feature.
      const auto factory = [this](std::string_view kind, double, std::size_t step)
        -> std::unique_ptr<RuleHandler<RouteEvidence>> {
          namespace kinds = uamc::task::handler_kind;
          if (step >= route_sequence_.size() || route_sequence_[step].kind != kind) {return nullptr;}
          const auto timeout_ns = static_cast<std::int64_t>(timeout_ * 1e9);
          const double stop_distance_m = footprint_front_m_ + drive_limits_.stop_target_m;
          const double cruise = drive_limits_.cruise_speed_mps;
          if (kind == kinds::RouteFinish) {
            return std::make_unique<RouteFinishHandler>(
              route_->path->length(), route_finish_tolerance_m_, cruise);
          }
          if (kind == kinds::Bypass) {
            return std::make_unique<RouteBypassHandler>(
              bypass_stretches_.at(route_sequence_[step].binding), route_bypass_config_);
          }
          if (kind == kinds::Parking) {
            return std::make_unique<ParkingHandler>(*parking_binding_, parking_config_);
          }
          if (kind == kinds::Roundabout) {
            const auto & ring = roundabout_bindings_.at(route_sequence_[step].binding);
            return std::make_unique<YieldHandler>(kRoundaboutYield, ring.line,
              ring.ring_zone_id, stop_distance_m, cruise, footprint_front_m_, timeout_ns, 0.0, false,
              stop_target_limits_);
          }
          if (kind == kinds::Crosswalk) {
            const auto & crossing = crosswalk_bindings_.at(route_sequence_[step].binding);
            return std::make_unique<YieldHandler>(kCrosswalkYield, crossing.line, crossing.zone_id,
              stop_distance_m, cruise, footprint_front_m_, timeout_ns, crosswalk_release_window_m_, crosswalk_full_stop_,
              stop_target_limits_);
          }
          if (kind == kinds::StopLine) {
            const auto & stop = stop_line_bindings_.at(route_sequence_[step].binding);
            return std::make_unique<YieldHandler>(kStopLineYield, stop.line, stop.zone_id,
              stop_distance_m, cruise, footprint_front_m_, timeout_ns, 0.0, true, stop_target_limits_);
          }
          if (kind == kinds::Signal) {
            const auto & bound = signal_bindings_.at(route_sequence_[step].binding);
            return std::make_unique<SignalHandler>(bound.line, stop_distance_m, cruise,
              footprint_front_m_, timeout_ns, bound.exit_clear_s_m, footprint_rear_m_,
              stop_target_limits_);
          }
          return nullptr;
        };
      std::vector<std::string> script;
      std::vector<bool> with_previous;
      for (const auto & step : route_sequence_) {
        script.push_back(step.kind);
        with_previous.push_back(step.with_previous);
      }
      route_runner_ = std::make_unique<TaskRunner<RouteEvidence>>(
        task_->title, std::move(script), factory, drive_limits_.cruise_speed_mps,
        drive_limits_.standstill_speed_mps, drive_limits_.standstill_dwell_s, std::move(with_previous));
      // B9 (S-18, AR5): only a route with a limit below cruise gets a standing constraint.
      if (std::any_of(speed_spans_.begin(), speed_spans_.end(), [&](const auto & span) {
          return span.speed_mps < drive_limits_.cruise_speed_mps;}))
      {
        route_runner_->add_standing(std::make_unique<SpeedZoneHandler>(speed_spans_,
          SpeedZoneHandler::Config{drive_limits_.cruise_speed_mps, max_speed_mps_,
            footprint_front_m_, footprint_rear_m_, stop_target_limits_.route_margin_m}));
      }
    } else {
      qualification_.emplace(drive_limits_, task_->handlers);
    }
    previous_publish_ = 0;
    terminal_driver_.emplace(run, goal.arm_id, *registration_revision);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void observe_motion(const Motion & message)
  {
    const auto current = stamp_ns(message.header.stamp);
    if (current <= stamp_ns(motion_.stamp) || !authority_ ||
      message.backend_session_id != authority_->backend_session_id)
    {
      return;
    }
    motion_.update(message, message.header.stamp);
    if (!goal_) {
      return;
    }
    if (!message.valid || !std::isfinite(message.speed_mps) || message.speed_mps < 0.0 ||
      message.header.frame_id != "base_link")
    {
      record_task_motion(std::nullopt, false);
      recent_motion_ = 0;
      return;
    }
    const double dt = (current - recent_motion_) * 1e-9;
    const bool continuous = recent_motion_ && dt <= timeout_;
    if (continuous) {
      state_.progress_m += 0.5 * (last_speed_ + message.speed_mps) * dt;
    }
    recent_motion_ = current;
    last_speed_ = message.speed_mps;
    record_task_motion(MeasuredMotion{current, message.speed_mps}, continuous);
  }

  void record_task_motion(std::optional<MeasuredMotion> motion, bool continuous)
  {
    if (basic_course_) {
      basic_course_->observe_motion(motion, continuous);
    } else if (route_runner_) {
      route_runner_->observe_motion(motion, continuous);
    } else {
      qualification_->observe_motion(motion, continuous);
    }
  }

  void tick()
  {
    if (goal_ && authority_ && terminal_driver_->confirm_revoked(
        authority_->revision, authority_->identity.arm_id, authority_->revoked_run_id))
    {
      finish_authoritative();
    }
    poll_pending_reply();
    const auto ros_now = now();
    state_.header.stamp = ros_now;
    statuses_->publish(state_);
    if (basic_course_ && !goal_) {
      basic_course_->publish_idle(ros_now, state_);
    }
    if (goal_ && goal_->is_canceling()) {
      // Stop renewal even if the scoped Stop cannot be delivered.
      request_terminal(Terminal::Cancel, "Action cancellation");
      return;
    }
    if (!goal_ || ros_now.nanoseconds() <= previous_publish_) {
      return;
    }
    previous_publish_ = ros_now.nanoseconds();
    drive(ros_now);
  }

  void drive(const rclcpp::Time & ros_now)
  {
    const auto now_ns = ros_now.nanoseconds();
    if (route_runner_) {drive_route(ros_now); return;}
    std::optional<double> desired;
    bool tracker_failed = false;
    if (lane_.current(now_ns, timeout_)) {
      const auto & lane = **lane_.value;
      if (lane.valid && lane.path.header.frame_id == "base_link") {
        const auto tracked = track_lane(lane, stamp_ns(lane_.stamp), now_ns);
        if (tracked.steering) {
          desired = tracked.steering->steering_rad;
          tracked_this_run_ = true;
          steering_hold_.record(*desired, now_ns);
          if (!cannot_track_reason_.empty() && state_.reason == cannot_track_reason_) {
            state_.reason = "Tracking camera lane";
          }
          cannot_track_reason_.clear();
        } else if (tracker_->reference_frame() == ReferenceFrame::Odom && tracked.failure) {
          // Body-frame trackers keep today's status texts.
          const auto reason = "Cannot track: " + tracked.failure->reason;
          if (reason != cannot_track_reason_) {
            RCLCPP_INFO(get_logger(), "%s", reason.c_str());
          }
          cannot_track_reason_ = reason;
          state_.reason = cannot_track_reason_;
          tracker_failed = true;
        }
      }
    }
    if (basic_course_ && !desired && tracker_failed) {
      // The tracker failed this tick on a lane that is current and valid: an odom-frame tracker
      // whose transform has not caught up, or whose host is still starting. A stale or invalid
      // lane never gets here and goes the way it always did (lane evidence lost).
      if (tracked_this_run_) {
        // One tick without a steering is not lost evidence: keep the last steering for the
        // sensor timeout. A persistent failure outlasts it and is evidence lost, as before.
        desired = steering_hold_.hold(now_ns, timeout_);
      } else {
        // Not steered yet in this run (the Nav2 host starts its costmap in the background).
        // Qualification holds on a missing steering; Basic would fault on it at once, so it holds
        // at zero speed, but only until the startup deadline: a tracker that never becomes ready
        // is a fault with its reason, not a silent hold.
        if (static_cast<double>(now_ns - run_started_ns_) > startup_hold_s_ * 1e9) {
          state_.phase = "faulting";
          state_.reason = "Tracker not ready at the startup deadline: " + cannot_track_reason_;
          publish_intent(ros_now, true, 0.0);
          publish_request(ros_now, 0.0, 0.0);
          task_states_->publish_run_record(
            ros_now, state_.identity, state_.reason.c_str(), true, kLaneSource);
          request_terminal(Terminal::Fault, state_.reason);
          return;
        }
        publish_intent(ros_now, true, 0.0);
        publish_request(ros_now, 0.0, 0.0);
        task_states_->publish_run_record(
          ros_now, state_.identity, cannot_track_reason_.c_str(), false, kLaneSource);
        return;
      }
    }
    if (basic_course_) {
      const auto command = basic_course_->step(ros_now, state_, lane_, desired, fresh_motion(now_ns));
      const auto & decision = command.decision;
      state_.phase = decision.activity;
      state_.reason = decision.reason;
      publish_command(ros_now, decision.task, command.steering_rad);
      if (decision.task.state == TaskState::Finish) {
        request_terminal(Terminal::Complete, decision.reason);
      } else if (decision.task.fault) {
        request_terminal(Terminal::Fault, decision.reason);
      }
      return;
    }
    if (!desired) {
      publish_intent(ros_now, true, 0.0);
      task_states_->publish_run_record(
        ros_now, state_.identity, "Waiting for a trackable lane", false, kLaneSource);
      return;
    }
    std::optional<StopAssessment> assessment;
    if (assessment_.current(now_ns, timeout_) &&
      current_stamp(assessment_.value->header.stamp, now_ns, timeout_))
    {
      const auto & sample = *assessment_.value;
      assessment = StopAssessment{
        stamp_ns(sample.request_source.stamp), std::nullopt, sample.steering_rad};
      if (sample.coverage == Assessment::OCCUPIED && std::isfinite(sample.nearest_separation_m)) {
        assessment->occupied_separation_m = sample.nearest_separation_m;
      }
    }
    const auto decision = qualification_->step(now_ns, assessment, fresh_motion(now_ns));
    // The status line says what the handlers' arbitrated narrative says, as Basic's does.
    state_.phase = qualification_->arbiter().narrative.activity;
    state_.reason = qualification_->arbiter().narrative.reason;

    publish_command(ros_now, decision, decision.hold_steering_rad.value_or(*desired));
    publish_qualification_state(ros_now, decision);
    drive_terminal(decision);
  }

  // The car's rear axle in the odom frame from the newest odom -> base_link transform, when it is
  // current (the maneuver's own pose: it never goes through the route estimate).
  std::optional<AxlePose> car_in_odom(std::int64_t now_ns)
  {
    try {
      const auto tf = transforms_->lookupTransform("odom", "base_link", tf2::TimePointZero);
      if (!current_stamp(tf.header.stamp, now_ns, timeout_)) {return std::nullopt;}
      return AxlePose{tf.transform.translation.x, tf.transform.translation.y,
        yaw_of(tf.transform.rotation)};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  // The assigned bay's centre in the odom frame now: the overlay pose moved by map -> odom.
  std::optional<AxlePose> bay_in_odom()
  {
    try {
      const auto tf = transforms_->lookupTransform("odom", "map", tf2::TimePointZero);
      const double yaw = yaw_of(tf.transform.rotation);
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      const auto & bay = parking_binding_->bay.centre;
      return AxlePose{tf.transform.translation.x + c * bay.x - s * bay.y,
        tf.transform.translation.y + s * bay.x + c * bay.y,
        uamc_assessment::wrap_angle(bay.yaw + yaw)};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  void drive_route(const rclcpp::Time & time)
  {
    const auto now_ns = time.nanoseconds();
    const auto & progress = route_progress_.value;
    const auto cursor = progress && route_progress_.current(now_ns, timeout_) &&
      progress->course_revision == route_->course->revision() && progress->route_id == route_id_ &&
      progress->header.frame_id == "map" && std::isfinite(progress->route_s_m) ?
      route_cursor_from_progress(*progress) : std::nullopt;
    std::optional<double> steering;
    std::string track_reason = "Route position unavailable or not localised";
    // B8: the course reference steers unless the lane is chosen below (reason only for lane tasks).
    route_source_ = uamc::task::Source::CourseReference;
    route_source_reason_ = lane_spans_.empty() ? "" :
      "Route position unavailable: steering by the course reference";
    RouteEvidence evidence;
    std::optional<AxlePose> car;
    if (parking_binding_) {
      if (bays_.value && bays_.current(now_ns, timeout_) &&
        (!parking_config_.route_parking_recheck ||
        (bays_.value->meta.source == uamc_interfaces::msg::ObservationMeta::SOURCE_LIDAR &&
        bays_.value->meta.source_id == "observation_node" &&
        bays_.value->header.frame_id == "base_link" && bays_.value->meta.inputs.size() == 1 &&
        bays_.value->meta.inputs.front().stamp == bays_.value->header.stamp)))
      {
        const auto bay = bay_observations(*bays_.value, parking_binding_->bay_id);
        evidence.bay = bay.bay;
        evidence.bay_stamp_ns = bay.bay_stamp_ns;
      }
      car = car_in_odom(now_ns);
      evidence.car = car;
      evidence.bay_centre = bay_in_odom();
      if (const auto motion = fresh_motion(now_ns)) {
        evidence.speed_mps = motion->speed_mps;
        evidence.speed_stamp_ns = motion->stamp_ns;
      }
    }
    // Reversing into the bay is steered from the bay's own plan, not from the route.
    const auto * parking = parking_binding_ ? route_runner_->live_as<ParkingHandler>() : nullptr;
    const bool maneuver = parking && (parking->phase() == ParkingPhase::Reversing ||
      parking->phase() == ParkingPhase::Correcting);
    if (maneuver) {
      track_reason = "Bay position unavailable";
      route_source_reason_.clear();
      if (car) {
        const auto tracked = track_maneuver(*parking_tracker_, *parking_adapter_,
          maneuver_path(*parking, *car, parking_lookahead_m_, now_ns), "no bay path ahead", now_ns);
        if (tracked.steering) {steering = tracked.steering->steering_rad;}
        else if (tracked.failure) {track_reason = tracked.failure->reason;}
      }
    } else if (cursor && cursor->localised()) {
      route_source_reason_.clear();
      if (!lane_spans_.empty()) {
        const LaneFacts lane{lane_.value ? stamp_ns(lane_.stamp) : 0,
          lane_.value && (*lane_.value)->valid};
        auto choice = choose_route_source(lane_spans_, lane_limits_, cursor->route_s_m, lane, now_ns);
        if (choice.source == uamc::task::Source::LaneTracker) {
          const auto tracked = track_lane(**lane_.value, stamp_ns(lane_.stamp), now_ns);
          if (tracked.steering) {
            steering = tracked.steering->steering_rad;
          } else {
            choice = {uamc::task::Source::CourseReference, "Lane not tracked (" +
              std::string(tracked.failure ? tracked.failure->reason : "no steering") +
              "): steering by the course reference"};
          }
        }
        route_source_ = choice.source;
        route_source_reason_ = choice.reason;
      }
      if (route_source_ == uamc::task::Source::CourseReference) {
        try {
          const auto tf = transforms_->lookupTransform("odom", "map",
            tf2::TimePoint(std::chrono::nanoseconds(stamp_ns(route_progress_.stamp))));
          const OdomFromCourse from_course{tf.transform.translation.x, tf.transform.translation.y,
            yaw_of(tf.transform.rotation)};
          const auto reference = adapter_->adapt_course(*route_->path, cursor->route_s_m, 0.80,
            from_course, stamp_ns(route_progress_.stamp), now_ns);
          if (reference.path) {
            const auto tracked = track_path(*tracker_, *reference.path, now_ns);
            if (tracked.steering) {steering = tracked.steering->steering_rad;}
            else if (tracked.failure) {track_reason = tracked.failure->reason;}
          } else if (reference.failure) {
            track_reason = reference.failure->reason;
          }
        } catch (const tf2::TransformException & error) {
          track_reason = error.what();
        }
      }
    }
    // Each bound feature's evidence; a task fills only what its handlers bind.
    if (!signal_bindings_.empty() && signals_.value && zones_.value) {
      const auto & bound =
        signal_bindings_[signal_visit_at(signal_bindings_, cursor ? cursor->route_s_m : 0.0)];
      const auto signal = signal_observations(*signals_.value, *zones_.value,
        bound.signal_id, bound.movement_id, bound.exit_zone_id);
      evidence.signal = signal.signal;
      evidence.signal_stamp_ns = signal.signal_stamp_ns;
      evidence.exit = signal.exit;
      evidence.exit_stamp_ns = signal.exit_stamp_ns;
    }
    if (course_features_.value && course_features_.current(now_ns, timeout_)) {
      const auto & features = *course_features_.value;
      if (features.valid && features.stop_line_observed &&
        features.header.frame_id == "base_link" && std::isfinite(features.stop_line_distance_m))
      {
        evidence.stop_line_m = features.stop_line_distance_m;
        evidence.stop_line_stamp_ns = stamp_ns(course_features_.stamp);
      }
    }
    if (zones_.value && !yield_zone_ids_.empty()) {
      evidence.zones = zone_observations(*zones_.value, yield_zone_ids_);
    }
    // The obstruction's evidence while the bypass handler is the live one.
    const auto * bypass = route_obstruction_ && cursor && cursor->localised() ?
      route_runner_->live_as<RouteBypassHandler>() : nullptr;
    if (bypass) {
      route_obstruction_->observe(now_ns, cursor->route_s_m, fresh_motion(now_ns), *bypass, evidence);
    }
    // S-16: an obstacle in the lane where no bypass may pass it holds the run with its reason. Only a
    // task with a route bypass reads the scan here; inside a stretch the bypass handler owns the
    // obstacle, and the parking maneuver's stops and reverse are left to it.
    std::optional<Proposal> lane_obstacle;
    if (route_obstruction_ && cursor && cursor->localised() && steering &&
      !(parking && parking->phase() != ParkingPhase::Approach))
    {
      lane_obstacle = lane_obstacle_hold(bypass_stretches_, cursor->route_s_m,
        route_obstruction_->lane_contact(now_ns, std::tan(*steering) / tracking_config_.wheelbase_m,
        route_bypass_config_.hold_distance_m + 0.10),
        route_bypass_config_.hold_distance_m);
    }
    const auto tick = route_runner_->tick(now_ns, cursor,
      cursor ? cursor->route_s_m : 0.0, evidence, fresh_motion(now_ns), steering.value_or(0.0),
      hold_give_up_reason_.empty() ? nullptr : hold_give_up_reason_.c_str(), lane_obstacle);
    auto decision = tick.outcome;
    // One steering choice (D-6): the hold's frozen steering, else the path owner's, else the lane's.
    const auto published = route_steering(decision, tick.arbiter, steering);
    // No usable steering for travel: hold, and say why (tested before the state is changed).
    const bool untracked = !published && decision.state == TaskState::Travel;
    if (untracked) {
      decision.state = TaskState::Hold;
      decision.speed_mps = 0.0;
    }
    if (const auto reason = hold_give_up_->update(now_ns, decision, tick.arbiter); reason) {
      if (hold_give_up_reason_.empty()) {hold_give_up_reason_ = "Hold give-up: " + *reason;}
      decision.state = TaskState::Fault;
      decision.speed_mps = 0.0;
    }
    state_.phase = hold_give_up_reason_.empty() ? tick.arbiter.narrative.activity : "faulting";
    state_.reason = !hold_give_up_reason_.empty() ? hold_give_up_reason_ :
      untracked ? "Cannot track course: " + track_reason : tick.arbiter.narrative.reason;
    if (cursor) {state_.progress_m = std::max(state_.progress_m, cursor->route_s_m);}
    // The maneuver's travel is backward; its odometry progress (distance driven) keeps growing.
    const bool backward = tick.arbiter.reverse && decision.state == TaskState::Travel;
    publish_command(time, decision, published.value_or(0.0), backward);
    TaskStateMsg task = base_task_state(
      tick.arbiter.narrator, state_.phase, decision.state, state_.progress_m, state_.reason);
    task.identity = state_.identity;
    task.phase_id = parking ? static_cast<std::uint8_t>(parking->phase()) :
      tick.arbiter.narrator == "route_finish" ? 1 : 0;
    task.finish_status = hold_give_up_reason_.empty() && tick.arbiter.hold == HoldDirective::FinishWhenStopped ?
      TaskStateMsg::FINISH_IN_BAND : TaskStateMsg::FINISH_NOT_REACHED;
    task.reverse_allowed = hold_give_up_reason_.empty() && tick.arbiter.reverse;
    task.route_valid = cursor && cursor->localised();
    if (progress && cursor) {
      task.route_edge_id = progress->edge_id;
      task.route_s_m = cursor->route_s_m;
    }
    task.sources.resize(1);
    task.sources[0].name = uamc::task::to_string(uamc::task::Source::CourseReference);
    task.sources[0].source.stamp = route_progress_.stamp;
    if (route_source_ == uamc::task::Source::LaneTracker) {
      task.sources.resize(2);
      task.sources[1].name = uamc::task::to_string(uamc::task::Source::LaneTracker);
      task.sources[1].source.stamp = lane_.stamp;
    }
    task_states_->publish(time, std::move(task), tick.arbiter, route_source_, route_source_reason_);
    if (!hold_give_up_reason_.empty()) {
      request_terminal(Terminal::Fault, hold_give_up_reason_);
    } else if (decision.state == TaskState::Finish) {
      request_terminal(Terminal::Complete, parking_binding_ ?
        "Parked in the bay at measured standstill" : "Route end reached at measured standstill");
    } else if (decision.fault) {
      request_terminal(Terminal::Fault, parking_binding_ ?
        (tick.fault_reason ? tick.fault_reason : "Required parking evidence lost") :
        "Required route task evidence lost");
    }
  }

  std::optional<MeasuredMotion> fresh_motion(std::int64_t now_ns) const
  {
    if (!motion_.current(now_ns, timeout_) || !motion_.value->valid ||
      !std::isfinite(motion_.value->speed_mps) ||
      ((basic_course_ || route_) && (motion_.value->header.frame_id != "base_link" ||
      motion_.value->speed_mps < 0.0)))
    {
      return std::nullopt;
    }
    return MeasuredMotion{stamp_ns(motion_.stamp), motion_.value->speed_mps};
  }

  // Qualification's task state: no phase machine (`phase_id` 0), so the epoch counts the hold
  // changes.
  void publish_qualification_state(const rclcpp::Time & time, const TaskDecision & decision)
  {
    TaskStateMsg message = base_task_state(
      qualification_->arbiter().narrator, state_.phase, decision.state, state_.progress_m,
      state_.reason);
    message.identity = state_.identity;
    message.finish_status = decision.state == TaskState::Finish ?
      TaskStateMsg::FINISH_PROVEN : TaskStateMsg::FINISH_NOT_REACHED;
    task_states_->publish(time, std::move(message), qualification_->arbiter(), kLaneSource);
  }

  void publish_command(
    const rclcpp::Time & ros_now, const TaskDecision & decision, double steering,
    bool backward = false)
  {
    publish_intent(ros_now, decision.state != TaskState::Travel, decision.speed_mps);
    // The intent's cap is a magnitude; only the request carries the direction.
    publish_request(ros_now, backward ? -decision.speed_mps : decision.speed_mps, steering);
    auto feedback = std::make_shared<Drive::Feedback>();
    feedback->phase = state_.phase;
    feedback->reason = state_.reason;
    feedback->progress_m = state_.progress_m;
    if (goal_->is_active()) {
      goal_->publish_feedback(feedback);
    }
  }

  void drive_terminal(const TaskDecision & decision)
  {
    if (decision.state == TaskState::Finish) {
      request_terminal(
        Terminal::Complete, "Obstacle confirmed within stop range at measured standstill");
    } else if (decision.fault) {
      switch (*decision.fault) {
        case TaskFault::ObstacleLost:
          request_terminal(Terminal::Fault, "In-path obstacle evidence lost while stopping");
          break;
        case TaskFault::StopCriteriaUnmet:
          request_terminal(
            Terminal::Fault,
            "Obstacle stop lacks a measured approach or is outside the declared stop range");
          break;
        case TaskFault::RequiredEvidenceLost:
          request_terminal(Terminal::Fault, "Required task observations or motion lost");
          break;
      }
    }
  }

  void publish_intent(const rclcpp::Time & time, bool hold, double speed)
  {
    Intent intent;
    intent.header.stamp = time;
    intent.identity.session_id = state_.identity.session_id;
    intent.identity.arm_id = state_.identity.arm_id;
    intent.identity.run_id = state_.identity.run_id;
    intent.hold = hold;
    intent.speed_cap_mps = speed;
    intents_->publish(intent);
  }

  void publish_request(const rclcpp::Time & time, double speed, double steering)
  {
    Request request;
    request.command.header.stamp = time;
    request.command.header.frame_id = "base_link";
    request.command.drive.speed = speed;
    request.command.drive.steering_angle = steering;
    const auto source = route_ ? route_source_ : kLaneSource;
    request.source = uamc::task::to_string(source);
    request.identity.session_id = state_.identity.session_id;
    request.identity.arm_id = state_.identity.arm_id;
    request.identity.run_id = state_.identity.run_id;
    request.lane_source.stamp = source == uamc::task::Source::CourseReference ?
      route_progress_.stamp : lane_.stamp;
    requests_->publish(request);
  }

  // Adapts the lane path for the tracker's frame and tracks it. The tracker
  // is stateful and not thread-safe: this runs from the lane subscription and
  // the timer, which share the node's default (mutually exclusive) callback
  // group, so the executor never runs them concurrently.
  TrackResult track_lane(const Lane & lane, std::int64_t lane_stamp_ns, std::int64_t now_ns)
  {
    std::vector<BodyPoint> points;
    points.reserve(lane.path.poses.size());
    for (const auto & pose : lane.path.poses) {
      points.push_back({pose.pose.position.x, pose.pose.position.y});
    }
    return track_reference(*tracker_, *adapter_, points, lane_stamp_ns, now_ns);
  }

  // The one tracking call of every maneuver (Q-4): the maneuver's path, adapted for `tracker`'s
  // frame and tracked. No path is NoReference with `missing` as the reason.
  TrackResult track_maneuver(
    Tracker & tracker, ReferenceAdapter & adapter, const std::optional<ManeuverPath> & path,
    const char * missing, std::int64_t now_ns)
  {
    if (!path) {
      return {std::nullopt, CannotTrack{TrackFailure::NoReference, missing}};
    }
    return track_reference(tracker, adapter, path->points, path->stamp_ns, now_ns);
  }

  // Adapts body-frame points for `tracker`'s frame and tracks them: the one path both the lane
  // and the Basic bypass take. For an odom-frame tracker the state is the latest odometry.
  TrackResult track_reference(
    Tracker & tracker, ReferenceAdapter & adapter, const std::vector<BodyPoint> & points,
    std::int64_t stamp_ns, std::int64_t now_ns)
  {
    const auto adapted = adapter.adapt(points, stamp_ns, now_ns);
    if (!adapted.path) {
      return {std::nullopt, adapted.failure};
    }
    return track_path(tracker, *adapted.path, now_ns);
  }

  // Tracks an adapted path from the body state, or for an odom-frame tracker from the latest
  // odometry (distrusted when the sensors behind it are): the one place the state is assembled.
  TrackResult track_path(Tracker & tracker, const ReferencePath & path, std::int64_t now_ns)
  {
    TrackerState state = body_state(now_ns);
    if (tracker.reference_frame() == ReferenceFrame::Odom) {
      if (!odometry_) {
        return {std::nullopt, CannotTrack{TrackFailure::PoseUnavailable, "no odometry received"}};
      }
      const auto & pose = odometry_->pose.pose;
      state.x = pose.position.x;
      state.y = pose.position.y;
      state.yaw = yaw_of(pose.orientation);
      state.speed_mps = odometry_->twist.twist.linear.x;
      state.yaw_rate_rps = odometry_->twist.twist.angular.z;
      state.odometry_trusted = current_stamp(odometry_->header.stamp, now_ns, timeout_);
      // On the car the odometry is only as good as the sensors behind it: distrust it unless
      // the required diagnostics are OK and recent (a no-op when none are configured).
      if (const auto distrust = sensor_distrust()) {
        state.odometry_trusted = false;
        auto result = tracker.track(path, drive_limits_.cruise_speed_mps, state);
        if (result.failure && result.failure->failure == TrackFailure::PoseUnavailable) {
          result.failure->reason += ": " + *distrust;
        }
        return result;
      }
    }
    return tracker.track(path, drive_limits_.cruise_speed_mps, state);
  }

  std::optional<std::string> sensor_distrust() const
  {
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    return diagnostic_trust_->distrust(now_ns);
  }

  // The odom -> base_link pose at an image stamp. Odometry arrives every 34 ms and image stamps
  // fall between samples, so a stamp a few milliseconds newer than the newest transform is
  // routine (every 10 Hz image has some chance); the newest transform stands in for it within
  // `ODOM_LEAD_TOLERANCE_NS` (at 0.16 m/s that is under 1 cm). Anything older than the buffer
  // or further ahead than that is a real gap and is refused.
  std::optional<OdomFromBody> odom_from_body(std::int64_t stamp_ns)
  {
    const auto pose = [](const geometry_msgs::msg::TransformStamped & transform) {
      return OdomFromBody{
        transform.transform.translation.x, transform.transform.translation.y,
        yaw_of(transform.transform.rotation)};
    };
    try {
      return pose(transforms_->lookupTransform(
        "odom", "base_link", tf2::TimePoint(std::chrono::nanoseconds(stamp_ns))));
    } catch (const tf2::TransformException &) {
    }
    try {
      const auto latest = transforms_->lookupTransform("odom", "base_link", tf2::TimePointZero);
      const auto lead = stamp_ns - rclcpp::Time(latest.header.stamp).nanoseconds();
      if (lead > 0 && lead <= ODOM_LEAD_TOLERANCE_NS) {
        return pose(latest);
      }
    } catch (const tf2::TransformException &) {
    }
    return std::nullopt;
  }

  void finish_authoritative()
  {
    state_.outcome = authority_->revoked_outcome;
    state_.reason = authority_->revoked_reason;
    state_.phase = state_.outcome == Drive::Result::COMPLETED ? "completed" :
      state_.outcome == Drive::Result::CANCELLED ? "cancelled" : "faulted";
    auto result = std::make_shared<Drive::Result>();
    result->outcome = state_.outcome;
    result->reason = state_.reason;
    result->run_id = state_.identity.run_id;
    result->progress_m = state_.progress_m;
    if (state_.outcome == Drive::Result::COMPLETED) {
      goal_->succeed(result);
    } else if (state_.outcome == Drive::Result::CANCELLED && goal_->is_canceling()) {
      goal_->canceled(result);
    } else {
      // Direct Stop has no action cancellation transition.
      goal_->abort(result);
    }
    state_.header.stamp = now();
    results_->publish(state_);
    remove_pending_terminal();
    goal_.reset();
    qualification_.reset();
    route_runner_.reset();
    if (route_obstruction_) {route_obstruction_->reset();}
    if (basic_course_) {
      basic_course_->end();
    }
    terminal_driver_.reset();
  }

  std::optional<uamc_course::CourseRoute> route_;
  std::vector<SignalRoute> signal_bindings_;
  std::vector<RoundaboutRoute> roundabout_bindings_;
  std::vector<CrosswalkRoute> crosswalk_bindings_;
  std::vector<StopLineRoute> stop_line_bindings_;
  // The route task's handlers in route order (T12), and the zones its yield handlers read.
  std::vector<RouteStep> route_sequence_;
  std::vector<std::string> yield_zone_ids_;
  std::vector<BypassStretch> bypass_stretches_;
  // B8: where the lane camera may steer on the route, and which source steers this tick.
  std::vector<uamc_course::LaneSpan> lane_spans_;
  std::vector<uamc_course::SpeedSpan> speed_spans_;
  LaneSourceLimits lane_limits_;
  uamc::task::Source route_source_{uamc::task::Source::CourseReference};
  std::string route_source_reason_;
  RouteBypassConfig route_bypass_config_;
  std::unique_ptr<RouteObstruction> route_obstruction_;
  SteeringHold bypass_hold_;
  std::optional<ParkingRoute> parking_binding_;
  ParkingConfig parking_config_;
  std::shared_ptr<Tracker> parking_tracker_;
  std::optional<ReferenceAdapter> parking_adapter_;
  // The reference is padded past the plan's end by this much (the tracker's lookahead).
  double parking_lookahead_m_{0.0};
  std::string route_id_;
  double max_speed_mps_{0.0};
  double footprint_front_m_{0.0};
  double footprint_rear_m_{0.0};
  double footprint_half_width_m_{0.0};
  double route_finish_tolerance_m_{0.20};
  double route_hold_give_up_s_{0.0};
  std::optional<RouteHoldGiveUp> hold_give_up_;
  std::string hold_give_up_reason_;
  double crosswalk_release_window_m_{0.0};
  bool crosswalk_full_stop_{false};
  StopTargetLimits stop_target_limits_;
  Sample<uamc_interfaces::msg::RouteProgress> route_progress_;
  Sample<uamc_interfaces::msg::SignalObservation> signals_;
  Sample<uamc_interfaces::msg::ZoneObservation> zones_;
  Sample<uamc_interfaces::msg::CourseFeatures> course_features_;
  Sample<uamc_interfaces::msg::BayObservation> bays_;
  std::unique_ptr<TaskRunner<RouteEvidence>> route_runner_;
  rclcpp::Subscription<uamc_interfaces::msg::RouteProgress>::SharedPtr route_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::SignalObservation>::SharedPtr signal_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::ZoneObservation>::SharedPtr zones_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::CourseFeatures>::SharedPtr course_features_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::BayObservation>::SharedPtr bays_sub_;
  CourseContext course_;
  const uamc::task::TaskDefinition * task_{nullptr};
  Status state_;
  std::optional<Authority> authority_;
  Sample<Lane::ConstSharedPtr> lane_;
  Sample<Assessment> assessment_;
  Sample<Motion> motion_;
  std::shared_ptr<GoalHandle> goal_;
  std::optional<PendingTerminalRequest> pending_;
  std::optional<TerminalDriver> terminal_driver_;
  int64_t recent_motion_{0};
  int64_t previous_publish_{0};
  double last_speed_{0.0};

  TrackerConfig tracking_config_{};
  std::shared_ptr<Tracker> tracker_;
  std::optional<ReferenceAdapter> adapter_;
  // The Basic bypass's own tracker and adapter (Basic only).
  std::shared_ptr<Tracker> bypass_tracker_;
  std::optional<ReferenceAdapter> bypass_adapter_;
  std::unique_ptr<tf2_ros::Buffer> transforms_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  nav_msgs::msg::Odometry::ConstSharedPtr odometry_;
  std::string cannot_track_reason_;
  std::optional<DiagnosticTrust> diagnostic_trust_;
  double diagnostics_max_age_s_{3.0};
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
  // The tracker has produced a steering angle since this run started.
  bool tracked_this_run_{false};
  SteeringHold steering_hold_;
  // When the run was admitted, and how long Basic holds at zero speed for a tracker that has not
  // yet steered (see `drive`).
  std::int64_t run_started_ns_{0};
  double startup_hold_s_{10.0};
  DriveLimits drive_limits_{};
  std::optional<TaskStatePublisher> task_states_;
  std::optional<QualificationPolicy> qualification_;
  std::unique_ptr<BasicCourse> basic_course_;
  double timeout_{};

  rclcpp::Subscription<Lane>::SharedPtr lane_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<Assessment>::SharedPtr assessment_sub_;
  rclcpp::Subscription<Motion>::SharedPtr motion_sub_;
  rclcpp::Subscription<Authority>::SharedPtr authority_sub_;
  rclcpp::Publisher<Intent>::SharedPtr intents_;
  rclcpp::Publisher<Request>::SharedPtr requests_;
  rclcpp::Publisher<Status>::SharedPtr statuses_;
  rclcpp::Publisher<Status>::SharedPtr results_;
  rclcpp::CallbackGroup::SharedPtr control_group_;
  rclcpp::Client<Register>::SharedPtr register_;
  rclcpp::Client<Cancel>::SharedPtr cancel_;
  rclcpp::Client<Complete>::SharedPtr complete_;
  rclcpp::Client<Fault>::SharedPtr fault_;
  rclcpp_action::Server<Drive>::SharedPtr action_;
  rclcpp::TimerBase::SharedPtr timer_;
};

std::shared_ptr<rclcpp::Node> make_practice_mission(
  const rclcpp::NodeOptions & options, CourseContext course)
{
  return std::make_shared<PracticeMission>(options, std::move(course));
}
}  // namespace uamc
