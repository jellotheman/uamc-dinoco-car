#include "basic_course.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <utility>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "uamc_interfaces/msg/basic_state_v2.hpp"
#include "uamc_mission/signal_observations.hpp"

namespace uamc
{
namespace
{
using uamc_assessment::Coverage;

constexpr double DEPARTURE_DRIFT_M = 0.004;
constexpr double RETURN_CLEARANCE_M = 0.008;
// Provisional geometry: rebuild the bypass candidate when the standstill lane
// fit moves a few millimetres laterally or a few hundredths of a radian in
// heading, so the clearance-checked path always matches the lane the vehicle
// would depart on.
constexpr double ALIGNMENT_REALIGN_LATERAL_M = 0.008;
constexpr double ALIGNMENT_REALIGN_HEADING_RAD = 0.04;
// Provisional bounds for lane observations during the bypass: the checked path
// fixes the alignment a tracking vehicle observes at each progress, so larger
// deviations mean the live lane no longer describes the clearance-checked path.
constexpr double BYPASS_DRIFT_LATERAL_M = 0.03;
constexpr double BYPASS_DRIFT_HEADING_RAD = 0.10;

// TaskState.phase_id for Basic is the archived BasicStateV2 phase number; pin the two together.
using Archived = uamc_interfaces::msg::BasicStateV2;
using StateMsg = uamc_interfaces::msg::TaskState;
static_assert(static_cast<int>(BasicPhase::ApproachStop) == Archived::APPROACH_STOP);
static_assert(static_cast<int>(BasicPhase::StopIntersection) == Archived::STOP_INTERSECTION);
static_assert(static_cast<int>(BasicPhase::ApproachCrosswalk) == Archived::APPROACH_CROSSWALK);
static_assert(static_cast<int>(BasicPhase::YieldCrosswalk) == Archived::YIELD_CROSSWALK);
static_assert(static_cast<int>(BasicPhase::ApproachObstruction) == Archived::APPROACH_OBSTRUCTION);
static_assert(static_cast<int>(BasicPhase::WaitBypass) == Archived::WAIT_BYPASS);
static_assert(static_cast<int>(BasicPhase::Bypass) == Archived::BYPASS);
static_assert(static_cast<int>(BasicPhase::VerifyLaneReturn) == Archived::VERIFY_LANE_RETURN);
static_assert(static_cast<int>(BasicPhase::ApproachFinish) == Archived::APPROACH_FINISH);
static_assert(static_cast<int>(BasicPhase::StopAtFinish) == Archived::STOP_AT_FINISH);
static_assert(static_cast<int>(BasicPhase::Fault) == Archived::FAULT);
static_assert(static_cast<int>(Coverage::Unknown) == StateMsg::COVERAGE_UNKNOWN);
static_assert(static_cast<int>(Coverage::Clear) == StateMsg::COVERAGE_CLEAR);
static_assert(static_cast<int>(Coverage::Occupied) == StateMsg::COVERAGE_OCCUPIED);
using ZoneMsg = uamc_interfaces::msg::ZoneState;
static_assert(static_cast<int>(Coverage::Unknown) == ZoneMsg::UNKNOWN);
static_assert(static_cast<int>(Coverage::Clear) == ZoneMsg::CLEAR);
static_assert(static_cast<int>(Coverage::Occupied) == ZoneMsg::OCCUPIED);

bool nearby_stamps(const Time & left, const Time & right, double max_skew)
{
  return std::abs(stamp_ns(left) - stamp_ns(right)) * 1e-9 <= max_skew;
}

std::optional<double> mark_distance(bool observed, double distance, double lateral, double yaw)
{
  if (!observed || !std::isfinite(distance) || !std::isfinite(lateral) ||
    !std::isfinite(yaw) || std::abs(yaw) > 0.35)
  {
    return std::nullopt;
  }
  return distance * std::cos(yaw) + lateral * std::sin(yaw);
}

template<typename Poses>
std::optional<LaneAlignment> fit_straight_lane(const Poses & poses)
{
  if (poses.size() < 9 ||
    poses.back().pose.position.x - poses.front().pose.position.x < 0.23)
  {
    return std::nullopt;
  }
  double mean_x = 0.0;
  double mean_y = 0.0;
  for (const auto & sample : poses) {
    const auto & point = sample.pose.position;
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      return std::nullopt;
    }
    mean_x += point.x;
    mean_y += point.y;
  }
  mean_x /= poses.size();
  mean_y /= poses.size();
  double variance = 0.0;
  double covariance = 0.0;
  for (const auto & sample : poses) {
    const auto & point = sample.pose.position;
    variance += (point.x - mean_x) * (point.x - mean_x);
    covariance += (point.x - mean_x) * (point.y - mean_y);
  }
  if (!(variance > 0.0)) {
    return std::nullopt;
  }
  const double slope = covariance / variance;
  const double intercept = mean_y - slope * mean_x;
  if (std::any_of(poses.begin(), poses.end(), [&](const auto & sample) {
      const auto & point = sample.pose.position;
      return std::abs(point.y - intercept - slope * point.x) > 0.020;
    }))
  {
    return std::nullopt;
  }
  return LaneAlignment{intercept, std::atan(slope)};
}

// The zone of that ID in the observation, or null when the check did not observe it.
const uamc_interfaces::msg::ZoneState * find_zone(
  const uamc_interfaces::msg::ZoneObservation & zones, const std::string & id)
{
  const auto found = std::find_if(zones.zones.begin(), zones.zones.end(),
    [&](const auto & zone) {return zone.zone_id == id;});
  return found == zones.zones.end() ? nullptr : &*found;
}
}  // namespace

BasicCourse::BasicCourse(
  rclcpp::Node & node, TrackerConfig tracking, LaneTracking lane_tracking,
  BypassTracking bypass_tracking, DriveLimits drive_limits, double sensor_timeout,
  const uamc::task::TaskDefinition & task, const CourseContext & course,
  TaskStatePublisher & publisher)
: task_(task), publisher_(publisher), tracking_(tracking), lane_tracking_(std::move(lane_tracking)),
  bypass_tracking_(std::move(bypass_tracking)), logger_(node.get_logger()),
  sensor_timeout_(sensor_timeout), transforms_(node.get_clock()), listener_(transforms_)
{
  // Every Basic number is a session parameter with NO default (T8f-c, audit finding 1): the
  // session's Basic scene is the one source, and a launch that leaves one out fails here instead
  // of running on a copy of the scene's value.
  const auto parameter = [&](const std::string & name) {
      return node.declare_parameter<double>(name);
    };
  limits_.cruise_speed_mps = drive_limits.cruise_speed_mps;
  limits_.standstill_speed_mps = drive_limits.standstill_speed_mps;
  limits_.standstill_dwell_s = drive_limits.standstill_dwell_s;
  limits_.stop_marker_target_m = parameter("basic_stop_marker_distance_m");
  // The finish band under the names the task definition gives it (motion authority reads the same).
  limits_.finish_marker_near_m = parameter(task.finish.near_param);
  limits_.finish_marker_far_m = parameter(task.finish.far_param);
  limits_.bypass_hold_distance_m = parameter("basic_bypass_hold_distance_m");
  limits_.stop_search_limit_m = parameter("basic_stop_search_limit_m");
  limits_.crosswalk_search_limit_m = parameter("basic_crosswalk_search_limit_m");
  limits_.obstruction_search_limit_m = parameter("basic_obstruction_search_limit_m");
  limits_.finish_search_limit_m = parameter("basic_finish_search_limit_m");
  limits_.intersection_length_m = parameter("course_intersection_length_m");
  limits_.crosswalk_length_m = parameter("course_crosswalk_length_m");
  limits_.intersection_allowed = node.declare_parameter<bool>("basic_intersection_allowed");
  limits_.bypass_allowed = node.declare_parameter<bool>("basic_bypass_allowed") && !course.has_bus_lane();
  footprint_ = {
    node.declare_parameter<double>("footprint_front"), node.declare_parameter<double>("footprint_rear"),
    node.declare_parameter<double>("footprint_half_width")
  };
  limits_.footprint_front_m = footprint_.front;
  limits_.footprint_rear_m = footprint_.rear;
  geometry_ = {
    parameter("basic_bypass_offset_m"), parameter("basic_bypass_length_m"),
    parameter("basic_bypass_shift_out_end_m"), parameter("basic_bypass_return_start_m"),
    course.bypass_side()
  };
  const double corridor = parameter("basic_corridor_half_width_m");
  // The selected Basic course has two 20 mm paint strips. The center spacing
  // parameter is also used by lane perception to associate the pair.
  paint_clear_half_width_m_ = (parameter("paint_center_spacing_m") - 0.020) / 2.0;
  pair_skew_s_ = parameter("course_pair_max_skew_s");
  intersection_zone_ = node.declare_parameter<std::string>("course_intersection_zone_id");
  crosswalk_zone_ = node.declare_parameter<std::string>("course_crosswalk_zone_id");
  const double positive[] = {
    limits_.finish_marker_near_m, limits_.finish_marker_far_m, limits_.bypass_hold_distance_m,
    limits_.stop_search_limit_m, limits_.crosswalk_search_limit_m, limits_.obstruction_search_limit_m,
    limits_.finish_search_limit_m, limits_.intersection_length_m, limits_.crosswalk_length_m,
    footprint_.front, footprint_.rear, footprint_.half_width, paint_clear_half_width_m_, corridor
  };
  if (!std::all_of(std::begin(positive), std::end(positive),
    [](double limit) {return std::isfinite(limit) && limit > 0.0;}) ||
    !(footprint_.front < limits_.finish_marker_near_m &&
    limits_.finish_marker_near_m < limits_.stop_marker_target_m &&
    limits_.stop_marker_target_m < limits_.finish_marker_far_m) ||
    !(paint_clear_half_width_m_ > footprint_.half_width + RETURN_CLEARANCE_M) ||
    !(corridor > geometry_.offset_m + footprint_.half_width) ||
    !(pair_skew_s_ > 0.0 && pair_skew_s_ <= std::min(sensor_timeout_, 0.10)) ||
    intersection_zone_.empty() || crosswalk_zone_.empty() || intersection_zone_ == crosswalk_zone_ ||
    !BypassReference::make(
      {0.0, 0.0}, std::tan(tracking_.max_steering_rad) / tracking_.wheelbase_m, geometry_))
  {
    throw std::invalid_argument("Invalid Basic mission course or vehicle profile");
  }

  course_sub_ = node.create_subscription<Features>("/perception/course_features", 5,
    [this](Features::ConstSharedPtr message) {
      course_.update(message, message->header.stamp);
      if (course_.value == message) {
        course_history_.push_back(message);
        if (course_history_.size() > 12) {
          course_history_.pop_front();
        }
      }
    });
  zones_sub_ = node.create_subscription<Zones>("/perception/zones", 5,
    [this](Zones::ConstSharedPtr message) {
      zones_.update(message, message->header.stamp);
    });
  scan_sub_ = node.create_subscription<Scan>("/scan", rclcpp::SensorDataQoS(),
    [this](Scan::ConstSharedPtr message) {
      scan_.update(message, message->header.stamp);
      if (scan_.value == message) {
        scan_history_.push_back(message);
        if (scan_history_.size() > 12) {scan_history_.pop_front();}
      }
    });
}

void BasicCourse::start()
{
  end();
  bypass_hold_.reset();
  bypass_cannot_track_reason_.clear();
  policy_.emplace(limits_, task_.handlers);
}

void BasicCourse::end()
{
  policy_.reset();
  last_decision_.reset();
  still_since_.reset();
  candidate_.reset();
  bypass_started_m_.reset();
}

void BasicCourse::observe_lane(const Lane::ConstSharedPtr & message)
{
  if (!message || !message->valid || message->path.header.frame_id != "base_link") {
    return;
  }
  const auto & stamp = message->path.header.stamp;
  if (stamp_ns(stamp) <= 0 ||
    (!lane_history_.empty() && stamp_ns(stamp) <= stamp_ns(lane_history_.back().stamp)))
  {
    return;
  }
  if (!lane_tracking_(message).steering) {
    return;
  }
  const auto alignment = fit_straight_lane(message->path.poses);
  if (!alignment) {
    return;
  }
  lane_history_.push_back({stamp, *alignment});
  if (lane_history_.size() > 12) {
    lane_history_.pop_front();
  }
}

void BasicCourse::observe_motion(std::optional<MeasuredMotion> motion, bool continuous)
{
  if (!policy_) {
    return;
  }
  policy_->observe_motion(motion, continuous);
  if (!motion || motion->speed_mps > limits_.standstill_speed_mps) {
    still_since_.reset();
  } else if (!still_since_ || !continuous) {
    still_since_ = motion->stamp_ns;
  }
}

void BasicCourse::observe_straight(const Assessment & message)
{
  if (message.header.frame_id == "base_link" && message.identity.arm_id.empty() && message.identity.run_id.empty()) {
    straight_.update(message, message.header.stamp);
    if (straight_.stamp == message.header.stamp &&
      (straight_history_.empty() || straight_history_.back().header.stamp != message.header.stamp))
    {
      straight_history_.push_back(message);
      if (straight_history_.size() > 12) {straight_history_.pop_front();}
    }
  }
}

void BasicCourse::publish_idle(const rclcpp::Time & time, const Status & status)
{
  publisher_.publish_idle(time, status.identity.session_id, status.reason);
}

bool BasicCourse::collect_occupancy(std::int64_t now_ns, BasicEvidence & evidence) const
{
  if (!zones_.current(now_ns, sensor_timeout_)) {
    return false;
  }
  const auto & observed = **zones_.value;
  // The LiDAR region check is made from one camera image and one scan (`meta.inputs`, in that
  // order); the image is the course-feature sample its regions are anchored on.
  if (!observed.meta.valid || observed.header.frame_id != "base_link" ||
    observed.meta.inputs.size() != 2)
  {
    return false;
  }
  const auto & camera_stamp = observed.meta.inputs[0].stamp;
  if (!current_stamp(camera_stamp, now_ns, sensor_timeout_) ||
    !nearby_stamps(camera_stamp, zones_.stamp, pair_skew_s_) ||
    !current_stamp(scan_.stamp, now_ns, sensor_timeout_) ||
    stamp_ns(zones_.stamp) > stamp_ns(scan_.stamp))
  {
    return false;
  }
  const auto paired = std::find_if(course_history_.crbegin(), course_history_.crend(),
    [&](const auto & feature) {return feature->header.stamp == camera_stamp;});
  if (paired == course_history_.crend() || !(*paired)->valid ||
    (*paired)->header.frame_id != "base_link")
  {
    return false;
  }
  const auto * intersection = find_zone(observed, intersection_zone_);
  if (evidence.stop_line_m && (*paired)->stop_line_observed && intersection) {
    evidence.intersection = *basic_zone_coverage(observed, intersection_zone_);
    evidence.intersection_stamp_ns = stamp_ns(zones_.stamp);
  }
  const auto * crosswalk = find_zone(observed, crosswalk_zone_);
  if (evidence.crosswalk_m && (*paired)->crosswalk_observed && crosswalk) {
    evidence.crosswalk = *basic_zone_coverage(observed, crosswalk_zone_);
    evidence.crosswalk_stamp_ns = stamp_ns(zones_.stamp);
  }
  return true;
}

std::optional<double> BasicCourse::bypass_steering(
  const std::vector<BypassTrackingPoint> & points, std::int64_t now_ns, bool tracking)
{
  // The points are re-anchored to the current vehicle frame, so they are as
  // fresh as now. The tracker was chosen for the bypass apart from the lane's.
  const auto tracked = bypass_tracking_.track(points, now_ns);
  if (tracked.steering) {
    bypass_hold_.record(tracked.steering->steering_rad, now_ns);
    bypass_cannot_track_reason_.clear();
    return tracked.steering->steering_rad;
  }
  if (bypass_tracking_.holds_last_steering && tracked.failure) {
    // The lane gets the same treatment: a tick without a steering is not lost evidence, a
    // persistent failure outlasts the sensor timeout and is.
    if (tracked.failure->reason != bypass_cannot_track_reason_) {
      RCLCPP_INFO(logger_, "Bypass cannot track: %s", tracked.failure->reason.c_str());
    }
    bypass_cannot_track_reason_ = tracked.failure->reason;
    if (tracking) {
      return bypass_hold_.hold(now_ns, sensor_timeout_);
    }
  }
  return std::nullopt;
}

bool BasicCourse::captured_while_still(const Time & stamp) const
{
  return still_since_ && stamp_ns(stamp) >= *still_since_;
}

void BasicCourse::assess_departure(
  std::int64_t now_ns, const LaneAlignment & alignment, BasicEvidence & evidence)
{
  if (!evidence.motion || evidence.motion->speed_mps > limits_.standstill_speed_mps) {
    return;
  }
  const auto alignments_close = [](const LaneAlignment & left, const LaneAlignment & right) {
      return std::abs(left.center_y_m - right.center_y_m) <= ALIGNMENT_REALIGN_LATERAL_M &&
             std::abs(left.yaw_rad - right.yaw_rad) <= ALIGNMENT_REALIGN_HEADING_RAD;
    };
  if (candidate_ && !alignments_close(alignment, candidate_->checked_alignment)) {
    // The standstill lane fit moved beyond the realignment tolerance: the
    // clearance-checked path no longer matches the lane the vehicle would
    // depart on, so restart clearance checking from the current alignment.
    candidate_.reset();
  }
  if (straight_.value->coverage != Assessment::OCCUPIED ||
    !std::isfinite(straight_.value->contact_travel_m) ||
    straight_.value->contact_travel_m <= 0.0 ||
    straight_.value->contact_travel_m > limits_.bypass_hold_distance_m + 0.10)
  {
    return;
  }
  const LaneSample * selected_lane = nullptr;
  const Scan * selected_scan = nullptr;
  const Assessment * selected_assessment = nullptr;
  for (auto lane_it = lane_history_.crbegin(); lane_it != lane_history_.crend(); ++lane_it) {
    if (!captured_while_still(lane_it->stamp) ||
      !current_stamp(lane_it->stamp, now_ns, sensor_timeout_))
    {
      continue;
    }
    const auto feature = std::find_if(course_history_.crbegin(), course_history_.crend(),
      [&](const auto & item) {
        return item->header.stamp == lane_it->stamp && item->valid &&
               item->header.frame_id == "base_link";
      });
    if (feature == course_history_.crend()) {
      continue;
    }
    for (auto scan_it = scan_history_.crbegin(); scan_it != scan_history_.crend(); ++scan_it) {
      const auto & scan = **scan_it;
      if (!captured_while_still(scan.header.stamp) ||
        !current_stamp(scan.header.stamp, now_ns, sensor_timeout_) ||
        !nearby_stamps(lane_it->stamp, scan.header.stamp, pair_skew_s_))
      {
        continue;
      }
      const auto assessment = std::find_if(
        straight_history_.crbegin(), straight_history_.crend(),
        [&](const auto & item) {
          return item.header.stamp == scan.header.stamp &&
                 item.coverage == Assessment::OCCUPIED &&
                 std::isfinite(item.contact_travel_m) && item.contact_travel_m > 0.0 &&
                 item.contact_travel_m <= limits_.bypass_hold_distance_m + 0.10;
        });
      if (assessment != straight_history_.crend()) {
        selected_lane = &*lane_it;
        selected_scan = &scan;
        selected_assessment = &*assessment;
        break;
      }
    }
    if (selected_lane) {
      break;
    }
  }
  if (!selected_lane) {
    return;
  }
  evidence.obstacle_contact_m = selected_assessment->contact_travel_m;
  if (!candidate_ || evidence.progress_m - candidate_->origin_m > DEPARTURE_DRIFT_M ||
    !captured_while_still(candidate_->lane_stamp) ||
    !current_stamp(candidate_->lane_stamp, now_ns, sensor_timeout_) ||
    !nearby_stamps(candidate_->lane_stamp, selected_scan->header.stamp, pair_skew_s_) ||
    std::none_of(course_history_.cbegin(), course_history_.cend(), [&](const auto & item) {
      return item->header.stamp == candidate_->lane_stamp && item->valid &&
             item->header.frame_id == "base_link";
    }))
  {
    if (!alignments_close(alignment, selected_lane->alignment)) {
      candidate_.reset();
      return;
    }
    // Axle creep or an aged checked lane observation also restart the check.
    if (auto reference = BypassReference::make(
        selected_lane->alignment,
        std::tan(tracking_.max_steering_rad) / tracking_.wheelbase_m, geometry_))
    {
      candidate_ = BypassCandidate{
        std::move(*reference), selected_lane->alignment, selected_lane->stamp, Time{},
        uamc_assessment::Coverage::Unknown, evidence.progress_m};
    } else {
      candidate_.reset();
    }
  }
  if (!candidate_) {
    return;
  }
  const auto assess = [&](const Scan & scan) {
      const auto transform = transforms_.lookupTransform(
        "base_link", scan.header.frame_id, rclcpp::Time(scan.header.stamp));
      tf2::Transform base_from_scan;
      tf2::fromMsg(transform.transform, base_from_scan);
      const auto & origin = base_from_scan.getOrigin();
      const auto & basis = base_from_scan.getBasis();
      const uamc_assessment::ScanTransform pose{origin.x(), origin.y(), {{
        {basis[0][0], basis[0][1], basis[0][2]},
        {basis[1][0], basis[1][1], basis[1][2]},
        {basis[2][0], basis[2][1], basis[2][2]}
      }}};
      return uamc_assessment::assess_path(
        {scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, scan.ranges},
        pose, footprint_, candidate_->reference.path()).coverage;
    };
  try {
    if (selected_scan->header.stamp != candidate_->scan_stamp) {
      candidate_->coverage = assess(*selected_scan);
      candidate_->scan_stamp = selected_scan->header.stamp;
    }
    // A newer raw scan can arrive before its straight assessment. It may veto
    // this departure, but cannot replace the matched departure proof.
    if (stamp_ns(scan_.stamp) > stamp_ns(selected_scan->header.stamp) &&
      assess(**scan_.value) != Coverage::Clear)
    {
      candidate_->coverage = Coverage::Unknown;
      candidate_->scan_stamp = Time{};
      return;
    }
  } catch (const tf2::TransformException &) {
    candidate_->coverage = Coverage::Unknown;
    evidence.scan_current = false;
    return;
  }
  evidence.bypass = candidate_->coverage;
  evidence.bypass_stamp_ns = stamp_ns(candidate_->scan_stamp);
  evidence.bypass_length_m = candidate_->reference.path().back().progress_m;
  const auto points = candidate_->reference.tracking_points(0.0, candidate_->checked_alignment);
  evidence.bypass_steering_rad = bypass_steering(points, now_ns, false);
}

BasicCourse::Command BasicCourse::step(
  const rclcpp::Time & time, const Status & status,
  const Sample<Lane::ConstSharedPtr> & lane, std::optional<double> desired,
  std::optional<MeasuredMotion> motion)
{
  BasicEvidence evidence;
  const auto now_ns = time.nanoseconds();
  evidence.motion = motion;
  evidence.progress_m = status.progress_m;
  evidence.lane_steering_rad = desired;
  evidence.lane_stamp_ns = stamp_ns(lane.stamp);
  evidence.features_current = course_.current(now_ns, sensor_timeout_) &&
    (*course_.value)->valid && (*course_.value)->header.frame_id == "base_link";
  evidence.scan_current = scan_.current(now_ns, sensor_timeout_) &&
    !(*scan_.value)->header.frame_id.empty() && !(*scan_.value)->ranges.empty() &&
    straight_.current(now_ns, sensor_timeout_);
  if (evidence.features_current) {
    const auto & camera = **course_.value;
    evidence.stop_line_m = mark_distance(camera.stop_line_observed,
      camera.stop_line_distance_m, camera.stop_line_lateral_m, camera.stop_line_yaw_rad);
    evidence.crosswalk_m = mark_distance(camera.crosswalk_observed,
      camera.crosswalk_distance_m, camera.crosswalk_lateral_m, camera.crosswalk_yaw_rad);
    evidence.finish_marker_m = mark_distance(camera.finish_observed,
      camera.finish_distance_m, camera.finish_lateral_m, camera.finish_yaw_rad);
  }
  if (evidence.scan_current) {
    evidence.regional_scan_current = collect_occupancy(now_ns, evidence);
    if (straight_.value->coverage == Assessment::OCCUPIED &&
      std::isfinite(straight_.value->contact_travel_m))
    {
      evidence.obstacle_contact_m = straight_.value->contact_travel_m;
    }
  }

  const auto alignment = desired ? fit_straight_lane((**lane.value).path.poses) : std::nullopt;
  if (alignment) {
    const double cosine = std::cos(alignment->yaw_rad);
    const double sine = std::abs(std::sin(alignment->yaw_rad));
    const double outside = std::abs(alignment->center_y_m) * cosine +
      footprint_.half_width * cosine + std::max(footprint_.front, footprint_.rear) * sine;
    evidence.lane_aligned = outside + RETURN_CLEARANCE_M <= paint_clear_half_width_m_;
    if (evidence.scan_current && last_decision_ && last_decision_->phase == BasicPhase::WaitBypass &&
      limits_.bypass_allowed)
    {
      assess_departure(now_ns, *alignment, evidence);
    }
    if (bypass_started_m_ && candidate_ && last_decision_ &&
      last_decision_->phase == BasicPhase::Bypass)
    {
      // The path and departure anchor stay fixed. Only transform its samples
      // into the observed vehicle frame after enforcing the drift bounds.
      const double progress = status.progress_m - *bypass_started_m_;
      const auto expected = candidate_->reference.expected_alignment(progress);
      if (expected &&
        std::abs(alignment->center_y_m - expected->center_y_m) <= BYPASS_DRIFT_LATERAL_M &&
        std::abs(alignment->yaw_rad - expected->yaw_rad) <= BYPASS_DRIFT_HEADING_RAD)
      {
        const auto points =
          candidate_->reference.tracking_points(progress, *alignment);
        evidence.bypass_steering_rad = bypass_steering(points, now_ns, true);
      }
    }
  }
  const auto decision = policy_->step(now_ns, evidence);
  if (decision.phase == BasicPhase::Bypass && !bypass_started_m_) {
    bypass_started_m_ = status.progress_m;
  }
  publish_state(time, status, decision, evidence);
  last_decision_ = decision;
  const double steering = decision.phase == BasicPhase::Bypass ?
    evidence.bypass_steering_rad.value_or(0.0) : desired.value_or(0.0);
  return {decision, decision.task.hold_steering_rad.value_or(steering)};
}

void BasicCourse::publish_state(
  const rclcpp::Time & time, const Status & status,
  const BasicDecision & decision, const BasicEvidence & evidence)
{
  const bool hold = decision.task.state != TaskState::Travel;
  State state = base_task_state(
    decision.handler, basic_phase_name(decision.phase), decision.task.state, status.progress_m,
    decision.reason);
  state.identity.session_id = status.identity.session_id;
  state.identity.arm_id = status.identity.arm_id;
  state.identity.run_id = status.identity.run_id;
  state.phase_id = static_cast<std::uint16_t>(decision.phase);
  state.state = decision.phase == BasicPhase::Fault ? State::STATE_FAULT :
    decision.task.state == TaskState::Finish ? State::STATE_FINISH :
    hold ? State::STATE_HOLD : State::STATE_TRAVEL;
  state.hold = hold;
  switch (finish_status(decision, evidence, limits_)) {
    case FinishStatus::NotReached: state.finish_status = State::FINISH_NOT_REACHED; break;
    case FinishStatus::InBand: state.finish_status = State::FINISH_IN_BAND; break;
    case FinishStatus::Proven: state.finish_status = State::FINISH_PROVEN; break;
  }
  auto camera_stamp = course_.stamp;
  auto scan_stamp = scan_.stamp;
  const bool near_intersection = (decision.phase == BasicPhase::StopIntersection ||
    (decision.phase == BasicPhase::ApproachCrosswalk && last_decision_ &&
    last_decision_->phase == BasicPhase::StopIntersection)) && evidence.intersection_stamp_ns > 0;
  const bool near_crosswalk = (decision.phase == BasicPhase::YieldCrosswalk ||
    (decision.phase == BasicPhase::ApproachObstruction && last_decision_ &&
    last_decision_->phase == BasicPhase::YieldCrosswalk)) && evidence.crosswalk_stamp_ns > 0;
  if (near_intersection || near_crosswalk) {
    camera_stamp = (*zones_.value)->meta.inputs[0].stamp;
    scan_stamp = zones_.stamp;
  }

  if (decision.phase == BasicPhase::WaitBypass || decision.phase == BasicPhase::Bypass)
  {
    state.evidence_coverage = static_cast<std::uint8_t>(
      candidate_ ? candidate_->coverage : uamc_assessment::Coverage::Unknown);
    const bool departure = decision.phase == BasicPhase::Bypass &&
      (!last_decision_ || last_decision_->phase != BasicPhase::Bypass);
    if ((decision.phase == BasicPhase::WaitBypass || departure) &&
      candidate_ && stamp_ns(candidate_->lane_stamp) > 0)
    {
      // Preserve the checked-path provenance on the departure decision; later
      // bypass states carry current observations, not a new path assessment.
      camera_stamp = candidate_->lane_stamp;
      if (stamp_ns(candidate_->scan_stamp) > 0) {
        scan_stamp = candidate_->scan_stamp;
      }
    }
  }
  // The state names the sources the task definition says authority joins.
  for (const auto source : task_.state_sources) {
    uamc_interfaces::msg::NamedSourceRef named;
    named.name = uamc::task::to_string(source);
    named.source.stamp = source == uamc::task::Source::Camera ? camera_stamp : scan_stamp;
    state.sources.push_back(std::move(named));
  }
  publisher_.publish(time, std::move(state), decision.arbiter, kLaneSource);
}
}  // namespace uamc
