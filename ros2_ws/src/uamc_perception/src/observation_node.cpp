#include "observation_node.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "cv_bridge/cv_bridge.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "uamc_assessment/assessment.hpp"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_interfaces/msg/object_instance.hpp"
#include "uamc_interfaces/msg/observation_meta.hpp"
#include "uamc_interfaces/msg/signal_state.hpp"
#include "uamc_interfaces/msg/sign_instance.hpp"

namespace uamc::observation
{
namespace
{
using uamc_interfaces::msg::ObjectInstance;
using uamc_interfaces::msg::ObjectObservation;
using uamc_interfaces::msg::ObservationMeta;
using uamc_interfaces::msg::RouteProgress;
using uamc_interfaces::msg::SignalObservation;
using uamc_interfaces::msg::SignalState;
using uamc_interfaces::msg::SignInstance;
using uamc_interfaces::msg::SignObservation;

constexpr char kSourceId[] = "observation_node";
constexpr char kFrame[] = "base_link";

template<typename Message>
void fill_header(Message & message, const std_msgs::msg::Header & image_header)
{
  message.header.stamp = image_header.stamp;
  message.header.frame_id = kFrame;
  message.meta.source = ObservationMeta::SOURCE_CAMERA;
  message.meta.source_id = kSourceId;
  message.meta.valid = true;
  uamc_interfaces::msg::SourceRef image;
  image.stamp = image_header.stamp;
  message.meta.inputs.push_back(image);
}

}  // namespace

ObservationNode::ObservationNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("observation_node", options), transforms_(get_clock()), listener_(transforms_)
{
  config_.light_class = declare_parameter<std::string>("light_class", config_.light_class);
  config_.pedestrian_class = declare_parameter<std::string>("pedestrian_class", config_.pedestrian_class);
  config_.car_class = declare_parameter<std::string>("car_class", config_.car_class);
  config_.sign_height_m = declare_parameter<double>("sign_height_m", config_.sign_height_m);
  config_.light_height_m = declare_parameter<double>("light_height_m", config_.light_height_m);
  const auto rule = [this](const char * name, VoteRule fallback) {
      VoteRule r;
      r.window = static_cast<int>(declare_parameter<int64_t>(std::string(name) + "_window", fallback.window));
      r.required = static_cast<int>(
        declare_parameter<int64_t>(std::string(name) + "_required", fallback.required));
      return r;
    };
  config_.sign_rule = rule("sign", config_.sign_rule);
  config_.signal_rule = rule("signal", config_.signal_rule);
  config_.object_rule = rule("object", config_.object_rule);
  config_.known_size.pixel_sigma =
    declare_parameter<double>("pixel_sigma_px", config_.known_size.pixel_sigma);
  config_.known_size.min_height_px =
    declare_parameter<double>("min_box_height_px", config_.known_size.min_height_px);
  config_.light.min_peak = static_cast<int>(declare_parameter<int64_t>("light_min_peak", config_.light.min_peak));
  config_.light.min_contrast =
    static_cast<int>(declare_parameter<int64_t>("light_min_contrast", config_.light.min_contrast));
  config_.lidar.margin_rad = declare_parameter<double>("lidar_margin_rad", config_.lidar.margin_rad);
  config_.lidar.min_points = static_cast<size_t>(
    declare_parameter<int64_t>("lidar_min_points", static_cast<int64_t>(config_.lidar.min_points)));
  config_.lidar.cluster_gap_m = declare_parameter<double>("lidar_cluster_gap_m", config_.lidar.cluster_gap_m);
  scan_max_skew_s_ = declare_parameter<double>("scan_max_skew_s", scan_max_skew_s_);
  max_gap_s_ = declare_parameter<double>("max_gap_s", max_gap_s_);
  image_buffer_ = static_cast<size_t>(std::max<int64_t>(1, declare_parameter<int64_t>("image_buffer", 8)));
  bind_ahead_m_ = declare_parameter<double>("bind_ahead_m", bind_ahead_m_);
  bind_behind_m_ = declare_parameter<double>("bind_behind_m", bind_behind_m_);
  pipeline_ = std::make_unique<ObservationPipeline>(config_);
  configure_binder();

  const auto topic = [this](const char * name, const char * fallback) {
      return declare_parameter<std::string>(name, fallback);
    };
  signs_pub_ = create_publisher<SignObservation>(topic("signs_topic", "/perception/signs"), 10);
  signals_pub_ = create_publisher<SignalObservation>(topic("signals_topic", "/perception/signals"), 10);
  objects_pub_ = create_publisher<ObjectObservation>(topic("objects_topic", "/perception/objects"), 10);
  detections_sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
    topic("detections_topic", "/perception/detections"), rclcpp::QoS(5),
    [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr m) {on_detections(std::move(m));});
  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
    topic("image_topic", "/camera/image_raw"), rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::Image::ConstSharedPtr image) {
      images_.push_back(std::move(image));
      while (images_.size() > image_buffer_) {images_.pop_front();}
    });
  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    topic("camera_info_topic", "/camera/camera_info"), rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) {
      calibration_ = read_camera_calibration(*info);
      camera_info_ = std::move(info);
    });
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    topic("scan_topic", "/scan"), rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {scan_ = std::move(scan);});
  last_report_ = now();
  watchdog_ = create_wall_timer(std::chrono::seconds(10), [this]() {report(now());});
  RCLCPP_INFO(
    get_logger(),
    "Observation node (source camera): signs %d of %d, lights %d of %d, objects %d of %d frames; "
    "%s", config_.sign_rule.required, config_.sign_rule.window, config_.signal_rule.required,
    config_.signal_rule.window, config_.object_rule.required, config_.object_rule.window,
    binder_ ? "binding to the overlay along the route" : "no course: landmark and signal IDs stay empty");
}

void ObservationNode::configure_binder()
{
  const auto graph = declare_parameter<std::string>("graph_file", "");
  const auto overlay = declare_parameter<std::string>("overlay_file", "");
  const auto start = declare_parameter<std::string>("route_start_id", "");
  const auto via = declare_parameter("route_via", std::vector<std::string>{});
  const auto to = declare_parameter<std::string>("route_to", "");
  max_progress_age_s_ = declare_parameter<double>("route_progress_max_age_s", 1.0);
  if (graph.empty() || overlay.empty()) {
    return;
  }
  auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(graph), uamc_course::load_overlay_file(overlay));
  std::shared_ptr<const uamc_course::ArcLengthPath> route =
    uamc_course::plan_route_reference(*course, start, via, to);
  binder_ = std::make_unique<LandmarkBinder>(std::move(course), std::move(route));
  progress_sub_ = create_subscription<RouteProgress>(
    "/localization/route_progress", 5,
    [this](RouteProgress::ConstSharedPtr message) {progress_ = std::move(message);});
}

std::optional<double> ObservationNode::route_s(const rclcpp::Time & stamp) const
{
  if (!binder_ || !progress_ ||
    (progress_->status != RouteProgress::LOCALISED && progress_->status != RouteProgress::DEAD_RECKONING))
  {
    return std::nullopt;
  }
  const double age = std::abs((stamp - rclcpp::Time(progress_->header.stamp)).seconds());
  return age <= max_progress_age_s_ ? std::optional<double>(progress_->route_s_m) : std::nullopt;
}

std::optional<CameraGeometry> ObservationNode::camera_for(const sensor_msgs::msg::Image & image) const
{
  if (!camera_info_ || !calibration_.calibration ||
    camera_info_->header.frame_id != image.header.frame_id ||
    camera_info_->width != image.width || camera_info_->height != image.height)
  {
    return std::nullopt;
  }
  try {
    const auto transform = transforms_.lookupTransform(
      image.header.frame_id, kFrame, rclcpp::Time(image.header.stamp));
    CameraGeometry geometry;
    geometry.calibration = *calibration_.calibration;
    tf2::fromMsg(transform.transform, geometry.camera_from_body);
    return geometry;
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

std::optional<std::vector<BodyPoint>> ObservationNode::scan_near(const rclcpp::Time & stamp)
{
  if (!scan_ || std::abs((stamp - rclcpp::Time(scan_->header.stamp)).seconds()) > scan_max_skew_s_) {
    return std::nullopt;
  }
  try {
    const auto transform = transforms_.lookupTransform(
      kFrame, scan_->header.frame_id, rclcpp::Time(scan_->header.stamp));
    tf2::Transform base_from_scan;
    tf2::fromMsg(transform.transform, base_from_scan);
    const auto & origin = base_from_scan.getOrigin();
    const auto & basis = base_from_scan.getBasis();
    uamc_assessment::ScanTransform t{origin.x(), origin.y(), {{
        {basis[0][0], basis[0][1], basis[0][2]},
        {basis[1][0], basis[1][1], basis[1][2]},
        {basis[2][0], basis[2][1], basis[2][2]}}}};
    uamc_assessment::Scan scan{scan_->angle_min, scan_->angle_increment, scan_->range_min,
      scan_->range_max, scan_->ranges};
    return scan_points(scan, t);
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

void ObservationNode::on_detections(vision_msgs::msg::Detection2DArray::ConstSharedPtr detections)
{
  saw_detections_ = true;
  const rclcpp::Time stamp(detections->header.stamp);
  if (stamp.nanoseconds() <= 0) {
    return;
  }
  // A restarted clock or a long silence ends the windows: votes from before it are not evidence.
  if (last_stamp_ && (stamp < *last_stamp_ || (stamp - *last_stamp_).seconds() > max_gap_s_)) {
    pipeline_->reset();
  }
  last_stamp_ = stamp;

  FrameInput frame;
  sensor_msgs::msg::Image::ConstSharedPtr image;
  for (auto it = images_.rbegin(); it != images_.rend(); ++it) {
    if ((*it)->header.stamp == detections->header.stamp) {
      image = *it;
      break;
    }
  }
  std::string note;
  if (image) {
    try {
      frame.image = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8)->image;
    } catch (const cv_bridge::Exception & e) {
      note = std::string("image not readable: ") + e.what();
    }
    frame.camera = camera_for(*image);
    if (!frame.camera) {
      note += "no camera calibration or transform; ranges unavailable. ";
    }
  } else {
    note = "the detection's image is no longer buffered; light states unavailable. ";
  }
  frame.scan = scan_near(stamp);
  for (const auto & d : detections->detections) {
    if (d.results.empty()) {
      continue;
    }
    frame.detections.push_back({d.results[0].hypothesis.class_id, d.results[0].hypothesis.score,
        {d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size_x, d.bbox.size_y}});
  }
  // The camera geometry also needs the image's frame; without the buffered image the camera is
  // unknown for this frame and ranges are marked invalid (lights are Unknown).
  const FrameResult result = pipeline_->process(frame);
  ++frames_processed_;
  ++frames_since_report_;
  unplaced_since_report_ += result.unplaced.size();

  const auto bound_s = route_s(stamp);
  const auto source_note = [&](ObservationMeta & meta) {
      meta.reason = note;
      if (frame.scan) {
        uamc_interfaces::msg::SourceRef scan_ref;
        scan_ref.stamp = scan_->header.stamp;
        meta.inputs.push_back(scan_ref);
      }
    };

  SignObservation signs;
  fill_header(signs, detections->header);
  source_note(signs.meta);
  for (const auto & s : result.signs) {
    SignInstance item;
    item.sign_class = s.sign_class;
    item.confidence = static_cast<float>(s.confidence);
    item.votes = static_cast<uint8_t>(s.votes);
    item.vote_window = static_cast<uint8_t>(s.window);
    item.range_valid = s.placement.valid;
    if (s.placement.valid) {
      item.range_m = s.placement.range_m;
      item.range_variance_m2 = s.placement.variance_m2;
      item.bearing_rad = s.placement.bearing_rad;
    }
    // Which overlay sign this is comes from the route cursor and the overlay's own type, never
    // from the range (D5): the range is no distance to stop at.
    if (binder_ && bound_s) {
      item.landmark_id = binder_->bind_next_sign(s.sign_class, *bound_s, bind_ahead_m_, bind_behind_m_);
    }
    signs.signs.push_back(std::move(item));
  }
  signs_pub_->publish(signs);

  SignalObservation signals;
  fill_header(signals, detections->header);
  source_note(signals.meta);
  for (const auto & s : result.signals) {
    std::vector<std::pair<std::string, std::string>> targets;  // movement, signal
    if (binder_ && bound_s) {
      if (const auto bound = binder_->bind_next_signal(*bound_s, bind_ahead_m_, bind_behind_m_)) {
        for (const auto & movement : bound->movement_ids) {
          targets.emplace_back(movement, bound->signal_id);
        }
      }
    }
    if (targets.empty()) {
      targets.emplace_back("", "");  // seen but not associated with an overlay signal
    }
    for (const auto & [movement, signal] : targets) {
      SignalState state;
      state.movement_id = movement;
      state.signal_id = signal;
      state.state = static_cast<uint8_t>(s.state);
      state.confidence = static_cast<float>(s.confidence);
      signals.signals.push_back(std::move(state));
    }
  }
  signals_pub_->publish(signals);

  ObjectObservation objects;
  fill_header(objects, detections->header);
  source_note(objects.meta);
  for (const auto & o : result.objects) {
    ObjectInstance item;
    item.object_class = o.kind == ObjectKind::Pedestrian ? ObjectInstance::CLASS_PEDESTRIAN :
      ObjectInstance::CLASS_CAR;
    item.confidence = static_cast<float>(o.confidence);
    item.pose.pose.position.x = o.placement.ahead_m;
    item.pose.pose.position.y = o.placement.left_m;
    item.pose.pose.orientation.w = 1.0;
    // Covariance of (x, y): the range variance along the line of sight, a return's width across.
    const double c = std::cos(o.placement.bearing_rad);
    const double s = std::sin(o.placement.bearing_rad);
    const double along = o.placement.variance_m2;
    const double across = 0.03 * 0.03;
    item.pose.covariance[0] = along * c * c + across * s * s;
    item.pose.covariance[1] = item.pose.covariance[6] = (along - across) * c * s;
    item.pose.covariance[7] = along * s * s + across * c * c;
    item.velocity_valid = false;
    objects.objects.push_back(std::move(item));
  }
  if (!result.unplaced.empty()) {
    objects.meta.reason += "unplaced: " + result.unplaced.front();
  }
  objects_pub_->publish(objects);
}

void ObservationNode::report(const rclcpp::Time & now)
{
  if (!saw_detections_) {
    RCLCPP_WARN(
      get_logger(), "No detections received yet: the detector is off or has no model, so nothing "
      "is observed through the camera.");
  } else {
    RCLCPP_INFO(
      get_logger(), "Observation: %lu detector frames in the last %.0f s, %lu confirmed objects "
      "left unplaced (no LiDAR range)", static_cast<unsigned long>(frames_since_report_),
      (now - last_report_).seconds(), static_cast<unsigned long>(unplaced_since_report_));
  }
  frames_since_report_ = 0;
  unplaced_since_report_ = 0;
  last_report_ = now;
}

}  // namespace uamc::observation

RCLCPP_COMPONENTS_REGISTER_NODE(uamc::observation::ObservationNode)
