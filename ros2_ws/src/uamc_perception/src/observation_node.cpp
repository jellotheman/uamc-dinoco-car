#include "observation_node.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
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
constexpr double kEnvelopeAgeS = 0.50;

uamc_assessment::Scan view_scan(const sensor_msgs::msg::LaserScan & scan)
{
  return {scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, scan.ranges};
}

bool usable_scan(const sensor_msgs::msg::LaserScan & scan)
{
  return !scan.header.frame_id.empty() && std::isfinite(scan.angle_min) &&
    std::isfinite(scan.angle_increment) && scan.angle_increment > 0.0 &&
    std::isfinite(scan.range_min) && std::isfinite(scan.range_max) &&
    scan.range_min >= 0.0 && scan.range_max > scan.range_min &&
    std::any_of(scan.ranges.begin(), scan.ranges.end(), [&](float r) {
      return r >= scan.range_min && (r <= scan.range_max || std::isinf(r));
    });
}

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
  // The same names and defaults the offline evaluation reads from observation.yaml.
  struct RosParameters : ParameterSource
  {
    explicit RosParameters(rclcpp::Node & n) : node(n) {}
    std::string text(const std::string & name, const std::string & fallback) override
    {return node.declare_parameter<std::string>(name, fallback);}
    double number(const std::string & name, double fallback) override
    {return node.declare_parameter<double>(name, fallback);}
    int64_t integer(const std::string & name, int64_t fallback) override
    {return node.declare_parameter<int64_t>(name, fallback);}
    rclcpp::Node & node;
  } parameters(*this);
  config_ = pipeline_config_from(parameters, config_);
  scan_max_skew_s_ = declare_parameter<double>("scan_max_skew_s", scan_max_skew_s_);
  max_gap_s_ = declare_parameter<double>("max_gap_s", max_gap_s_);
  // Images are kept by age, not by count: a slow detector (the Pi with the whole stack) still finds
  // the image its detections came from. The cap only bounds memory.
  image_buffer_s_ = std::max(0.1, declare_parameter<double>("image_buffer_s", image_buffer_s_));
  image_buffer_max_ = static_cast<size_t>(std::max<int64_t>(
      1, declare_parameter<int64_t>("image_buffer_max", static_cast<int64_t>(image_buffer_max_))));
  bind_ahead_m_ = declare_parameter<double>("bind_ahead_m", bind_ahead_m_);
  bind_behind_m_ = declare_parameter<double>("bind_behind_m", bind_behind_m_);
  pipeline_ = std::make_unique<ObservationPipeline>(config_);
  rear_axle_height_m_ = declare_parameter("rear_axle_height", rear_axle_height_m_);
  if (!std::isfinite(rear_axle_height_m_) || rear_axle_height_m_ < 0.0) {
    throw std::invalid_argument("rear_axle_height must be finite and nonnegative");
  }
  const bool route_observations = declare_parameter("route_observations", false);
  binding_ = std::make_unique<RouteBinding>(*this, route_observations);
  if (route_observations) {
    using uamc_interfaces::msg::AuthorityStatusV2;
    occupancy_ = std::make_unique<RouteOccupancy>(binding_->course() ?
      binding_->course()->overlay() : uamc_course::Overlay{});
    zones_pub_ = create_publisher<uamc_interfaces::msg::ZoneObservation>("/perception/zones", 10);
    bays_pub_ = create_publisher<uamc_interfaces::msg::BayObservation>("/perception/bays", 10);
    bay_retry_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {publish_bays();});
    landmarks_pub_ = create_publisher<uamc_interfaces::msg::LandmarkEvent>("/perception/landmarks", 20);
    landmark_sign_votes_ = std::make_unique<FrameVoter>(config_.sign_rule);
    authority_sub_ = create_subscription<AuthorityStatusV2>("/authority/status", 10,
      [this](AuthorityStatusV2::ConstSharedPtr m) {
        if (!m->armed) {
          arm_stamp_.reset();
        } else if (!m->identity.arm_id.empty() && m->identity.arm_id != landmark_arm_id_ &&
          m->header.stamp.sec >= 0 && (m->header.stamp.sec > 0 || m->header.stamp.nanosec > 0))
        {
          landmark_arm_id_ = m->identity.arm_id;
          arm_stamp_ = rclcpp::Time(m->header.stamp);
          last_landmark_stamp_.reset();
          landmark_sign_votes_->reset();
          previous_bay_fit_.clear();
        }
      });
  }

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
      const rclcpp::Time newest(image->header.stamp);
      images_.push_back(std::move(image));
      while (images_.size() > image_buffer_max_ ||
        (images_.size() > 1 && (newest - rclcpp::Time(images_.front()->header.stamp)).seconds() > image_buffer_s_))
      {
        images_.pop_front();
      }
    });
  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    topic("camera_info_topic", "/camera/camera_info"), rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr info) {
      calibration_ = read_camera_calibration(*info);
      camera_info_ = std::move(info);
    });
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    topic("scan_topic", "/scan"), rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {on_scan(std::move(scan));});
  last_report_ = now();
  watchdog_ = create_wall_timer(std::chrono::seconds(10), [this]() {report(now());});
  RCLCPP_INFO(
    get_logger(),
    "Observation node (source camera): signs %d of %d, lights %d of %d, objects %d of %d frames; "
    "%s", config_.sign_rule.required, config_.sign_rule.window, config_.signal_rule.required,
    config_.signal_rule.window, config_.object_rule.required, config_.object_rule.window,
    binding_->binder() ? "binding to the overlay along the route" : "no course: landmark and signal IDs stay empty");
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

std::optional<tf2::Transform> ObservationNode::at(const std::string & target,
  const std::string & source, const builtin_interfaces::msg::Time & stamp)
{
  try {
    const auto transform = transforms_.lookupTransform(target, source, rclcpp::Time(stamp));
    tf2::Transform result;
    tf2::fromMsg(transform.transform, result);
    return result;
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

void ObservationNode::on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
{
  if (!occupancy_) {scan_ = std::move(scan); return;}
  if (scan->header.stamp.sec < 0) {return;}
  const rclcpp::Time stamp(scan->header.stamp);
  const double age = (now() - stamp).seconds();
  if (stamp.nanoseconds() <= 0 || age < 0. || age > kEnvelopeAgeS ||
    (scan_ && stamp <= rclcpp::Time(scan_->header.stamp))) {return;}
  if (pending_bays_) {publish_bays();}
  scan_ = std::move(scan);
  scan_usable_ = usable_scan(*scan_);
  pending_bays_ = scan_;
  publish_bays();
}

void ObservationNode::publish_bays()
{
  if (!pending_bays_) {return;}
  const auto & scan = *pending_bays_;
  const auto age = (now() - rclcpp::Time(scan.header.stamp)).seconds();
  const bool usable = scan_usable_ && age >= 0. && age <= kEnvelopeAgeS;
  const auto map_from_scan = usable ? at("map", scan.header.frame_id, scan.header.stamp) :
    std::nullopt;
  if (usable && !map_from_scan && age < scan_max_skew_s_) {return;}
  uamc_interfaces::msg::BayObservation message;
  fill_header(message, scan.header);
  message.meta.source = ObservationMeta::SOURCE_LIDAR;
  message.meta.valid = usable;
  if (!map_from_scan) {message.meta.reason = usable ? "No stamped scan transform" : "Unusable scan";}
  for (const auto & region : occupancy_->bays(view_scan(scan),
      map_from_scan ? std::optional(scan_transform(*map_from_scan)) : std::nullopt))
  {
    auto & bay = message.bays.emplace_back();
    bay.bay_id = region.id;
    bay.occupancy = static_cast<uint8_t>(region.coverage);
    bay.coverage = region.fraction;
    bay.confidence = region.coverage == uamc_assessment::Coverage::Unknown ? 0.f : 1.f;
  }
  bays_pub_->publish(message);
  pending_bays_.reset();
}

void ObservationNode::publish_zones(const std_msgs::msg::Header & header, const FrameInput & frame,
  const FrameResult & result, bool image_valid, bool scan_aligned)
{
  uamc_interfaces::msg::ZoneObservation message;
  fill_header(message, header);
  message.meta.source = ObservationMeta::SOURCE_FUSED;
  message.meta.valid = image_valid && scan_aligned;
  CameraCoverage camera;
  if (image_valid) {
    camera = {at("map", kFrame, header.stamp), &*frame.camera, frame.image.cols,
      frame.image.rows, -rear_axle_height_m_, result.hazards};
  }
  std::optional<uamc_assessment::ScanTransform> transform;
  uamc_assessment::Scan scan;
  if (scan_aligned) {
    scan = view_scan(*scan_);
    uamc_interfaces::msg::SourceRef ref;
    ref.stamp = scan_->header.stamp;
    message.meta.inputs.push_back(ref);
    const auto tf = at("map", scan_->header.frame_id, scan_->header.stamp);
    if (tf) {transform = scan_transform(*tf);}
  }
  if (!message.meta.valid) {message.meta.reason = "Unusable image or missing aligned scan";}
  else if (!transform) {message.meta.reason = "No stamped scan transform";}
  for (const auto & region : occupancy_->zones(scan, message.meta.valid ? transform : std::nullopt, camera)) {
    auto & zone = message.zones.emplace_back();
    zone.zone_id = region.id;
    zone.occupancy = static_cast<uint8_t>(region.coverage);
    zone.coverage = region.fraction;
    zone.confidence = region.coverage == uamc_assessment::Coverage::Unknown ? 0.f : 1.f;
  }
  zones_pub_->publish(message);
}

std::optional<std::vector<BodyPoint>> ObservationNode::scan_near(const rclcpp::Time & stamp)
{
  if (!scan_ || std::abs((stamp - rclcpp::Time(scan_->header.stamp)).seconds()) > scan_max_skew_s_) {
    return std::nullopt;
  }
  auto body_from_scan = at(kFrame, scan_->header.frame_id, scan_->header.stamp);
  if (occupancy_ && rclcpp::Time(scan_->header.stamp) != stamp) {
    const auto body_from_map = at(kFrame, "map", stamp);
    const auto map_from_scan = at("map", scan_->header.frame_id, scan_->header.stamp);
    if (!body_from_map || !map_from_scan) {return std::nullopt;}
    body_from_scan = *body_from_map * *map_from_scan;
  }
  if (!body_from_scan) {return std::nullopt;}
  return scan_points(view_scan(*scan_), scan_transform(*body_from_scan));
}

void ObservationNode::on_detections(vision_msgs::msg::Detection2DArray::ConstSharedPtr detections)
{
  saw_detections_ = true;
  if (detections->header.stamp.sec < 0) {return;}
  const rclcpp::Time stamp(detections->header.stamp);
  if (stamp.nanoseconds() <= 0) {
    return;
  }
  const double age = (now() - stamp).seconds();
  if (occupancy_ && (age < 0. || age > kEnvelopeAgeS ||
    (last_stamp_ && stamp <= *last_stamp_))) {return;}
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
    ++missed_images_;
    ++missed_since_report_;
  }
  const bool image_matched = image && image->header.frame_id == detections->header.frame_id &&
    !frame.image.empty();
  const bool scan_aligned = scan_ && scan_usable_ &&
    std::abs((stamp - rclcpp::Time(scan_->header.stamp)).seconds()) <= scan_max_skew_s_ &&
    (now() - rclcpp::Time(scan_->header.stamp)).seconds() <= kEnvelopeAgeS;
  if (!occupancy_ || scan_aligned) {frame.scan = scan_near(stamp);}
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

  if (landmarks_pub_) {
    publish_landmarks(detections->header, frame, result,
      image && image->header.frame_id == detections->header.frame_id);
  }

  if (occupancy_) {
    publish_zones(detections->header, frame, result, image_matched && frame.camera.has_value(), scan_aligned);
  }

  const auto bound_s = binding_->route_s(stamp);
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
    if (binding_->binder() && bound_s) {
      item.landmark_id = binding_->binder()->bind_next_sign(s.sign_class, *bound_s, bind_ahead_m_, bind_behind_m_);
    }
    signs.signs.push_back(std::move(item));
  }
  signs_pub_->publish(signs);

  SignalObservation signals;
  fill_header(signals, detections->header);
  source_note(signals.meta);
  if (occupancy_) {signals.meta.valid = image_matched;}
  for (const auto & s : result.signals) {
    std::vector<std::pair<std::string, std::string>> targets;  // movement, signal
    if (binding_->binder() && bound_s) {
      if (const auto bound = binding_->binder()->bind_next_signal(*bound_s, bind_ahead_m_, bind_behind_m_)) {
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

void ObservationNode::publish_landmarks(
  const std_msgs::msg::Header & header, const FrameInput & frame, const FrameResult & result,
  bool matched_image_frame)
{
  const rclcpp::Time stamp(header.stamp);
  const auto age = (now() - stamp).seconds();
  if (last_landmark_stamp_ && stamp <= *last_landmark_stamp_) {return;}
  if (!arm_stamp_ || stamp <= *arm_stamp_ || age < 0.0 || age > 0.50) {
    previous_bay_fit_.clear();
    return;
  }
  if (last_landmark_stamp_ && (stamp - *last_landmark_stamp_).seconds() > max_gap_s_) {
    landmark_sign_votes_->reset();
    previous_bay_fit_.clear();
  }
  last_landmark_stamp_ = stamp;
  const auto route_s = binding_->landmark_route_s(stamp, *arm_stamp_);
  std::optional<tf2::Transform> body_from_map;
  if (route_s && matched_image_frame && frame.camera && !frame.image.empty()) {
    try {
      const auto pose = transforms_.lookupTransform(kFrame, "map", stamp);
      body_from_map.emplace();
      tf2::fromMsg(pose.transform, *body_from_map);
    } catch (const tf2::TransformException &) {
      // A later image may have its transform buffered; never look up the latest pose instead.
    }
  }
  std::map<std::string, size_t> counts;
  if (body_from_map) {
    for (const auto & detection : frame.detections) {++counts[detection.class_name];}
  }
  std::vector<Hit> hits;
  for (const auto & [name, count] : counts) {
    if (count == 1) {hits.push_back({name, 1.0, 0});}
  }
  const auto votes = landmark_sign_votes_->push(hits);
  if (!body_from_map) {
    previous_bay_fit_.clear();
    return;
  }
  auto body_header = header;
  body_header.frame_id = kFrame;
  for (const auto & sign : result.signs) {
    const auto confirmed = std::find_if(votes.begin(), votes.end(), [&](const Vote & vote) {
        return vote.key == sign.sign_class && vote.confirmed && vote.present;
      });
    if (confirmed != votes.end()) {
      const auto event = binding_->binder()->measured_sign(sign, body_header, *body_from_map, *route_s);
      if (event) {landmarks_pub_->publish(*event);}
    }
  }
  const auto bay = binding_->binder()->measured_bay(
    frame.image, frame.camera, body_header, *body_from_map, *route_s, rear_axle_height_m_);
  if (bay && bay->landmark_id == previous_bay_fit_) {landmarks_pub_->publish(*bay);}
  previous_bay_fit_ = bay ? bay->landmark_id : "";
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
      "left unplaced (no LiDAR range), %lu detections whose image was no longer buffered",
      static_cast<unsigned long>(frames_since_report_), (now - last_report_).seconds(),
      static_cast<unsigned long>(unplaced_since_report_), static_cast<unsigned long>(missed_since_report_));
  }
  frames_since_report_ = 0;
  unplaced_since_report_ = 0;
  missed_since_report_ = 0;
  last_report_ = now;
}

}  // namespace uamc::observation

RCLCPP_COMPONENTS_REGISTER_NODE(uamc::observation::ObservationNode)
