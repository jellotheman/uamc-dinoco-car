#include "landmark_events.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "uamc_interfaces/msg/observation_meta.hpp"

#include "observation_pipeline.hpp"

namespace uamc
{
using uamc_interfaces::msg::LandmarkEvent;
using uamc_interfaces::msg::ObservationMeta;

LandmarkBinder::LandmarkBinder(
  std::shared_ptr<const uamc_course::CourseSnapshot> course,
  std::shared_ptr<const uamc_course::ArcLengthPath> route, double tolerance_m)
: course_(std::move(course)), route_(std::move(route)), tolerance_m_(tolerance_m)
{
}

std::string LandmarkBinder::bind(
  uamc_course::LandmarkKind kind, double ahead_m, double route_s) const
{
  const double expected = route_s + ahead_m;
  std::string best;
  double best_error = tolerance_m_;
  for (const auto & landmark : course_->landmarks()) {
    if (landmark.kind != kind) {
      continue;
    }
    // A route may drive an edge twice; the pass nearest to the car is the one it sees.
    const auto passes = route_->s_of_edge_offset(landmark.edge, landmark.offset_m);
    if (passes.empty()) {
      continue;
    }
    const double error = std::fabs(uamc_course::nearest_pass(passes, expected) - expected);
    if (error <= best_error) {
      best = landmark.id;
      best_error = error;
    }
  }
  return best;
}

namespace
{
// The smallest route position of `landmark` inside [route_s - behind_m, route_s + max_ahead_m].
std::optional<double> next_pass(
  const uamc_course::ArcLengthPath & route, const uamc_course::Landmark & landmark, double route_s,
  double max_ahead_m, double behind_m)
{
  std::optional<double> best;
  for (const double s : route.s_of_edge_offset(landmark.edge, landmark.offset_m)) {
    if (s >= route_s - behind_m && s <= route_s + max_ahead_m && (!best || s < *best)) {
      best = s;
    }
  }
  return best;
}
LandmarkEvent camera_landmark(
  const std_msgs::msg::Header & header, const std::string & id, std::uint8_t kind,
  double ahead_m, double left_m, double variance_m2, double confidence)
{
  LandmarkEvent event;
  event.header = header;
  event.landmark_id = id;
  event.kind = kind;
  event.event = LandmarkEvent::EVENT_OBSERVED;
  event.ahead_valid = true;
  event.ahead_m = ahead_m;
  event.lateral_m = left_m;
  event.ahead_variance_m2 = variance_m2;
  event.confidence = static_cast<float>(confidence);
  event.meta.source = ObservationMeta::SOURCE_CAMERA;
  event.meta.source_id = "observation_node";
  event.meta.valid = true;
  uamc_interfaces::msg::SourceRef input;
  input.stamp = header.stamp;
  event.meta.inputs.push_back(input);
  return event;
}
}  // namespace

std::string LandmarkBinder::bind_next_sign(
  const std::string & sign_type, double route_s, double max_ahead_m, double behind_m) const
{
  std::string best;
  double best_s = 0.0;
  for (const auto & sign : course_->overlay().signs) {
    if (sign.type != sign_type) {
      continue;
    }
    const auto * landmark = course_->find_landmark(sign.id);
    if (landmark == nullptr) {
      continue;
    }
    if (const auto s = next_pass(*route_, *landmark, route_s, max_ahead_m, behind_m);
      s && (best.empty() || *s < best_s))
    {
      best = sign.id;
      best_s = *s;
    }
  }
  return best;
}

std::optional<SignalBinding> LandmarkBinder::bind_next_signal(
  double route_s, double max_ahead_m, double behind_m) const
{
  std::optional<SignalBinding> best;
  double best_s = 0.0;
  for (const auto & signal : course_->overlay().signals) {
    const auto * landmark = course_->find_landmark(signal.stop_line);
    if (landmark == nullptr) {
      continue;
    }
    if (const auto s = next_pass(*route_, *landmark, route_s, max_ahead_m, behind_m);
      s && (!best || *s < best_s))
    {
      SignalBinding binding;
      binding.signal_id = signal.id;
      for (const auto & movement : signal.movements) {
        binding.movement_ids.push_back(movement.id);
      }
      best = std::move(binding);
      best_s = *s;
    }
  }
  return best;
}

std::optional<LandmarkEvent> LandmarkBinder::measured_sign(
  const observation::SignSeen & sign, const std_msgs::msg::Header & header,
  const tf2::Transform & body_from_map, double route_s) const
{
  const auto & seen = sign.placement;
  if (header.frame_id != "base_link" || !std::isfinite(route_s) || !seen.valid ||
    !std::isfinite(seen.ahead_m) || seen.ahead_m <= 0.0 || !std::isfinite(seen.left_m) ||
    !std::isfinite(seen.variance_m2) || seen.variance_m2 <= 0.0 || !std::isfinite(sign.confidence))
  {
    return std::nullopt;
  }
  const double side = course_->overlay().traffic_side == uamc_course::TrafficSide::KeepLeft ? 1.0 : -1.0;
  const uamc_course::Landmark * match = nullptr;
  for (const auto & candidate : course_->overlay().signs) {
    if (candidate.type != sign.sign_class) {
      continue;
    }
    const auto * anchor = course_->find_landmark(candidate.id);
    if (!anchor || anchor->kind != uamc_course::LandmarkKind::Sign) {
      continue;
    }
    const auto prior = body_from_map * tf2::Vector3(anchor->x, anchor->y, 0.0);
    const auto forward = body_from_map.getBasis() *
      tf2::Vector3(std::cos(anchor->yaw_rad), std::sin(anchor->yaw_rad), 0.0);
    const double dx = seen.ahead_m - prior.x();
    const double dy = seen.left_m - prior.y();
    const double along = dx * forward.x() + dy * forward.y();
    const double lateral = side * (-dx * forward.y() + dy * forward.x());
    if (!(std::abs(along) <= 0.25 && lateral > 0.0 && lateral <= 0.45)) {
      continue;
    }
    for (const double pass : route_->s_of_edge_offset(anchor->edge, anchor->offset_m)) {
      if (pass < route_s - 0.5 || pass > route_s + 3.0 ||
        std::abs(pass - route_s - seen.ahead_m) > 0.25)
      {
        continue;
      }
      if (match) {return std::nullopt;}
      match = anchor;
    }
  }
  if (!match) {return std::nullopt;}

  return camera_landmark(header, match->id, LandmarkEvent::KIND_SIGN,
    seen.ahead_m, seen.left_m, seen.variance_m2, sign.confidence);
}

std::optional<LandmarkEvent> LandmarkBinder::measured_bay(
  const cv::Mat & image, const std::optional<observation::CameraGeometry> & camera,
  const std_msgs::msg::Header & header, const tf2::Transform & body_from_map,
  double route_s, double rear_axle_height_m) const
{
  if (header.frame_id != "base_link" || !std::isfinite(route_s)) {return std::nullopt;}
  std::vector<observation::BayLandmarkRoi> rois;
  for (const auto & bay : course_->overlay().parking_bays) {
    const auto * anchor = course_->find_landmark(bay.id);
    if (!anchor || anchor->kind != uamc_course::LandmarkKind::ParkingBay) {continue;}
    const auto point = body_from_map * tf2::Vector3(bay.x, bay.y, 0.0);
    const auto forward = body_from_map.getBasis() *
      tf2::Vector3(std::cos(bay.yaw_rad), std::sin(bay.yaw_rad), 0.0);
    for (const double pass : route_->s_of_edge_offset(anchor->edge, anchor->offset_m)) {
      if (pass >= route_s - 0.5 && pass <= route_s + 3.0 &&
        std::abs(pass - route_s - point.x()) <= 0.45)
      {
        // Repeated eligible passes remain distinct candidates; fitting both is ambiguous.
        rois.push_back({bay.id, point.x(), point.y(), std::atan2(forward.y(), forward.x()),
          bay.length_m, bay.width_m});
      }
    }
  }
  const auto seen = observation::measure_bay_landmarks(image, camera, rois, rear_axle_height_m);
  if (!seen) {return std::nullopt;}
  const auto * anchor = course_->find_landmark(seen->id);
  const auto point = body_from_map * tf2::Vector3(anchor->x, anchor->y, 0.0);
  if (!(seen->left_m * point.y() > 0.0)) {return std::nullopt;}
  const auto passes = route_->s_of_edge_offset(anchor->edge, anchor->offset_m);
  if (std::count_if(passes.begin(), passes.end(), [&](double pass) {
      return pass >= route_s - 0.5 && pass <= route_s + 3.0 &&
             std::abs(pass - route_s - seen->ahead_m) <= 0.25;
    }) != 1)
  {
    return std::nullopt;
  }
  return camera_landmark(header, seen->id, LandmarkEvent::KIND_BAY,
    seen->ahead_m, seen->left_m, seen->variance_m2, 1.0);
}

std::vector<LandmarkEvent> landmark_events(
  const CourseMarkings & marks, const std_msgs::msg::Header & header,
  const LandmarkContext & context, double ahead_sigma_m)
{
  std::vector<LandmarkEvent> events;
  if (!marks.valid) {
    return events;
  }
  const auto add = [&](const CourseMark & mark, std::uint8_t kind,
      std::optional<uamc_course::LandmarkKind> overlay_kind) {
      if (!mark.observed) {
        return;
      }
      LandmarkEvent event;
      event.header = header;
      event.kind = kind;
      event.event = LandmarkEvent::EVENT_OBSERVED;
      event.ahead_valid = true;
      event.ahead_m = mark.distance_m;
      event.lateral_m = mark.lateral_m;
      event.yaw_rad = mark.yaw_rad;
      event.ahead_variance_m2 = ahead_sigma_m * ahead_sigma_m;
      event.confidence = 1.0F;
      event.meta.source = ObservationMeta::SOURCE_CAMERA;
      event.meta.source_id = "lane_perception";
      event.meta.valid = true;
      if (overlay_kind && context.binder && context.route_s) {
        event.landmark_id = context.binder->bind(*overlay_kind, mark.distance_m, *context.route_s);
      }
      events.push_back(std::move(event));
    };
  add(marks.stop_line, LandmarkEvent::KIND_STOP_LINE, uamc_course::LandmarkKind::StopLine);
  add(marks.crosswalk, LandmarkEvent::KIND_CROSSWALK, uamc_course::LandmarkKind::Crosswalk);
  add(marks.finish, LandmarkEvent::KIND_FINISH, std::nullopt);
  return events;
}
}  // namespace uamc
