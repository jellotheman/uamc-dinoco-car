#include "landmark_events.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "uamc_interfaces/msg/observation_meta.hpp"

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
