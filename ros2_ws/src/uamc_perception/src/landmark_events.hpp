#ifndef UAMC_PERCEPTION__LANDMARK_EVENTS_HPP_
#define UAMC_PERCEPTION__LANDMARK_EVENTS_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "std_msgs/msg/header.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"

#include "bay_landmarks.hpp"
#include "course_observations.hpp"

namespace uamc
{
namespace observation
{
struct SignSeen;
}
// Names the overlay landmark a seen mark is, from the course snapshot and the route (T1 and T2's
// types; there is no hand-written ID table). The mark is `ahead_m` in front of a car whose route
// position is `route_s`: the landmark of that kind whose position on the route is nearest to
// `route_s + ahead_m` and within `tolerance_m` is it. The ground ahead follows the route only
// approximately, so the tolerance is generous; the matcher's own gate does the rest.
struct SignalBinding
{
  std::string signal_id;
  std::vector<std::string> movement_ids;
};

class LandmarkBinder
{
public:
  LandmarkBinder(
    std::shared_ptr<const uamc_course::CourseSnapshot> course,
    std::shared_ptr<const uamc_course::ArcLengthPath> route, double tolerance_m = 0.75);

  // The landmark ID, or an empty string when no landmark of `kind` is near.
  std::string bind(uamc_course::LandmarkKind kind, double ahead_m, double route_s) const;

  // The overlay sign of overlay type `sign_type` that is next on the route: its position is
  // within `max_ahead_m` in front of `route_s` (or `behind_m` behind it, since it stays in view
  // for a moment after the car passes). The sign's detected range is never used, so it cannot
  // become a stop distance (D5); only the route cursor and the overlay decide. Empty when none.
  std::string bind_next_sign(
    const std::string & sign_type, double route_s, double max_ahead_m, double behind_m = 0.5) const;

  // The signal of the overlay whose stop line is next on the route (same window), with every
  // movement it controls: one head shows one state to all its movements.
  std::optional<SignalBinding> bind_next_signal(
    double route_s, double max_ahead_m, double behind_m = 0.5) const;

  // The map transform and route cursor only identify the pass; the event retains measured x/y.
  std::optional<uamc_interfaces::msg::LandmarkEvent> measured_sign(
    const observation::SignSeen & sign, const std_msgs::msg::Header & header,
    const tf2::Transform & body_from_map, double route_s) const;

  std::optional<uamc_interfaces::msg::LandmarkEvent> measured_bay(
    const cv::Mat & image, const std::optional<observation::CameraGeometry> & camera,
    const std_msgs::msg::Header & header, const tf2::Transform & body_from_map,
    double route_s, double rear_axle_height_m) const;

private:
  std::shared_ptr<const uamc_course::CourseSnapshot> course_;
  std::shared_ptr<const uamc_course::ArcLengthPath> route_;
  double tolerance_m_;
};

// What binding needs besides the marks: absent (a Basic session has no course) leaves the
// landmark IDs empty, which T3a defines as "could not be associated".
struct LandmarkContext
{
  const LandmarkBinder * binder{};
  std::optional<double> route_s{};
};

// The T3a events for the marks a lane image shows: one OBSERVED event per observed mark, source
// camera, geometry in the image's `base_link`. The stop line and the crosswalk are bound to an
// overlay landmark when `context` allows; the finish is not an overlay landmark.
std::vector<uamc_interfaces::msg::LandmarkEvent> landmark_events(
  const CourseMarkings & marks, const std_msgs::msg::Header & header,
  const LandmarkContext & context, double ahead_sigma_m = 0.03);
}  // namespace uamc

#endif  // UAMC_PERCEPTION__LANDMARK_EVENTS_HPP_
