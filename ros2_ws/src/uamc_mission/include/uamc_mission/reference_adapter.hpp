#ifndef UAMC_MISSION__REFERENCE_ADAPTER_HPP_
#define UAMC_MISSION__REFERENCE_ADAPTER_HPP_

#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_tracking/tracker.hpp"

namespace uamc
{
struct BodyPoint
{
  double x;
  double y;
};

// Pose of the rear axle (base_link) in the odom frame.
struct OdomFromBody
{
  double x;
  double y;
  double yaw;
};

// Looks up odom <- base_link at a time. Returns nothing when the transform is
// unavailable (no data, extrapolation). Injected so the adapter has no ROS.
// Pose of the course frame's origin in the odom frame (the inverse of what a
// course matcher publishes as map -> odom). Identity when course and odom are
// the same frame.
struct OdomFromCourse
{
  double x;
  double y;
  double yaw;
};

using OdomFromBodyLookup = std::function<std::optional<OdomFromBody>(std::int64_t stamp_ns)>;

struct AdaptedReference
{
  std::optional<ReferencePath> path;
  std::optional<CannotTrack> failure;
};

// Turns a body-frame lane path into the reference a tracker asked for.
//
// Body: the points as they are, orientations zero, no checks (the tracker and
// mission judge age as before). Odom: each point is transformed with
// odom <- base_link at the image stamp, the rear-axle origin is prepended,
// tangents are filled from the segments, and an empty or non-finite path, a
// failed lookup or a path older than `max_reference_age_s` is refused with a
// reason. Every call yields a new path id. Not thread-safe.
class ReferenceAdapter
{
public:
  ReferenceAdapter(ReferenceFrame frame, double max_reference_age_s, OdomFromBodyLookup lookup);

  ReferenceFrame frame() const {return frame_;}

  AdaptedReference adapt(
    const std::vector<BodyPoint> & points, std::int64_t stamp_ns, std::int64_t now_ns);

  // The window [s_begin, s_begin + length_m] of a route reference (T2), in the
  // frame the tracker declares. The window is cut where the path's direction
  // changes, so one reference never mixes forward and reverse; its direction
  // is that of its first point. `stamp_ns` is the time of the pose estimate
  // that chose `s_begin` and `odom_from_course`. Refused like `adapt`: empty
  // or non-finite window, stale stamp, or (body frame) no transform. Every
  // call yields a new path id.
  AdaptedReference adapt_course(
    const uamc_course::ArcLengthPath & path, double s_begin, double length_m,
    const OdomFromCourse & odom_from_course, std::int64_t stamp_ns, std::int64_t now_ns);

private:
  ReferenceFrame frame_;
  std::int64_t max_age_ns_;
  OdomFromBodyLookup lookup_;
  std::uint64_t next_id_{1};
};
}  // namespace uamc

#endif  // UAMC_MISSION__REFERENCE_ADAPTER_HPP_
