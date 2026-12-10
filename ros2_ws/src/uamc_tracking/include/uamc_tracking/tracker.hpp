#ifndef UAMC_TRACKING__TRACKER_HPP_
#define UAMC_TRACKING__TRACKER_HPP_

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace uamc
{
// Frame a tracker wants its reference in. Body is the rear-axle frame
// (x forward, y left) with the state at the origin; Odom is the fixed frame
// the state's pose is expressed in.
enum class ReferenceFrame {Body, Odom};

enum class Direction {Forward, Reverse};

struct ReferencePose
{
  double x;
  double y;
  double yaw;
};

// A stamped reference path. `id` tells a replaced path from a repeated one.
struct ReferencePath
{
  std::int64_t stamp_ns{};
  std::uint64_t id{};
  Direction direction{Direction::Forward};
  std::vector<ReferencePose> poses;
};

// Pose and twist of the rear axle in the reference frame, stamped. The stamp
// is also the time the tracker judges reference age against.
struct TrackerState
{
  std::int64_t stamp_ns{};
  double x{};
  double y{};
  double yaw{};
  double speed_mps{};
  double yaw_rate_rps{};
  bool odometry_trusted{true};
};

struct TrackerConfig
{
  std::string name;
  double wheelbase_m{};
  double lookahead_m{};
  double max_steering_rad{};
  double max_reference_age_s{};
  // ROS 2 parameters file for a tracker that is itself made of ROS nodes (the
  // Nav2 host). Empty for trackers that need none.
  std::string parameters_file;
};

enum class TrackFailure
{
  NoReference, StaleReference, Unsupported, PoseUnavailable, ControllerError
};

// Steering is positive left and already clamped. Curvature is 1/m.
struct Steering
{
  double steering_rad;
  double curvature;
  bool saturated;
};

struct CannotTrack
{
  TrackFailure failure;
  std::string reason;
};

struct TrackResult
{
  std::optional<Steering> steering;
  std::optional<CannotTrack> failure;
};

// Steering only. Mission policy chooses speed and holds. `speed_setpoint_mps`
// is the speed mission intends; a tracker may ignore it.
class Tracker
{
public:
  virtual ~Tracker() = default;
  virtual void initialize(const TrackerConfig & config) = 0;
  virtual ReferenceFrame reference_frame() const = 0;
  virtual TrackResult track(
    const ReferencePath & reference, double speed_setpoint_mps, const TrackerState & state) = 0;
};

// Loads a Tracker by its pluginlib class name and initializes it. Throws
// std::runtime_error naming the class and the known classes when it is unknown.
std::shared_ptr<Tracker> load_tracker(const std::string & class_name, const TrackerConfig & config);
}  // namespace uamc

#endif  // UAMC_TRACKING__TRACKER_HPP_
