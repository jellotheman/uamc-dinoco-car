#pragma once

#include <array>
#include <optional>

namespace uamc::bringup
{

/// Planar odometry sample in a plain struct, so the core needs no ROS headers.
/// Pose is x, y, yaw (z, roll and pitch are dropped); twist is [vx vy vz wx wy wz] in the body frame.
struct OdometrySample
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  std::array<double, 6> twist{};
  std::array<double, 36> pose_covariance{};
  std::array<double, 36> twist_covariance{};
};

/// Re-expresses a motion-reference odometry stream relative to its first sample, so the output
/// starts at the identity. The pose is composed as inverse(first) * sample; twist and both
/// covariances pass through unchanged. The sim reports zero covariance, and rotating the position
/// block of a covariance that is zero or uniform would change nothing.
class OdomRebaser
{
public:
  /// The first call fixes the origin and returns the identity pose.
  OdometrySample rebase(const OdometrySample & measured);

  bool has_origin() const {return origin_.has_value();}

private:
  std::optional<OdometrySample> origin_;
};

double yaw_from_quaternion(double x, double y, double z, double w);

}  // namespace uamc::bringup
