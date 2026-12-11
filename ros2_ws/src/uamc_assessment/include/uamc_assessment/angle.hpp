#ifndef UAMC_ASSESSMENT__ANGLE_HPP_
#define UAMC_ASSESSMENT__ANGLE_HPP_

#include <cmath>

namespace uamc_assessment
{
inline constexpr double PI = 3.14159265358979323846;

// The one planar-angle helper set (ROS-free), shared by mission, the course library, the
// operator view and the odometry relay.

// The same angle in (-pi, pi].
inline double wrap_angle(double angle)
{
  const double wrapped = std::remainder(angle, 2.0 * PI);
  return wrapped <= -PI ? wrapped + 2.0 * PI : wrapped;
}

// Heading about +z of a unit quaternion (x, y, z, w); roll and pitch tilt carry no yaw.
inline double yaw_from_quaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}
}  // namespace uamc_assessment

#endif  // UAMC_ASSESSMENT__ANGLE_HPP_
