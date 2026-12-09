#include "odom_rebaser.hpp"

#include <cmath>

namespace uamc::bringup
{

namespace
{

double wrap_pi(double angle)
{
  return std::remainder(angle, 2.0 * M_PI);
}

}  // namespace

OdometrySample OdomRebaser::rebase(const OdometrySample & measured)
{
  if (!origin_) {
    origin_ = measured;
  }
  const double dx = measured.x - origin_->x;
  const double dy = measured.y - origin_->y;
  const double c = std::cos(origin_->yaw);
  const double s = std::sin(origin_->yaw);
  OdometrySample result = measured;
  result.x = c * dx + s * dy;
  result.y = -s * dx + c * dy;
  result.yaw = wrap_pi(measured.yaw - origin_->yaw);
  return result;
}

double yaw_from_quaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

}  // namespace uamc::bringup
