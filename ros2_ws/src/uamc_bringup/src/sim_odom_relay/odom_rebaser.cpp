#include "odom_rebaser.hpp"

#include <cmath>

#include "uamc_assessment/angle.hpp"

namespace uamc::bringup
{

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
  result.yaw = uamc_assessment::wrap_angle(measured.yaw - origin_->yaw);
  return result;
}

}  // namespace uamc::bringup
