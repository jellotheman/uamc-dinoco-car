#pragma once

#include <optional>

#include "odom_rebaser.hpp"

namespace uamc::bringup
{

/// Sim-only odometry error, all off by default. The shortfall follows the A4 hand measurements:
/// the encoder read about 13 % short in tight turns and exact in straight lines, so the speed
/// scale is `speed_scale * (1 - curvature_speed_shortfall * min(1, |curvature| * shortfall_curvature_gain))`
/// with curvature taken as measured yaw rate over measured speed.
struct OdomErrorParameters
{
  double speed_scale{1.0};
  double curvature_speed_shortfall{0.0};
  double shortfall_curvature_gain{0.410};  // metres: |curvature| in 1/m times this reaches 1 at saturation
  double yaw_rate_scale{1.0};
  double yaw_rate_bias_rps{0.0};

  /// True when any error is set; the relay then dead-reckons instead of rebasing.
  bool active() const;
  /// Throws std::invalid_argument for a non-finite or out-of-range value.
  void validate() const;
};

/// Dead-reckons a planar pose from the measured twist after the error is applied, which is how
/// the car's odom accumulates error. The first sample is the identity; later samples integrate
/// the perturbed twist over the header-stamp interval (midpoint heading). The output twist is
/// the perturbed twist; covariances pass through.
class OdomDeadReckoner
{
public:
  explicit OdomDeadReckoner(const OdomErrorParameters & parameters);

  OdometrySample step(const OdometrySample & measured, double stamp_s);

private:
  OdomErrorParameters parameters_;
  std::optional<double> last_stamp_s_;
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
};

}  // namespace uamc::bringup
