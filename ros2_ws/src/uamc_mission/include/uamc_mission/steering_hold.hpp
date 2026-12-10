#pragma once

#include <cstdint>
#include <optional>

namespace uamc
{

// The last good steering of an odom-frame tracker, kept for a short time so that one tick without
// a steering (a transform that has not caught up with a fresh lane, a late reply) does not look
// like lost evidence. Once the hold is older than the sensor timeout it gives nothing, so a
// persistent failure is evidence lost exactly as before.
class SteeringHold
{
public:
  void record(double steering_rad, std::int64_t now_ns)
  {
    steering_rad_ = steering_rad;
    stamp_ns_ = now_ns;
  }

  std::optional<double> hold(std::int64_t now_ns, double timeout_s) const
  {
    if (!steering_rad_ || now_ns < stamp_ns_ ||
      static_cast<double>(now_ns - stamp_ns_) > timeout_s * 1e9)
    {
      return std::nullopt;
    }
    return steering_rad_;
  }

  void reset() {steering_rad_.reset();}

private:
  std::optional<double> steering_rad_;
  std::int64_t stamp_ns_{0};
};

}  // namespace uamc
