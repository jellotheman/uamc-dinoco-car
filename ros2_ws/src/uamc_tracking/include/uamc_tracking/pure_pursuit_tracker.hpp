#ifndef UAMC_TRACKING__PURE_PURSUIT_TRACKER_HPP_
#define UAMC_TRACKING__PURE_PURSUIT_TRACKER_HPP_

#include "uamc_tracking/lane_steering.hpp"
#include "uamc_tracking/tracker.hpp"

namespace uamc
{
// The baseline: lane_steering on a body-frame reference, unchanged.
class PurePursuitTracker : public Tracker
{
public:
  void initialize(const TrackerConfig & config) override;
  ReferenceFrame reference_frame() const override {return ReferenceFrame::Body;}
  TrackResult track(
    const ReferencePath & reference, double speed_setpoint_mps, const TrackerState & state) override;

private:
  TrackingLimits limits_{};
  double max_reference_age_s_{};
};
}  // namespace uamc

#endif  // UAMC_TRACKING__PURE_PURSUIT_TRACKER_HPP_
