// The course, the route and the car's route position, as a node needs them to bind what it sees to
// the overlay's landmark IDs (T7, T8b; stage B review S9). One owner of the parameters, the snapshot
// build, the route plan and the progress-age gate, used by the lane node (white-mark events) and by
// the observation node (signs and signals). Without a course (a Basic session) it stays unbound and
// the IDs stay empty ("could not be associated").
#pragma once

#include <memory>
#include <optional>

#include "rclcpp/rclcpp.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"

#include "landmark_events.hpp"

namespace uamc
{

class RouteBinding
{
public:
  /// Declares `graph_file`, `overlay_file`, `route_start_id`, `route_via`, `route_to` and
  /// `route_progress_max_age_s` on `node`; with a graph and an overlay builds the binder and
  /// subscribes to /localization/route_progress.
  explicit RouteBinding(rclcpp::Node & node);

  /// Null without a course.
  const LandmarkBinder * binder() const {return binder_.get();}

  /// The car's route position for an image stamped `stamp`, when the progress is localised (or
  /// dead reckoning) and close enough in time.
  std::optional<double> route_s(const rclcpp::Time & stamp) const;

private:
  std::unique_ptr<LandmarkBinder> binder_;
  rclcpp::Subscription<uamc_interfaces::msg::RouteProgress>::SharedPtr subscription_;
  uamc_interfaces::msg::RouteProgress::ConstSharedPtr progress_;
  double max_progress_age_s_{1.0};
};

}  // namespace uamc
