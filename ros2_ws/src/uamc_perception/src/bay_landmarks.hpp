#pragma once

#include <optional>
#include <string>
#include <vector>

#include "opencv2/core.hpp"

#include "range_estimation.hpp"

namespace uamc::observation
{

// Search prior only: centre and heading in base_link at the image time.
struct BayLandmarkRoi
{
  std::string id;
  double ahead_m;
  double left_m;
  double yaw_rad;
  double length_m;
  double width_m;
};

struct BayLandmarkMeasurement
{
  std::string id;
  double ahead_m;
  double left_m;
  double variance_m2;
};

// Fit one unambiguous painted bay in the calibrated acquisition image. The floor is at
// z = -rear_axle_height_m in base_link. A measurement says nothing about bay occupancy.
std::optional<BayLandmarkMeasurement> measure_bay_landmarks(
  const cv::Mat & image, const std::optional<CameraGeometry> & camera,
  const std::vector<BayLandmarkRoi> & candidates, double rear_axle_height_m);

}  // namespace uamc::observation
