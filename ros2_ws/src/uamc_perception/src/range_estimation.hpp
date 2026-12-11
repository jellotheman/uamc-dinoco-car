// Where a detected thing is, from a pixel box (T8b, D5): by known size (signs and the light
// housing; a pinhole through the shared camera model) or from the LiDAR (pedestrians and
// obstacle cars; the seam for low obstacles, G1, and moving traffic, the Grand Finale). Pure C++,
// no ROS. Results are in the car's `base_link`: ahead (x) and left (y), as the T3a types state.
#pragma once

#include <string>
#include <vector>

#include "tf2/LinearMath/Transform.hpp"
#include "uamc_assessment/assessment.hpp"

#include "camera_model.hpp"

namespace uamc::observation
{

/// A detection's box in the image's pixels (x right, y down), centre and size.
struct PixelBox
{
  double cx = 0.0;
  double cy = 0.0;
  double width = 0.0;
  double height = 0.0;
};

/// The camera as the observation needs it: intrinsics (the shared model) and the transform
/// from `base_link` to the camera's optical frame at the image's acquisition time.
struct CameraGeometry
{
  CameraCalibration calibration;
  tf2::Transform camera_from_body;
};

struct Placement
{
  bool valid = false;
  double ahead_m = 0.0;
  double left_m = 0.0;
  double range_m = 0.0;     ///< from the base_link origin, in the ground plane
  double bearing_rad = 0.0; ///< atan2(left, ahead)
  double variance_m2 = 0.0; ///< of the range
  size_t points = 0;        ///< LiDAR points behind the answer (0 for known size)
  std::string reason;       ///< why not valid
};

struct KnownSizeOptions
{
  double pixel_sigma = 1.5;    ///< error of the box height, pixels
  double min_height_px = 6.0;  ///< a smaller box is too coarse for a range
  /// The image's height. When set, a box within `edge_margin_px` of the top or bottom edge is
  /// truncated (the detector clips boxes to the image), so its height says nothing about the
  /// range and the placement is refused. 0 leaves the rule off (no image known).
  int image_height_px = 0;
  double edge_margin_px = 2.0;
};

/// True when the box touches the top or bottom edge of an image `image_height_px` tall. The one
/// rule for a truncated housing or sign, used by the range and by the light reader's crop.
bool cut_by_vertical_edge(const PixelBox & box, int image_height_px, double margin_px);

/// Range by the apparent height of an object of known real height (a 6 cm sign face, the 24 cm
/// housing): depth along the optical axis is fy * height / pixels, the box centre's ray is
/// undistorted through the calibration, and the point is moved to base_link. The range is
/// nothing to stop at: it names where the thing is (D5: never a stop distance).
Placement place_by_known_size(
  const CameraGeometry & camera, const PixelBox & box, double real_height_m,
  const KnownSizeOptions & options = {});

/// The horizontal span of a box as bearings in base_link seen from the camera's own position
/// (the rays of its left and right edges at mid height).
struct BearingSpan
{
  bool valid = false;
  double right_rad = 0.0;  ///< the smaller (rightmost) bearing
  double left_rad = 0.0;
  double origin_x = 0.0;   ///< the camera's position in base_link
  double origin_y = 0.0;
};
BearingSpan box_bearing_span(const CameraGeometry & camera, const PixelBox & box);

struct BodyPoint
{
  double x = 0.0;
  double y = 0.0;
};

/// The scan's finite returns inside [range_min, range_max] as points in base_link.
std::vector<BodyPoint> scan_points(
  const uamc_assessment::Scan & scan, const uamc_assessment::ScanTransform & base_from_scan);

struct LidarOptions
{
  double margin_rad = 0.03;   ///< widen the span by this at each side (calibration slack)
  size_t min_points = 3;      ///< an object needs this many returns
  double cluster_gap_m = 0.10;///< the nearest returns within this of each other are the object
  double sigma_m = 0.03;      ///< range noise of one return
};

/// The nearest cluster of returns inside the span: the thing in the box blocks everything behind
/// it, so the nearest cluster is it. The answer is the cluster's centroid; its variance is the
/// return noise plus the cluster's depth. Invalid when fewer than `min_points` returns lie inside.
Placement place_by_lidar(
  const std::vector<BodyPoint> & points, const BearingSpan & span, const LidarOptions & options = {});

}  // namespace uamc::observation
