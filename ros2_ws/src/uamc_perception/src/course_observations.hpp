#ifndef UAMC_PERCEPTION__COURSE_OBSERVATIONS_HPP_
#define UAMC_PERCEPTION__COURSE_OBSERVATIONS_HPP_

#include <optional>
#include <vector>

#include "opencv2/core.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "uamc_assessment/assessment.hpp"
#include "uamc_perception/sample.hpp"

namespace uamc
{
using uamc_assessment::Scan;
using uamc_assessment::ScanTransform;

struct GroundProjection
{
  tf2::Transform camera_from_body;
  double fx;
  double fy;
  double cx;
  double cy;
  double rear_axle_height_m;
  // OpenCV-ordered k1 k2 p1 p2 [k3 [k4 k5 k6]]; empty means a pinhole camera. Ground points are
  // projected through the model, so the image is used as captured.
  std::vector<double> distortion{};

  std::optional<cv::Point> pixel(const cv::Mat & image, double forward, double left) const;
};

struct CourseMark
{
  bool observed{};
  double distance_m{};
  double lateral_m{};
  double yaw_rad{};
};

struct CourseMarkings
{
  bool valid{};
  CourseMark stop_line;
  CourseMark crosswalk;
  CourseMark finish;
};

// Expected course-mark colors in a BGR image. A valid view may contain no mark.
CourseMarkings observe_course_markings(const cv::Mat & bgr, const GroundProjection & projection);

bool course_pair_matches(const Time & camera_stamp, const Time & scan_stamp, double max_skew_s);

// Region begins at the observed near edge and extends length_m forward. Padding
// covers mark localization and optional camera-to-scan motion.
uamc_assessment::CoverageResult observe_course_region(
  const Scan & scan, const ScanTransform & frame_from_scan, const CourseMark & mark,
  double length_m, double width_m, double translation_m = 0.0, double rotation_rad = 0.0);
}  // namespace uamc

#endif  // UAMC_PERCEPTION__COURSE_OBSERVATIONS_HPP_
