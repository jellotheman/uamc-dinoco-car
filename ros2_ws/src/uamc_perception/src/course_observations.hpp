#ifndef UAMC_PERCEPTION__COURSE_OBSERVATIONS_HPP_
#define UAMC_PERCEPTION__COURSE_OBSERVATIONS_HPP_

#include <optional>
#include <vector>

#include "opencv2/core.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "frame_voter.hpp"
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

// Which paint the stop line and the crosswalk are. Colour is the rehearsal paint (blue stop,
// green crosswalk, magenta finish); White is the competition paint (D6): a stop line is one
// transverse white bar across most of the lane, a crosswalk is a regular run of two or more of them (two
// because a far view shows only the first stripes; the scene validator asks for three).
// The finish stays magenta in both, because the organiser's finish marking is not known yet.
enum class MarkPaint {Colour, White};

struct MarkOptions
{
  MarkPaint paint{MarkPaint::Colour};
  // White only: a ground sample is white paint when every channel is at least this and the
  // channels differ by at most 50 (the lane node's `lane_min_brightness`, provisional until C3).
  int white_min_level{145};
};

// Expected course-mark paint in a BGR image, sampled on the ground grid through `projection`.
// A valid view may contain no mark. Both paints report the same CourseMarkings: the near edge of
// the mark, forward and left in metres, and its heading.
CourseMarkings observe_course_markings(
  const cv::Mat & bgr, const GroundProjection & projection, const MarkOptions & options = {});

// Confirms white marks over frames (stage B review S3). One call per processed camera frame; the
// stop line and the crosswalk are each reported only when seen in `rule.required` of the last
// `rule.window` frames and in this frame, with this frame's own distance and heading. The finish
// is passed through. The colour paint does not use it (its behaviour is unchanged).
class MarkConfirmation
{
public:
  explicit MarkConfirmation(observation::VoteRule rule = {5, 3});
  CourseMarkings confirm(const CourseMarkings & marks);
  void reset();

private:
  observation::FrameVoter voter_;
};

bool course_pair_matches(const Time & camera_stamp, const Time & scan_stamp, double max_skew_s);

// Region begins at the observed near edge and extends length_m forward. Padding
// covers mark localization and optional camera-to-scan motion.
uamc_assessment::CoverageResult observe_course_region(
  const Scan & scan, const ScanTransform & frame_from_scan, const CourseMark & mark,
  double length_m, double width_m, double translation_m = 0.0, double rotation_rad = 0.0);
}  // namespace uamc

#endif  // UAMC_PERCEPTION__COURSE_OBSERVATIONS_HPP_
