#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "opencv2/imgproc.hpp"
#include "course_observations.hpp"

namespace uamc
{
namespace
{
using uamc_assessment::Coverage;

GroundProjection downward_camera()
{
  return {
    tf2::Transform(tf2::Matrix3x3(0, -1, 0, -1, 0, 0, 0, 0, -1), tf2::Vector3(0, 0, 1)),
    300.0, 300.0, 300.0, 600.0, 0.0
  };
}

ScanTransform camera_pair_scan_transform()
{
  ScanTransform transform;
  transform.origin_x = 0.105;
  return transform;
}

TEST(CourseMarkings, ObservesTransverseClassesAndReportsTheirLeadingEdges)
{
  cv::Mat image(720, 600, CV_8UC3, cv::Scalar(35, 35, 35));
  image(cv::Rect(258, 391, 85, 18)).setTo(cv::Scalar(210, 24, 10));
  image(cv::Rect(258, 310, 85, 18)).setTo(cv::Scalar(20, 174, 25));
  image(cv::Rect(258, 226, 85, 18)).setTo(cv::Scalar(180, 18, 170));
  // Longitudinal white lane paint has no course event class.
  image(cv::Rect(242, 180, 5, 300)).setTo(cv::Scalar(244, 244, 244));

  const auto features = observe_course_markings(image, downward_camera());
  ASSERT_TRUE(features.valid);
  ASSERT_TRUE(features.stop_line.observed);
  ASSERT_TRUE(features.crosswalk.observed);
  ASSERT_TRUE(features.finish.observed);
  EXPECT_NEAR(features.stop_line.distance_m, 0.64, 0.015);
  EXPECT_NEAR(features.crosswalk.distance_m, 0.91, 0.015);
  EXPECT_NEAR(features.finish.distance_m, 1.19, 0.015);
  EXPECT_NEAR(features.crosswalk.lateral_m, 0.0, 0.015);
  EXPECT_NEAR(features.crosswalk.yaw_rad, 0.0, 0.05);
}

TEST(CourseMarkings, ObservesLineWithQuantizedEndpoint)
{
  cv::Mat image(720, 600, CV_8UC3, cv::Scalar(35, 35, 35));
  // A 28 cm transverse line: the last sampled column starts 2 cm farther away,
  // matching the projected edge samples in the recorded 0.95 s camera frame.
  image(cv::Rect(258, 250, 84, 12)).setTo(cv::Scalar(210, 24, 10));
  image(cv::Rect(342, 244, 1, 12)).setTo(cv::Scalar(210, 24, 10));
  const auto features = observe_course_markings(image, downward_camera());
  ASSERT_TRUE(features.valid);
  ASSERT_TRUE(features.stop_line.observed);
  EXPECT_NEAR(features.stop_line.distance_m, 1.13, 0.01);
  EXPECT_NEAR(features.stop_line.yaw_rad, 0.0, 0.05);
}

TEST(CourseMarkings, ObservesSupportedLineWithFartherThreeCentimetreEndpoint)
{
  cv::Mat image(720, 600, CV_8UC3, cv::Scalar(35, 35, 35));
  image(cv::Rect(258, 250, 84, 12)).setTo(cv::Scalar(210, 24, 10));
  image(cv::Rect(342, 241, 1, 12)).setTo(cv::Scalar(210, 24, 10));
  const auto features = observe_course_markings(image, downward_camera());
  ASSERT_TRUE(features.valid);
  ASSERT_TRUE(features.stop_line.observed);
  EXPECT_NEAR(features.stop_line.distance_m, 1.13, 0.01);
}

TEST(CourseMarkings, RejectsInteriorClutterAndTooShortEdgeAfterEndpointRemoval)
{
  cv::Mat image(720, 600, CV_8UC3, cv::Scalar(35, 35, 35));
  image(cv::Rect(258, 250, 85, 12)).setTo(cv::Scalar(210, 24, 10));
  image(cv::Rect(300, 250, 1, 12)).setTo(cv::Scalar(35, 35, 35));
  image(cv::Rect(300, 244, 1, 12)).setTo(cv::Scalar(210, 24, 10));
  EXPECT_FALSE(observe_course_markings(image, downward_camera()).stop_line.observed);

  image.setTo(cv::Scalar(35, 35, 35));
  image(cv::Rect(267, 250, 66, 12)).setTo(cv::Scalar(210, 24, 10));
  image(cv::Rect(333, 244, 1, 12)).setTo(cv::Scalar(210, 24, 10));
  EXPECT_FALSE(observe_course_markings(image, downward_camera()).stop_line.observed);
}

TEST(CourseMarkings, EndpointRetryRequiresContinuousSupportAndNeverDropsNearerCue)
{
  const auto paint = cv::Scalar(210, 24, 10);
  const auto ground = cv::Scalar(35, 35, 35);
  for (const bool first : {false, true}) {
    cv::Mat image(720, 600, CV_8UC3, ground);
    const int endpoint = first ? 258 : 342;
    image(cv::Rect(258, 250, 85, 12)).setTo(paint);
    image(cv::Rect(endpoint, 250, 1, 12)).setTo(ground);
    image(cv::Rect(endpoint, 241, 1, 12)).setTo(paint);
    EXPECT_TRUE(observe_course_markings(image, downward_camera()).stop_line.observed);

    image(cv::Rect(endpoint, 241, 1, 12)).setTo(ground);
    image(cv::Rect(endpoint, 259, 1, 12)).setTo(paint);
    EXPECT_FALSE(observe_course_markings(image, downward_camera()).stop_line.observed);

    image(cv::Rect(endpoint, 259, 1, 12)).setTo(ground);
    image(cv::Rect(endpoint, 241, 1, 12)).setTo(paint);
    const int adjacent = first ? 261 : 339;
    image(cv::Rect(adjacent, 250, 1, 12)).setTo(ground);
    EXPECT_FALSE(observe_course_markings(image, downward_camera()).stop_line.observed);
  }
}

TEST(CourseMarkings, EndpointRetryRejectsTwoAnomalousEndpoints)
{
  cv::Mat image(720, 600, CV_8UC3, cv::Scalar(35, 35, 35));
  image(cv::Rect(261, 250, 79, 12)).setTo(cv::Scalar(210, 24, 10));
  image(cv::Rect(258, 241, 1, 12)).setTo(cv::Scalar(210, 24, 10));
  image(cv::Rect(342, 241, 1, 12)).setTo(cv::Scalar(210, 24, 10));
  EXPECT_FALSE(observe_course_markings(image, downward_camera()).stop_line.observed);
}

TEST(CourseMarkings, AbsentOrNarrowColourHasAValidAcquisitionWithoutAnEvent)
{
  cv::Mat image(720, 600, CV_8UC3, cv::Scalar(35, 35, 35));
  image(cv::Rect(290, 391, 18, 18)).setTo(cv::Scalar(210, 24, 10));
  const auto features = observe_course_markings(image, downward_camera());
  EXPECT_TRUE(features.valid);
  EXPECT_FALSE(features.stop_line.observed);
  EXPECT_FALSE(features.crosswalk.observed);
  EXPECT_FALSE(features.finish.observed);
  EXPECT_FALSE(observe_course_markings(cv::Mat{}, downward_camera()).valid);
}

// White paint (D6). The downward camera maps forward f to image row 600 - 300 f and left l to
// column 300 - 300 l; a lane is 0.35 m clear between 20 mm lines at l = +-0.185.
const cv::Scalar WHITE_PAINT(236, 236, 236);
const cv::Scalar ASPHALT(60, 60, 60);

MarkOptions white()
{
  MarkOptions options;
  options.paint = MarkPaint::White;
  return options;
}

// Paint the ground rectangle from `near_f` to `near_f + depth` forward, `left_lo` to `left_hi` left.
void paint_ground(
  cv::Mat & image, double near_f, double depth, double left_lo, double left_hi,
  const cv::Scalar & colour = WHITE_PAINT)
{
  const int top = static_cast<int>(std::lround(600 - 300 * (near_f + depth)));
  const int bottom = static_cast<int>(std::lround(600 - 300 * near_f));
  const int left = static_cast<int>(std::lround(300 - 300 * left_hi));
  const int right = static_cast<int>(std::lround(300 - 300 * left_lo));
  image(cv::Rect(left, top, right - left, bottom - top)).setTo(colour);
}

cv::Mat lane_with_lines()
{
  cv::Mat image(720, 600, CV_8UC3, ASPHALT);
  paint_ground(image, 0.30, 1.30, -0.195, -0.175);
  paint_ground(image, 0.30, 1.30, 0.175, 0.195);
  return image;
}

TEST(WhiteMarkings, StopLineIsFoundAtItsNearEdge)
{
  auto image = lane_with_lines();
  paint_ground(image, 0.80, 0.06, -0.14, 0.14);
  const auto marks = observe_course_markings(image, downward_camera(), white());
  ASSERT_TRUE(marks.valid);
  ASSERT_TRUE(marks.stop_line.observed);
  EXPECT_NEAR(marks.stop_line.distance_m, 0.80, 0.015);
  EXPECT_NEAR(marks.stop_line.lateral_m, 0.0, 0.015);
  EXPECT_NEAR(marks.stop_line.yaw_rad, 0.0, 0.05);
  EXPECT_FALSE(marks.crosswalk.observed);
  EXPECT_FALSE(marks.finish.observed);
}

TEST(WhiteMarkings, StopLineOffCentreReportsItsLateralOffset)
{
  auto image = lane_with_lines();
  paint_ground(image, 0.95, 0.04, -0.09, 0.19 - 0.01);
  const auto marks = observe_course_markings(image, downward_camera(), white());
  ASSERT_TRUE(marks.stop_line.observed);
  EXPECT_NEAR(marks.stop_line.distance_m, 0.95, 0.015);
  EXPECT_NEAR(marks.stop_line.lateral_m, 0.05, 0.02);
}

TEST(WhiteMarkings, CrosswalkIsARunOfRepeatedStripesAndReportsTheNearestEdge)
{
  auto image = lane_with_lines();
  for (const double near : {1.00, 1.11, 1.22}) {
    paint_ground(image, near, 0.05, -0.14, 0.14);
  }
  const auto marks = observe_course_markings(image, downward_camera(), white());
  ASSERT_TRUE(marks.crosswalk.observed);
  EXPECT_NEAR(marks.crosswalk.distance_m, 1.00, 0.015);
  EXPECT_NEAR(marks.crosswalk.lateral_m, 0.0, 0.015);
  EXPECT_FALSE(marks.stop_line.observed) << "a crosswalk stripe is not a stop line";
}

TEST(WhiteMarkings, StopLineAndCrosswalkInOneViewAreToldApart)
{
  auto image = lane_with_lines();
  paint_ground(image, 0.50, 0.06, -0.14, 0.14);
  for (const double near : {0.90, 1.01, 1.12}) {
    paint_ground(image, near, 0.05, -0.14, 0.14);
  }
  const auto marks = observe_course_markings(image, downward_camera(), white());
  ASSERT_TRUE(marks.stop_line.observed);
  ASSERT_TRUE(marks.crosswalk.observed);
  EXPECT_NEAR(marks.stop_line.distance_m, 0.50, 0.015);
  EXPECT_NEAR(marks.crosswalk.distance_m, 0.90, 0.015);
}

TEST(WhiteMarkings, TwoRegularStripesAreACrosswalkNotAStopLine)
{
  // A crosswalk seen from afar shows only its first stripes.
  auto image = lane_with_lines();
  paint_ground(image, 1.20, 0.05, -0.14, 0.14);
  paint_ground(image, 1.31, 0.05, -0.14, 0.14);
  const auto marks = observe_course_markings(image, downward_camera(), white());
  EXPECT_TRUE(marks.valid);
  EXPECT_FALSE(marks.stop_line.observed);
  ASSERT_TRUE(marks.crosswalk.observed);
  EXPECT_NEAR(marks.crosswalk.distance_m, 1.20, 0.015);
}

TEST(WhiteMarkings, StripesWithAHoleWhereSomethingStandsOnThemAreStillACrosswalk)
{
  // The Basic crossing's occupant hides the middle of the stripes behind it.
  auto image = lane_with_lines();
  for (const double near : {0.90, 1.01, 1.12}) {
    paint_ground(image, near, 0.05, -0.14, 0.14);
  }
  paint_ground(image, 0.99, 0.30, -0.08, 0.08, ASPHALT);
  const auto marks = observe_course_markings(image, downward_camera(), white());
  ASSERT_TRUE(marks.crosswalk.observed);
  EXPECT_NEAR(marks.crosswalk.distance_m, 0.90, 0.015);
  EXPECT_FALSE(marks.stop_line.observed);
}

TEST(WhiteMarkings, ABarBesideOtherChunkyWhiteIsNotAStopLine)
{
  // Everything but a remnant of the neighbouring stripe is hidden: the bar must not pass for a
  // stop line, because that would send the mission back to the stop line it already left.
  auto image = lane_with_lines();
  paint_ground(image, 0.89, 0.05, 0.02, 0.14);
  paint_ground(image, 1.00, 0.05, -0.14, 0.14);
  const auto marks = observe_course_markings(image, downward_camera(), white());
  EXPECT_TRUE(marks.valid);
  EXPECT_FALSE(marks.stop_line.observed);
}

TEST(WhiteMarkings, UnevenStripesAreNotACrosswalk)
{
  auto image = lane_with_lines();
  for (const double near : {0.60, 0.68, 0.84}) {
    paint_ground(image, near, 0.04, -0.14, 0.14);
  }
  const auto marks = observe_course_markings(image, downward_camera(), white());
  EXPECT_FALSE(marks.crosswalk.observed);
  EXPECT_FALSE(marks.stop_line.observed);
}

TEST(WhiteMarkings, PlainLaneLinesAndADashedCentreLineAreNoEvent)
{
  auto image = lane_with_lines();
  for (double near = 0.30; near < 1.30; near += 0.16) {
    paint_ground(image, near, 0.08, -0.01, 0.01);
  }
  const auto marks = observe_course_markings(image, downward_camera(), white());
  EXPECT_TRUE(marks.valid);
  EXPECT_FALSE(marks.stop_line.observed);
  EXPECT_FALSE(marks.crosswalk.observed);
  EXPECT_FALSE(marks.finish.observed);
}

TEST(WhiteMarkings, WhiteThatDoesNotSpanMostOfTheLaneIsNoEvent)
{
  // 75 % of the 0.35 m lane is 0.26 m: a 0.20 m patch, a 0.14 m patch and a bar touching one line.
  for (const auto & [lo, hi] : {std::pair{-0.10, 0.10}, std::pair{-0.07, 0.07}, std::pair{-0.14, 0.05}}) {
    auto image = lane_with_lines();
    paint_ground(image, 0.80, 0.06, lo, hi);
    const auto marks = observe_course_markings(image, downward_camera(), white());
    EXPECT_TRUE(marks.valid);
    EXPECT_FALSE(marks.stop_line.observed) << lo << " to " << hi;
    EXPECT_FALSE(marks.crosswalk.observed);
  }
}

TEST(WhiteMarkings, AGlareBlobIsNoEvent)
{
  auto image = lane_with_lines();
  // A wide bright ellipse: wide enough in its middle rows to look like a bar, but round.
  const cv::Point centre(300, static_cast<int>(600 - 300 * 0.85));
  cv::ellipse(image, centre, cv::Size(48, 33), 0, 0, 360, cv::Scalar(250, 250, 250), cv::FILLED);
  const auto marks = observe_course_markings(image, downward_camera(), white());
  EXPECT_TRUE(marks.valid);
  EXPECT_FALSE(marks.stop_line.observed);
  EXPECT_FALSE(marks.crosswalk.observed);
}

TEST(WhiteMarkings, ADeepWhiteAreaIsNotAStopLine)
{
  auto image = lane_with_lines();
  paint_ground(image, 0.70, 0.25, -0.14, 0.14);
  EXPECT_FALSE(observe_course_markings(image, downward_camera(), white()).stop_line.observed);
}

TEST(WhiteMarkings, ALoneBarAtTheFarEdgeOfTheViewIsNotCalledAStopLine)
{
  // The next stripe of a crosswalk could be just beyond the grid, so the view cannot tell yet.
  auto image = lane_with_lines();
  paint_ground(image, 1.42, 0.05, -0.14, 0.14);
  const auto marks = observe_course_markings(image, downward_camera(), white());
  EXPECT_TRUE(marks.valid);
  EXPECT_FALSE(marks.stop_line.observed);
}

TEST(WhiteMarkings, AMarkAlreadyUnderTheNearEdgeOfTheViewIsNotReported)
{
  auto image = lane_with_lines();
  paint_ground(image, 0.30, 0.15, -0.14, 0.14);
  EXPECT_FALSE(observe_course_markings(image, downward_camera(), white()).stop_line.observed);
}

TEST(WhiteMarkings, ATiltedStopLineReportsItsHeading)
{
  auto image = lane_with_lines();
  // Rotate the near edge by about 0.1 rad across the bar: 2.8 cm over 0.28 m.
  const std::vector<cv::Point> polygon = {
    {342, 600 - 240}, {258, 600 - 240 - 8}, {258, 600 - 240 - 8 - 18}, {342, 600 - 240 - 18}};
  cv::fillConvexPoly(image, polygon, WHITE_PAINT);
  const auto marks = observe_course_markings(image, downward_camera(), white());
  ASSERT_TRUE(marks.stop_line.observed);
  EXPECT_NEAR(std::abs(marks.stop_line.yaw_rad), 0.095, 0.04);
}

TEST(WhiteMarkings, FinishStaysMagentaAndTheColourPaintIsNotAStopLineOrCrosswalk)
{
  auto image = lane_with_lines();
  paint_ground(image, 0.60, 0.06, -0.14, 0.14, cv::Scalar(210, 24, 10));
  paint_ground(image, 0.85, 0.06, -0.14, 0.14, cv::Scalar(20, 174, 25));
  paint_ground(image, 1.10, 0.06, -0.14, 0.14, cv::Scalar(180, 18, 170));
  const auto marks = observe_course_markings(image, downward_camera(), white());
  EXPECT_FALSE(marks.stop_line.observed);
  EXPECT_FALSE(marks.crosswalk.observed);
  ASSERT_TRUE(marks.finish.observed);
  EXPECT_NEAR(marks.finish.distance_m, 1.10, 0.015);
}

TEST(WhiteMarkings, ColourModeDoesNotSeeWhitePaintAndIsUnchanged)
{
  auto image = lane_with_lines();
  paint_ground(image, 0.80, 0.06, -0.14, 0.14);
  for (const double near : {1.00, 1.11, 1.22}) {
    paint_ground(image, near, 0.05, -0.14, 0.14);
  }
  const auto marks = observe_course_markings(image, downward_camera());
  EXPECT_TRUE(marks.valid);
  EXPECT_FALSE(marks.stop_line.observed);
  EXPECT_FALSE(marks.crosswalk.observed);
  EXPECT_FALSE(marks.finish.observed);
  // Passing the colour option explicitly is the default.
  EXPECT_FALSE(observe_course_markings(image, downward_camera(), MarkOptions{}).stop_line.observed);
}

TEST(WhiteMarkings, TheWhiteLevelIsAnOption)
{
  auto image = lane_with_lines();
  paint_ground(image, 0.80, 0.06, -0.14, 0.14, cv::Scalar(170, 170, 170));
  auto options = white();
  EXPECT_TRUE(observe_course_markings(image, downward_camera(), options).stop_line.observed);
  options.white_min_level = 200;
  EXPECT_FALSE(observe_course_markings(image, downward_camera(), options).stop_line.observed);
}

TEST(CourseOccupancy, DistinguishesClearReturnShadowAndUnobservedRegion)
{
  constexpr float pi = 3.14159265F;
  const float infinity = std::numeric_limits<float>::infinity();
  Scan scan{-pi, 2 * pi / 959, 0.05F, 12.0F, std::vector<float>(960, infinity)};
  const auto transform = camera_pair_scan_transform();
  const CourseMark marker{true, 0.53, 0.0, 0.0};

  EXPECT_EQ(observe_course_region(scan, transform, marker, 0.27, 0.35).coverage,
    Coverage::Clear);
  scan.ranges[480] = 0.55F;
  EXPECT_EQ(observe_course_region(scan, transform, marker, 0.27, 0.35).coverage,
    Coverage::Occupied);
  scan.ranges[480] = 0.12F;
  EXPECT_EQ(observe_course_region(scan, transform, marker, 0.27, 0.35).coverage,
    Coverage::Unknown);
  scan.ranges[480] = infinity;
  EXPECT_EQ(observe_course_region(scan, transform, CourseMark{}, 0.27, 0.35).coverage,
    Coverage::Unknown);
}

TEST(CourseOccupancy, BoundsTheOriginalTimeSkewInBothDirections)
{
  const Time scan{Time().set__sec(4)};
  EXPECT_TRUE(course_pair_matches(Time().set__sec(3).set__nanosec(900000000), scan, 0.10));
  EXPECT_TRUE(course_pair_matches(Time().set__sec(4).set__nanosec(100000000), scan, 0.10));
  EXPECT_FALSE(course_pair_matches(Time().set__sec(3).set__nanosec(899999999), scan, 0.10));
  EXPECT_FALSE(course_pair_matches(Time().set__sec(4).set__nanosec(100000001), scan, 0.10));
  EXPECT_FALSE(course_pair_matches(Time{}, scan, 0.10));
}
}  // namespace
}  // namespace uamc
