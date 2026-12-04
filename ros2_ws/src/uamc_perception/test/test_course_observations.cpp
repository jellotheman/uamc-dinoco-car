#include <cmath>
#include <limits>

#include "gtest/gtest.h"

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
