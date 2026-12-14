#include "gtest/gtest.h"

#include "bay_landmarks.hpp"
#include "observation_fixture.hpp"

namespace uamc::observation
{
namespace
{
cv::Mat painted_bay(
  const CameraGeometry & camera, double x, double y, double yaw, double height,
  bool end = true, bool occluded = false)
{
  cv::Mat image(kHeight, kWidth, CV_8UC3, cv::Scalar(55, 55, 55));
  const auto point = [&](double u, double v) {
      const auto [col, row] = project(camera, x + u * std::cos(yaw) - v * std::sin(yaw),
        y + u * std::sin(yaw) + v * std::cos(yaw), -height);
      return cv::Point(cvRound(col), cvRound(row));
    };
  const auto line = [&](double a, double b, double c, double d) {
      cv::line(image, point(a, b), point(c, d), cv::Scalar(245, 245, 245), 3);
    };
  line(-0.38, 0.18, 0.38, 0.18);
  line(-0.38, -0.18, occluded ? -0.22 : 0.38, -0.18);
  if (end) {line(-0.38, -0.18, -0.38, 0.18);}
  return image;
}

TEST(BayLandmarks, MeasuredCentreFollowsPaintAtTwoPosesAndAxleHeights)
{
  const CameraGeometry camera = sim_camera();
  const std::vector<BayLandmarkRoi> prior{{"bay", 1.28, 0.26, 0.0, 0.76, 0.36}};
  const auto first = measure_bay_landmarks(
    painted_bay(camera, 1.18, 0.24, 0.06, 0.052), camera, prior, 0.052);
  const auto second = measure_bay_landmarks(
    painted_bay(camera, 1.36, 0.31, -0.08, 0.042), camera, prior, 0.042);
  ASSERT_TRUE(first);
  ASSERT_TRUE(second);
  EXPECT_EQ(first->id, "bay");
  EXPECT_NEAR(first->ahead_m, 1.18, 0.04);
  EXPECT_NEAR(first->left_m, 0.24, 0.03);
  EXPECT_NEAR(second->ahead_m, 1.36, 0.04);
  EXPECT_NEAR(second->left_m, 0.31, 0.03);
  EXPECT_GT(second->ahead_m - first->ahead_m, 0.10);
  EXPECT_GE(first->variance_m2, 0.03 * 0.03);
}

TEST(BayLandmarks, RefusesMissingEndOcclusionCroppingAndCompetingIdentities)
{
  const CameraGeometry camera = sim_camera();
  const std::vector<BayLandmarkRoi> prior{{"bay", 1.25, 0.29, 0.0, 0.76, 0.36}};
  const auto image = painted_bay(camera, 1.25, 0.29, 0.0, 0.052);
  EXPECT_FALSE(measure_bay_landmarks(
      painted_bay(camera, 1.25, 0.29, 0.0, 0.052, false), camera, prior, 0.052));
  EXPECT_FALSE(measure_bay_landmarks(
      painted_bay(camera, 1.25, 0.29, 0.0, 0.052, true, true), camera, prior, 0.052));
  auto cropped_camera = camera;
  cropped_camera.calibration.cx -= 135;
  EXPECT_FALSE(measure_bay_landmarks(
      image.colRange(135, image.cols), cropped_camera, prior, 0.052));
  auto competing = prior;
  competing.push_back({"adjacent", 1.30, 0.31, 0.0, 0.76, 0.36});
  EXPECT_FALSE(measure_bay_landmarks(image, camera, competing, 0.052));
}

TEST(BayLandmarks, RefusesMissingCalibrationInvalidHeightAndABoxWithoutPaint)
{
  const CameraGeometry camera = sim_camera();
  const std::vector<BayLandmarkRoi> prior{{"bay", 1.25, 0.29, 0.0, 0.76, 0.36}};
  const auto image = painted_bay(camera, 1.25, 0.29, 0.0, 0.052);
  EXPECT_FALSE(measure_bay_landmarks({}, camera, prior, 0.052));
  EXPECT_FALSE(measure_bay_landmarks(image, std::nullopt, prior, 0.052));
  EXPECT_FALSE(measure_bay_landmarks(image, camera, prior, -0.052));
  cv::Mat box(kHeight, kWidth, CV_8UC3, cv::Scalar(55, 55, 55));
  cv::rectangle(box, cv::Rect(160, 170, 70, 50), cv::Scalar(245, 245, 245), cv::FILLED);
  EXPECT_FALSE(measure_bay_landmarks(box, camera, prior, 0.052));
}
}  // namespace
}  // namespace uamc::observation
