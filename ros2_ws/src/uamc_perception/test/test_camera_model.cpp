#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"

#include "camera_model.hpp"
#include "course_observations.hpp"

namespace uamc
{
namespace
{
// Camera 1 m above the ground looking straight down, image x along -left and image y along
// -forward: a ground point (forward f, left l) is at camera (-l, -f, 1).
tf2::Transform downward()
{
  return tf2::Transform(tf2::Matrix3x3(0, -1, 0, -1, 0, 0, 0, 0, -1), tf2::Vector3(0, 0, 1));
}

GroundProjection with_distortion(std::vector<double> distortion)
{
  GroundProjection projection{downward(), 300.0, 310.0, 320.0, 600.0, 0.0};
  projection.distortion = std::move(distortion);
  return projection;
}

// Independent oracle: OpenCV projects the ground point's camera-frame coordinates.
cv::Point2d opencv_pixel(
  double forward, double left, const GroundProjection & p, const std::vector<double> & distortion)
{
  const cv::Matx33d k(p.fx, 0, p.cx, 0, p.fy, p.cy, 0, 0, 1);
  std::vector<cv::Point3d> camera{{-left, -forward, 1.0}};
  std::vector<cv::Point2d> image;
  cv::projectPoints(camera, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), k, distortion, image);
  return image.front();
}

const CameraCalibration T9_CAMERA{464.1736, 462.2791, 324.2928, 221.4982,
  {-0.0092263, -0.0992475, -0.0022595, 0.0025394, 0.0}};

// The pre-guard expression, retained here to check the exact bits on the valid branch.
void expect_original_pixel(const CameraCalibration & model, double x, double y, double z)
{
  const double nx = x / z;
  const double ny = y / z;
  double dx = nx;
  double dy = ny;
  if (!model.distortion.empty()) {
    const auto & d = model.distortion;
    const double s = nx * nx + ny * ny;
    const double radial = 1.0 + d[0] * s + d[1] * (s * s);
    dx = nx * radial + 2.0 * d[2] * nx * ny + d[3] * (s + 2.0 * nx * nx);
    dy = ny * radial + d[2] * (s + 2.0 * ny * ny) + 2.0 * d[3] * nx * ny;
  }
  const double u = model.fx * dx + model.cx;
  const double v = model.fy * dy + model.cy;
  const auto pixel = project_to_pixel(model, x, y, z);
  ASSERT_TRUE(pixel);
  EXPECT_EQ(std::memcmp(&pixel->first, &u, sizeof(u)), 0);
  EXPECT_EQ(std::memcmp(&pixel->second, &v, sizeof(v)), 0);
}

sensor_msgs::msg::CameraInfo info(
  const std::string & model, const std::vector<double> & d)
{
  sensor_msgs::msg::CameraInfo message;
  message.width = 640;
  message.height = 480;
  message.distortion_model = model;
  message.d = d;
  message.k = {500.0, 0.0, 321.0, 0.0, 510.0, 241.0, 0.0, 0.0, 1.0};
  message.p = {480.0, 0.0, 300.0, 0.0, 0.0, 470.0, 200.0, 0.0, 0.0, 0.0, 1.0, 0.0};
  return message;
}

TEST(GroundProjectionDistortion, KnownGroundLineLandsOnHandComputedPixels)
{
  // k1 -0.3, k2 0.1, no tangential. Ground line forward 0.5 m: normalized y = -0.5 so
  // r2 = 0.25 and radial = 1 - 0.075 + 0.00625 = 0.93125. At left 0 the pixel is
  // (320, 600 - 310 * 0.5 * 0.93125) = (320, 455.66), against (320, 445) without distortion.
  const auto projection = with_distortion({-0.3, 0.1, 0.0, 0.0, 0.0});
  cv::Mat image(720, 640, CV_8UC1);
  const auto pixel = projection.pixel(image, 0.5, 0.0);
  ASSERT_TRUE(pixel);
  EXPECT_EQ(*pixel, cv::Point(320, 456));
  const auto flat = with_distortion({});
  EXPECT_EQ(*flat.pixel(image, 0.5, 0.0), cv::Point(320, 445));
  // Left 0.2 on the same line: xn = -0.2, yn = -0.5, r2 = 0.29, r4 = 0.0841,
  // radial = 1 - 0.087 + 0.00841 = 0.92141: col = 320 + 300 * -0.2 * 0.92141 = 264.71.
  const auto offset = projection.pixel(image, 0.5, 0.2);
  ASSERT_TRUE(offset);
  EXPECT_EQ(*offset, cv::Point(265, 600 - static_cast<int>(std::lround(310 * 0.5 * 0.92141))));
}

TEST(GroundProjectionDistortion, PlumbBobMatchesOpenCvProjectPoints)
{
  const std::vector<double> d{-0.31, 0.12, 0.0011, -0.0007, -0.02};
  const auto projection = with_distortion(d);
  cv::Mat image(720, 640, CV_8UC1);
  int compared = 0;
  for (double forward = 0.35; forward <= 1.0; forward += 0.025) {
    for (double left = -0.65; left <= 0.65; left += 0.05) {
      const auto pixel = projection.pixel(image, forward, left);
      const auto expected = opencv_pixel(forward, left, projection, d);
      const bool inside = expected.x > -0.5 && expected.x < 639.5 &&
        expected.y > -0.5 && expected.y < 719.5;
      ASSERT_EQ(static_cast<bool>(pixel), inside) << forward << " " << left;
      if (pixel) {
        EXPECT_EQ(pixel->x, std::lround(expected.x));
        EXPECT_EQ(pixel->y, std::lround(expected.y));
        ++compared;
      }
    }
  }
  EXPECT_GT(compared, 200);
}

TEST(GroundProjectionDistortion, FourTermPlumbBobAndRationalMatchOpenCv)
{
  cv::Mat image(720, 640, CV_8UC1);
  for (const auto & d : std::vector<std::vector<double>>{
      {-0.25, 0.08, 0.001, 0.002},
      {-0.3, 0.1, 0.001, -0.001, 0.01, 0.2, -0.05, 0.01}})
  {
    const auto projection = with_distortion(d);
    for (double forward = 0.4; forward <= 0.9; forward += 0.1) {
      for (double left = -0.4; left <= 0.4; left += 0.1) {
        const auto pixel = projection.pixel(image, forward, left);
        const auto expected = opencv_pixel(forward, left, projection, d);
        ASSERT_TRUE(pixel);
        EXPECT_EQ(pixel->x, std::lround(expected.x));
        EXPECT_EQ(pixel->y, std::lround(expected.y));
      }
    }
  }
}

TEST(GroundProjectionDistortion, EmptyOrZeroDistortionIsTheOriginalPinholeProjection)
{
  cv::Mat image(720, 640, CV_8UC1);
  const GroundProjection original{downward(), 300.0, 310.0, 320.0, 600.0, 0.0};
  const auto zeros = with_distortion({0.0, 0.0, 0.0, 0.0, 0.0});
  for (double forward = 0.05; forward <= 1.5; forward += 0.013) {
    for (double left = -1.0; left <= 1.0; left += 0.011) {
      // The pre-distortion code, written out.
      const auto camera = original.camera_from_body * tf2::Vector3(forward, left, 0.0);
      const double col = 300.0 * camera.x() / camera.z() + 320.0;
      const double row = 310.0 * camera.y() / camera.z() + 600.0;
      const bool inside = camera.z() > 0.01 && col > -0.5 && col < 639.5 &&
        row > -0.5 && row < 719.5;
      const auto a = original.pixel(image, forward, left);
      const auto b = zeros.pixel(image, forward, left);
      ASSERT_EQ(static_cast<bool>(a), inside);
      if (a) {
        EXPECT_EQ(*a, cv::Point(static_cast<int>(std::lround(col)), static_cast<int>(std::lround(row))));
        // Explicit zeros take the distortion path, whose arithmetic differs in the last bit,
        // so a pixel on a rounding boundary may move by one. The node never gets there: it
        // passes an empty vector for zero D (CameraCalibration test above).
        ASSERT_TRUE(b);
        EXPECT_LE(std::abs(a->x - b->x), 1);
        EXPECT_LE(std::abs(a->y - b->y), 1);
      }
    }
  }
}

TEST(CameraCalibration, ZeroDistortionUsesProjectionMatrixAsBefore)
{
  for (const auto & d : std::vector<std::vector<double>>{
      {}, {0, 0, 0, 0, 0}, {1e-9, 0, 0, 0, -1e-9}})
  {
    const auto result = read_camera_calibration(info("plumb_bob", d));
    ASSERT_TRUE(result.calibration) << result.reason;
    EXPECT_EQ(result.calibration->fx, 480.0);
    EXPECT_EQ(result.calibration->fy, 470.0);
    EXPECT_EQ(result.calibration->cx, 300.0);
    EXPECT_EQ(result.calibration->cy, 200.0);
    EXPECT_TRUE(result.calibration->distortion.empty());
  }
  // The model name is not consulted while D is zero (the simulator's camera).
  EXPECT_TRUE(read_camera_calibration(info("", {})).calibration);
}

TEST(CameraCalibration, NonZeroDistortionUsesCameraMatrixAndKeepsCoefficients)
{
  const std::vector<double> d{-0.3, 0.1, 0.001, -0.002, 0.0};
  const auto result = read_camera_calibration(info("plumb_bob", d));
  ASSERT_TRUE(result.calibration) << result.reason;
  EXPECT_EQ(result.calibration->fx, 500.0);
  EXPECT_EQ(result.calibration->fy, 510.0);
  EXPECT_EQ(result.calibration->cx, 321.0);
  EXPECT_EQ(result.calibration->cy, 241.0);
  EXPECT_EQ(result.calibration->distortion, d);
  EXPECT_TRUE(read_camera_calibration(info("plumb_bob", {-0.3, 0.1, 0.001, -0.002})).calibration);
  EXPECT_TRUE(read_camera_calibration(
      info("rational_polynomial", {-0.3, 0.1, 0, 0, 0, 0.1, 0, 0})).calibration);
}

TEST(CameraCalibration, RejectsUnsupportedOrMalformedDistortion)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<std::vector<double>> plumb_bad{
    {-0.3}, {-0.3, 0.1, 0, 0, 0, 0}, {-0.3, 0.1, 0, 0, 0, 0, 0, 0, 0}, {nan, 0, 0, 0, 0}};
  for (const auto & d : plumb_bad) {
    const auto result = read_camera_calibration(info("plumb_bob", d));
    EXPECT_FALSE(result.calibration);
    EXPECT_FALSE(result.reason.empty());
  }
  EXPECT_FALSE(read_camera_calibration(info("equidistant", {-0.3, 0.1, 0, 0})).calibration);
  EXPECT_FALSE(read_camera_calibration(info("", {-0.3, 0.1, 0, 0, 0})).calibration);
  EXPECT_FALSE(read_camera_calibration(info("rational_polynomial", {-0.3, 0.1, 0, 0, 0})).calibration);
  EXPECT_NE(read_camera_calibration(info("equidistant", {-0.3, 0.1, 0, 0})).reason.find("equidistant"),
    std::string::npos);
}

TEST(CameraCalibration, RejectsBadIntrinsics)
{
  // Zero distortion: the projection matrix must be valid, as before.
  auto zero = info("plumb_bob", {});
  zero.p[0] = 0.0;
  EXPECT_FALSE(read_camera_calibration(zero).calibration);
  zero = info("plumb_bob", {});
  zero.p[2] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(read_camera_calibration(zero).calibration);
  // Distortion: the camera matrix must be valid.
  auto bent = info("plumb_bob", {-0.3, 0.1, 0, 0, 0});
  bent.k[4] = -1.0;
  EXPECT_FALSE(read_camera_calibration(bent).calibration);
  bent = info("plumb_bob", {-0.3, 0.1, 0, 0, 0});
  bent.k[2] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(read_camera_calibration(bent).calibration);
  // A projection matrix that is all zeros (an uncalibrated driver) is not accepted either.
  bent = info("plumb_bob", {-0.3, 0.1, 0, 0, 0});
  bent.k = {};
  EXPECT_FALSE(read_camera_calibration(bent).calibration);
  EXPECT_FALSE(read_camera_calibration(sensor_msgs::msg::CameraInfo()).calibration);
}
}  // namespace
// T8f-a: one lens model. The forward projection (lane projection) and the back-projection
// (observation range, offline evaluation) are inverses of each other, with and without distortion.
TEST(CameraModel, ProjectionAndTheRayOfAPixelAreInverses)
{
  for (const std::vector<double> & distortion : {std::vector<double>{},
      std::vector<double>{-0.30, 0.12, 0.001, -0.002, -0.02}})
  {
    const CameraCalibration model{300.0, 310.0, 320.0, 240.0, distortion};
    for (const auto & point : {std::array<double, 3>{0.2, -0.1, 1.0}, {-0.4, 0.3, 0.8},
        {0.0, 0.0, 2.0}})
    {
      const auto pixel = project_to_pixel(model, point[0], point[1], point[2]);
      ASSERT_TRUE(pixel.has_value());
      double x = 0.0;
      double y = 0.0;
      ASSERT_TRUE(pixel_ray(model, pixel->first, pixel->second, x, y));
      EXPECT_NEAR(x, point[0] / point[2], 1e-5);
      EXPECT_NEAR(y, point[1] / point[2], 1e-5);
    }
  }
}

TEST(CameraModel, T9FoldbackCannotAliasAVisibleGroundPixel)
{
  // base_link -> camera optical: 0.235 m ahead, 0.205 m above the floor, 0.30 rad down.
  const double c = std::cos(0.30);
  const double s = std::sin(0.30);
  const tf2::Matrix3x3 rotation(0, -1, 0, -s, 0, -c, c, 0, -s);
  const auto & model = T9_CAMERA;
  const GroundProjection ground{
    tf2::Transform(rotation, rotation * tf2::Vector3(-0.235, 0, -0.163)),
    model.fx, model.fy, model.cx, model.cy, 0.042, model.distortion};
  const cv::Mat image(480, 640, CV_8UC1);
  for (const double left : {-0.245, 0.235}) {
    const auto ray = ground.camera_from_body * tf2::Vector3(0.375, left, -0.042);
    const cv::Matx33d k(model.fx, 0, model.cx, 0, model.fy, model.cy, 0, 0, 1);
    std::vector<cv::Point2d> alias;
    cv::projectPoints(std::vector<cv::Point3d>{{ray.x(), ray.y(), ray.z()}},
      cv::Vec3d(), cv::Vec3d(), k, model.distortion, alias);
    ASSERT_TRUE(cv::Rect2d(0, 0, 640, 480).contains(alias.front()));
    double nx, ny;
    ASSERT_TRUE(pixel_ray(model, alias.front().x, alias.front().y, nx, ny));
    EXPECT_LT(nx * nx + ny * ny, 1.3919);  // OpenCV inverts to the inner branch, not this ray.
    EXPECT_FALSE(project_to_pixel(model, ray.x(), ray.y(), ray.z()));
    EXPECT_FALSE(ground.pixel(image, 0.375, left));
  }
}

TEST(CameraModel, RejectsRadialBranchAfterTheDerivativeBecomesPositiveAgain)
{
  auto model = T9_CAMERA;
  // At r=1.6, N>0 and dr_d/dr>0, but the derivative is negative at r^2=2.
  model.distortion = {0.0, -0.35, 0.0, 0.0, 0.10};
  EXPECT_FALSE(project_to_pixel(model, 1.6, 0.0, 1.0));
  EXPECT_TRUE(project_to_pixel(model, 0.8, 0.0, 1.0));

  // A shallow positive minimum must still pass. Q(s) = (1-s)^2 + 0.01*s^2.
  model.distortion = {-2.0 / 3.0, 1.01 / 5.0, 0.0, 0.0};
  EXPECT_TRUE(project_to_pixel(model, std::sqrt(2.0), 0.0, 1.0));
}

TEST(CameraModel, RejectsRationalFoldbackAndEarlierDenominatorPoles)
{
  auto model = T9_CAMERA;
  // r_d = r/(1+0.5*r^2) is decreasing at r=2 and maps inside the image.
  model.distortion = {0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0};
  EXPECT_FALSE(project_to_pixel(model, 2.0, 0.0, 1.0));
  EXPECT_TRUE(project_to_pixel(model, 0.5, 0.0, 1.0));

  // N = D = (1-16*r^2)(1-8*r^2). At r=0.5 everything is locally positive
  // but reaching it crosses two poles in the supplied rational model.
  model.distortion = {-24.0, 128.0, 0.0, 0.0, 0.0, -24.0, 128.0, 0.0};
  EXPECT_FALSE(project_to_pixel(model, 0.25, 0.0, 1.0));
  EXPECT_FALSE(project_to_pixel(model, 0.5, 0.0, 1.0));
  EXPECT_TRUE(project_to_pixel(model, 0.125, 0.0, 1.0));
}

TEST(CameraModel, T9CornersAndPinholeKeepOriginalPixels)
{
  const auto & model = T9_CAMERA;
  const cv::Matx33d k(model.fx, 0, model.cx, 0, model.fy, model.cy, 0, 0, 1);
  const std::vector<cv::Point2d> corners{{0, 0}, {639, 0}, {0, 479}, {639, 479}};
  std::vector<cv::Point2d> rays;
  cv::undistortPoints(corners, rays, k, model.distortion, cv::noArray(), cv::noArray(),
    cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-12));
  const GroundProjection ground{
    downward(), model.fx, model.fy, model.cx, model.cy, 0.0, model.distortion};
  const cv::Mat image(480, 640, CV_8UC1);
  for (size_t i = 0; i < corners.size(); ++i) {
    expect_original_pixel(model, rays[i].x, rays[i].y, 1.0);
    EXPECT_EQ(ground.pixel(image, -rays[i].y, -rays[i].x), cv::Point(corners[i]));
    double x, y;
    ASSERT_TRUE(pixel_ray(model, corners[i].x, corners[i].y, x, y));
    const auto pixel = project_to_pixel(model, x, y, 1.0);
    ASSERT_TRUE(pixel);
    // pixel_ray uses OpenCV's default five inverse iterations, not the converged corner ray.
    EXPECT_NEAR(pixel->first, corners[i].x, 1.0);
    EXPECT_NEAR(pixel->second, corners[i].y, 1.0);
  }

  const auto pinhole = read_camera_calibration(info("plumb_bob", {0, 0, 0, 0, 0}));
  ASSERT_TRUE(pinhole.calibration);
  for (const auto & point : {std::array<double, 3>{0.3, -0.2, 0.7}, {-1.7, 2.8, 0.5}}) {
    expect_original_pixel(*pinhole.calibration, point[0], point[1], point[2]);
  }
}

TEST(CameraModel, APointBehindTheLensHasNoPixelAndABadCalibrationNoRay)
{
  const CameraCalibration model{300.0, 310.0, 320.0, 240.0, {}};
  EXPECT_FALSE(project_to_pixel(model, 0.1, 0.1, 0.0).has_value());
  EXPECT_FALSE(project_to_pixel(model, 0.1, 0.1, -1.0).has_value());
  double x = 0.0;
  double y = 0.0;
  EXPECT_FALSE(pixel_ray(CameraCalibration{0.0, 310.0, 320.0, 240.0, {}}, 1.0, 1.0, x, y));
  EXPECT_FALSE(pixel_ray(model, std::nan(""), 1.0, x, y));
}

}  // namespace uamc
