#include "uamc_assessment/angle.hpp"

#include <cmath>

#include "gtest/gtest.h"

namespace
{
using uamc_assessment::PI;
using uamc_assessment::wrap_angle;
using uamc_assessment::yaw_from_quaternion;

TEST(Angle, WrapsIntoMinusPiExclusiveToPiInclusive)
{
  EXPECT_NEAR(wrap_angle(0.0), 0.0, 1e-12);
  EXPECT_NEAR(wrap_angle(3.0 * PI / 2.0), -PI / 2.0, 1e-12);
  EXPECT_NEAR(wrap_angle(-3.0 * PI / 2.0), PI / 2.0, 1e-12);
  EXPECT_NEAR(wrap_angle(7.0 * PI), PI, 1e-12);
  EXPECT_NEAR(wrap_angle(PI), PI, 1e-12);
  EXPECT_NEAR(wrap_angle(-PI), PI, 1e-12);
  EXPECT_NEAR(wrap_angle(-20.0 * PI - 0.25), -0.25, 1e-9);
}

TEST(Angle, YawFromQuaternionIgnoresRollAndPitchTilt)
{
  EXPECT_NEAR(yaw_from_quaternion(0, 0, 0, 1), 0.0, 1e-12);
  EXPECT_NEAR(yaw_from_quaternion(0, 0, std::sin(0.4), std::cos(0.4)), 0.8, 1e-12);
  EXPECT_NEAR(yaw_from_quaternion(0, std::sin(0.05), 0, std::cos(0.05)), 0.0, 1e-12);
}
}  // namespace
