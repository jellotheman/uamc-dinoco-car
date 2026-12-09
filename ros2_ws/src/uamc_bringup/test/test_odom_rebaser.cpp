// The relay's core: odometry is re-based to its first sample, so odom starts at the identity.
#include <gtest/gtest.h>

#include <cmath>

#include "odom_rebaser.hpp"

using uamc::bringup::OdometrySample;
using uamc::bringup::OdomRebaser;

namespace
{

OdometrySample at(double x, double y, double yaw)
{
  OdometrySample sample;
  sample.x = x;
  sample.y = y;
  sample.yaw = yaw;
  return sample;
}

}  // namespace

TEST(OdomRebaser, FirstSampleIsTheIdentity)
{
  OdomRebaser rebaser;
  EXPECT_FALSE(rebaser.has_origin());
  const auto first = rebaser.rebase(at(3.0, -2.0, 1.2));
  EXPECT_TRUE(rebaser.has_origin());
  EXPECT_NEAR(first.x, 0.0, 1e-12);
  EXPECT_NEAR(first.y, 0.0, 1e-12);
  EXPECT_NEAR(first.yaw, 0.0, 1e-12);
}

TEST(OdomRebaser, TranslationOnlyWhenOriginIsUnrotated)
{
  OdomRebaser rebaser;
  rebaser.rebase(at(1.0, 2.0, 0.0));
  const auto next = rebaser.rebase(at(1.5, 1.0, 0.3));
  EXPECT_NEAR(next.x, 0.5, 1e-12);
  EXPECT_NEAR(next.y, -1.0, 1e-12);
  EXPECT_NEAR(next.yaw, 0.3, 1e-12);
}

TEST(OdomRebaser, PoseIsExpressedInTheOriginFrame)
{
  // Origin faces +y. Driving 1 m along +y in the reference is 1 m forward in odom.
  OdomRebaser rebaser;
  rebaser.rebase(at(5.0, 5.0, M_PI / 2));
  const auto forward = rebaser.rebase(at(5.0, 6.0, M_PI / 2));
  EXPECT_NEAR(forward.x, 1.0, 1e-12);
  EXPECT_NEAR(forward.y, 0.0, 1e-12);
  EXPECT_NEAR(forward.yaw, 0.0, 1e-12);
  // 1 m along -x in the reference is 1 m to the left (+y) of a car facing +y.
  const auto left = rebaser.rebase(at(4.0, 5.0, M_PI));
  EXPECT_NEAR(left.x, 0.0, 1e-12);
  EXPECT_NEAR(left.y, 1.0, 1e-12);
  EXPECT_NEAR(left.yaw, M_PI / 2, 1e-12);
}

TEST(OdomRebaser, YawComposesAcrossTheWrap)
{
  OdomRebaser rebaser;
  rebaser.rebase(at(0.0, 0.0, 3.0));
  const auto next = rebaser.rebase(at(0.0, 0.0, -3.0));
  // -3.0 is 2*pi - 6.0 = 0.283 rad further round than 3.0, not 6 rad back.
  EXPECT_NEAR(next.yaw, 2.0 * M_PI - 6.0, 1e-12);
}

TEST(OdomRebaser, TwistAndCovariancePassThrough)
{
  OdomRebaser rebaser;
  rebaser.rebase(at(1.0, 1.0, 0.7));
  auto sample = at(2.0, 1.0, 0.9);
  sample.twist = {0.2, 0.01, 0.0, 0.0, 0.0, -0.4};
  sample.pose_covariance[0] = 0.5;
  sample.pose_covariance[35] = 0.25;
  sample.twist_covariance[7] = 0.125;
  const auto out = rebaser.rebase(sample);
  EXPECT_EQ(out.twist, sample.twist);
  EXPECT_EQ(out.pose_covariance, sample.pose_covariance);
  EXPECT_EQ(out.twist_covariance, sample.twist_covariance);
}

TEST(OdomRebaser, OriginIsNotReplacedByLaterSamples)
{
  OdomRebaser rebaser;
  rebaser.rebase(at(1.0, 0.0, 0.0));
  rebaser.rebase(at(2.0, 0.0, 0.0));
  const auto third = rebaser.rebase(at(3.0, 0.0, 0.0));
  EXPECT_NEAR(third.x, 2.0, 1e-12);
}

TEST(OdomRebaser, YawFromQuaternionIgnoresRollAndPitchTilt)
{
  using uamc::bringup::yaw_from_quaternion;
  EXPECT_NEAR(yaw_from_quaternion(0, 0, 0, 1), 0.0, 1e-12);
  EXPECT_NEAR(yaw_from_quaternion(0, 0, std::sin(0.4), std::cos(0.4)), 0.8, 1e-12);
  // A pure 0.1 rad pitch carries no yaw.
  EXPECT_NEAR(yaw_from_quaternion(0, std::sin(0.05), 0, std::cos(0.05)), 0.0, 1e-12);
}
