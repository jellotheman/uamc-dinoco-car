// The relay's core: odometry is re-based to its first sample, so odom starts at the identity.
#include <gtest/gtest.h>

#include <cmath>

#include <functional>
#include <stdexcept>
#include <vector>

#include "odom_error.hpp"
#include "odom_rebaser.hpp"

using uamc::bringup::OdometrySample;
using uamc::bringup::OdomDeadReckoner;
using uamc::bringup::OdomErrorParameters;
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

namespace
{

OdometrySample moving(double speed, double yaw_rate)
{
  OdometrySample sample;
  sample.twist = {speed, 0.0, 0.0, 0.0, 0.0, yaw_rate};
  return sample;
}

// Runs the dead reckoner for `seconds` at 100 Hz on a constant measured twist.
OdometrySample run(OdomErrorParameters parameters, double speed, double yaw_rate, double seconds)
{
  OdomDeadReckoner reckoner(parameters);
  OdometrySample last = reckoner.step(moving(speed, yaw_rate), 0.0);
  const int steps = static_cast<int>(std::lround(seconds * 100.0));
  for (int i = 1; i <= steps; ++i) {
    last = reckoner.step(moving(speed, yaw_rate), i * 0.01);
  }
  return last;
}

}  // namespace

TEST(OdomError, NoErrorIsInactiveAndAnyOptionActivatesIt)
{
  OdomErrorParameters parameters;
  EXPECT_FALSE(parameters.active());
  for (auto set : std::vector<std::function<void(OdomErrorParameters &)>>{
      [](auto & p) {p.speed_scale = 0.9;},
      [](auto & p) {p.curvature_speed_shortfall = 0.13;},
      [](auto & p) {p.yaw_rate_scale = 0.935;},
      [](auto & p) {p.yaw_rate_bias_rps = 0.002;}})
  {
    OdomErrorParameters changed;
    set(changed);
    EXPECT_TRUE(changed.active());
  }
}

TEST(OdomError, TheFirstSampleIsTheIdentity)
{
  OdomErrorParameters parameters;
  parameters.speed_scale = 0.87;
  OdomDeadReckoner reckoner(parameters);
  const auto first = reckoner.step(moving(0.2, 0.0), 5.0);
  EXPECT_DOUBLE_EQ(first.x, 0.0);
  EXPECT_DOUBLE_EQ(first.y, 0.0);
  EXPECT_DOUBLE_EQ(first.yaw, 0.0);
}

TEST(OdomError, ASpeedScaleOfPoint87GivesEightySevenPercentOfTheDistanceOver10s)
{
  OdomErrorParameters parameters;
  parameters.speed_scale = 0.87;
  const auto end = run(parameters, 0.2, 0.0, 10.0);
  EXPECT_NEAR(end.x, 0.87 * 0.2 * 10.0, 1e-9);
  EXPECT_NEAR(end.y, 0.0, 1e-12);
  EXPECT_NEAR(end.twist[0], 0.174, 1e-12);
}

TEST(OdomError, TheCurvatureShortfallActsInTurnsAndNotOnStraights)
{
  OdomErrorParameters parameters;
  parameters.curvature_speed_shortfall = 0.13;
  // Straight: exact.
  EXPECT_NEAR(run(parameters, 0.2, 0.0, 1.0).twist[0], 0.2, 1e-12);
  // Curvature 1 / 2.439 m = 0.410 per metre-gain unit: at saturation the speed is 87 %.
  const double saturated = 1.0 / 0.410;
  EXPECT_NEAR(run(parameters, 0.2, 0.2 * saturated, 1.0).twist[0], 0.2 * 0.87, 1e-12);
  // Beyond saturation it stays at 87 %, in either turn direction.
  EXPECT_NEAR(run(parameters, 0.2, -0.2 * 3.0 * saturated, 1.0).twist[0], 0.2 * 0.87, 1e-12);
  // Halfway to saturation, half the shortfall.
  EXPECT_NEAR(run(parameters, 0.2, 0.2 * 0.5 * saturated, 1.0).twist[0], 0.2 * (1.0 - 0.065), 1e-12);
}

TEST(OdomError, AYawRateScaleChangesTheIntegratedHeading)
{
  OdomErrorParameters parameters;
  parameters.yaw_rate_scale = 0.935;
  const auto end = run(parameters, 0.0, 0.2, 10.0);
  EXPECT_NEAR(end.yaw, 0.935 * 0.2 * 10.0, 1e-9);
  EXPECT_NEAR(end.twist[5], 0.935 * 0.2, 1e-12);
}

TEST(OdomError, AYawBiasIntegratesToTheExpectedHeadingError)
{
  OdomErrorParameters parameters;
  parameters.yaw_rate_bias_rps = 0.002;
  const auto end = run(parameters, 0.2, 0.0, 10.0);
  EXPECT_NEAR(end.yaw, 0.02, 1e-9);
  // The heading error bends a straight run: the lateral drift is about v * bias * t^2 / 2.
  EXPECT_NEAR(end.y, 0.2 * 0.002 * 100.0 / 2.0, 1e-4);
}

TEST(OdomError, TheIntegratedPoseFollowsTheArcOfTheErroredTwist)
{
  OdomErrorParameters parameters;
  parameters.speed_scale = 0.9;
  // A quarter circle of radius 1 m measured; at 0.9 the car covers 90 % of the arc.
  const double speed = 0.5;
  const double rate = 0.5;
  const double seconds = 3.14;  // a whole number of 10 ms steps, close to a quarter turn
  const auto end = run(parameters, speed, rate, seconds);
  EXPECT_NEAR(end.yaw, rate * seconds, 1e-9);
  const double radius = 0.9 * speed / rate;
  EXPECT_NEAR(end.x, radius * std::sin(rate * seconds), 1e-3);
  EXPECT_NEAR(end.y, radius * (1.0 - std::cos(rate * seconds)), 1e-3);
}

TEST(OdomError, AnUnchangedOrBackwardsStampDoesNotAdvanceThePose)
{
  OdomErrorParameters parameters;
  parameters.speed_scale = 0.9;
  OdomDeadReckoner reckoner(parameters);
  reckoner.step(moving(1.0, 0.0), 1.0);
  const auto same = reckoner.step(moving(1.0, 0.0), 1.0);
  const auto back = reckoner.step(moving(1.0, 0.0), 0.5);
  EXPECT_DOUBLE_EQ(same.x, 0.0);
  EXPECT_DOUBLE_EQ(back.x, 0.0);
  EXPECT_NEAR(reckoner.step(moving(1.0, 0.0), 2.0).x, 0.9, 1e-12);
}

TEST(OdomError, InvalidParametersAreRejected)
{
  const std::vector<std::function<void(OdomErrorParameters &)>> bad{
    [](auto & p) {p.speed_scale = 0.0;},
    [](auto & p) {p.speed_scale = std::nan("");},
    [](auto & p) {p.yaw_rate_scale = -1.0;},
    [](auto & p) {p.yaw_rate_bias_rps = INFINITY;},
    [](auto & p) {p.curvature_speed_shortfall = 1.0;},
    [](auto & p) {p.curvature_speed_shortfall = -0.1;},
    [](auto & p) {p.shortfall_curvature_gain = -1.0;}};
  for (const auto & set : bad) {
    OdomErrorParameters parameters;
    set(parameters);
    EXPECT_THROW(OdomDeadReckoner{parameters}, std::invalid_argument);
  }
}
