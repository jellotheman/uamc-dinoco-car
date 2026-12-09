#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "uamc_mission/body_reference.hpp"
#include "uamc_mission/reference_adapter.hpp"

namespace uamc
{
namespace
{
constexpr double PI = 3.14159265358979323846;
constexpr std::int64_t SECOND = 1000000000;

const std::vector<BodyPoint> LANE{{0.35, 0.0}, {0.6, 0.05}, {1.0, 0.2}};

OdomFromBodyLookup fixed(OdomFromBody pose)
{
  return [pose](std::int64_t) {return std::optional<OdomFromBody>(pose);};
}

TEST(ReferenceAdapter, BodyFrameIsTheInputUnchanged)
{
  ReferenceAdapter adapter(ReferenceFrame::Body, 0.35, nullptr);
  const auto adapted = adapter.adapt(LANE, 5 * SECOND, 100 * SECOND);  // stale, still passed
  ASSERT_TRUE(adapted.path);
  const auto expected = body_reference(LANE, 5 * SECOND, [](const auto & p) -> const auto & {return p;});
  ASSERT_EQ(adapted.path->poses.size(), expected.poses.size());
  for (std::size_t i = 0; i < expected.poses.size(); ++i) {
    EXPECT_EQ(adapted.path->poses[i].x, expected.poses[i].x);
    EXPECT_EQ(adapted.path->poses[i].y, expected.poses[i].y);
    EXPECT_EQ(adapted.path->poses[i].yaw, 0.0);
  }
  EXPECT_EQ(adapted.path->stamp_ns, 5 * SECOND);
  EXPECT_EQ(adapted.path->direction, Direction::Forward);
}

TEST(ReferenceAdapter, OdomPathUsesTheTransformAtTheImageStamp)
{
  std::int64_t asked = 0;
  // The car was at (2, 1) heading +90 deg when the image was taken.
  ReferenceAdapter adapter(
    ReferenceFrame::Odom, 0.35, [&asked](std::int64_t stamp) {
      asked = stamp;
      return std::optional<OdomFromBody>(OdomFromBody{2.0, 1.0, PI / 2.0});
    });
  const auto adapted = adapter.adapt(LANE, 10 * SECOND, 10 * SECOND + 100000000);
  ASSERT_TRUE(adapted.path);
  EXPECT_EQ(asked, 10 * SECOND);
  EXPECT_EQ(adapted.path->stamp_ns, 10 * SECOND);
  const auto & poses = adapted.path->poses;
  ASSERT_EQ(poses.size(), 4u);
  // Origin prepended, then body (x, y) rotated by 90 deg: odom (2 - y, 1 + x).
  EXPECT_NEAR(poses[0].x, 2.0, 1e-12);
  EXPECT_NEAR(poses[0].y, 1.0, 1e-12);
  EXPECT_NEAR(poses[1].x, 2.0, 1e-12);
  EXPECT_NEAR(poses[1].y, 1.35, 1e-12);
  EXPECT_NEAR(poses[2].x, 1.95, 1e-12);
  EXPECT_NEAR(poses[2].y, 1.6, 1e-12);
  EXPECT_NEAR(poses[3].x, 1.8, 1e-12);
  EXPECT_NEAR(poses[3].y, 2.0, 1e-12);
}

TEST(ReferenceAdapter, TangentsFollowTheSegmentsAndTheLastRepeats)
{
  ReferenceAdapter adapter(ReferenceFrame::Odom, 0.35, fixed({0.0, 0.0, 0.0}));
  const auto adapted = adapter.adapt({{0.5, 0.0}, {1.0, 0.5}}, SECOND, SECOND);
  ASSERT_TRUE(adapted.path);
  const auto & poses = adapted.path->poses;
  ASSERT_EQ(poses.size(), 3u);
  EXPECT_NEAR(poses[0].yaw, 0.0, 1e-12);       // lead-in to the first point
  EXPECT_NEAR(poses[1].yaw, PI / 4.0, 1e-12);  // first to second point
  EXPECT_NEAR(poses[2].yaw, PI / 4.0, 1e-12);  // repeated
}

TEST(ReferenceAdapter, EveryCallGivesANewIdentity)
{
  ReferenceAdapter adapter(ReferenceFrame::Odom, 0.35, fixed({0.0, 0.0, 0.0}));
  const auto first = adapter.adapt(LANE, SECOND, SECOND);
  const auto second = adapter.adapt(LANE, SECOND, SECOND);
  ASSERT_TRUE(first.path && second.path);
  EXPECT_NE(first.path->id, second.path->id);
}

TEST(ReferenceAdapter, TransformFailureIsRefusedWithAReason)
{
  ReferenceAdapter adapter(
    ReferenceFrame::Odom, 0.35, [](std::int64_t) {return std::optional<OdomFromBody>();});
  const auto adapted = adapter.adapt(LANE, SECOND, SECOND);
  EXPECT_FALSE(adapted.path);
  ASSERT_TRUE(adapted.failure);
  EXPECT_EQ(adapted.failure->failure, TrackFailure::PoseUnavailable);
  EXPECT_FALSE(adapted.failure->reason.empty());
}

TEST(ReferenceAdapter, EmptyAndNonFinitePathsAreRefused)
{
  ReferenceAdapter adapter(ReferenceFrame::Odom, 0.35, fixed({0.0, 0.0, 0.0}));
  const auto empty = adapter.adapt({}, SECOND, SECOND);
  ASSERT_TRUE(empty.failure);
  EXPECT_EQ(empty.failure->failure, TrackFailure::NoReference);
  for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    const auto adapted = adapter.adapt({{0.5, 0.0}, {bad, 0.1}}, SECOND, SECOND);
    EXPECT_FALSE(adapted.path);
    ASSERT_TRUE(adapted.failure);
    EXPECT_EQ(adapted.failure->failure, TrackFailure::NoReference);
  }
}

TEST(ReferenceAdapter, StalePathIsRefusedBeforeTheLookup)
{
  bool looked_up = false;
  ReferenceAdapter adapter(
    ReferenceFrame::Odom, 0.35, [&looked_up](std::int64_t) {
      looked_up = true;
      return std::optional<OdomFromBody>(OdomFromBody{0, 0, 0});
    });
  const auto adapted = adapter.adapt(LANE, SECOND, SECOND + 400000000);
  EXPECT_FALSE(adapted.path);
  ASSERT_TRUE(adapted.failure);
  EXPECT_EQ(adapted.failure->failure, TrackFailure::StaleReference);
  EXPECT_FALSE(looked_up);
  EXPECT_TRUE(adapter.adapt(LANE, SECOND, SECOND + 300000000).path);
}
}  // namespace
}  // namespace uamc
