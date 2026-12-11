#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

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
  // The lane above, written out; orientations are not known and stay zero.
  const double expected[][2] = {{0.35, 0.0}, {0.6, 0.05}, {1.0, 0.2}};
  ASSERT_EQ(adapted.path->poses.size(), 3u);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(adapted.path->poses[i].x, expected[i][0]);
    EXPECT_EQ(adapted.path->poses[i].y, expected[i][1]);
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

// A 3 m straight route reference along +x in the course frame, one point every
// 0.5 m; points beyond 2 m are marked reverse.
uamc_course::ArcLengthPath course_line()
{
  std::vector<uamc_course::ReferencePoint> points;
  for (int i = 0; i <= 6; ++i) {
    uamc_course::ReferencePoint p;
    p.x = 0.5 * i;
    p.s = 0.5 * i;
    p.edge = 1;
    if (p.s > 2.0) {p.motion = uamc_course::Motion::Reverse;}
    points.push_back(p);
  }
  return uamc_course::ArcLengthPath(points);
}

TEST(ReferenceAdapterCourse, OdomWindowIsTheRouteSliceInTheOdomFrame)
{
  ReferenceAdapter adapter(ReferenceFrame::Odom, 0.35, nullptr);
  // Course origin sits at (1, 2) in odom, turned 90 degrees left.
  const auto adapted = adapter.adapt_course(
    course_line(), 0.25, 1.0, OdomFromCourse{1.0, 2.0, PI / 2.0}, SECOND, SECOND);
  ASSERT_TRUE(adapted.path);
  const auto & poses = adapted.path->poses;
  ASSERT_EQ(poses.size(), 3u);  // s = 0.25 (interpolated), 0.5, 1.0
  EXPECT_NEAR(poses[0].x, 1.0, 1e-12);
  EXPECT_NEAR(poses[0].y, 2.25, 1e-12);
  EXPECT_NEAR(poses[2].y, 3.0, 1e-12);
  for (const auto & pose : poses) {EXPECT_NEAR(pose.yaw, PI / 2.0, 1e-12);}
  EXPECT_EQ(adapted.path->direction, Direction::Forward);
  EXPECT_EQ(adapted.path->stamp_ns, SECOND);
}

TEST(ReferenceAdapterCourse, WindowStopsWhereTheDirectionChanges)
{
  ReferenceAdapter adapter(ReferenceFrame::Odom, 0.35, nullptr);
  const auto forward = adapter.adapt_course(
    course_line(), 1.0, 5.0, OdomFromCourse{0, 0, 0}, SECOND, SECOND);
  ASSERT_TRUE(forward.path);
  EXPECT_EQ(forward.path->direction, Direction::Forward);
  EXPECT_NEAR(forward.path->poses.back().x, 2.0, 1e-12);
  const auto reverse = adapter.adapt_course(
    course_line(), 2.5, 5.0, OdomFromCourse{0, 0, 0}, SECOND, SECOND);
  ASSERT_TRUE(reverse.path);
  EXPECT_EQ(reverse.path->direction, Direction::Reverse);
  EXPECT_NEAR(reverse.path->poses.back().x, 3.0, 1e-12);
  EXPECT_NE(forward.path->id, reverse.path->id);
}

TEST(ReferenceAdapterCourse, BodyFrameReceivesTheWindowInTheRearAxleFrame)
{
  ReferenceAdapter adapter(ReferenceFrame::Body, 0.35, fixed({1.0, 0.0, PI / 2.0}));
  const auto adapted = adapter.adapt_course(
    course_line(), 1.0, 1.0, OdomFromCourse{0, 0, 0}, SECOND, SECOND);
  ASSERT_TRUE(adapted.path);
  // Odom (1, 0) .. (2, 0) seen from a car at (1, 0) facing +y: body (0, 0) .. (0, -1).
  const auto & poses = adapted.path->poses;
  EXPECT_NEAR(poses.front().x, 0.0, 1e-12);
  EXPECT_NEAR(poses.front().y, 0.0, 1e-12);
  EXPECT_NEAR(poses.back().x, 0.0, 1e-12);
  EXPECT_NEAR(poses.back().y, -1.0, 1e-12);
  EXPECT_NEAR(poses.front().yaw, -PI / 2.0, 1e-12);
}

TEST(ReferenceAdapterCourse, StaleOutsideAndMissingTransformAreRefusedWithAReason)
{
  ReferenceAdapter odom(ReferenceFrame::Odom, 0.35, nullptr);
  const auto stale = odom.adapt_course(
    course_line(), 0.0, 1.0, OdomFromCourse{0, 0, 0}, SECOND, SECOND + 400000000);
  ASSERT_TRUE(stale.failure);
  EXPECT_EQ(stale.failure->failure, TrackFailure::StaleReference);
  const auto outside = odom.adapt_course(
    course_line(), 9.0, 1.0, OdomFromCourse{0, 0, 0}, SECOND, SECOND);
  ASSERT_TRUE(outside.failure);
  EXPECT_EQ(outside.failure->failure, TrackFailure::NoReference);
  const auto empty = odom.adapt_course(
    course_line(), 0.0, 0.0, OdomFromCourse{0, 0, 0}, SECOND, SECOND);
  EXPECT_TRUE(empty.failure);
  ReferenceAdapter body(ReferenceFrame::Body, 0.35, [](std::int64_t) {return std::optional<OdomFromBody>();});
  const auto no_tf = body.adapt_course(
    course_line(), 0.0, 1.0, OdomFromCourse{0, 0, 0}, SECOND, SECOND);
  ASSERT_TRUE(no_tf.failure);
  EXPECT_EQ(no_tf.failure->failure, TrackFailure::PoseUnavailable);
}
}  // namespace
}  // namespace uamc
