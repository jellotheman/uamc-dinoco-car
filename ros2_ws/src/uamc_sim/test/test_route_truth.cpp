#include <limits>

#include "gtest/gtest.h"
#include "uamc_sim/route_truth.hpp"
#include "uamc_sim/truth_observer.hpp"

TEST(RouteTruth, MatchesLegacyProjectionAtNearReturnAndExit)
{
  using namespace uamc_sim;
  using uamc_course::ReferencePoint;
  std::vector<ReferencePoint> points(6);
  points[0].x = 0.; points[0].y = 0.;
  points[1].x = 1.; points[1].y = 0.;
  points[2].x = 2.; points[2].y = 0.;
  points[3].x = 2.; points[3].y = .2;
  points[4].x = 1.; points[4].y = .2;
  points[5].x = 0.; points[5].y = .2;
  for (size_t i = 0; i < points.size(); ++i) {
    points[i].s = i;
    points[i].edge = i < 3 ? 12 : 13;
  }
  TruthScene scene;
  scene.route = std::make_shared<uamc_course::ArcLengthPath>(points);
  TruthObserver observer(scene, {});
  RouteTruthSamples scoring(scene.route);
  builtin_interfaces::msg::Time stamp;
  for (const auto & point : points) {
    ++stamp.sec;
    observer.observe({point.x, point.y + .01, .03});
    const auto sample = scoring.update(stamp, point.x, point.y + .01, .03);
    ASSERT_TRUE(sample);
    ASSERT_TRUE(observer.route_position());
    const auto expected = route_truth_message(*scene.route, *observer.route_position(), stamp, .03);
    EXPECT_EQ(*sample, expected);
    EXPECT_EQ(sample->header.stamp, stamp);
    EXPECT_EQ(sample->header.frame_id, "map");
    EXPECT_FALSE(scoring.update(stamp, point.x, point.y, 0.));
  }
  ++stamp.sec;
  EXPECT_FALSE(scoring.update(stamp, std::numeric_limits<double>::quiet_NaN(), 0., 0.));
  EXPECT_TRUE(scoring.update(stamp, 0., .2, 0.));
  EXPECT_THROW(RouteTruthSamples(nullptr), std::invalid_argument);
}
