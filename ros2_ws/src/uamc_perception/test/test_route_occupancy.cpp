#include <limits>

#include "gtest/gtest.h"
#include "route_occupancy.hpp"

namespace uamc::observation
{
namespace
{
using uamc_assessment::Coverage;
constexpr double kPi = 3.141592653589793;

TEST(RouteOccupancy, OnlyAWholeUnoccludedScanCertifiesARearBay)
{
  uamc_course::Overlay overlay;
  overlay.parking_bays.push_back({"bay", 0, "", -1., 0., 0., .5, .3, ""});
  RouteOccupancy occupancy(overlay);
  uamc_assessment::Scan scan{-kPi, kPi / 360., .06, 4.,
    std::vector<float>(720, std::numeric_limits<float>::infinity())};
  EXPECT_EQ(occupancy.bays(scan, uamc_assessment::ScanTransform{}).at(0).coverage, Coverage::Clear);
  scan.ranges[0] = .65f;
  EXPECT_EQ(occupancy.bays(scan, uamc_assessment::ScanTransform{}).at(0).coverage, Coverage::Unknown);
  scan.ranges[0] = 1.f;
  scan.ranges[1] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(occupancy.bays(scan, uamc_assessment::ScanTransform{}).at(0).coverage, Coverage::Occupied);
}

TEST(RouteOccupancy, ScanClearWithoutCameraAndOptionalObjectVeto)
{
  uamc_course::Overlay overlay;
  overlay.zones.push_back({"kerbs", "crosswalk", {{1., -.3}, {1.4, -.3}, {1.4, .3}, {1., .3}}, {}, {}});
  overlay.zones.push_back({"unsupported", "junction_exit", {{1., -.3}, {1.4, -.3}, {1.4, .3}}, {}, {}});
  RouteOccupancy occupancy(overlay);
  uamc_assessment::Scan scan{-kPi, kPi / 360., .06, 4.,
    std::vector<float>(720, std::numeric_limits<float>::infinity())};
  CameraCoverage camera;
  auto evidence = occupancy.zones(scan, uamc_assessment::ScanTransform{}, camera);
  EXPECT_EQ(evidence.at(0).coverage, Coverage::Clear);
  EXPECT_EQ(evidence.at(0).fraction, 1.);
  EXPECT_EQ(evidence.at(1).coverage, Coverage::Unknown);
  camera.map_from_body = tf2::Transform::getIdentity();
  camera.hazards.push_back({{}, {true, 1.2, .32, 0., 0., .0025}});
  EXPECT_EQ(occupancy.zones(scan, uamc_assessment::ScanTransform{}, camera).at(0).coverage,
    Coverage::Occupied);
  camera.hazards = {{{true, -.1, .1, 0., 0.}, {}}};
  EXPECT_EQ(occupancy.zones(scan, uamc_assessment::ScanTransform{}, camera).at(0).coverage,
    Coverage::Unknown);
}
}  // namespace
}  // namespace uamc::observation
