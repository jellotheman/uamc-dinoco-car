#include <chrono>
#include <cstdint>

#include "gtest/gtest.h"
#include "uamc_perception/sample.hpp"

namespace uamc
{
namespace
{
constexpr int64_t ROS_NOW_NS = 2'000'000'000;
constexpr double SENSOR_TIMEOUT_S = 0.35;

TEST(ScanFreshness, OriginalSourceAgeUsesTheInclusiveSensorDeadline)
{
  Time scan_stamp;
  scan_stamp.sec = 1;
  scan_stamp.nanosec = 650'000'000;
  EXPECT_TRUE(current_stamp(scan_stamp, ROS_NOW_NS, SENSOR_TIMEOUT_S));

  --scan_stamp.nanosec;
  EXPECT_FALSE(current_stamp(scan_stamp, ROS_NOW_NS, SENSOR_TIMEOUT_S));
}

TEST(ScanFreshness, ARecentDeliveryCannotRefreshAnOldSourceStamp)
{
  Time scan_stamp;
  scan_stamp.sec = 1;
  scan_stamp.nanosec = 600'000'000;
  Sample<int> scan;
  scan.update(1, scan_stamp);

  ASSERT_TRUE(scan.value.has_value());
  EXPECT_FALSE(scan.current(ROS_NOW_NS, SENSOR_TIMEOUT_S));
}

TEST(ScanFreshness, RepeatedSourceStampCannotRefreshAnExpiredReceipt)
{
  Time scan_stamp;
  scan_stamp.sec = 1;
  scan_stamp.nanosec = 900'000'000;
  Sample<int> scan;
  scan.update(1, scan_stamp);
  const auto expired_receipt = SteadyClock::now() - std::chrono::seconds{1};
  scan.received = expired_receipt;

  scan.update(2, scan_stamp);

  EXPECT_EQ(scan.received, expired_receipt);
  EXPECT_FALSE(scan.current(ROS_NOW_NS, SENSOR_TIMEOUT_S));
}
}  // namespace
}  // namespace uamc
