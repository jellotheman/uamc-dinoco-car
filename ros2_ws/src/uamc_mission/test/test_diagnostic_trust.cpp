#include <gtest/gtest.h>

#include <string>

#include "uamc_mission/diagnostic_trust.hpp"

namespace
{
constexpr std::int64_t S = 1'000'000'000;
constexpr const char * IMU = "vehicle_link: imu topic status";
constexpr const char * WHEEL = "vehicle_link: wheel topic status";
// DiagnosticStatus levels.
constexpr unsigned char OK = 0, WARN = 1, ERROR = 2, STALE = 3;

uamc::DiagnosticTrust both(double max_age_s = 1.0)
{
  return uamc::DiagnosticTrust({IMU, WHEEL}, max_age_s);
}
}  // namespace

TEST(DiagnosticTrust, IsOffWithNoRequiredStatusesAndNeverDistrusts)
{
  uamc::DiagnosticTrust trust({}, 1.0);
  EXPECT_FALSE(trust.enabled());
  trust.observe(IMU, ERROR, 0);
  EXPECT_FALSE(trust.distrust(100 * S));
}

TEST(DiagnosticTrust, DistrustsUntilEveryRequiredStatusHasBeenSeen)
{
  auto trust = both();
  EXPECT_TRUE(trust.enabled());
  auto reason = trust.distrust(0);
  ASSERT_TRUE(reason);
  EXPECT_NE(reason->find(IMU), std::string::npos) << *reason;
  EXPECT_NE(reason->find("not received"), std::string::npos) << *reason;

  trust.observe(IMU, OK, 0);
  reason = trust.distrust(0);
  ASSERT_TRUE(reason);
  EXPECT_NE(reason->find(WHEEL), std::string::npos) << *reason;
  EXPECT_EQ(reason->find(IMU), std::string::npos) << *reason;

  trust.observe(WHEEL, OK, 0);
  EXPECT_FALSE(trust.distrust(0));
}

TEST(DiagnosticTrust, OnlyOkIsTrustedAndTheReasonNamesTheLevelAndStatus)
{
  const struct {unsigned char level; const char * word;} cases[] = {
    {WARN, "WARN"}, {ERROR, "ERROR"}, {STALE, "STALE"}, {7, "level 7"}};
  for (const auto & c : cases) {
    auto trust = both();
    trust.observe(IMU, OK, 0);
    trust.observe(WHEEL, c.level, 0);
    const auto reason = trust.distrust(0);
    ASSERT_TRUE(reason) << c.word;
    EXPECT_NE(reason->find(WHEEL), std::string::npos) << *reason;
    EXPECT_NE(reason->find(c.word), std::string::npos) << *reason;
  }
}

TEST(DiagnosticTrust, DistrustsAStatusOlderThanTheMaximumAge)
{
  auto trust = both(1.0);
  trust.observe(IMU, OK, 0);
  trust.observe(WHEEL, OK, 0);
  EXPECT_FALSE(trust.distrust(1 * S));  // exactly the age is still recent
  const auto reason = trust.distrust(1 * S + 1);
  ASSERT_TRUE(reason);
  EXPECT_NE(reason->find("old"), std::string::npos) << *reason;
  // One fresh status does not cover for the other.
  trust.observe(IMU, OK, 2 * S);
  const auto other = trust.distrust(2 * S);
  ASSERT_TRUE(other);
  EXPECT_NE(other->find(WHEEL), std::string::npos) << *other;
}

TEST(DiagnosticTrust, TheNewestStatusWinsAndTrustRecovers)
{
  auto trust = both();
  trust.observe(IMU, OK, 0);
  trust.observe(WHEEL, OK, 0);
  trust.observe(WHEEL, ERROR, 1 * S / 2);
  EXPECT_TRUE(trust.distrust(1 * S / 2));
  trust.observe(WHEEL, OK, 1 * S);
  trust.observe(IMU, OK, 1 * S);
  EXPECT_FALSE(trust.distrust(1 * S));
}

TEST(DiagnosticTrust, IgnoresStatusesThatAreNotRequired)
{
  auto trust = both();
  trust.observe("other: status", ERROR, 0);
  trust.observe(IMU, OK, 0);
  trust.observe(WHEEL, OK, 0);
  EXPECT_FALSE(trust.distrust(0));
}

TEST(DiagnosticTrust, AReceiptTimeThatRunsBackwardsIsNotOld)
{
  auto trust = both();
  trust.observe(IMU, OK, 5 * S);
  trust.observe(WHEEL, OK, 5 * S);
  EXPECT_FALSE(trust.distrust(4 * S));
}
