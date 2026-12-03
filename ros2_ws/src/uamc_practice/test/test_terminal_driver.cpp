#include "gtest/gtest.h"
#include "uamc_practice/terminal_driver.hpp"

namespace uamc
{
namespace
{
TEST(TerminalDriver, PublishesOnceOnlyAfterMatchingAuthoritativeRevocation)
{
  TerminalDriver terminal("active-run", "current-arm", 10);
  ASSERT_TRUE(terminal.begin_request());
  EXPECT_FALSE(terminal.begin_request());
  EXPECT_FALSE(terminal.confirm_revoked(12, "", "previous-run"));
  terminal.observe_reply(true);
  EXPECT_FALSE(terminal.can_request());
  EXPECT_FALSE(terminal.confirm_revoked(12, "", ""));
  EXPECT_FALSE(terminal.confirm_revoked(12, "", "previous-run"));

  EXPECT_TRUE(terminal.confirm_revoked(12, "", "active-run"));
  terminal.observe_reply(false);
  EXPECT_FALSE(terminal.confirm_revoked(12, "", "active-run"));
  EXPECT_FALSE(terminal.begin_request());
}

TEST(TerminalDriver, RetainedRevocationCannotEndReusedGoalOnNewArm)
{
  TerminalDriver terminal("reused-run", "fresh-arm", 10);

  EXPECT_FALSE(terminal.confirm_revoked(9, "", "reused-run"));
  EXPECT_FALSE(terminal.confirm_revoked(10, "", "reused-run"));
  // Activation increments the revision while retaining the previous result.
  EXPECT_FALSE(terminal.confirm_revoked(11, "fresh-arm", "reused-run"));
  EXPECT_TRUE(terminal.confirm_revoked(12, "", "reused-run"));
  EXPECT_FALSE(terminal.confirm_revoked(13, "later-arm", "reused-run"));
}

TEST(TerminalDriver, RejectedOrExpiredAttemptAllowsRetry)
{
  TerminalDriver terminal("active-run", "current-arm", 10);
  ASSERT_TRUE(terminal.begin_request());
  EXPECT_FALSE(terminal.begin_request());
  terminal.observe_reply(false);
  EXPECT_TRUE(terminal.begin_request());
  EXPECT_FALSE(terminal.begin_request());
}

TEST(TerminalDriver, IndependentStopOrFaultCanWinWithNoAcceptedServiceReply)
{
  TerminalDriver terminal("active-run", "current-arm", 10);
  // Direct Stop of a pending registration may revoke before activation.
  EXPECT_TRUE(terminal.confirm_revoked(11, "", "active-run"));
  EXPECT_FALSE(terminal.confirm_revoked(11, "", "active-run"));
  EXPECT_FALSE(terminal.begin_request());
}
}  // namespace
}  // namespace uamc
