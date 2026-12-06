#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>

#include <gtest/gtest.h>

#include "display_data.hpp"
#include "operator_state.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"

namespace uamc
{
namespace
{
using namespace std::chrono_literals;
using DrivePractice = uamc_interfaces::action::DrivePractice;

AuthorityDisplay make_authority(
  const std::string & session_id = "sess-1",
  const std::string & arm_id = "arm-1",
  const std::string & run_id = "",
  bool ready = true,
  bool armed = false,
  bool permitted = false,
  bool faulted = false)
{
  AuthorityDisplay auth;
  auth.stamp_ns = 1000000000LL;
  auth.session_id = session_id;
  auth.arm_id = arm_id;
  auth.run_id = run_id;
  auth.revision = 4;
  auth.backend_session_id = "backend-1";
  auth.ready = ready;
  auth.armed = armed;
  auth.permitted = permitted;
  auth.faulted = faulted;
  auth.reason = "ok";
  return auth;
}

MissionDisplay make_mission_result(
  const std::string & session_id,
  const std::string & arm_id,
  const std::string & run_id,
  uint8_t outcome,
  int64_t stamp_ns = 2000000000LL,
  const std::string & reason = "done")
{
  MissionDisplay m;
  m.stamp_ns = stamp_ns;
  m.session_id = session_id;
  m.arm_id = arm_id;
  m.run_id = run_id;
  m.task = "obstacle_stop";
  m.phase = "done";
  m.reason = reason;
  m.progress_m = 4.2;
  m.outcome = outcome;
  return m;
}

TEST(OperatorStateTest, LateServiceReplyAfterTimeoutIsIgnored)
{
  OperatorState state("sess-1");
  const auto t0 = SteadyClock::time_point{10s};
  uint64_t sent_id = 0;
  int retire_calls = 0;

  ASSERT_TRUE(state.request_service(
      "Arm", false, true, true, t0,
      [&](uint64_t id) {
        sent_id = id;
        return [&retire_calls]() {++retire_calls;};
      }));
  EXPECT_TRUE(std::holds_alternative<OperatorState::PendingService>(state.request_state()));
  EXPECT_EQ(state.status_text(), "Arm pending");

  // At exactly 2s: not yet timed out (> 2s required)
  state.tick(t0 + 2s, make_authority("sess-1", "", "", true, false), std::nullopt);
  EXPECT_TRUE(std::holds_alternative<OperatorState::PendingService>(state.request_state()));
  EXPECT_EQ(retire_calls, 0);

  // Beyond 2s: retires pending service and transitions to Idle
  state.tick(t0 + 2001ms, make_authority("sess-1", "", "", true, false), std::nullopt);
  EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
  EXPECT_EQ(retire_calls, 1);
  EXPECT_EQ(
    state.status_text(),
    "Command reply unknown. See current run and authority status.");

  // Late reply for the timed-out request must be ignored
  state.on_service_reply(sent_id, "sess-1", true, "Armed");
  EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
  EXPECT_EQ(
    state.status_text(),
    "Command reply unknown. See current run and authority status.");
}

TEST(OperatorStateTest, LateServiceReplyAfterSupersedingRequestAndWrongSessionIgnored)
{
  OperatorState state("sess-1");
  const auto t0 = SteadyClock::time_point{20s};
  uint64_t arm_id = 0;
  uint64_t stop_id = 0;
  int arm_retire = 0;
  int stop_retire = 0;

  ASSERT_TRUE(state.request_service(
      "Arm", false, true, true, t0,
      [&](uint64_t id) {
        arm_id = id;
        return [&arm_retire]() {++arm_retire;};
      }));

  // Supersede with Stop
  ASSERT_TRUE(state.request_service(
      "Stop", true, true, false, t0 + 100ms,
      [&](uint64_t id) {
        stop_id = id;
        return [&stop_retire]() {++stop_retire;};
      }));
  EXPECT_EQ(arm_retire, 1);
  EXPECT_EQ(stop_retire, 0);
  EXPECT_NE(arm_id, stop_id);

  // Late reply for superseded Arm request is ignored
  state.on_service_reply(arm_id, "sess-1", true, "Armed");
  EXPECT_TRUE(std::holds_alternative<OperatorState::PendingService>(state.request_state()));
  EXPECT_EQ(state.status_text(), "Stop pending");

  // Reply for Stop with wrong session_id is ignored
  state.on_service_reply(stop_id, "sess-other", true, "Stopped");
  EXPECT_TRUE(std::holds_alternative<OperatorState::PendingService>(state.request_state()));
  EXPECT_EQ(state.status_text(), "Stop pending");

  // Valid reply for Stop settles to Idle without invoking stop_retire
  state.on_service_reply(stop_id, "sess-1", true, "Stopped");
  EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
  EXPECT_EQ(stop_retire, 0);
  EXPECT_EQ(state.status_text(), "Stop accepted. Stopped");

  // Reply in Idle state is ignored
  state.on_service_reply(stop_id, "sess-1", false, "Too late");
  EXPECT_EQ(state.status_text(), "Stop accepted. Stopped");
}

TEST(OperatorStateTest, LateStartGoalRejectionAfterTimeoutAndAfterStopIgnored)
{
  // Case A: Rejection arrives after 2s timeout -> AwaitingStartConfirmation
  {
    OperatorState state("sess-1");
    const auto t0 = SteadyClock::time_point{30s};
    uint64_t start_id = 0;
    ASSERT_TRUE(state.request_start(
        "arm-1", true, true, t0, [&](uint64_t id) {start_id = id;}));

    const auto armed_auth = make_authority("sess-1", "arm-1", "", true, true, false, false);
    state.tick(t0 + 2100ms, armed_auth, std::nullopt);
    ASSERT_TRUE(
      std::holds_alternative<OperatorState::AwaitingStartConfirmation>(state.request_state()));
    EXPECT_EQ(
      state.status_text(),
      "Command reply unknown. See current run and authority status.");

    // Late rejection for timed-out start_id must be ignored; blocked_start_arm_id stays set
    state.on_start_goal_response(start_id, false);
    EXPECT_TRUE(
      std::holds_alternative<OperatorState::AwaitingStartConfirmation>(state.request_state()));
    EXPECT_EQ(state.blocked_start_arm_id(), "arm-1");
    EXPECT_FALSE(state.buttons(armed_auth).start);

    // Still confirms when live authority reports run_id
    const auto running_auth = make_authority("sess-1", "arm-1", "run-1", true, true, true, false);
    state.tick(t0 + 2500ms, running_auth, std::nullopt);
    EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
    EXPECT_EQ(state.status_text(), "Start confirmed by live authority");
  }

  // Case B: Rejection arrives after Stop superseded PendingStart
  {
    OperatorState state("sess-1");
    const auto t0 = SteadyClock::time_point{40s};
    uint64_t start_id = 0;
    uint64_t stop_id = 0;
    ASSERT_TRUE(state.request_start(
        "arm-1", true, true, t0, [&](uint64_t id) {start_id = id;}));

    ASSERT_TRUE(state.request_service(
        "Stop", true, true, false, t0 + 100ms,
        [&](uint64_t id) {
          stop_id = id;
          return std::function<void()>{};
        }));
    ASSERT_TRUE(std::holds_alternative<OperatorState::PendingService>(state.request_state()));

    // Late Start rejection is ignored and does not disturb PendingService(Stop)
    state.on_start_goal_response(start_id, false);
    EXPECT_TRUE(std::holds_alternative<OperatorState::PendingService>(state.request_state()));
    EXPECT_EQ(state.status_text(), "Stop pending");
    EXPECT_EQ(state.blocked_start_arm_id(), "arm-1");

    state.on_service_reply(stop_id, "sess-1", true, "Stopped");
    EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
    EXPECT_EQ(state.status_text(), "Stop accepted. Stopped");
  }
}

TEST(OperatorStateTest, RepeatStartBlockingAndRetryRules)
{
  OperatorState state("sess-1");
  const auto t0 = SteadyClock::time_point{50s};
  const auto arm1_auth = make_authority("sess-1", "arm-1", "", true, true, false, false);
  const auto arm2_auth = make_authority("sess-1", "arm-2", "", true, true, false, false);

  EXPECT_TRUE(state.buttons(arm1_auth).start);

  uint64_t req1 = 0;
  int dispatches = 0;
  ASSERT_TRUE(state.request_start(
      "arm-1", true, true, t0, [&](uint64_t id) {req1 = id; ++dispatches;}));
  EXPECT_EQ(dispatches, 1);

  // Blocked while PendingStart
  EXPECT_FALSE(state.buttons(arm1_auth).start);
  EXPECT_FALSE(state.request_start(
      "arm-1", true, true, t0 + 50ms, [&](uint64_t) {++dispatches;}));
  EXPECT_EQ(dispatches, 1);

  // Explicit goal rejection unblocks retry for arm-1
  state.on_start_goal_response(req1, false);
  EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
  EXPECT_EQ(state.status_text(), "Start rejected");
  EXPECT_TRUE(state.blocked_start_arm_id().empty());
  EXPECT_TRUE(state.buttons(arm1_auth).start);

  // Retry succeeds and times out into AwaitingStartConfirmation
  uint64_t req2 = 0;
  ASSERT_TRUE(state.request_start(
      "arm-1", true, true, t0 + 100ms, [&](uint64_t id) {req2 = id; ++dispatches;}));
  EXPECT_EQ(dispatches, 2);
  EXPECT_NE(req1, req2);

  state.tick(t0 + 2200ms, arm1_auth, std::nullopt);
  ASSERT_TRUE(
    std::holds_alternative<OperatorState::AwaitingStartConfirmation>(state.request_state()));

  // Repeat Start for arm-1 stays blocked while AwaitingStartConfirmation,
  // while Arm/Reset are no longer blocked by a pending service
  EXPECT_FALSE(state.buttons(arm1_auth).start);
  EXPECT_FALSE(state.request_start(
      "arm-1", true, true, t0 + 2300ms, [&](uint64_t) {++dispatches;}));
  EXPECT_EQ(dispatches, 2);

  const auto disarmed_auth = make_authority("sess-1", "", "", true, false, false, false);
  EXPECT_TRUE(state.buttons(disarmed_auth).arm);
  const auto faulted_auth = make_authority("sess-1", "", "", true, false, false, true);
  EXPECT_TRUE(state.buttons(faulted_auth).reset);

  // Confirmed arm-1 remains blocked for repeat Start of arm-1
  state.tick(
    t0 + 2400ms,
    make_authority("sess-1", "arm-1", "run-1", true, true, true, false),
    std::nullopt);
  EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
  EXPECT_FALSE(state.buttons(arm1_auth).start);
  EXPECT_FALSE(state.request_start(
      "arm-1", true, true, t0 + 2500ms, [&](uint64_t) {++dispatches;}));
  EXPECT_EQ(dispatches, 2);

  // New arm_id ("arm-2") is enabled and can be started normally
  EXPECT_TRUE(state.buttons(arm2_auth).start);
  ASSERT_TRUE(state.request_start(
      "arm-2", true, true, t0 + 2600ms, [&](uint64_t) {++dispatches;}));
  EXPECT_EQ(dispatches, 3);
}

TEST(OperatorStateTest, StartBlockedAfterStopSupersedesAndEnabledOnNewArm)
{
  OperatorState state("sess-1");
  const auto t0 = SteadyClock::time_point{60s};
  int start_dispatches = 0;

  ASSERT_TRUE(state.request_start(
      "arm-1", true, true, t0, [&](uint64_t) {++start_dispatches;}));

  uint64_t stop_id = 0;
  ASSERT_TRUE(state.request_service(
      "Stop", true, true, true, t0 + 50ms,
      [&](uint64_t id) {
        stop_id = id;
        return std::function<void()>{};
      }));
  state.on_service_reply(stop_id, "sess-1", true, "Stopped");
  ASSERT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));

  // Even if authority still reported arm-1 as armed & idle, repeat Start for arm-1 stays blocked
  const auto arm1_auth = make_authority("sess-1", "arm-1", "", true, true, false, false);
  EXPECT_FALSE(state.buttons(arm1_auth).start);
  EXPECT_FALSE(state.request_start(
      "arm-1", true, true, t0 + 100ms, [&](uint64_t) {++start_dispatches;}));
  EXPECT_EQ(start_dispatches, 1);

  // New arm_id can be started
  const auto arm2_auth = make_authority("sess-1", "arm-2", "", true, true, false, false);
  EXPECT_TRUE(state.buttons(arm2_auth).start);
  EXPECT_TRUE(state.request_start(
      "arm-2", true, true, t0 + 150ms, [&](uint64_t) {++start_dispatches;}));
  EXPECT_EQ(start_dispatches, 2);
}

TEST(OperatorStateTest, StartConfirmationFromLiveAuthorityBeforeAndAfterTimeout)
{
  // Before 2s timeout (with accepted goal response staying PendingStart until confirmed)
  {
    OperatorState state("sess-1");
    const auto t0 = SteadyClock::time_point{70s};
    uint64_t req_id = 0;
    ASSERT_TRUE(state.request_start("arm-1", true, true, t0, [&](uint64_t id) {req_id = id;}));

    state.on_start_goal_response(req_id, true);
    EXPECT_TRUE(std::holds_alternative<OperatorState::PendingStart>(state.request_state()));
    EXPECT_EQ(state.status_text(), "Start pending");

    // Empty run_id or mismatched arm_id does not confirm
    state.tick(
      t0 + 200ms,
      make_authority("sess-1", "arm-1", "", true, true, false, false),
      std::nullopt);
    EXPECT_TRUE(std::holds_alternative<OperatorState::PendingStart>(state.request_state()));

    state.tick(
      t0 + 300ms,
      make_authority("sess-1", "arm-other", "run-9", true, true, true, false),
      std::nullopt);
    EXPECT_TRUE(std::holds_alternative<OperatorState::PendingStart>(state.request_state()));

    // Matching arm_id + non-empty run_id confirms
    state.tick(
      t0 + 400ms,
      make_authority("sess-1", "arm-1", "run-1", true, true, true, false),
      std::nullopt);
    EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
    EXPECT_EQ(state.status_text(), "Start confirmed by live authority");
  }

  // After 2s timeout
  {
    OperatorState state("sess-1");
    const auto t0 = SteadyClock::time_point{80s};
    ASSERT_TRUE(state.request_start("arm-1", true, true, t0, [](uint64_t) {}));
    state.tick(
      t0 + 2500ms,
      make_authority("sess-1", "arm-1", "", true, true, false, false),
      std::nullopt);
    ASSERT_TRUE(
      std::holds_alternative<OperatorState::AwaitingStartConfirmation>(state.request_state()));

    state.tick(
      t0 + 2700ms,
      make_authority("sess-1", "arm-1", "run-2", true, true, true, false),
      std::nullopt);
    EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
    EXPECT_EQ(state.status_text(), "Start confirmed by live authority");
  }
}

TEST(OperatorStateTest, StartConfirmationFromMissionResultAcrossAllOutcomesAndTiming)
{
  const uint8_t outcomes[] = {
    DrivePractice::Result::COMPLETED,
    DrivePractice::Result::CANCELLED,
    DrivePractice::Result::FAULTED,
  };

  for (const uint8_t outcome : outcomes) {
    // Before 2s timeout with authority already disarmed/faulted (fast fault / Stop)
    {
      OperatorState state("sess-1");
      const auto t0 = SteadyClock::time_point{90s};
      ASSERT_TRUE(state.request_start("arm-1", true, true, t0, [](uint64_t) {}));

      // Authority is already disarmed or faulted with empty run_id (or stale)
      const auto ended_auth = make_authority(
        "sess-1", "", "", true, false, false, outcome == DrivePractice::Result::FAULTED);
      const auto result = make_mission_result("sess-1", "arm-1", "run-1", outcome);
      state.tick(t0 + 200ms, ended_auth, result);

      EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
      EXPECT_EQ(state.status_text(), "Start confirmed by mission result");
    }

    // After 2s timeout with stale authority (std::nullopt)
    {
      OperatorState state("sess-1");
      const auto t0 = SteadyClock::time_point{100s};
      ASSERT_TRUE(state.request_start("arm-1", true, true, t0, [](uint64_t) {}));
      state.tick(t0 + 2200ms, std::nullopt, std::nullopt);
      ASSERT_TRUE(
        std::holds_alternative<OperatorState::AwaitingStartConfirmation>(state.request_state()));

      // Non-terminal outcome == 0 must not confirm
      state.tick(
        t0 + 2300ms, std::nullopt, make_mission_result("sess-1", "arm-1", "run-1", 0));
      EXPECT_TRUE(
        std::holds_alternative<OperatorState::AwaitingStartConfirmation>(state.request_state()));

      state.tick(
        t0 + 2400ms, std::nullopt, make_mission_result("sess-1", "arm-1", "run-1", outcome));
      EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
      EXPECT_EQ(state.status_text(), "Start confirmed by mission result");
    }
  }
}

TEST(OperatorStateTest, UnavailableServicesAndStartDoNotDispatchAndClearPending)
{
  const auto t0 = SteadyClock::time_point{110s};

  // Arm/Reset/Stop when service unavailable
  for (const auto & [label, direct_stop] :
    {std::pair<std::string, bool>{"Arm", false},
      std::pair<std::string, bool>{"Reset", false},
      std::pair<std::string, bool>{"Stop", true}})
  {
    OperatorState state("sess-1");
    int dispatches = 0;
    EXPECT_FALSE(state.request_service(
        label, direct_stop, /*service_ready=*/false, /*live_authority=*/true, t0,
        [&](uint64_t) {
          ++dispatches;
          return std::function<void()>{};
        }));
    EXPECT_EQ(dispatches, 0);
    EXPECT_EQ(state.status_text(), label + " delivery unavailable");
    EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
  }

  // Arm/Reset/Stop when session_id is empty
  for (const auto & [label, direct_stop] :
    {std::pair<std::string, bool>{"Arm", false},
      std::pair<std::string, bool>{"Reset", false},
      std::pair<std::string, bool>{"Stop", true}})
  {
    OperatorState state("");
    int dispatches = 0;
    EXPECT_FALSE(state.request_service(
        label, direct_stop, /*service_ready=*/true, /*live_authority=*/true, t0,
        [&](uint64_t) {
          ++dispatches;
          return std::function<void()>{};
        }));
    EXPECT_EQ(dispatches, 0);
    EXPECT_EQ(state.status_text(), label + " delivery unavailable");
  }

  // Arm/Reset when authority is stale (!live_authority)
  for (const std::string label : {"Arm", "Reset"}) {
    OperatorState state("sess-1");
    int dispatches = 0;
    EXPECT_FALSE(state.request_service(
        label, /*direct_stop=*/false, /*service_ready=*/true, /*live_authority=*/false, t0,
        [&](uint64_t) {
          ++dispatches;
          return std::function<void()>{};
        }));
    EXPECT_EQ(dispatches, 0);
    EXPECT_EQ(state.status_text(), label + " delivery unavailable");
  }

  // Unavailable Stop retires an active PendingService and clears AwaitingStartConfirmation
  {
    OperatorState state("sess-1");
    int arm_retire = 0;
    ASSERT_TRUE(state.request_service(
        "Arm", false, true, true, t0,
        [&](uint64_t) {return [&arm_retire]() {++arm_retire;};}));
    EXPECT_FALSE(state.request_service(
        "Stop", true, /*service_ready=*/false, false, t0 + 10ms,
        [](uint64_t) {return std::function<void()>{};}));
    EXPECT_EQ(arm_retire, 1);
    EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
    EXPECT_EQ(state.status_text(), "Stop delivery unavailable");
  }
  {
    OperatorState state("sess-1");
    ASSERT_TRUE(state.request_start("arm-1", true, true, t0, [](uint64_t) {}));
    state.tick(t0 + 2100ms, std::nullopt, std::nullopt);
    ASSERT_TRUE(
      std::holds_alternative<OperatorState::AwaitingStartConfirmation>(state.request_state()));
    EXPECT_FALSE(state.request_service(
        "Stop", true, /*service_ready=*/false, false, t0 + 2200ms,
        [](uint64_t) {return std::function<void()>{};}));
    EXPECT_TRUE(std::holds_alternative<OperatorState::Idle>(state.request_state()));
    EXPECT_EQ(state.status_text(), "Stop delivery unavailable");
  }

  // Start when !live_authority or !action_ready
  {
    OperatorState state("sess-1");
    int dispatches = 0;
    EXPECT_FALSE(state.request_start(
        "arm-1", /*live_authority=*/false, /*action_ready=*/true, t0,
        [&](uint64_t) {++dispatches;}));
    EXPECT_EQ(dispatches, 0);
    EXPECT_EQ(state.status_text(), "Start delivery unavailable");

    EXPECT_FALSE(state.request_start(
        "arm-1", /*live_authority=*/true, /*action_ready=*/false, t0,
        [&](uint64_t) {++dispatches;}));
    EXPECT_EQ(dispatches, 0);
    EXPECT_EQ(state.status_text(), "Start delivery unavailable");
  }
}

TEST(OperatorStateTest, DirectStopWorksWhenAuthorityMissingStaleOrFaultedAndSupersedesAllStates)
{
  const auto t0 = SteadyClock::time_point{120s};

  // Missing/stale authority: Stop button enabled and Stop dispatches directly
  {
    OperatorState state("sess-1");
    const auto btns = state.buttons(std::nullopt);
    EXPECT_FALSE(btns.arm);
    EXPECT_FALSE(btns.start);
    EXPECT_TRUE(btns.stop);
    EXPECT_FALSE(btns.reset);

    uint64_t stop_id = 0;
    ASSERT_TRUE(state.request_service(
        "Stop", /*direct_stop=*/true, /*service_ready=*/true, /*live_authority=*/false, t0,
        [&](uint64_t id) {
          stop_id = id;
          return std::function<void()>{};
        }));
    EXPECT_TRUE(std::holds_alternative<OperatorState::PendingService>(state.request_state()));
    state.on_service_reply(stop_id, "sess-1", true, "Disarmed");
    EXPECT_EQ(state.status_text(), "Stop accepted. Disarmed");
  }

  // Faulted authority (Round 6): Stop stays enabled and succeeds while Reset is also enabled
  {
    OperatorState state("sess-1");
    const auto faulted_auth = make_authority("sess-1", "", "", true, false, false, true);
    const auto btns = state.buttons(faulted_auth);
    EXPECT_FALSE(btns.arm);
    EXPECT_FALSE(btns.start);
    EXPECT_TRUE(btns.stop);
    EXPECT_TRUE(btns.reset);

    uint64_t stop_id = 0;
    ASSERT_TRUE(state.request_service(
        "Stop", true, true, true, t0,
        [&](uint64_t id) {
          stop_id = id;
          return std::function<void()>{};
        }));
    state.on_service_reply(stop_id, "sess-1", true, "Fault remains latched");
    EXPECT_EQ(state.status_text(), "Stop accepted. Fault remains latched");
  }

  // Stop supersedes AwaitingStartConfirmation so later authority/result does not confirm old Start
  {
    OperatorState state("sess-1");
    ASSERT_TRUE(state.request_start("arm-1", true, true, t0, [](uint64_t) {}));
    state.tick(t0 + 2100ms, std::nullopt, std::nullopt);
    ASSERT_TRUE(
      std::holds_alternative<OperatorState::AwaitingStartConfirmation>(state.request_state()));

    uint64_t stop_id = 0;
    ASSERT_TRUE(state.request_service(
        "Stop", true, true, true, t0 + 2200ms,
        [&](uint64_t id) {
          stop_id = id;
          return std::function<void()>{};
        }));
    EXPECT_TRUE(std::holds_alternative<OperatorState::PendingService>(state.request_state()));
    state.on_service_reply(stop_id, "sess-1", true, "Cancelled");
    EXPECT_EQ(state.status_text(), "Stop accepted. Cancelled");

    state.tick(
      t0 + 2300ms,
      make_authority("sess-1", "arm-1", "run-1", true, false, false, false),
      make_mission_result("sess-1", "arm-1", "run-1", DrivePractice::Result::CANCELLED));
    EXPECT_EQ(state.status_text(), "Stop accepted. Cancelled");
  }
}

TEST(OperatorStateTest, MissionResultAcceptanceAndRetentionRules)
{
  const std::string session = "sess-1";
  std::optional<MissionDisplay> current;

  // Reject wrong session or non-terminal outcome
  EXPECT_FALSE(accept_mission_result(
      current, make_mission_result("other", "arm-1", "run-1", 1, 100), session));
  EXPECT_FALSE(accept_mission_result(
      current, make_mission_result(session, "arm-1", "run-1", 0, 100), session));

  // Accept first valid result
  const auto first = make_mission_result(
    session, "arm-1", "run-1", DrivePractice::Result::COMPLETED, 100);
  EXPECT_TRUE(accept_mission_result(current, first, session));
  current = first;

  // Reject same run_id even with newer timestamp
  EXPECT_FALSE(accept_mission_result(
      current,
      make_mission_result(session, "arm-1", "run-1", DrivePractice::Result::FAULTED, 200),
      session));

  // Reject older or equal timestamp even with new run_id
  EXPECT_FALSE(accept_mission_result(
      current,
      make_mission_result(session, "arm-2", "run-2", DrivePractice::Result::CANCELLED, 100),
      session));
  EXPECT_FALSE(accept_mission_result(
      current,
      make_mission_result(session, "arm-2", "run-2", DrivePractice::Result::CANCELLED, 90),
      session));

  // Accept newer timestamp with different run_id across CANCELLED and FAULTED
  const auto second = make_mission_result(
    session, "arm-2", "run-2", DrivePractice::Result::CANCELLED, 200);
  EXPECT_TRUE(accept_mission_result(current, second, session));
  current = second;

  const auto third = make_mission_result(
    session, "arm-3", "run-3", DrivePractice::Result::FAULTED, 300);
  EXPECT_TRUE(accept_mission_result(current, third, session));
}

TEST(DisplayDataTest, LegacyAndCurrentMessagesProduceIdenticalDisplays)
{
  // 1. AuthorityStatus vs AuthorityStatusV2
  {
    uamc_interfaces::msg::AuthorityStatus v1;
    v1.header.stamp.sec = 12;
    v1.header.stamp.nanosec = 345678901;
    v1.session_id = "sess-a";
    v1.arm_id = "arm-7";
    v1.run_id = "run-9";
    v1.revision = 42;
    v1.backend_session_id = "backend-3";
    v1.ready = true;
    v1.armed = true;
    v1.permitted = false;
    v1.faulted = true;
    v1.reason = "stop latched";

    uamc_interfaces::msg::AuthorityStatusV2 v2;
    v2.header.stamp = v1.header.stamp;
    v2.identity.session_id = v1.session_id;
    v2.identity.arm_id = v1.arm_id;
    v2.identity.run_id = v1.run_id;
    v2.revision = v1.revision;
    v2.backend_session_id = v1.backend_session_id;
    v2.ready = v1.ready;
    v2.armed = v1.armed;
    v2.permitted = v1.permitted;
    v2.faulted = v1.faulted;
    v2.reason = v1.reason;

    const auto d1 = to_display(v1);
    const auto d2 = to_display(v2);
    EXPECT_EQ(d1.stamp_ns, 12345678901LL);
    EXPECT_EQ(d1.stamp_ns, d2.stamp_ns);
    EXPECT_EQ(d1.session_id, d2.session_id);
    EXPECT_EQ(d1.arm_id, d2.arm_id);
    EXPECT_EQ(d1.run_id, d2.run_id);
    EXPECT_EQ(d1.revision, d2.revision);
    EXPECT_EQ(d1.backend_session_id, d2.backend_session_id);
    EXPECT_EQ(d1.ready, d2.ready);
    EXPECT_EQ(d1.armed, d2.armed);
    EXPECT_EQ(d1.permitted, d2.permitted);
    EXPECT_EQ(d1.faulted, d2.faulted);
    EXPECT_EQ(d1.reason, d2.reason);
  }

  // 2. MissionStatus vs MissionStatusV2
  {
    uamc_interfaces::msg::MissionStatus v1;
    v1.header.stamp.sec = 55;
    v1.header.stamp.nanosec = 123;
    v1.session_id = "sess-m";
    v1.arm_id = "arm-2";
    v1.run_id = "run-5";
    v1.task = "basic_heat";
    v1.phase = "bypass";
    v1.reason = "clear";
    v1.progress_m = 3.75;
    v1.outcome = DrivePractice::Result::COMPLETED;

    uamc_interfaces::msg::MissionStatusV2 v2;
    v2.header.stamp = v1.header.stamp;
    v2.identity.session_id = v1.session_id;
    v2.identity.arm_id = v1.arm_id;
    v2.identity.run_id = v1.run_id;
    v2.task = v1.task;
    v2.phase = v1.phase;
    v2.reason = v1.reason;
    v2.progress_m = v1.progress_m;
    v2.outcome = v1.outcome;

    const auto d1 = to_display(v1);
    const auto d2 = to_display(v2);
    EXPECT_EQ(d1.stamp_ns, 55000000123LL);
    EXPECT_EQ(d1.stamp_ns, d2.stamp_ns);
    EXPECT_EQ(d1.session_id, d2.session_id);
    EXPECT_EQ(d1.arm_id, d2.arm_id);
    EXPECT_EQ(d1.run_id, d2.run_id);
    EXPECT_EQ(d1.task, d2.task);
    EXPECT_EQ(d1.phase, d2.phase);
    EXPECT_EQ(d1.reason, d2.reason);
    EXPECT_DOUBLE_EQ(d1.progress_m, d2.progress_m);
    EXPECT_EQ(d1.outcome, d2.outcome);
  }

  // 3. StoppingAssessment vs StoppingAssessmentV2
  {
    uamc_interfaces::msg::StoppingAssessment v1;
    v1.header.stamp.sec = 7;
    v1.header.stamp.nanosec = 99;
    v1.reason = "clear horizon";

    uamc_interfaces::msg::StoppingAssessmentV2 v2;
    v2.header.stamp = v1.header.stamp;
    v2.reason = v1.reason;

    const auto d1 = to_display(v1);
    const auto d2 = to_display(v2);
    EXPECT_EQ(d1.stamp_ns, 7000000099LL);
    EXPECT_EQ(d1.stamp_ns, d2.stamp_ns);
    EXPECT_EQ(d1.reason, d2.reason);
  }

  // 4. DriveRequest vs DriveRequestV2
  {
    uamc_interfaces::msg::DriveRequest v1;
    v1.command.header.stamp.sec = 8;
    v1.command.header.stamp.nanosec = 500;
    v1.command.drive.speed = 1.25F;
    v1.session_id = "sess-d";
    v1.arm_id = "arm-4";
    v1.run_id = "run-8";

    uamc_interfaces::msg::DriveRequestV2 v2;
    v2.command = v1.command;
    v2.identity.session_id = v1.session_id;
    v2.identity.arm_id = v1.arm_id;
    v2.identity.run_id = v1.run_id;

    const auto d1 = to_display(v1);
    const auto d2 = to_display(v2);
    EXPECT_EQ(d1.stamp_ns, 8000000500LL);
    EXPECT_EQ(d1.stamp_ns, d2.stamp_ns);
    EXPECT_EQ(d1.session_id, d2.session_id);
    EXPECT_EQ(d1.arm_id, d2.arm_id);
    EXPECT_EQ(d1.run_id, d2.run_id);
    EXPECT_DOUBLE_EQ(d1.speed_mps, 1.25);
    EXPECT_DOUBLE_EQ(d1.speed_mps, d2.speed_mps);
  }

  // 5. AuthorizedDrive vs AuthorizedDriveV2
  {
    uamc_interfaces::msg::AuthorizedDrive v1;
    v1.command.header.stamp.sec = 9;
    v1.command.header.stamp.nanosec = 600;
    v1.command.drive.speed = 0.875F;
    v1.session_id = "sess-z";
    v1.arm_id = "arm-5";
    v1.run_id = "run-6";
    v1.backend_session_id = "backend-9";

    uamc_interfaces::msg::AuthorizedDriveV2 v2;
    v2.command = v1.command;
    v2.identity.session_id = v1.session_id;
    v2.identity.arm_id = v1.arm_id;
    v2.identity.run_id = v1.run_id;
    v2.backend_session_id = v1.backend_session_id;

    const auto d1 = to_display(v1);
    const auto d2 = to_display(v2);
    EXPECT_EQ(d1.stamp_ns, 9000000600LL);
    EXPECT_EQ(d1.stamp_ns, d2.stamp_ns);
    EXPECT_EQ(d1.session_id, d2.session_id);
    EXPECT_EQ(d1.arm_id, d2.arm_id);
    EXPECT_EQ(d1.run_id, d2.run_id);
    EXPECT_EQ(d1.backend_session_id, d2.backend_session_id);
    EXPECT_DOUBLE_EQ(d1.speed_mps, 0.875);
    EXPECT_DOUBLE_EQ(d1.speed_mps, d2.speed_mps);
  }
}
}  // namespace
}  // namespace uamc
