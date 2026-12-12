#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_mission/task_runner.hpp"

namespace uamc
{
namespace
{
// A task's evidence, reduced to what the fake handlers read.
struct FakeEvidence
{
  bool done{false};
  const char * fault{nullptr};
  HoldDirective hold{HoldDirective::ReleaseWhenStopped};
  bool claim_path{false};
};

class FakeHandler : public RuleHandler<FakeEvidence>
{
public:
  FakeHandler(std::string id, double start_m, std::vector<double> & starts)
  : id_(std::move(id))
  {
    starts.push_back(start_m);
  }
  const char * id() const override {return id_.c_str();}
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const FakeEvidence & evidence) override
  {
    last_input = input;
    Proposal proposal;
    proposal.handler = id_;
    proposal.hold = evidence.hold;
    proposal.owns_path = evidence.claim_path;
    proposal.narrative = {"driving", id_.c_str()};
    proposal.fault = evidence.fault;
    done_ = evidence.done;
    return proposal;
  }
  bool done() const override {return done_;}
  HandlerInput last_input{};

private:
  std::string id_;
  bool done_{false};
};

struct FakeRun
{
  explicit FakeRun(std::vector<std::string> script)
  : runner("Fake", std::move(script),
      [this](std::string_view kind, double start_m, std::size_t step)
      -> std::unique_ptr<RuleHandler<FakeEvidence>> {
        if (kind != "a" && kind != "b") {return nullptr;}
        steps.push_back(step);
        return std::make_unique<FakeHandler>(std::string(kind), start_m, starts);
      },
      0.16, 0.015, 0.45) {}

  TaskRunner<FakeEvidence>::Tick tick(
    double along_m, FakeEvidence evidence = {}, const char * lost = nullptr)
  {
    now_ns += 100'000'000;
    return runner.tick(
      now_ns, std::nullopt, along_m, evidence, MeasuredMotion{now_ns, 0.1}, 0.05, lost);
  }

  std::vector<double> starts;
  std::vector<std::size_t> steps;
  std::int64_t now_ns{0};
  TaskRunner<FakeEvidence> runner;
};

TEST(TaskRunner, RefusesAnEmptyOrUnknownHandlerList)
{
  EXPECT_THROW(FakeRun({}), std::invalid_argument);
  EXPECT_THROW(FakeRun({"a", "z"}), std::invalid_argument);
}

TEST(TaskRunner, ActivatesTheNextHandlerWhereTheLastHandedOn)
{
  FakeRun run({"a", "b"});
  ASSERT_STREQ(run.runner.live().id(), "a");
  const auto travel = run.tick(0.4);
  EXPECT_EQ(travel.outcome.state, TaskState::Travel);
  EXPECT_DOUBLE_EQ(travel.outcome.speed_mps, 0.16);
  EXPECT_DOUBLE_EQ(travel.arbiter.steering_rad, 0.05);
  EXPECT_EQ(travel.fault_reason, nullptr);

  run.tick(1.25, {true});
  EXPECT_STREQ(run.runner.live().id(), "b");
  // Validation built one of each kind at 0, then "a" at 0 and "b" where "a" handed on.
  EXPECT_EQ(run.starts, (std::vector<double>{0.0, 0.0, 0.0, 1.25}));
}

TEST(TaskRunner, TheFactoryIsToldWhichEntryOfTheListItMakes)
{
  // A route task lists one kind more than once (a crosswalk before and after the junction): the
  // factory binds each entry to its own feature by the entry's place in the list.
  FakeRun run({"a", "b", "a"});
  run.tick(1.0, {true});
  run.tick(2.0, {true});
  ASSERT_STREQ(run.runner.live().id(), "a");
  // Validation asked for every entry, then the run activated them one after another.
  EXPECT_EQ(run.steps, (std::vector<std::size_t>{0, 1, 2, 0, 1, 2}));
}

TEST(TaskRunner, AnExhaustedListFaultsTheRunForGood)
{
  FakeRun run({"a"});
  const auto end = run.tick(2.0, {true});
  EXPECT_STREQ(end.fault_reason, "The Fake handler list ended before the finish");
  const auto later = run.tick(2.1);
  EXPECT_STREQ(later.fault_reason, "The Fake handler list ended before the finish");
  ASSERT_EQ(later.arbiter.proposals.size(), 1u);
  EXPECT_EQ(later.arbiter.proposals[0].handler, "run");
  EXPECT_EQ(later.outcome.state, TaskState::Fault);
}

TEST(TaskRunner, LatchesTheFirstFaultFromAHandlerTheArbiterOrTheAdapter)
{
  FakeRun handler({"a"});
  EXPECT_STREQ(handler.tick(0.1, {false, "rule broken"}).fault_reason, "rule broken");
  EXPECT_STREQ(handler.tick(0.2, {}, "evidence lost").fault_reason, "rule broken");

  FakeRun path({"a"});
  EXPECT_STREQ(
    path.tick(0.1, {false, nullptr, HoldDirective::ReleaseWhenStopped, true}).fault_reason,
    "Conflicting rule handler path ownership");

  FakeRun adapter({"a"});
  const auto lost = adapter.tick(0.1, {}, "evidence lost");
  EXPECT_STREQ(lost.fault_reason, "evidence lost");
  EXPECT_EQ(lost.outcome.state, TaskState::Fault);
  EXPECT_EQ(lost.outcome.fault, TaskFault::RequiredEvidenceLost);
}

TEST(TaskRunner, HandlersSeeTheHoldInForceAndTheirPosition)
{
  FakeRun run({"a"});
  run.tick(0.3, {false, nullptr, HoldDirective::Wait});
  const auto & handler = static_cast<const FakeHandler &>(run.runner.live());
  EXPECT_FALSE(handler.last_input.hold_started_ns);
  run.tick(0.3, {false, nullptr, HoldDirective::Wait});
  EXPECT_EQ(handler.last_input.hold_started_ns, 100'000'000);
  EXPECT_DOUBLE_EQ(handler.last_input.along_track_m, 0.3);
}
}  // namespace
}  // namespace uamc
