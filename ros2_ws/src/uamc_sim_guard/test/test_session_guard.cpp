#include <fstream>
#include <stdexcept>
#include <string>

#include "gtest/gtest.h"
#include "uamc_sim_guard/session_guard.hpp"

using uamc_sim_guard::file_refusal;
using uamc_sim_guard::refusal;
using uamc_sim_guard::require_simulation;

TEST(Guard, OnlyASimulationSessionMayStart)
{
  EXPECT_EQ(refusal(R"({"environment": "Simulation", "task": "obstacle_stop"})"), "");
  EXPECT_NE(refusal(R"({"environment": "Physical"})"), "");
  EXPECT_NE(refusal(R"({"environment": "simulation"})"), "");
  EXPECT_NE(refusal(R"({"task": "obstacle_stop"})"), "");
  EXPECT_NE(refusal("not json: ["), "");
  EXPECT_NE(refusal("[1, 2]"), "");
  EXPECT_NE(refusal(""), "");
  EXPECT_NE(file_refusal("/nonexistent/session.json"), "");
  EXPECT_NE(file_refusal(""), "");
}

TEST(Guard, RequireSimulationNeedsTheSessionFileAndSimulationTime)
{
  const std::string path = ::testing::TempDir() + "guard_session.json";
  {
    std::ofstream file(path);
    file << R"({"environment": "Physical"})";
  }
  try {
    require_simulation("demo node", path, true);
    FAIL() << "a physical session must refuse";
  } catch (const std::runtime_error & error) {
    EXPECT_NE(std::string(error.what()).find("demo node refuses to start"), std::string::npos);
    EXPECT_NE(std::string(error.what()).find("simulation only"), std::string::npos);
  }
  {
    std::ofstream file(path);
    file << R"({"environment": "Simulation"})";
  }
  EXPECT_NO_THROW(require_simulation("demo node", path, true));
  EXPECT_THROW(require_simulation("demo node", path, false), std::runtime_error);
  EXPECT_THROW(require_simulation("demo node", "", true), std::runtime_error);
}
