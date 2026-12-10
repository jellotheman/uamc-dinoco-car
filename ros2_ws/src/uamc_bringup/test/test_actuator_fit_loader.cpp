// The calibration actuator_fit writes, read by the real A2 loader the physical adapter uses.
// Fixtures come from the synthetic recording generator; the fitter runs as the installed script.
#include <gtest/gtest.h>

#include <stdlib.h>
#include <sys/wait.h>

#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "actuator_calibration.hpp"

using namespace uamc::physical_adapter;

namespace
{

int run(const std::string & command)
{
  const int status = std::system(command.c_str());
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

std::string read_file(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

class FitLoader : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char path[] = "/tmp/uamc-fit-loader-XXXXXX";
    ASSERT_NE(::mkdtemp(path), nullptr);
    dir_ = path;
    ASSERT_EQ(run(std::string("python3 '") + ACTUATOR_SYNTHETIC_SCRIPT + "' '" + dir_ + "'"), 0);
  }
  void TearDown() override {EXPECT_EQ(run("rm -rf '" + dir_ + "'"), 0);}

  int fit(const std::string & name)
  {
    return run(std::string("python3 '") + ACTUATOR_FIT_SCRIPT + "' --throttle '" + dir_ +
               "/throttle.jsonl' --steer '" + dir_ + "/steer.jsonl' --out '" + dir_ + "/" + name +
               ".yaml' --report '" + dir_ + "/" + name + ".json' >/dev/null 2>&1");
  }
  std::string dir_;
};

TEST_F(FitLoader, TheStrictLoaderAcceptsTheFittedFile)
{
  ASSERT_EQ(fit("cal"), 0);
  ActuatorCalibration calibration;
  ASSERT_NO_THROW(calibration = load_calibration_file(dir_ + "/cal.yaml")) << read_file(dir_ + "/cal.yaml");
  EXPECT_EQ(calibration.version, 1);
  EXPECT_NE(calibration.provenance.firmware.find("LEGACY_PWM"), std::string::npos);
  EXPECT_NE(calibration.provenance.reference.find("throttle.jsonl"), std::string::npos);
  EXPECT_GE(calibration.throttle.samples.size(), 4U);
  EXPECT_GE(calibration.steering.samples.size(), 5U);
  EXPECT_DOUBLE_EQ(calibration.throttle.samples.front().input, 0.0);
  EXPECT_DOUBLE_EQ(calibration.throttle.samples.front().output, 0.0);
  EXPECT_DOUBLE_EQ(calibration.neutral_command().throttle, 0.0);
}

TEST_F(FitLoader, TheTablesRoundTripThroughMapCommand)
{
  ASSERT_EQ(fit("cal"), 0);
  const ActuatorCalibration calibration = load_calibration_file(dir_ + "/cal.yaml");
  for (const auto & point : calibration.throttle.samples) {
    EXPECT_NEAR(calibration.map_command(point.input, 0.0).throttle, point.output, 1e-9) << point.input;
  }
  for (const auto & point : calibration.steering.samples) {
    EXPECT_NEAR(calibration.map_command(0.3, point.input).steering, point.output, 1e-9) << point.input;
  }
  // A speed asked for between two measured points is a command between theirs, never beyond.
  const auto & a = calibration.throttle.samples[2];
  const auto & b = calibration.throttle.samples[3];
  const double mid = calibration.map_command(0.5 * (a.input + b.input), 0.0).throttle;
  EXPECT_GT(mid, a.output);
  EXPECT_LT(mid, b.output);
  EXPECT_LE(calibration.map_command(0.5, 0.0).throttle, 0.45);
}

TEST_F(FitLoader, TheMeasuredRangeServesTheCapsTheAdapterChecks)
{
  ASSERT_EQ(fit("cal"), 0);
  const ActuatorCalibration calibration = load_calibration_file(dir_ + "/cal.yaml");
  const double speed = 0.5 * (calibration.min_moving_speed() + calibration.max_measured_speed());
  EXPECT_NO_THROW(calibration.validate_caps(speed, 0.50));
  EXPECT_ANY_THROW(calibration.validate_caps(calibration.max_measured_speed() + 0.1, 0.50));
  EXPECT_ANY_THROW(calibration.validate_caps(speed, 0.70));  // beyond the measured steering
  EXPECT_LT(calibration.min_measured_steering(), 0.0);
  EXPECT_GT(calibration.max_measured_steering(), 0.0);
}

TEST_F(FitLoader, CalibrationCheckReadsTheSameFile)
{
  ASSERT_EQ(fit("cal"), 0);
  EXPECT_EQ(run(std::string("'") + CALIBRATION_CHECK_PATH + "' '" + dir_ + "/cal.yaml' --max-speed 0.3 --max-steering 0.5 >/dev/null"), 0);
  EXPECT_EQ(run(std::string("'") + CALIBRATION_CHECK_PATH + "' '" + dir_ + "/cal.yaml' --max-speed 0.3 --max-steering 0.9 >/dev/null 2>&1"), 1);
}

TEST_F(FitLoader, ARejectedFitWritesNoCalibration)
{
  // Truncate the throttle recording: no end record, so the fit refuses it.
  ASSERT_EQ(run("head -n 200 '" + dir_ + "/throttle.jsonl' > '" + dir_ + "/cut.jsonl'"), 0);
  EXPECT_EQ(run(std::string("python3 '") + ACTUATOR_FIT_SCRIPT + "' --throttle '" + dir_ +
                "/cut.jsonl' --steer '" + dir_ + "/steer.jsonl' --out '" + dir_ + "/c.yaml' --report '" +
                dir_ + "/c.json' >/dev/null 2>&1"), 1);
  EXPECT_NE(::access((dir_ + "/c.yaml").c_str(), F_OK), 0);
  EXPECT_NE(read_file(dir_ + "/c.json").find("run_not_completed"), std::string::npos);
}

}  // namespace
