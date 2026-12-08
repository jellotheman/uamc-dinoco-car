// The watchdog reports /scan age on /diagnostics, because the LiDAR driver goes silent
// (it does not exit) when the sensor is unplugged.
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include "scan_watchdog.hpp"

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{

class ScanWatchdogTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void start(double timeout_s)
  {
    watchdog_ = std::make_shared<uamc::bringup::ScanWatchdog>(
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("stale_timeout_s", timeout_s)}));
    probe_ = std::make_shared<rclcpp::Node>("scan_watchdog_probe");
    scan_pub_ = probe_->create_publisher<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS());
    diag_sub_ = probe_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10, [this](diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
        for (const auto & status : msg->status) {
          if (status.name.rfind("scan_watchdog: ", 0) == 0) {last_ = status; have_ = true;}
        }
      });
    executor_.add_node(watchdog_);
    executor_.add_node(probe_);
  }

  template<typename Pred>
  bool wait(Pred pred, std::chrono::milliseconds limit)
  {
    const auto end = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(20ms);
      if (have_ && pred(last_)) {return true;}
    }
    return false;
  }

  std::string value(const std::string & key) const
  {
    for (const auto & kv : last_.values) {
      if (kv.key == key) {return kv.value;}
    }
    return "<missing>";
  }

  std::shared_ptr<uamc::bringup::ScanWatchdog> watchdog_;
  std::shared_ptr<rclcpp::Node> probe_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  DiagnosticStatus last_;
  bool have_{false};
};

TEST_F(ScanWatchdogTest, ReportsErrorWhenNoScanEverArrives)
{
  start(0.3);
  ASSERT_TRUE(wait([](const auto & s) {return s.level == DiagnosticStatus::ERROR;}, 3s));
}

TEST_F(ScanWatchdogTest, NoScanYetIsReportedAsNever)
{
  start(0.3);
  ASSERT_TRUE(wait([](const auto & s) {return s.level == DiagnosticStatus::ERROR;}, 3s));
  EXPECT_EQ(value("scan_receipt_age_s"), "never");
}

TEST_F(ScanWatchdogTest, FreshScansAreOkAndSilenceBecomesStale)
{
  start(0.5);
  const auto end = std::chrono::steady_clock::now() + 2500ms;
  bool ok = false;
  while (std::chrono::steady_clock::now() < end && !ok) {
    scan_pub_->publish(sensor_msgs::msg::LaserScan());
    executor_.spin_some(50ms);
    // The updater also publishes a "starting up" placeholder at OK: a scan age proves a
    // real report.
    ok = have_ && last_.level == DiagnosticStatus::OK && value("scan_receipt_age_s") != "never" &&
      value("scan_receipt_age_s") != "<missing>";
  }
  ASSERT_TRUE(ok);
  // Stop publishing: the age grows past the timeout.
  ASSERT_TRUE(wait([](const auto & s) {return s.level == DiagnosticStatus::ERROR;}, 3s));
  EXPECT_NE(value("scan_receipt_age_s"), "<missing>");
  EXPECT_NE(value("scan_receipt_age_s"), "never");
}

}  // namespace
