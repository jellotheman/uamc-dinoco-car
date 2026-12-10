// Starts the Nav2 host on a parameters file, optionally drives it, and exits.
// It exists for tests and for measuring the host's start-up and shutdown in a
// process of its own: it publishes an identity odom -> base_link transform so
// the host's costmap can activate.
//
//   tracker_probe PARAMS_FILE [--lookahead M] [--cycles N] [--dump] [--hold]
//
// --dump prints the host node's parameters as JSON, --cycles runs N tracking
// cycles at 30 ms on a straight path and prints the counts, --hold then waits
// for SIGINT so the shutdown path can be tested.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <memory>
#include <string>
#include <thread>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "uamc_tracking/tracker.hpp"
#include "uamc_tracking_nav2/nav2_controller_tracker.hpp"

namespace
{
using namespace std::chrono_literals;

std::string json_string(const std::string & text)
{
  std::string out = "\"";
  for (const char c : text) {
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c;
  }
  return out + "\"";
}

std::string json_value(const rclcpp::Parameter & parameter)
{
  switch (parameter.get_type()) {
    case rclcpp::ParameterType::PARAMETER_BOOL:
      return parameter.as_bool() ? "true" : "false";
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      return std::to_string(parameter.as_int());
    case rclcpp::ParameterType::PARAMETER_DOUBLE: {
        std::ostringstream out;
        out << std::setprecision(17) << parameter.as_double();
        return out.str();
      }
    case rclcpp::ParameterType::PARAMETER_STRING:
      return json_string(parameter.as_string());
    default:
      return json_string(parameter.value_to_string());
  }
}

void dump(const rclcpp_lifecycle::LifecycleNode & node)
{
  const auto names = node.list_parameters({}, 0).names;
  std::cout << "{";
  for (size_t i = 0; i < names.size(); ++i) {
    std::cout << (i ? "," : "") << json_string(names[i]) << ":"
              << json_value(node.get_parameter(names[i]));
  }
  std::cout << "}" << std::endl;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::string file;
  double lookahead = 0.60;
  long cycles = 0;
  bool dump_parameters = false;
  bool hold = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--lookahead" && i + 1 < argc) {
      lookahead = std::atof(argv[++i]);
    } else if (arg == "--cycles" && i + 1 < argc) {
      cycles = std::atol(argv[++i]);
    } else if (arg == "--dump") {
      dump_parameters = true;
    } else if (arg == "--hold") {
      hold = true;
    } else if (file.empty() && arg.rfind("--", 0) != 0) {
      file = arg;
    }
  }
  if (file.empty()) {
    std::cerr << "usage: tracker_probe PARAMS_FILE [--lookahead M] [--cycles N] [--dump] [--hold]\n";
    return 2;
  }

  auto tf_node = std::make_shared<rclcpp::Node>("tracker_probe_tf");
  tf2_ros::TransformBroadcaster broadcaster(tf_node);
  std::atomic<bool> publishing{true};
  std::thread tf_thread([&]() {
      while (publishing) {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = tf_node->now();
        transform.header.frame_id = "odom";
        transform.child_frame_id = "base_link";
        transform.transform.rotation.w = 1.0;
        broadcaster.sendTransform(transform);
        std::this_thread::sleep_for(20ms);
      }
    });

  int status = 0;
  {
    uamc::TrackerConfig config{"tracker", 0.232, lookahead, 0.50, 0.35, file};
    std::shared_ptr<uamc::Tracker> tracker;
    try {
      tracker = uamc::load_tracker("uamc_tracking_nav2/Nav2ControllerTracker", config);
    } catch (const std::exception & error) {
      std::cerr << "load failed: " << error.what() << std::endl;
      status = 1;
    }
    if (tracker) {
      auto host = std::dynamic_pointer_cast<uamc::Nav2ControllerTracker>(tracker);
      if (dump_parameters && host) {
        dump(*host->node());
      }
      long ok = 0;
      long done = 0;
      uamc::ReferencePath path;
      path.id = 1;
      for (double x = 0.35; x <= 1.0001; x += 0.05) {
        path.poses.push_back({x, 0.0, 0.0});
      }
      while (done < cycles && rclcpp::ok()) {
        uamc::TrackerState state;
        state.stamp_ns = tf_node->now().nanoseconds();
        path.stamp_ns = state.stamp_ns;
        const auto result = tracker->track(path, 0.16, state);
        ok += result.steering ? 1 : 0;
        ++done;
        std::this_thread::sleep_for(30ms);
      }
      if (cycles > 0) {
        std::cout << "cycles=" << done << " steering=" << ok << std::endl;
        status = ok > 0 ? 0 : 1;
      }
      if (hold) {
        std::cout << "holding" << std::endl;
        while (rclcpp::ok()) {
          std::this_thread::sleep_for(50ms);
        }
      }
    }
    // The tracker is destroyed here: after rclcpp::shutdown() when SIGINT
    // ended the hold, as in the mission process.
  }
  publishing = false;
  tf_thread.join();
  rclcpp::shutdown();
  std::cout << "done" << std::endl;
  return status;
}
