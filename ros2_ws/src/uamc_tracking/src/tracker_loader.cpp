#include <stdexcept>
#include <utility>

#include "pluginlib/class_loader.hpp"
#include "uamc_tracking/tracker.hpp"

namespace uamc
{
namespace
{
// The loader must outlive the instance it created. The instance is declared
// last so it is destroyed first.
struct Loaded
{
  std::unique_ptr<pluginlib::ClassLoader<Tracker>> loader;
  pluginlib::UniquePtr<Tracker> instance;
};
}  // namespace

std::shared_ptr<Tracker> load_tracker(const std::string & class_name, const TrackerConfig & config)
{
  auto loaded = std::make_shared<Loaded>();
  loaded->loader = std::make_unique<pluginlib::ClassLoader<Tracker>>(
    "uamc_tracking", "uamc::Tracker");
  try {
    loaded->instance = loaded->loader->createUniqueInstance(class_name);
  } catch (const pluginlib::PluginlibException & error) {
    std::string known;
    for (const auto & name : loaded->loader->getDeclaredClasses()) {
      known += (known.empty() ? "" : ", ") + name;
    }
    throw std::runtime_error(
      "Unknown tracker class '" + class_name + "' (known: " + known + "): " + error.what());
  }
  loaded->instance->initialize(config);
  return std::shared_ptr<Tracker>(loaded, loaded->instance.get());
}
}  // namespace uamc
