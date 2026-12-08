#include "clock_mapper.hpp"

namespace uamc::sensor_bridge
{

void ClockMapper::observe(int64_t esp32_us, int64_t host_receipt_ns)
{
  if (!window_.empty() &&
    (esp32_us < last_esp32_us_ || host_receipt_ns - last_host_ns_ > config_.silence_reset_ns))
  {
    window_.clear();
    observations_ = 0;
  }
  ++observations_;
  last_esp32_us_ = esp32_us;
  last_host_ns_ = host_receipt_ns;

  const int64_t offset = host_receipt_ns - esp32_us * 1000;
  while (!window_.empty() && window_.back().second >= offset) {
    window_.pop_back();
  }
  window_.emplace_back(host_receipt_ns, offset);
  while (window_.front().first < host_receipt_ns - config_.window_ns) {
    window_.pop_front();
  }
}

void ClockMapper::reset()
{
  window_.clear();
  observations_ = 0;
}

std::optional<int64_t> ClockMapper::map(int64_t esp32_us) const
{
  if (!ready()) {
    return std::nullopt;
  }
  return esp32_us * 1000 + window_.front().second;
}

}  // namespace uamc::sensor_bridge
