#include "task_display.hpp"

#include <cmath>
#include <cstdarg>
#include <cstdio>

#include "display_data.hpp"

namespace uamc
{
namespace
{
using uamc_interfaces::msg::DecisionRecord;
using uamc_interfaces::msg::LandmarkEvent;
using uamc_interfaces::msg::RouteProgress;
using uamc_interfaces::msg::SignalObservation;
using uamc_interfaces::msg::SignalState;
using uamc_interfaces::msg::TaskState;

std::string format(const char * pattern, ...) __attribute__((format(printf, 1, 2)));

std::string format(const char * pattern, ...)
{
  char buffer[512];
  va_list args;
  va_start(args, pattern);
  std::vsnprintf(buffer, sizeof buffer, pattern, args);
  va_end(args);
  return buffer;
}

std::string or_dash(const std::string & value) {return value.empty() ? "-" : value;}

std::string with_freshness(const std::string & body, Freshness freshness)
{
  return freshness == Freshness::Stale ? "(stale) " + body : body;
}

const char * state_name(uint8_t state)
{
  switch (state) {
    case TaskState::STATE_TRAVEL: return "travel";
    case TaskState::STATE_HOLD: return "hold";
    case TaskState::STATE_FINISH: return "finish";
    case TaskState::STATE_FAULT: return "fault";
    default: return "unknown";
  }
}

const char * status_name(uint8_t status)
{
  switch (status) {
    case RouteProgress::UNINITIALISED: return "uninitialised";
    case RouteProgress::ACQUIRING: return "acquiring";
    case RouteProgress::LOCALISED: return "localised";
    case RouteProgress::DEAD_RECKONING: return "dead reckoning";
    case RouteProgress::LOST: return "lost";
    default: return "unknown";
  }
}

const char * lamp_name(uint8_t state)
{
  switch (state) {
    case SignalState::RED: return "red";
    case SignalState::YELLOW: return "yellow";
    case SignalState::GREEN: return "green";
    default: return "unknown";
  }
}

const char * kind_name(uint8_t kind)
{
  switch (kind) {
    case LandmarkEvent::KIND_STOP_LINE: return "stop line";
    case LandmarkEvent::KIND_CROSSWALK: return "crosswalk";
    case LandmarkEvent::KIND_SIGN: return "sign";
    case LandmarkEvent::KIND_FINISH: return "finish";
    case LandmarkEvent::KIND_BAY: return "bay";
    default: return "landmark";
  }
}

const char * source_name(uint8_t source)
{
  switch (source) {
    case uamc_interfaces::msg::ObservationMeta::SOURCE_CAMERA: return "camera";
    case uamc_interfaces::msg::ObservationMeta::SOURCE_LIDAR: return "lidar";
    case uamc_interfaces::msg::ObservationMeta::SOURCE_WIFI: return "wifi";
    case uamc_interfaces::msg::ObservationMeta::SOURCE_TRUTH: return "truth";
    case uamc_interfaces::msg::ObservationMeta::SOURCE_FUSED: return "fused";
    default: return "unknown source";
  }
}
}  // namespace

std::string source_label(const uamc_interfaces::msg::ObservationMeta & meta)
{
  std::string label = source_name(meta.source);
  if (!meta.source_id.empty()) {
    label += " (" + meta.source_id + ")";
  }
  return label;
}

std::string task_text(const TaskState * message, Freshness freshness)
{
  if (!message || freshness == Freshness::Never) {
    return "Task: no data";
  }
  std::string body = format("Task %s  |  handler %s  |  phase %s\nState %s%s  |  epoch %u",
      or_dash(message->task_id).c_str(), or_dash(message->handler).c_str(),
      or_dash(message->phase).c_str(), state_name(message->state),
      message->hold ? " (hold commanded)" : "", message->epoch);
  if (message->reverse_allowed) {
    body += "  |  reverse allowed";
  }
  body += "\nReason: " + or_dash(message->reason);
  return with_freshness(body, freshness);
}

std::string decision_text(const DecisionRecord * message, Freshness freshness)
{
  if (!message || freshness == Freshness::Never) {
    return "Decision: no data";
  }
  std::string body = "Speed cap ";
  body += message->speed_capped ?
    format("%.2f m/s from %s", message->speed_cap_mps, or_dash(message->cap_owner).c_str()) :
    std::string("none");
  body += "  |  Hold ";
  body += message->hold ? "yes, " + or_dash(message->hold_owner) : std::string("no");
  body += "\nPath owner " + or_dash(message->path_owner) + "  |  reference " +
    or_dash(message->reference_source);
  body += format("  |  %zu proposal%s", message->proposals.size(),
      message->proposals.size() == 1 ? "" : "s");
  for (const auto & proposal : message->proposals) {
    body += "\n  " + proposal.handler_id + ": ";
    body += proposal.has_speed_cap ? format("cap %.2f m/s", proposal.speed_cap_mps) :
      std::string("no cap");
    if (proposal.hold) {
      body += ", hold";
    }
    if (proposal.wants_path) {
      body += ", wants path";
    }
    if (!proposal.feature_id.empty()) {
      body += " (" + proposal.feature_id + ")";
    }
  }
  body += "\nReason: " + or_dash(message->reason);
  return with_freshness(body, freshness);
}

std::string progress_text(const RouteProgress * message, Freshness freshness)
{
  if (!message || freshness == Freshness::Never) {
    return "Route progress: no data";
  }
  std::string body = format("Route %s  |  %s%s\nEdge %s  s %.2f m  |  along route %.2f m",
      or_dash(message->route_id).c_str(), status_name(message->status),
      message->frozen ? " (corrections frozen)" : "", or_dash(message->edge_id).c_str(),
      message->s_m, message->route_s_m);
  if (message->d_valid) {
    body += format("\nOffset %.2f m left", message->d_m);
    if (message->psi_valid) {
      body += format("  |  heading error %.2f rad", message->psi_rad);
    }
  }
  const bool corrected = message->correction_stamp.sec != 0 || message->correction_stamp.nanosec != 0;
  if (corrected) {
    body += format("\nLast correction %.1f s ago (%.2f m at %s)", message->correction_age_s,
        message->correction_size_m, or_dash(message->correction_landmark_id).c_str());
  } else {
    body += "\nNo correction yet";
  }
  body += format("  |  snaps %u accepted, %u rejected", message->snaps_accepted,
      message->snaps_rejected);
  if (!message->reason.empty()) {
    body += "\nReason: " + message->reason;
  }
  return with_freshness(body, freshness);
}

std::string signals_text(const SignalObservation * message, Freshness freshness, int64_t now_ns)
{
  if (!message || freshness == Freshness::Never) {
    return "Signals: no data";
  }
  std::string body = "Signals from " + source_label(message->meta);
  if (!message->meta.valid) {
    body += " (source reports invalid: " + or_dash(message->meta.reason) + ")";
  }
  if (message->signals.empty()) {
    body += "\nNo signal in view";
  }
  for (const auto & signal : message->signals) {
    body += format("\n  %s (%s): %s", or_dash(signal.movement_id).c_str(),
        or_dash(signal.signal_id).c_str(), lamp_name(signal.state));
    const int64_t since = stamp_to_ns(signal.state_since);
    if (since > 0 && now_ns >= since) {
      body += format(" for %.1f s", static_cast<double>(now_ns - since) * 1e-9);
    }
  }
  return with_freshness(body, freshness);
}

std::map<std::string, uint8_t> signal_states(const SignalObservation & message)
{
  std::map<std::string, uint8_t> states;
  if (!message.meta.valid) {
    return states;
  }
  for (const auto & signal : message.signals) {
    auto found = states.find(signal.signal_id);
    if (found == states.end()) {
      states[signal.signal_id] = signal.state;
    } else if (found->second == SignalState::UNKNOWN) {
      found->second = signal.state;
    }
  }
  return states;
}

void LandmarkLog::add(const LandmarkEvent & event)
{
  if (event.event != LandmarkEvent::EVENT_CROSSED) {
    return;
  }
  const std::string label = event.landmark_id.empty() ?
    std::string("unassociated ") + kind_name(event.kind) :
    event.landmark_id + " (" + kind_name(event.kind) + ")";
  passes_.push_back({label, source_label(event.meta), stamp_to_ns(event.header.stamp)});
  while (passes_.size() > capacity_) {
    passes_.pop_front();
  }
}

std::string LandmarkLog::text(int64_t now_ns) const
{
  if (passes_.empty()) {
    return "Landmark passes: none yet";
  }
  std::string body = "Landmark passes (newest first)";
  for (auto it = passes_.rbegin(); it != passes_.rend(); ++it) {
    body += "\n  " + it->label;
    if (it->stamp_ns > 0 && now_ns >= it->stamp_ns) {
      body += format("  %.1f s ago", static_cast<double>(now_ns - it->stamp_ns) * 1e-9);
    }
    body += "  [" + it->source + "]";
  }
  return body;
}
}  // namespace uamc
