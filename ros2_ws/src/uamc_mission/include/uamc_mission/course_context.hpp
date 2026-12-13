#ifndef UAMC_MISSION__COURSE_CONTEXT_HPP_
#define UAMC_MISSION__COURSE_CONTEXT_HPP_

#include <algorithm>
#include <memory>
#include <string>

#include "uamc_course/snapshot.hpp"
#include "uamc_mission/bypass.hpp"

namespace uamc
{
// What mission reads from the course. The values come from the typed course snapshot (T1), never
// from a mission parameter. The existing Basic and Qualification scenes have no course file yet,
// so a null snapshot means today's course: traffic keeps right, no revision.
class CourseContext
{
public:
  CourseContext() = default;
  explicit CourseContext(std::shared_ptr<const uamc_course::CourseSnapshot> snapshot)
  : snapshot_(std::move(snapshot)) {}

  uamc_course::TrafficSide traffic_side() const
  {
    return snapshot_ ? snapshot_->traffic_side() : uamc_course::TrafficSide::KeepRight;
  }
  // The revision recorded in TaskState and DecisionRecord; empty without a course.
  std::string revision() const {return snapshot_ ? snapshot_->revision() : std::string{};}
  // The bypass passes on the side of oncoming traffic.
  BypassSide bypass_side() const
  {
    return traffic_side() == uamc_course::TrafficSide::KeepLeft ? BypassSide::Right : BypassSide::Left;
  }

  // The course declares a bus lane (a zone with a bus-only `lane_use` rule). A bypass must never enter
  // it. Basic knows its place on the course only through the camera, so it cannot tell where its
  // bypass would go: on a course with a bus lane Basic holds instead of bypassing (T12). The route
  // tasks know their pose on the map and hold only when their own bypass would overlap the lane.
  bool has_bus_lane() const
  {
    if (!snapshot_) {
      return false;
    }
    const auto & zones = snapshot_->overlay().zones;
    return std::any_of(zones.begin(), zones.end(), [](const uamc_course::Zone & zone) {
        return zone.kind == "bus_lane" || std::any_of(zone.rules.begin(), zone.rules.end(),
          [](const uamc_course::ZoneRule & rule) {
            const auto allowed = rule.params.find("allowed");
            return rule.type == "lane_use" && allowed != rule.params.end() && allowed->second == "bus_only";
          });
      });
  }

private:
  std::shared_ptr<const uamc_course::CourseSnapshot> snapshot_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__COURSE_CONTEXT_HPP_
