#ifndef UAMC_MISSION__COURSE_CONTEXT_HPP_
#define UAMC_MISSION__COURSE_CONTEXT_HPP_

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

private:
  std::shared_ptr<const uamc_course::CourseSnapshot> snapshot_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__COURSE_CONTEXT_HPP_
