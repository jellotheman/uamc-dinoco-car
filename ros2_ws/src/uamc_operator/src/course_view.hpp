#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <QJsonObject>
#include <QPointF>
#include <QWidget>

#include "course_model.hpp"

namespace uamc
{
class CourseView : public QWidget
{
public:
  // `course` is the drawing of the session's course (see course_model.hpp): a course session's, or
  // a Qualification or Basic course's from the same `course_view.json` (an archived recording's
  // from its lane segments, `legacy_course_model`). The planned obstacle comes from the settings.
  CourseView(
    const QJsonObject & settings, std::optional<CourseModel> course, QWidget * parent);
  void update_observations(
    std::optional<Pose2d> car, std::vector<QPointF> lane, std::vector<QPointF> scan);
  // Course session only: the car as the course matcher puts it on the map, and the state of each
  // signal head (overlay signal ID to SignalState value; a head not listed is unknown).
  void update_course_state(
    std::optional<Pose2d> map_car, std::map<std::string, uint8_t> signal_states);
  void set_follow(bool enabled);
  bool has_course() const {return course_.has_value();}
  bool map_pose_drawn() const {return course_ && map_car_;}

protected:
  void paintEvent(QPaintEvent * event) override;

private:
  void paint_course(QPainter & painter);
  bool course_session_{false};
  double front_{};
  double rear_{};
  double half_width_{};
  std::optional<Pose2d> obstacle_;
  double obstacle_length_{};
  double obstacle_width_{};
  std::optional<Pose2d> car_;
  std::vector<QPointF> lane_;
  std::vector<QPointF> scan_;
  bool follow_{false};
  std::optional<CourseModel> course_;
  std::optional<Pose2d> map_car_;
  std::map<std::string, uint8_t> signal_states_;
};
}  // namespace uamc
