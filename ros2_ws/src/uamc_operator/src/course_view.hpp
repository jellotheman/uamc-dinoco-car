#pragma once

#include <optional>
#include <vector>

#include <QJsonObject>
#include <QPointF>
#include <QWidget>

namespace uamc
{
struct Pose2d
{
  double x{};
  double y{};
  double yaw{};
};

class CourseView : public QWidget
{
public:
  CourseView(const QJsonObject & settings, QWidget * parent);
  void update_observations(
    std::optional<Pose2d> car, std::vector<QPointF> lane, std::vector<QPointF> scan);
  void set_follow(bool enabled);

protected:
  void paintEvent(QPaintEvent * event) override;

private:
  std::vector<QPointF> center_;
  std::vector<QPointF> left_;
  std::vector<QPointF> right_;
  double lane_width_{};
  double paint_width_{};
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
};
}  // namespace uamc
