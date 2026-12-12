#pragma once

#include <optional>
#include <string>
#include <vector>

#include <QJsonObject>
#include <QPointF>
#include <QRectF>

namespace uamc
{
struct Pose2d
{
  double x{};
  double y{};
  double yaw{};
};

// What the course panel draws for a course session. Built from `course_view.json` (the section
// of the exported course snapshot, the world index and the planned route; see the practice
// launch). Plain data, no widgets: the geometry is already in course metres, which is the
// simulator's world frame and the `map` frame.
struct CourseLane
{
  QPointF from;
  QPointF to;
  bool dotted{false};
  bool ring{false};
};

struct CourseStopLine
{
  std::string id;
  Pose2d at;  // on the lane centre, yaw is the travel direction
  bool yield{false};
  std::string signal_id;  // the signal head that controls it, if any
};

struct CourseFinishLine
{
  std::string id;
  Pose2d at;  // on the lane centre, yaw is the travel direction
};

struct CourseCrosswalk
{
  std::string id;
  Pose2d at;  // centre
  double length_m{};
  double width_m{};
};

struct CourseSign
{
  std::string id;
  std::string type;
  Pose2d at;
};

struct CourseBay
{
  std::string id;
  Pose2d at;
  double length_m{};
  double width_m{};
};

struct CourseSignal
{
  std::string id;
  Pose2d at;  // the signal head beside the road
  std::string stop_line;
  std::vector<std::string> movements;
};

struct CourseRoundabout
{
  std::string id;
  QPointF centre;
};

struct CourseRoute
{
  std::string start;
  std::string to;
  double length_m{};
  std::vector<int> edges;
  std::vector<QPointF> points;  ///< the drawn reference path, about every 5 cm
};

struct CourseModel
{
  std::string course_id;
  std::string revision;
  std::string traffic_side;
  QRectF bounds;
  double lane_width_m{0.35};
  std::vector<CourseLane> lanes;
  std::vector<QPointF> junctions;
  std::vector<CourseRoundabout> roundabouts;
  std::vector<CourseStopLine> stop_lines;
  std::vector<CourseCrosswalk> crosswalks;
  std::vector<CourseFinishLine> finish_lines;
  std::vector<CourseSign> signs;
  std::vector<CourseBay> bays;
  std::vector<CourseSignal> heads;
  CourseRoute route;
};

// Reads a `uamc.course_view/1` document. Empty if the schema is another or nothing is drawable.
std::optional<CourseModel> parse_course_view(const QJsonObject & document);

// LEGACY, archives only: the lanes of a recording made before the session wrote a course view,
// read from the lane segments its `scene` block holds (straights, and arcs drawn as short chords).
// Empty if there are no segments. Remove with `uamc_bringup.legacy_scene`.
std::optional<CourseModel> legacy_course_model(const QJsonObject & scene);

// Reads and parses the file the session names (`course_view`), relative to the session file's
// directory. Empty if the session names none or the file is missing or unreadable.
std::optional<CourseModel> load_course_view(
  const QJsonObject & session, const std::string & session_file);
}  // namespace uamc
