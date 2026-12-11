#include "uamc_course/course_route.hpp"

#include "uamc_course/overlay.hpp"

namespace uamc_course
{

CourseRoute build_course_route(const RouteSetup & setup)
{
  CourseRoute route;
  route.course = CourseSnapshot::build(
    load_graphml_file(setup.graph_file), load_overlay_file(setup.overlay_file));
  route.path = plan_route_reference(
    *route.course, setup.start_id, setup.via, setup.to, setup.reference, &route.edges);
  return route;
}

}  // namespace uamc_course
