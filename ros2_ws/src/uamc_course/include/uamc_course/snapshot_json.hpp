#pragma once

#include <string>

#include "uamc_course/snapshot.hpp"

namespace uamc_course
{

/// The whole snapshot as one JSON document (schema "uamc.course_snapshot/1"),
/// for consumers that are not C++ (the sim world writer). Only this library
/// reads course files; the document is a read-only copy of what the snapshot
/// holds: edges are the final travel direction (after any traffic-side
/// reversal), IDs and offsets as in the overlay. Numbers are written with
/// enough digits to round-trip a double.
std::string snapshot_to_json(const CourseSnapshot & course);

}  // namespace uamc_course
