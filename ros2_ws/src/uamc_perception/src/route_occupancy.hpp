#pragma once

#include <optional>
#include <string>
#include <vector>

#include "observation_pipeline.hpp"
#include "uamc_course/overlay.hpp"

namespace uamc::observation
{

struct CameraCoverage
{
  std::optional<tf2::Transform> map_from_body;
  const CameraGeometry * camera = nullptr;
  int width = 0;
  int height = 0;
  double ground_z = 0.0;
  std::vector<OccupancyHazard> hazards;
};

struct RegionEvidence
{
  std::string id;
  uamc_assessment::Coverage coverage;
  float fraction;
};

uamc_assessment::ScanTransform scan_transform(const tf2::Transform & transform);

class RouteOccupancy
{
public:
  explicit RouteOccupancy(const uamc_course::Overlay & overlay);

  std::vector<RegionEvidence> zones(const uamc_assessment::Scan & scan,
    const std::optional<uamc_assessment::ScanTransform> & map_from_scan,
    const CameraCoverage & camera) const;
  std::vector<RegionEvidence> bays(const uamc_assessment::Scan & scan,
    const std::optional<uamc_assessment::ScanTransform> & map_from_scan) const;

private:
  struct NamedRegion
  {
    std::string id;
    std::optional<uamc_assessment::ConflictRegion> rectangle;
  };
  std::vector<NamedRegion> zones_;
  std::vector<NamedRegion> bays_;
};

}  // namespace uamc::observation
