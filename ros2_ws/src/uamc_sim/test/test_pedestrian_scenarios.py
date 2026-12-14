"""The pedestrian with a body (S-12): placed in a crosswalk, seen by the scan and by the truth zone."""
from pathlib import Path
import math

from ament_index_python.packages import get_package_prefix, get_package_share_path
import pytest

from uamc_sim import intermediate_scenarios, pedestrian_scenarios, truth_config
from uamc_sim.course_world import export_snapshot, load_manifest

LASER_Z_M = 0.215  # config/profile.yaml laser_z: the scan plane's height above the floor


@pytest.fixture(scope='module')
def snapshot():
    data = get_package_share_path('uamc_course') / 'data'
    manifest = load_manifest('intermediate')
    return export_snapshot(data / manifest['course']['graph'], data / manifest['course']['overlay'],
                           Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'))


def test_the_pedestrian_stands_in_the_crosswalk_with_a_body_the_scan_plane_cuts(snapshot):
    manifest = load_manifest('intermediate')
    routed = pedestrian_scenarios.manifest_with_pedestrian(manifest, snapshot, 'cw_junction_south')
    (doll,) = routed['pedestrians']
    assert doll['name'] == 'pedestrian' and doll['size_m'][2] > LASER_Z_M
    crosswalk = next(c for c in snapshot['crosswalks'] if c['id'] == 'cw_junction_south')
    landmark = next(m for m in snapshot['landmarks'] if m['id'] == 'cw_junction_south')
    along = ((doll['pose'][0] - landmark['x']) * math.cos(landmark['yaw_rad'])
             + (doll['pose'][1] - landmark['y']) * math.sin(landmark['yaw_rad']))
    assert 0.0 < along < crosswalk['length_m']
    assert 'pedestrians' not in manifest  # a copy


def test_the_truth_zone_of_the_crosswalk_is_occupied_with_the_body(snapshot):
    manifest = load_manifest('intermediate')
    base = truth_config.parameters()
    observer = pedestrian_scenarios.observer_with_pedestrian(base, snapshot, 'cw_junction_south')
    assert observer['occupied_zones'] == ['z_cw_junction_south']
    assert 'occupied_zones' not in base


def test_no_existing_case_places_a_pedestrian(snapshot):
    manifest = load_manifest('intermediate')
    for case in intermediate_scenarios.CASES:
        if case == 'kerb_pedestrian':
            continue
        assert 'pedestrians' not in intermediate_scenarios.manifest_for_case(manifest, snapshot, case)


def test_a_pedestrian_can_stand_beside_the_lane_centre(snapshot):
    manifest = load_manifest('intermediate')
    doll, = pedestrian_scenarios.manifest_with_pedestrian(manifest, snapshot, 'cw_junction_south', left_m=0.26)['pedestrians']
    assert doll['pose'][0] == pytest.approx(15.04, abs=0.002)
    assert doll['pose'][1] == pytest.approx(2.715, abs=0.002)
    with pytest.raises(ValueError):
        pedestrian_scenarios.manifest_with_pedestrian(manifest, snapshot, 'cw_junction_south', left_m=0.40)
