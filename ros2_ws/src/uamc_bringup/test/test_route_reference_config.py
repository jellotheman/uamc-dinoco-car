"""The reference path's minimum radius is the car's measured one (T8f-a, audit finding 3)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_path
import yaml

from uamc_bringup.physical_profile import load_path

PROFILE = Path(__file__).resolve().parents[1] / 'config/physical_vehicle.yaml'


def test_the_route_radius_is_the_physical_profiles_min_turn_radius():
    # uamc_course/config/reference.yaml is what every node's `route_min_radius_m` comes from. When
    # C4 re-measures the car, the profile loader's steering rule moves min_turn_radius_m and this
    # fails until the reference file follows.
    reference = yaml.safe_load((get_package_share_path('uamc_course') / 'config/reference.yaml').read_text())
    assert reference['min_radius_m'] == load_path(PROFILE)['vehicle']['min_turn_radius_m']
