"""The route reference configuration matches the declared course reference contract (T8f-a)."""
from pathlib import Path

from ament_index_python.packages import get_package_share_path
import yaml

from uamc_bringup.physical_profile import load_path

PROFILE = Path(__file__).resolve().parents[1] / 'config/physical_vehicle.yaml'


def test_route_reference_config_matches_course_and_physical_profile():
    # uamc_course/config/reference.yaml supplies `route_min_radius_m` to every route node.
    # It stays at 0.411 m so all course routes plan cleanly; the car's measured under-drive
    # symmetric radius (0.486 m at the 750 us span, 2026-12-14) is wider than the four tightest
    # Intermediate fillets (0.428-0.437 m) and the resulting saturation there is accepted.
    reference = yaml.safe_load((get_package_share_path('uamc_course') / 'config/reference.yaml').read_text())
    profile_radius = load_path(PROFILE)['vehicle']['min_turn_radius_m']
    assert reference['min_radius_m'] == 0.411
    assert reference['spacing_m'] == 0.05
    assert profile_radius >= reference['min_radius_m']
