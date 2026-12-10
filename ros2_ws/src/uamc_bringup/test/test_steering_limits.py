"""The one rounding rule for the steering limit and the minimum turning radius."""

from math import atan, tan

import pytest

from uamc_bringup.steering_limits import (
    radius_for_steering_limit, round_limit_down, round_radius_up, steering_limit_for_radius)


def test_the_cars_numbers():
    # atan(0.232 / 0.410) = 0.51493 rounds DOWN, 0.232 / tan(0.514) = 0.41089 rounds UP.
    assert steering_limit_for_radius(0.232, 0.410) == 0.514
    assert radius_for_steering_limit(0.232, 0.514) == 0.411


def test_limits_round_down_and_radii_round_up():
    assert round_limit_down(0.51493) == 0.514
    assert round_limit_down(0.5149) == 0.514
    assert round_limit_down(0.5151) == 0.515
    assert round_radius_up(0.41089) == 0.411
    assert round_radius_up(0.4101) == 0.411
    assert round_radius_up(0.4109999) == 0.411


@pytest.mark.parametrize('value', [0.411, 0.514, 0.5, 0.341, 0.425, 1.0])
def test_a_value_already_at_three_decimals_is_not_moved_by_float_noise(value):
    assert round_limit_down(value) == value
    assert round_radius_up(value) == value


@pytest.mark.parametrize('radius', [0.30, 0.341, 0.410, 0.48, 0.51, 0.9])
def test_the_rounded_pair_never_asks_for_more_lock_than_the_radius_allows(radius):
    wheelbase = 0.232
    limit = steering_limit_for_radius(wheelbase, radius)
    assert limit <= atan(wheelbase / radius)
    assert atan(wheelbase / radius) - limit < 1e-3 + 1e-9
    turn = radius_for_steering_limit(wheelbase, limit)
    assert turn >= wheelbase / tan(limit)
    assert turn - wheelbase / tan(limit) < 1e-3 + 1e-9
