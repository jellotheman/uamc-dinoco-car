"""The one rounding rule for the car's steering limit and minimum turning radius.

The profile stores both to three decimals. A limit must never be tighter than the car can steer
and never looser than it can really turn, so each is rounded in the direction that keeps the
authority inside what was measured:

* the steering limit (rad) is rounded DOWN: a rounded-up limit would ask for more lock than the
  measured one, and the adapter's calibration check, which has no tolerance, would refuse it;
* the minimum turning radius (m) is rounded UP, for the same reason seen from the other side.

Standard library only: `actuator_fit` runs on the Pi without ROS and uses this too.
"""

from math import atan, ceil, floor, tan

# Absorbs binary floating point (a value that is exactly 0.411 in decimal must not round to 0.412).
_EPSILON = 1.0e-9
DECIMALS = 3


def round_limit_down(value):
    """A steering limit in radians, rounded down to three decimals."""
    return floor(value * 10 ** DECIMALS + _EPSILON) / 10 ** DECIMALS


def round_radius_up(value):
    """A turning radius in metres, rounded up to three decimals."""
    return ceil(value * 10 ** DECIMALS - _EPSILON) / 10 ** DECIMALS


def steering_limit_for_radius(wheelbase_m, radius_m):
    """The steering limit that a lock radius allows: atan(wheelbase / radius), rounded down."""
    return round_limit_down(atan(wheelbase_m / radius_m))


def radius_for_steering_limit(wheelbase_m, limit_rad):
    """The minimum turning radius a steering limit means: wheelbase / tan(limit), rounded up."""
    return round_radius_up(wheelbase_m / tan(limit_rad))
