"""One generator session's randomised conditions, and the split by session (T8c).

A session is one block of frames with one draw of the lighting and camera effects; whole sessions
go to the train, validation or hold-out set, so the hold-out never shares a lighting draw with
the training data (the plan: "hold-out set from a separate session").

What the simulator lets us randomise at run time, and what it does not: the sun's direction, colour
and strength and a second, fill light (which stands in for ambient light) are set through
`light_config`; the scene's own ambient colour is fixed in the world file and Gazebo Harmonic has
no run-time service for it. Exposure, bloom and sensor noise are not simulator settings at all (the
camera sensor has no bloom), so they are applied to the saved frame (`camera_effects`) and said so in
the session record.
"""
from dataclasses import asdict, dataclass
import math
import random


@dataclass(frozen=True)
class Environment:
    sun_azimuth_rad: float
    sun_elevation_rad: float
    sun_intensity: float
    sun_tint: tuple           # rgb multipliers on the sun's colour
    fill_azimuth_rad: float
    fill_intensity: float
    exposure_ev: float
    bloom: float
    noise_sigma: float

    def to_json(self):
        return asdict(self)


def sun_direction(azimuth_rad, elevation_rad):
    """The direction the light travels (what a directional light's `direction` is) for a sun at
    this azimuth (from +x towards +y) and elevation above the horizon."""
    return (-math.cos(elevation_rad) * math.cos(azimuth_rad),
            -math.cos(elevation_rad) * math.sin(azimuth_rad),
            -math.sin(elevation_rad))


def draw_environment(rng: random.Random) -> Environment:
    return Environment(
        sun_azimuth_rad=rng.uniform(-math.pi, math.pi),
        sun_elevation_rad=rng.uniform(0.15, 1.4),
        sun_intensity=rng.uniform(0.15, 1.2),
        sun_tint=(1.0, rng.uniform(0.85, 1.0), rng.uniform(0.8, 1.0)),
        fill_azimuth_rad=rng.uniform(-math.pi, math.pi),
        fill_intensity=rng.uniform(0.0, 0.7),
        exposure_ev=rng.uniform(-1.0, 1.0),
        bloom=rng.uniform(0.0, 0.6),
        noise_sigma=rng.uniform(0.0, 6.0))


def assign_splits(sessions: int):
    """One split name per session, whole sessions only: about 15 % validation and 20 % hold-out
    (at least one session each), the rest training. The last sessions are the hold-out, so adding
    training sessions later does not move it."""
    if sessions < 3:
        raise ValueError('need at least 3 sessions for a train, validation and hold-out split')
    holdout = max(1, round(0.2 * sessions))
    val = max(1, round(0.15 * sessions))
    train = sessions - holdout - val
    return ['train'] * train + ['val'] * val + ['holdout'] * holdout


def lamp_state_plan(rng: random.Random, batches: int):
    """The lamp state of each batch of frames in a session: the three states in equal shares
    (a periodic schedule would show yellow a tenth of the time), in a shuffled order."""
    states = [('red', 'green', 'yellow')[i % 3] for i in range(batches)]
    rng.shuffle(states)
    return states


def draw_backdrops(rng: random.Random, sessions: int, grounds, skies):
    """(ground name, sky id or None) for each session (T8d): the grounds in turn, the skies drawn without
    repeating one until all have been used. Pure: the same generator state gives the same plan."""
    plan = []
    pool = []
    for number in range(sessions):
        sky = None
        if skies:
            if not pool:
                pool = list(skies)
                rng.shuffle(pool)
            sky = pool.pop()
        plan.append((grounds[number % len(grounds)], sky))
    return plan
