"""Camera effects applied to a saved simulator frame (T8c): exposure, bloom and sensor noise.

Gazebo's camera sensor has none of these at run time, and a real camera's auto-exposure and glare
are what the detector and the light-state reader must survive (D5), so the generator applies them
to the rendered frame and records the values. This is an approximation of a real sensor, not a model
of one: C3's real photographs are what settles it.
"""
from dataclasses import dataclass

import cv2
import numpy as np

BLOOM_THRESHOLD = 200      # pixels brighter than this glow
BLOOM_SIGMA_PX = 6.0


@dataclass(frozen=True)
class Effects:
    exposure_ev: float = 0.0   # stops: the frame is multiplied by 2 ** ev
    bloom: float = 0.0         # strength of the glow added around bright pixels (0 to 1)
    noise_sigma: float = 0.0   # standard deviation of per-channel Gaussian noise, in 0-255 steps


def apply_effects(image, effects: Effects, rng: np.random.Generator):
    """`image` is uint8 BGR (or any channel order); a new uint8 array is returned."""
    out = image.astype(np.float32) * (2.0 ** effects.exposure_ev)
    out = np.clip(out, 0, 255)
    if effects.bloom > 0:
        bright = np.clip(out - BLOOM_THRESHOLD, 0, None)
        glow = cv2.GaussianBlur(bright, (0, 0), BLOOM_SIGMA_PX)
        out = np.clip(out + effects.bloom * glow * 4.0, 0, 255)
    if effects.noise_sigma > 0:
        out = np.clip(out + rng.normal(0.0, effects.noise_sigma, out.shape), 0, 255)
    return np.rint(out).astype(np.uint8)
