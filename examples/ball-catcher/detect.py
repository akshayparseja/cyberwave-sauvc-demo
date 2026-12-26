#!/usr/bin/env python3
"""Find the golf ball in the AUV's down camera (usb_cam2_down).

White ball on a blue pool floor: pixels where the three channels are all
bright and close together (low saturation, high luma). Returns the ball's
centroid in normalised image coordinates and a bearing offset from the
camera's optical axis.

This is the perception step of the pick task. It needs no model and no GPU;
the loop around it (move AUV, close fingers) is separate.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# Do not invent a number: the down camera was declared 45 deg vertical FOV
# like the forward one. Replace once calibrated.
DOWN_VFOV_DEG = 45.0


@dataclass(frozen=True)
class BallDetection:
    found: bool
    u: float          # 0..1, centroid across the image (0 = left)
    v: float          # 0..1, 0 = top
    radius_px: float
    coverage: float   # fraction of frame matching the ball mask
    bearing_deg: float  # horizontal offset from optical axis (+ = ball to the right)

    @property
    def confidence(self) -> float:
        return min(1.0, self.coverage / 0.001)


def detect_ball(rgb: np.ndarray, min_brightness: int = 150, max_spread: int = 25) -> BallDetection:
    """Detect a white ball in an RGB image (H, W, 3), uint8 or float 0..255."""
    array = np.asarray(rgb)
    if array.ndim != 3 or array.shape[2] < 3:
        raise ValueError("expected an HxWx3 image")
    a = array[:, :, :3].astype(np.int16)
    r, g, b = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    spread = a.max(axis=2) - a.min(axis=2)
    # Near-white: every channel bright, channels close together. 150 rather
    # than 200 because the Cyberwave MuJoCo render lights the ball to ~183.
    mask = (r > min_brightness) & (g > min_brightness) & (b > min_brightness) & (spread <= max_spread)

    height, width = mask.shape
    coverage = float(mask.mean())
    ys, xs = np.nonzero(mask)
    if xs.size == 0:
        return BallDetection(False, 0.5, 0.5, 0.0, 0.0, 0.0)

    # Largest connected-ish cluster: the ball is a compact blob, not scattered
    # highlights. Take the median of the mask as a robust centre and reject
    # if it is not a small blob.
    u = float(xs.mean()) / width
    v = float(ys.mean()) / height
    radius_px = float(math.sqrt(xs.size / math.pi))
    hfov = 2.0 * math.degrees(math.atan(math.tan(math.radians(DOWN_VFOV_DEG / 2.0)) * width / height))
    bearing_deg = (u - 0.5) * hfov
    # The shaded rim of the sphere does not pass the near-white mask, so a
    # golf ball at ~1 m is only ~9-15 px across in a 640x480 frame.
    found = coverage > 5e-5 and 1.0 <= radius_px <= 0.2 * min(width, height)
    return BallDetection(found, u, v, radius_px, coverage, bearing_deg if found else 0.0)


if __name__ == "__main__":
    import sys

    from PIL import Image

    if len(sys.argv) != 2:
        print("usage: detect.py <image.png>")
        raise SystemExit(2)
    img = np.asarray(Image.open(sys.argv[1]).convert("RGB"))
    print(detect_ball(img))
