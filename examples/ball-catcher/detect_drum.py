#!/usr/bin/env python3
"""Find the blue target drum in the AUV's down camera (usb_cam2_down).

The drum is a deep blue octagon (render ~ RGB 76,108,178; g/b ~ 0.61) on the
light blue-cyan pool floor (render ~ 114,157,178; g/b ~ 0.87). Hue separates
them: blue dominance with a low green-to-blue ratio.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

DOWN_VFOV_DEG = 45.0
MIN_G_OVER_B = 0.0
MAX_G_OVER_B = 0.72
MIN_BLUE = 90


@dataclass(frozen=True)
class DrumDetection:
    found: bool
    u: float
    v: float
    coverage: float

    @property
    def confidence(self) -> float:
        return min(1.0, self.coverage / 0.05)


def detect_blue_drum(rgb: np.ndarray) -> DrumDetection:
    a = np.asarray(rgb)[:, :, :3].astype(np.int16)
    r, g, b = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    # Blue-dominant, low g/b (deeper blue than the cyan floor), not too dark.
    gb = np.where(b > 0, g / np.maximum(b, 1), 1.0)
    mask = (b > MIN_BLUE) & (b > r + 20) & (gb >= MIN_G_OVER_B) & (gb <= MAX_G_OVER_B)
    height, width = mask.shape
    coverage = float(mask.mean())
    ys, xs = np.nonzero(mask)
    if xs.size == 0 or coverage < 2e-4:
        return DrumDetection(False, 0.5, 0.5, coverage)
    return DrumDetection(True, float(xs.mean()) / width, float(ys.mean()) / height, coverage)


if __name__ == "__main__":
    import sys

    from PIL import Image

    if len(sys.argv) != 2:
        print("usage: detect_drum.py <image.png>")
        raise SystemExit(2)
    print(detect_blue_drum(np.asarray(Image.open(sys.argv[1]).convert("RGB"))))
