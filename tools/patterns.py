"""Regenerate the non-repeating, high-corner-density calibration patterns for Gazebo."""
from pathlib import Path
import random

import cv2
import numpy as np


def pattern(name, width, height, background, n):
    rng = random.Random(name)
    image = np.full((height, width, 3), background, np.uint8)
    # Labels and tiles are fixed in the world. Different distributions on each
    # surface reduce ambiguous matches between different depths during takeoff.
    for i in range(n):
        x = rng.randrange(width)
        y = rng.randrange(height)
        w, h = rng.randrange(6, 54), rng.randrange(8, 46)
        intensity = rng.choice([27, 60, 105, 201, 247])
        c = (intensity,) * 3
        cv2.rectangle(image, (x, y), (x + w, y + h), c, -1)
        if i % 2 == 0:
            cv2.rectangle(image, (x + w // 2, y + h // 3), (x + w, y + h),
                          (255 - intensity,) * 3, -1)
    for y in range(28, height, 128):
        for x in range(6, width, 156):
            cv2.putText(image, str(rng.randrange(100, 1000)), (x, y),
                        cv2.FONT_HERSHEY_SIMPLEX, .62, (15, 15, 15), 2)
    path = Path(__file__).resolve().parents[1] / "models/oafd_room/materials/textures"
    path.mkdir(exist_ok=True, parents=True)
    if not cv2.imwrite(str(path / (name + ".png")), image, [cv2.IMWRITE_PNG_COMPRESSION, 9]):
        raise OSError("Could not write texture")


if __name__ == "__main__":
    pattern("floor", 1408, 1024, (112, 122, 132), 3200)
    pattern("panel", 1536, 768, (218, 210, 192), 2400)
    pattern("column", 168, 960, (41, 110, 220), 310)
    pattern("shelf", 512, 768, (108, 158, 122), 910)
