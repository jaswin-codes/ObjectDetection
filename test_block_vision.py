"""Self-check for the arm's block finder. Run: python test_block_vision.py (needs no ROS or simulator)"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent / "ros2" / "arm_sim" / "scripts"))
from block_vision import block_yaw, find_block, fit_homography, pixel_to_table

# An overhead camera at 500 px per metre: image up is +x on the table, image left is +y, as in arm_table.sdf.
to_pixel = lambda x, y: (320 - 500 * y, 240 - 500 * (x - 0.45))
spots = [(x, y) for x in (0.3, 0.45, 0.6) for y in (-0.2, 0.0, 0.2)]
H = fit_homography([to_pixel(*s) for s in spots], spots)


def picture(x, y, yaw):
    """A grey table with a 50 mm red block at (x, y), turned yaw."""
    img = np.full((480, 640, 3), 200, np.uint8)
    corners = []
    for a, b in ((-1, -1), (-1, 1), (1, 1), (1, -1)):
        dx, dy = 0.025 * a, 0.025 * b
        corners.append(to_pixel(x + dx * math.cos(yaw) - dy * math.sin(yaw), y + dx * math.sin(yaw) + dy * math.cos(yaw)))
    cv2.fillPoly(img, [np.round(corners).astype(np.int32)], (230, 0, 0))
    return img


for x, y, degrees in ((0.45, 0.0, 0), (0.33, 0.15, 30), (0.54, -0.2, -40), (0.4, 0.1, 10)):
    img = picture(x, y, math.radians(degrees))
    found = pixel_to_table(H, find_block(img))
    assert math.dist(found, (x, y)) < 0.002, (found, (x, y))  # within 2 mm, one pixel here
    assert abs(math.degrees(block_yaw(img, H)) - degrees) < 4, (math.degrees(block_yaw(img, H)), degrees)

assert find_block(np.full((480, 640, 3), 200, np.uint8)) is None  # empty table
speck = np.full((480, 640, 3), 200, np.uint8)
speck[10:15, 10:15] = (230, 0, 0)
assert find_block(speck) is None  # too small to be the block

# Bad calibrations must be refused, not saved: pixels on a slanted line, and a block that never really moved.
for bad in ([(100 + 20 * i, 200 + 7 * i) for i in range(9)], [(320 + 0.01 * (i % 3), 240 + 0.013 * (i % 2)) for i in range(9)]):
    try:
        fit_homography(bad, spots)
    except ValueError:
        continue
    raise AssertionError(f"accepted degenerate pixels {bad}")
print("block vision OK")
