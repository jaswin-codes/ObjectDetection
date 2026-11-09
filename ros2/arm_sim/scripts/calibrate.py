#!/usr/bin/env python3
"""Fit the pixel-to-table homography by placing the block at known spots, then test it at random ones.

Usage: calibrate.py [test_count]   (exit code 0 only if the worst test error is within 1 cm)
"""
import itertools
import random
import sys

import numpy as np
import rclpy

from arm_client import Arm, block_position, set_block
from block_vision import find_block, fit_homography, pixel_to_table, save_homography

# inside what the camera sees and clear of the arm's home pose
GRID = list(itertools.product([0.32, 0.43, 0.54], [-0.2, 0.0, 0.2]))
MAX_ERROR = 0.01


def see_block(arm, x, y):
    set_block(x, y)
    pixel = find_block(arm.fresh_frame())
    if pixel is None:
        raise RuntimeError(f"block not seen at {x}, {y}")
    return pixel


def main():
    tests = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    rclpy.init()
    arm = Arm()
    if not arm.home():
        sys.exit("could not reach home")

    H = fit_homography([see_block(arm, x, y) for x, y in GRID], GRID)
    save_homography(H)

    rng = random.Random(1)
    errors = []
    for _ in range(tests):
        x, y = rng.uniform(0.32, 0.54), rng.uniform(-0.2, 0.2)
        estimate = pixel_to_table(H, see_block(arm, x, y))
        true_x, true_y, _ = block_position()
        errors.append(float(np.hypot(estimate[0] - true_x, estimate[1] - true_y)))
    print(f"tests={tests} mean_error={np.mean(errors) * 1000:.1f}mm max_error={max(errors) * 1000:.1f}mm")
    ok = max(errors) <= MAX_ERROR
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
