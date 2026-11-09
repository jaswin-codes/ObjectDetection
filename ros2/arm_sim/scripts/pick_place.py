#!/usr/bin/env python3
"""Find the block with the camera, pick it and place it, from random start positions.

Success is judged from the block's true pose in Gazebo, never from the arm's own view.
Usage: pick_place.py [trials] [seed]   (exit code 0 only if at least 80% succeed)
"""
import random
import sys

import numpy as np
import rclpy

from arm_client import GRIPPER_OPEN, Arm, block_position, set_block
from block_vision import find_block, load_homography, pixel_to_table

PLACE_XY = (0.35, -0.32)
TRAVEL_Z = 0.16
GRASP_Z = 0.03
RELEASE_Z = 0.035  # block centre at release, so it drops about a centimetre at most
PLACE_RADIUS = 0.025
BLOCK_HALF_WIDTH = 0.025
CLOSE_TARGET = 0.015  # below the block's half width, so the fingers keep squeezing


def pick_and_place(arm, x, y):
    """Run one cycle at the estimated block position; returns the step that failed, or None."""
    px, py = PLACE_XY
    steps = [
        ("approach", lambda: arm.move_tcp(x, y, TRAVEL_Z, speed=0.5)),
        ("descend", lambda: arm.move_tcp(x, y, GRASP_Z, speed=0.2)),
    ]
    for name, step in steps:
        if not step():
            return name
    width = arm.gripper(CLOSE_TARGET)
    if width < BLOCK_HALF_WIDTH - 0.005:
        return f"grasp (fingers closed to {width:.3f})"
    steps = [
        ("lift", lambda: arm.move_tcp(x, y, TRAVEL_Z, speed=0.2)),
        ("carry", lambda: arm.move_tcp(px, py, TRAVEL_Z, speed=0.3)),
        ("lower", lambda: arm.move_tcp(px, py, RELEASE_Z, speed=0.2)),
    ]
    for name, step in steps:
        if not step():
            return name
    arm.gripper(GRIPPER_OPEN)
    return None if arm.move_tcp(px, py, TRAVEL_Z, speed=0.2) else "retreat"


def main():
    trials = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 42
    H = load_homography()
    rclpy.init()
    arm = Arm()
    arm.add_table()
    rng = random.Random(seed)
    wins = 0
    for trial in range(1, trials + 1):
        arm.gripper(GRIPPER_OPEN)  # first, in case the last trial stopped while holding the block
        if not arm.home():
            print(f"trial {trial}: could not go home")
            continue
        true_x, true_y = rng.uniform(0.32, 0.54), rng.uniform(-0.2, 0.2)
        set_block(true_x, true_y)
        pixel = find_block(arm.fresh_frame())
        if pixel is None:
            print(f"trial {trial}: block not seen")
            continue
        x, y = pixel_to_table(H, pixel)
        failed = pick_and_place(arm, x, y)
        arm.wait(1.0)
        final = block_position()
        off = float(np.hypot(final[0] - PLACE_XY[0], final[1] - PLACE_XY[1]))
        success = failed is None and off <= PLACE_RADIUS and abs(final[2] - BLOCK_HALF_WIDTH) < 0.01
        wins += success
        print(f"trial {trial}: start=({true_x:.3f},{true_y:.3f}) detect_err={np.hypot(x - true_x, y - true_y) * 1000:.1f}mm "
              f"final=({final[0]:.3f},{final[1]:.3f},{final[2]:.3f}) off_target={off * 1000:.1f}mm "
              f"{'OK' if success else 'FAIL ' + str(failed)}", flush=True)
    print(f"{wins}/{trials} picks succeeded")
    ok = wins >= 0.8 * trials
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
