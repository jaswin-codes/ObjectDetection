#!/usr/bin/env python3
"""Find the block with the camera, pick it and place it, from random start positions.

Success is judged from the block's true pose in Gazebo, never from the arm's own view.
Usage: pick_place.py [trials] [seed]   (exit code 0 only if at least 80% succeed)
"""
import math
import random
import sys

import numpy as np
import rclpy

from arm_client import GRIPPER_OPEN, Arm, block_position, set_block
from block_vision import block_yaw, find_block, load_homography, pixel_to_table

PLACE_XY = (0.35, -0.32)
TRAVEL_Z = 0.16
GRASP_Z = 0.025  # the pads (20 mm tall, centred on the fingertip point) centre on the block, so it cannot pivot
RELEASE_Z = GRASP_Z  # fingertip height at release: the block is set down on the table, not dropped
PLACE_RADIUS = 0.025
BLOCK_HALF_WIDTH = 0.025
SQUEEZE = 0.003  # how far below the block's half width the fingers aim; the block can wander this far off-centre


def pick_and_place(arm, x, y, yaw=0.0):
    """Run one cycle at the estimated block position and angle; returns the step that failed, or None."""
    px, py = PLACE_XY
    # a square repeats every 90 degrees. Carried along the closing axis the block tips between the pads, so try the
    # angle that closes across the carry first; near the base some angles are out of reach, so the other is the fallback
    along = lambda a: abs(-math.sin(a) * (px - x) + math.cos(a) * (py - y))
    for yaw in sorted((yaw, yaw - math.copysign(math.pi / 2, yaw)), key=along):
        failed = "approach" if not arm.move_tcp(x, y, TRAVEL_Z, speed=0.5, yaw=yaw) else (
            "descend" if not arm.move_tcp(x, y, GRASP_Z, speed=0.2, yaw=yaw) else None)
        if not failed:
            break
    else:
        return failed
    width = arm.gripper(BLOCK_HALF_WIDTH - SQUEEZE)
    if width < BLOCK_HALF_WIDTH - SQUEEZE / 2:  # fingers that reach their target have nothing between them
        return f"grasp (fingers closed to {width:.3f})"
    steps = [
        ("lift", lambda: arm.move_tcp(x, y, TRAVEL_Z, speed=0.2, yaw=yaw)),
        ("carry", lambda: arm.move_tcp(px, py, TRAVEL_Z, speed=0.3, yaw=yaw)),
        ("lower", lambda: arm.move_tcp(px, py, RELEASE_Z, speed=0.2, yaw=yaw)),
    ]
    for name, step in steps:
        if not step():
            return name
    arm.gripper(GRIPPER_OPEN)
    return None if arm.move_tcp(px, py, TRAVEL_Z, speed=0.2, yaw=yaw) else "retreat"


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
        true_yaw = rng.uniform(-math.pi / 4, math.pi / 4)  # a square repeats every 90 degrees
        set_block(true_x, true_y, yaw=true_yaw)
        frame = arm.fresh_frame()
        pixel = find_block(frame)
        if pixel is None:
            print(f"trial {trial}: block not seen")
            continue
        x, y = pixel_to_table(H, pixel)
        yaw = block_yaw(frame, H)
        failed = pick_and_place(arm, x, y, yaw)
        arm.wait(1.0)
        final = block_position()
        off = float(np.hypot(final[0] - PLACE_XY[0], final[1] - PLACE_XY[1]))
        success = failed is None and off <= PLACE_RADIUS and abs(final[2] - BLOCK_HALF_WIDTH) < 0.01
        wins += success
        print(f"trial {trial}: start=({true_x:.3f},{true_y:.3f},{math.degrees(true_yaw):.0f}deg) "
              f"detect_err={np.hypot(x - true_x, y - true_y) * 1000:.1f}mm yaw_err={math.degrees(yaw - true_yaw):.1f}deg "
              f"final=({final[0]:.3f},{final[1]:.3f},{final[2]:.3f}) off_target={off * 1000:.1f}mm "
              f"{'OK' if success else 'FAIL ' + str(failed)}", flush=True)
    print(f"{wins}/{trials} picks succeeded")
    ok = wins >= 0.8 * trials
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
