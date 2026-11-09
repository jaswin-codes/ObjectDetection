#!/usr/bin/env python3
"""Move the fingertip midpoint to typed world coordinates and report the error.

Usage: move_to.py x y z [x y z ...]   (metres; exit code 0 only if every target is within 5 mm)
"""
import sys

import numpy as np
import rclpy

from arm_client import Arm

MAX_ERROR = 0.005


def main():
    values = [float(a) for a in sys.argv[1:]]
    if not values or len(values) % 3:
        sys.exit("need x y z triples")
    rclpy.init()
    arm = Arm()
    arm.add_table()
    errors = []
    for i in range(0, len(values), 3):
        target = np.array(values[i:i + 3])
        if not arm.move_tcp(*target):
            sys.exit(f"could not reach {target}")
        error = float(np.linalg.norm(arm.tcp() - target))
        errors.append(error)
        print(f"target={target} error={error * 1000:.1f}mm")
    print(f"max_error={max(errors) * 1000:.1f}mm")
    ok = max(errors) <= MAX_ERROR
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
