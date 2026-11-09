#!/usr/bin/env python3
"""Grab one overhead frame, find the red block, and compare its centre with the pinhole prediction.

Usage: scene_check.py [out.png]   (exit code 0 only if the block is found where it should be)
"""
import math
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

# must match worlds/arm_table.sdf
CAMERA_XY, CAMERA_Z, HFOV = (0.45, 0.0), 1.2, 0.8
BLOCK_XY, BLOCK_TOP_Z = (0.5, 0.15), 0.05
MAX_PIXEL_ERROR = 5.0


def predicted_pixel(width, height):
    focal = (width / 2) / math.tan(HFOV / 2)
    range_m = CAMERA_Z - BLOCK_TOP_Z
    # looking straight down: image up is world +X, image left is world +Y
    u = width / 2 - focal * (BLOCK_XY[1] - CAMERA_XY[1]) / range_m
    v = height / 2 - focal * (BLOCK_XY[0] - CAMERA_XY[0]) / range_m
    return u, v


def main():
    frames = []
    rclpy.init()
    node = Node("scene_check")
    node.create_subscription(Image, "/camera/image_raw", frames.append, 1)
    for _ in range(600):
        rclpy.spin_once(node, timeout_sec=0.1)
        if frames:
            break
    if not frames:
        sys.exit("no image on /camera/image_raw")

    msg = frames[-1]
    rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
    r, g, b = (rgb[..., i].astype(int) for i in range(3))
    mask = (r > 120) & (g < 70) & (b < 70)
    count = int(mask.sum())
    if len(sys.argv) > 1:
        cv2.imwrite(sys.argv[1], cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    if count == 0:
        sys.exit("FAIL: no red pixels")

    ys, xs = np.nonzero(mask)
    u, v = xs.mean(), ys.mean()
    eu, ev = predicted_pixel(msg.width, msg.height)
    error = math.hypot(u - eu, v - ev)
    print(f"encoding={msg.encoding} red_pixels={count} centroid=({u:.1f},{v:.1f}) "
          f"predicted=({eu:.1f},{ev:.1f}) error={error:.1f}px")
    ok = error <= MAX_PIXEL_ERROR
    print("PASS" if ok else "FAIL")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
