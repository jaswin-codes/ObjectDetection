#!/usr/bin/env python3
"""Prints how well the camera keeps the target centred, over three walk loops of simulated time.

Reads the follower's own /target_offset stream. Lost frames are reported, since they would otherwise flatter the error.
"""
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node

WARMUP = 11.0  # simulated seconds to ignore after the first frame: one full walk loop
WINDOW = 33.0
WIDTH, HEIGHT = 640, 480


def main():
    rclpy.init()
    node = Node("measure_follow")
    frames = []
    node.create_subscription(PointStamped, "/target_offset", frames.append, 100)

    start = None
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=1.0)
        if not frames:
            continue
        stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if start is None and stamp(frames[-1]) >= stamp(frames[0]) + WARMUP:
            start = stamp(frames[-1]), time.monotonic(), len(frames)
        if start and stamp(frames[-1]) >= start[0] + WINDOW:
            break

    sample = frames[start[2]:]
    seen = [m.point for m in sample if not math.isnan(m.point.x)]
    x = [abs(p.x) * WIDTH for p in seen]
    y = [abs(p.y) * HEIGHT for p in seen]
    wall = time.monotonic() - start[1]
    if not seen:  # nothing to average, but a total loss is still a result
        print(f"frames {len(sample)}  lost 100.0%")
        return
    print(f"frames {len(sample)} ({len(sample) / WINDOW:.1f}/s sim)  lost {100 * (1 - len(seen) / len(sample)):.1f}%  "
          f"mean |x| {sum(x) / len(x):.1f} px  max |x| {max(x):.1f} px  mean |y| {sum(y) / len(y):.1f} px  "
          f"real-time factor {WINDOW / wall:.2f}")


if __name__ == "__main__":
    main()
