#!/usr/bin/env python3
"""Finds the target in /camera/image_raw and publishes its offset from centre on /target_offset.

Offsets are fractions of the frame (-0.5 to 0.5, right and down positive). NaN means no target in that frame.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from ultralytics import YOLO

from follow_control import pick


class Detector(Node):
    def __init__(self):
        super().__init__("detector")
        self.model = YOLO(self.declare_parameter("model", "yolo11n.pt").value)
        target = self.declare_parameter("target", "person").value
        self.conf = self.declare_parameter("conf", 0.5).value
        self.classes = [i for i, n in self.model.names.items() if n == target]
        if not self.classes:
            raise SystemExit(f"Unknown target '{target}'")
        self.locked = None
        self.pub = self.create_publisher(PointStamped, "/target_offset", 10)
        # Depth 1: if YOLO falls behind, drop frames rather than queue up hidden lag.
        self.create_subscription(Image, "/camera/image_raw", self.on_image, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_image(self, msg):
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        result = self.model.track(rgb[:, :, ::-1].copy(), persist=True, conf=self.conf, classes=self.classes, verbose=False)[0]

        candidates = []
        if result.boxes.id is not None:
            for tid, (cx, cy, bw, bh) in zip(result.boxes.id.int().tolist(), result.boxes.xywh.tolist()):
                candidates.append((tid, bw * bh, cx, cy))
        target = pick(candidates, self.locked)

        out = PointStamped(header=msg.header)
        out.point.x = out.point.y = math.nan
        if target:
            self.locked = target[0]
            out.point.x = target[2] / msg.width - 0.5
            out.point.y = target[3] / msg.height - 0.5
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(Detector())
    except (Exception, KeyboardInterrupt):
        if rclpy.ok():  # otherwise it's only Ctrl-C landing mid-callback
            raise


if __name__ == "__main__":
    main()
