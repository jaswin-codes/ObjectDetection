#!/usr/bin/env python3
"""Turns /target_offset into /pan_cmd and /tilt_cmd. Knows nothing about Gazebo, so stage 3 can reuse it on hardware."""
import math
from collections import deque

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64

from follow_control import step

PAN_LIMITS = (-1.2217, 1.2217)  # +-70 degrees, as in the world file and firmware
TILT_LIMITS = (-0.6981, 0.6981)  # +-40 degrees


class Controller(Node):
    def __init__(self):
        super().__init__("controller")
        self.delay = self.declare_parameter("delay", 0.0).value
        self.gain = self.declare_parameter("gain", 0.8).value
        self.deadband = self.declare_parameter("deadband", 0.05).value
        # Defaults are the simulated camera: 640x480 with the horizontal FOV from the world file. Radians.
        self.fov = (self.declare_parameter("fov_x", 1.0472).value, self.declare_parameter("fov_y", 0.8189).value)
        self.pan = self.tilt = 0.0
        self.pending = deque()  # (arrival time, message), oldest first
        self.history = deque(maxlen=500)  # (time, pan, tilt) of past commands; 500 is over 30 s at camera rate
        self.pan_pub = self.create_publisher(Float64, "/pan_cmd", 10)
        self.tilt_pub = self.create_publisher(Float64, "/tilt_cmd", 10)
        self.create_subscription(PointStamped, "/target_offset", self.on_offset, 10)
        self.create_timer(0.01, self.apply_due)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_offset(self, msg):
        self.pending.append((self.now(), msg))

    def apply_due(self):
        while self.pending and self.pending[0][0] + self.delay <= self.now():
            msg = self.pending.popleft()[1]
            if math.isnan(msg.point.x):  # no target: hold position rather than sweep around
                continue
            # The image is old: take off what was already commanded since it was captured, or lag makes the loop oscillate.
            pan_then, tilt_then = self.commanded_at(Time.from_msg(msg.header.stamp).nanoseconds * 1e-9)
            # +pan turns left, so a target on the right needs a negative command; +tilt looks down.
            pan_error = -msg.point.x + (pan_then - self.pan) / self.fov[0]
            tilt_error = msg.point.y + (tilt_then - self.tilt) / self.fov[1]
            self.pan = step(self.pan, pan_error, self.fov[0], PAN_LIMITS, self.gain, self.deadband)
            self.tilt = step(self.tilt, tilt_error, self.fov[1], TILT_LIMITS, self.gain, self.deadband)
            self.history.append((self.now(), self.pan, self.tilt))
            self.pan_pub.publish(Float64(data=self.pan))
            self.tilt_pub.publish(Float64(data=self.tilt))

    def commanded_at(self, t):
        return next(((pan, tilt) for when, pan, tilt in reversed(self.history) if when <= t), (0.0, 0.0))


def main():
    rclpy.init()
    try:
        rclpy.spin(Controller())
    except (Exception, KeyboardInterrupt):
        if rclpy.ok():  # otherwise it's only Ctrl-C landing mid-callback
            raise


if __name__ == "__main__":
    main()
