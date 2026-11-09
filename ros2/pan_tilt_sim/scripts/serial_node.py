#!/usr/bin/env python3
"""Sends /pan_cmd and /tilt_cmd to the Arduino, in place of Gazebo's joints."""
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

from follow_control import to_servo


class SerialNode(Node):
    def __init__(self):
        super().__init__("serial")
        python = self.declare_parameter("python", "").value
        bridge = self.declare_parameter("bridge", "").value
        port = self.declare_parameter("port", "").value
        # +pan_cmd turns left but the servo's + is right, matching follow.py; +tilt_cmd and the servo's + both look down.
        self.pan_sign = 1 if self.declare_parameter("flip_pan", False).value else -1
        self.tilt_sign = -1 if self.declare_parameter("flip_tilt", False).value else 1
        self.pan = self.tilt = 0.0
        self.sent = None
        self.bridge = subprocess.Popen([python, bridge, port], stdin=subprocess.PIPE, text=True, bufsize=1)
        self.create_subscription(Float64, "/pan_cmd", self.on_pan, 10)
        self.create_subscription(Float64, "/tilt_cmd", self.on_tilt, 10)
        self.create_timer(0.02, self.send)  # one timer, because pan and tilt arrive as separate messages

    def on_pan(self, msg):
        self.pan = msg.data

    def on_tilt(self, msg):
        self.tilt = msg.data

    def send(self):
        if self.bridge.poll() is not None:
            raise SystemExit("Serial bridge stopped; see its error above")
        command = (to_servo(self.pan, self.pan_sign), to_servo(self.tilt, self.tilt_sign))
        if command != self.sent:
            self.bridge.stdin.write(f"{command[0]},{command[1]}\n")
            self.sent = command


def main():
    rclpy.init()
    node = SerialNode()
    try:
        rclpy.spin(node)
    except (Exception, KeyboardInterrupt):
        if rclpy.ok():  # otherwise it's only Ctrl-C landing mid-callback
            raise
    finally:
        node.bridge.stdin.close()  # end of input lets the Windows side exit and release the COM port


if __name__ == "__main__":
    main()
