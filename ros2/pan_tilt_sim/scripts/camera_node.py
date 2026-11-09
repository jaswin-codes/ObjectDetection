#!/usr/bin/env python3
"""Publishes a real camera or phone stream on /camera/image_raw, in place of Gazebo's camera."""
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image

from latest_frame import LatestFrame


def main():
    rclpy.init()
    node = Node("camera")
    source = node.declare_parameter("source", "").value
    # The stream's delay happens before we receive the frame, so the stamp is backdated by it for the controller.
    latency_ns = int(node.declare_parameter("latency", 0.0).value * 1e9)
    pub = node.create_publisher(Image, "/camera/image_raw", 10)
    camera = LatestFrame(source)
    try:
        while rclpy.ok() and (frame := camera.read()) is not None:
            msg = Image(height=frame.shape[0], width=frame.shape[1], encoding="rgb8", step=frame.shape[1] * 3)
            msg.header.stamp = Time(nanoseconds=node.get_clock().now().nanoseconds - latency_ns).to_msg()
            msg.data = frame[:, :, ::-1].tobytes()
            pub.publish(msg)
        if rclpy.ok():
            raise SystemExit(f"Camera stream {source} ended")
    except KeyboardInterrupt:
        pass
    finally:
        camera.close()


if __name__ == "__main__":
    main()
