"""Self-check: measure_follow.py still reports when the target is lost in every frame. Run: python test_measure_follow.py"""
import math
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock

callbacks, seconds = [], iter(range(100))


def spin_once(node, timeout_sec):
    stamp = types.SimpleNamespace(sec=next(seconds), nanosec=0)
    point = types.SimpleNamespace(x=math.nan, y=math.nan)
    callbacks[0](types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp), point=point))


node = MagicMock()
node.Node.return_value.create_subscription = lambda type_, topic, callback, depth: callbacks.append(callback)
for name in ("geometry_msgs", "geometry_msgs.msg"):
    sys.modules[name] = MagicMock()
sys.modules["rclpy"] = MagicMock(spin_once=spin_once)
sys.modules["rclpy.node"] = node
sys.path.insert(0, str(Path(__file__).parent / "ros2" / "pan_tilt_sim" / "scripts"))
from measure_follow import main

main()
print("measure follow OK")
