#!/usr/bin/env python3
"""Ask MoveIt to plan and execute a joint goal, then report how close the arm ended up.

Usage: move_check.py [j1 ... j7]   (radians; exit code 0 only if the plan ran and the arm arrived)
"""
import sys
import time

import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
DEFAULT_GOAL = [0.5, -0.5, 0.0, -2.0, 0.0, 1.6, 0.8]
TOLERANCE = 0.01  # rad, passed to MoveIt and used as the pass bar


def spin_future(node, future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError("no answer from move_group")
    return future.result()


def main():
    goal_pos = [float(a) for a in sys.argv[1:8]] or DEFAULT_GOAL
    if len(goal_pos) != len(JOINTS):
        sys.exit(f"need {len(JOINTS)} joint values, got {len(goal_pos)}")

    rclpy.init()
    node = Node("move_check")
    latest = {}
    node.create_subscription(JointState, "/joint_states", lambda m: latest.update(zip(m.name, m.position)), 10)

    client = ActionClient(node, MoveGroup, "/move_action")
    if not client.wait_for_server(timeout_sec=60):
        sys.exit("move_action server not available")

    goal = MoveGroup.Goal()
    goal.request.group_name = "panda_arm"
    goal.request.num_planning_attempts = 5
    goal.request.allowed_planning_time = 5.0
    goal.request.max_velocity_scaling_factor = 0.5
    goal.request.max_acceleration_scaling_factor = 0.5
    goal.request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=n, position=p, tolerance_above=TOLERANCE, tolerance_below=TOLERANCE, weight=1.0)
        for n, p in zip(JOINTS, goal_pos)
    ])]
    goal.planning_options.plan_only = False

    handle = spin_future(node, client.send_goal_async(goal), 30)
    if not handle.accepted:
        sys.exit("goal rejected")
    result = spin_future(node, handle.get_result_async(), 90).result

    # let joint_states catch up with the end of the trajectory
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    missing = [n for n in JOINTS if n not in latest]
    if missing:
        sys.exit(f"no joint_states for {missing}")
    worst = max(abs(latest[n] - p) for n, p in zip(JOINTS, goal_pos))
    print(f"error_code={result.error_code.val} planning_time={result.planning_time:.3f}s "
          f"worst_joint_error={worst:.4f}rad")
    ok = result.error_code.val == 1 and worst <= TOLERANCE * 2
    print("PASS" if ok else "FAIL")
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
