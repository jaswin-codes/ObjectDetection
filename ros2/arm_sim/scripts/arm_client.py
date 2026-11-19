"""MoveIt, gripper, camera and Gazebo calls shared by the arm_sim tools."""
import math
import re
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, OrientationConstraint, PlanningScene, PositionConstraint
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformListener

ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]
HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
# planning tip is panda_link8; the point between the fingertips is this far along its z axis
TCP_OFFSET = 0.1034
# fingers pointing straight down, closing along world y
DOWN_QUAT = (0.92388, -0.38268, 0.0, 0.0)
# not the joint limit (0.04): a finger parked on its limit sometimes ignores the next close command in Gazebo,
# and the other finger then shoves the block 10 mm off-centre
GRIPPER_OPEN = 0.035


class Arm(Node):
    def __init__(self):
        super().__init__("arm_client")
        self.joints = {}
        self.frames = []
        self.create_subscription(JointState, "/joint_states", lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.create_subscription(Image, "/camera/image_raw", self.frames.append, 1)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.move_client = ActionClient(self, MoveGroup, "/move_action")
        self.finger_cmd = self.create_publisher(Float64MultiArray, "/panda_hand_controller/commands", 10)
        if not self.move_client.wait_for_server(timeout_sec=60):
            raise RuntimeError("move_action server not available")

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _result(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError("no answer from server")
        return future.result()

    def add_table(self):
        """Tell MoveIt about the table, a little low so the base does not start in collision."""
        table = CollisionObject(id="table", operation=CollisionObject.ADD)
        table.header.frame_id = "world"
        table.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.4, 1.4, 0.05])]
        pose = Pose()
        pose.position.x, pose.position.z, pose.orientation.w = 0.3, -0.03, 1.0
        table.primitive_poses = [pose]
        client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        if not client.wait_for_service(timeout_sec=30):
            raise RuntimeError("apply_planning_scene not available")
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [table]
        if not self._result(client.call_async(ApplyPlanningScene.Request(scene=scene)), 30).success:
            raise RuntimeError("could not add table")

    def _run(self, constraints, pipeline, planner, speed, attempts=3):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "panda_arm"
        req.pipeline_id, req.planner_id = pipeline, planner
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = speed
        # straight-line plans are rejected outright if any joint exceeds its acceleration limit
        req.max_acceleration_scaling_factor = 0.1 if planner == "LIN" else speed
        req.start_state.is_diff = True
        req.goal_constraints = [constraints]
        goal.planning_options.planning_scene_diff.is_diff = True
        code = None
        for _ in range(attempts):
            handle = self._result(self.move_client.send_goal_async(goal), 30)
            if not handle.accepted:
                raise RuntimeError("goal rejected")
            code = self._result(handle.get_result_async(), 90).result.error_code.val
            if code == 1:
                return True
            self.wait(0.5)
        self.get_logger().warn(f"{pipeline}/{planner} failed, error_code={code}")
        return False

    def home(self):
        joints = [JointConstraint(joint_name=n, position=p, tolerance_above=0.01, tolerance_below=0.01, weight=1.0)
                  for n, p in zip(ARM_JOINTS, HOME)]
        return self._run(Constraints(joint_constraints=joints), "ompl", "", 0.5)

    def move_tcp(self, x, y, z, speed=0.3, yaw=0.0):
        """Move the fingertip midpoint in a straight line to (x, y, z) in world, fingers down, turned yaw about vertical.

        Straight lines keep the arm's posture; OMPL pose goals pick random ones, some right on a joint limit.
        A refused line is retried at half and quarter speed: near the base the arm is folded and
        the planner refuses a fast line it accepts slowly.
        """
        c, s = math.cos(yaw / 2), math.sin(yaw / 2)
        bx, by, bz, bw = DOWN_QUAT
        qx, qy, qz, qw = c * bx - s * by, c * by + s * bx, c * bz + s * bw, c * bw - s * bz  # Rz(yaw) * DOWN_QUAT
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z + TCP_OFFSET  # link8's z points down here
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = qx, qy, qz, qw

        position = PositionConstraint(link_name="panda_link8", weight=1.0)
        position.header.frame_id = "world"
        position.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])]
        position.constraint_region.primitive_poses = [pose]

        orientation = OrientationConstraint(link_name="panda_link8", orientation=pose.orientation, weight=1.0,
                                            absolute_x_axis_tolerance=0.01, absolute_y_axis_tolerance=0.01,
                                            absolute_z_axis_tolerance=0.01)
        orientation.header.frame_id = "world"
        constraints = Constraints(position_constraints=[position], orientation_constraints=[orientation])
        return any(self._run(constraints, "pilz_industrial_motion_planner", "LIN", speed * k) for k in (1, 0.5, 0.25))

    def tcp(self):
        """Where the fingertip midpoint really is, from the joint angles Gazebo reports."""
        self.wait(1.0)
        t = self.tf.lookup_transform("world", "panda_hand", rclpy.time.Time()).transform
        q = t.rotation
        # third column of the rotation matrix: the hand's z axis
        axis = np.array([2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x), 1 - 2 * (q.x ** 2 + q.y ** 2)])
        return np.array([t.translation.x, t.translation.y, t.translation.z]) + TCP_OFFSET * axis

    def gripper(self, position):
        """Command both fingers, give them time to arrive or stall, and return half the gap between them.

        Half the gap, not one finger: the fingers are independent, so a grasp can settle off-centre.
        """
        for _ in range(20):
            self.finger_cmd.publish(Float64MultiArray(data=[float(position)] * 2))
            self.wait(0.1)
        return (self.joints.get("panda_finger_joint1", math.nan) + self.joints.get("panda_finger_joint2", math.nan)) / 2

    def fresh_frame(self):
        """An RGB image taken after this call started."""
        self.wait(0.5)
        self.frames.clear()
        for _ in range(200):
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.frames:
                msg = self.frames[-1]
                return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        raise RuntimeError("no image on /camera/image_raw")


def set_block(x, y, z=0.025, yaw=0.0):
    """Teleport the block in Gazebo, turned yaw about vertical."""
    request = (f'name: "block", position: {{x: {x}, y: {y}, z: {z}}}, '
               f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    subprocess.run(["gz", "service", "-s", "/world/arm_table/set_pose", "--reqtype", "gz.msgs.Pose",
                    "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", request],
                   check=True, capture_output=True)


def block_position():
    """The block's true position, straight from Gazebo."""
    for _ in range(5):  # gz sometimes answers with nothing while the sim is busy
        out = subprocess.run(["gz", "model", "-m", "block", "-p"], check=True, capture_output=True, text=True).stdout
        found = re.findall(r"\[([^\]\[]+)\]", out)
        if len(found) >= 2:
            return [float(v) for v in found[-2].split()]
        time.sleep(0.5)
    raise RuntimeError("gz model returned no block pose")
