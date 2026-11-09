import os
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

ARM_JOINTS = [f"panda_joint{i}" for i in range(1, 8)]


def gazebo_urdf(config_dir, controllers):
    """The stock Panda URDF, plus what Gazebo needs and the stock one lacks."""
    home = yaml.safe_load(open(os.path.join(config_dir, "initial_positions.yaml")))["initial_positions"]
    desc = get_package_share_directory("moveit_resources_panda_description")
    robot = ET.fromstring(xacro.process_file(os.path.join(desc, "urdf", "panda.urdf.xacro")).toxml())

    # shortcut: rough masses and diagonal inertias, replace with identified values if dynamics start to matter
    for link in robot.findall("link"):
        finger = "finger" in link.get("name")
        mass, i = (0.1, 1e-4) if finger else (1.0, 0.01)
        link.append(ET.fromstring(
            f'<inertial><mass value="{mass}"/><inertia ixx="{i}" iyy="{i}" izz="{i}" ixy="0" ixz="0" iyz="0"/></inertial>'))

    # box pads grip far more steadily than the stock finger meshes; the inner faces meet at y=0
    for name, y in (("panda_leftfinger", 0.0075), ("panda_rightfinger", -0.0075)):
        link = robot.find(f"link[@name='{name}']")
        link.remove(link.find("collision"))
        link.append(ET.fromstring(
            f'<collision><origin xyz="0 {y} 0.045"/><geometry><box size="0.02 0.015 0.02"/></geometry></collision>'))
        robot.append(ET.fromstring(f'<gazebo reference="{name}"><mu1>2</mu1><mu2>2</mu2></gazebo>'))

    # the base link is otherwise free and the arm would fall over
    robot.append(ET.fromstring('<link name="world"/>'))
    robot.append(ET.fromstring(
        '<joint name="world_to_base" type="fixed"><parent link="world"/><child link="panda_link0"/></joint>'))

    joints = "".join(
        f'<joint name="{j}"><command_interface name="position"/>'
        f'<state_interface name="position"><param name="initial_value">{home[j]}</param></state_interface>'
        '<state_interface name="velocity"/></joint>'
        for j in ARM_JOINTS)
    # Gazebo's physics engine rejects mimic joints, so both fingers are commanded directly
    finger2 = robot.find("joint[@name='panda_finger_joint2']")
    finger2.remove(finger2.find("mimic"))
    joints += "".join(
        f'<joint name="{j}"><command_interface name="position"/>'
        '<state_interface name="position"><param name="initial_value">0.04</param></state_interface>'
        '<state_interface name="velocity"/></joint>'
        for j in ("panda_finger_joint1", "panda_finger_joint2"))
    robot.append(ET.fromstring(
        f'<ros2_control name="PandaGz" type="system"><hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>{joints}</ros2_control>'))
    robot.append(ET.fromstring(
        f'<gazebo><plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin"><parameters>{controllers}</parameters></plugin></gazebo>'))
    return ET.tostring(robot, encoding="unicode")


def generate_launch_description():
    share = get_package_share_directory("arm_sim")
    config_dir = os.path.join(get_package_share_directory("moveit_resources_panda_moveit_config"), "config")
    world = os.path.join(share, "worlds", "arm_table.sdf")
    gz_launch = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
    headless = LaunchConfiguration("headless")
    gz_args = PythonExpression(["'-r -s --headless-rendering " + world + "' if '", headless, "' == 'true' else '-r " + world + "'"])

    urdf = gazebo_urdf(config_dir, os.path.join(share, "config", "controllers.yaml"))
    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(file_path="config/panda.urdf.xacro")
        .robot_description_semantic(file_path="config/panda.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )
    moveit_config.robot_description = {"robot_description": urdf}

    sim_time = {"use_sim_time": True}
    # one spawner with long timeouts: the controller manager only runs when the sim steps, and startup is slow
    spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "panda_arm_controller", "panda_hand_controller",
                   "--controller-manager-timeout", "120", "--switch-timeout", "60", "--service-call-timeout", "60"],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        # package:// mesh paths resolve against this; without it the arm is silently invisible
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", "/opt/ros/jazzy/share"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch), launch_arguments={"gz_args": gz_args}.items()),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            output="screen",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            ],
        ),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": urdf}, sim_time]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-topic", "robot_description", "-name", "panda"]),
        spawner,
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[moveit_config.to_dict(), sim_time]),
    ])
