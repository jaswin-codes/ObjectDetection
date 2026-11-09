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
        mass, i = (0.01, 1e-5) if finger else (1.0, 0.01)
        link.append(ET.fromstring(
            f'<inertial><mass value="{mass}"/><inertia ixx="{i}" iyy="{i}" izz="{i}" ixy="0" ixz="0" iyz="0"/></inertial>'))

    # the base link is otherwise free and the arm would fall over
    robot.append(ET.fromstring('<link name="world"/>'))
    robot.append(ET.fromstring(
        '<joint name="world_to_base" type="fixed"><parent link="world"/><child link="panda_link0"/></joint>'))

    joints = "".join(
        f'<joint name="{j}"><command_interface name="position"/>'
        f'<state_interface name="position"><param name="initial_value">{home[j]}</param></state_interface>'
        '<state_interface name="velocity"/></joint>'
        for j in ARM_JOINTS)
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

    urdf = gazebo_urdf(config_dir, os.path.join(config_dir, "ros2_controllers.yaml"))
    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(file_path="config/panda.urdf.xacro")
        .robot_description_semantic(file_path="config/panda.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    moveit_config.robot_description = {"robot_description": urdf}

    sim_time = {"use_sim_time": True}
    spawner = lambda name: Node(  # noqa: E731
        package="controller_manager",
        executable="spawner",
        arguments=[name, "--controller-manager-timeout", "120"],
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
        spawner("joint_state_broadcaster"),
        spawner("panda_arm_controller"),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[moveit_config.to_dict(), sim_time]),
    ])
