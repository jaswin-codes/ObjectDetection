import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    world = os.path.join(get_package_share_directory("pan_tilt_sim"), "worlds", "pan_tilt.sdf")
    gz_launch = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
    headless = LaunchConfiguration("headless")
    gz_args = PythonExpression(["'-r -s --headless-rendering " + world + "' if '", headless, "' == 'true' else '-r " + world + "'"])

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch), launch_arguments={"gz_args": gz_args}.items()),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            output="screen",
            arguments=[
                "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                "/pan_cmd@std_msgs/msg/Float64]gz.msgs.Double",
                "/tilt_cmd@std_msgs/msg/Float64]gz.msgs.Double",
            ],
        ),
    ])
