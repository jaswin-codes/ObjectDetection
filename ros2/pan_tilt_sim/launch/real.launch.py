from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def number(name):
    return ParameterValue(Arg(name), value_type=float)


def flag(name):
    return ParameterValue(Arg(name), value_type=bool)


def text(name):
    return ParameterValue(Arg(name), value_type=str)


def generate_launch_description():
    defaults = {
        "latency": "0.0", "delay": "0.0", "gain": "0.3", "flip_pan": "false", "flip_tilt": "false", "target": "person",
        "fov_x": "1.047", "fov_y": "0.785",  # radians; shortcut: typical phone camera, measure yours if tracking overshoots
    }
    required = [DeclareLaunchArgument(name) for name in ("port", "source", "python", "bridge")]
    optional = [DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()]
    return LaunchDescription(required + optional + [
        Node(package="pan_tilt_sim", executable="camera_node.py", output="screen",
             parameters=[{"source": text("source"), "latency": number("latency")}]),
        Node(package="pan_tilt_sim", executable="detector_node.py", output="screen", parameters=[{"target": text("target")}]),
        Node(package="pan_tilt_sim", executable="controller_node.py", output="screen",
             parameters=[{"delay": number("delay"), "gain": number("gain"), "fov_x": number("fov_x"), "fov_y": number("fov_y")}]),
        Node(package="pan_tilt_sim", executable="serial_node.py", output="screen",
             parameters=[{
                 "python": text("python"), "bridge": text("bridge"), "port": text("port"),
                 "flip_pan": flag("flip_pan"), "flip_tilt": flag("flip_tilt"),
             }]),
    ])
