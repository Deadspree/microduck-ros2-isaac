"""Launch one simulation node; inspect it from another terminal."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("repo_root", default_value="/workspace"),
        DeclareLaunchArgument("web_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("web_port", default_value="8765"),
        DeclareLaunchArgument("web_enabled", default_value="true"),
        DeclareLaunchArgument("command_timeout_s", default_value="0.5"),
        DeclareLaunchArgument("frame_prefix", default_value="xgoduck"),
        Node(
            package="xgoduck_sim", executable="xgoduck_sim",
            namespace="/sim/xgoduck", name="mujoco_sim", output="screen",
            parameters=[{
                "repo_root": LaunchConfiguration("repo_root"),
                "web_host": LaunchConfiguration("web_host"),
                "web_port": ParameterValue(LaunchConfiguration("web_port"), value_type=int),
                "web_enabled": ParameterValue(LaunchConfiguration("web_enabled"), value_type=bool),
                "command_timeout_s": ParameterValue(LaunchConfiguration("command_timeout_s"), value_type=float),
                "frame_prefix": ParameterValue(LaunchConfiguration("frame_prefix"), value_type=str),
                "use_sim_time": True,
            }],
        ),
    ])
