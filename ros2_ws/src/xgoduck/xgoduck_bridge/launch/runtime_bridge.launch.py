"""Read-only physical runtime connection, separate from simulation topics/time."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_url", description="Robot HTTP origin, including port 9527"),
        DeclareLaunchArgument("publish_tof", default_value="true"),
        Node(package="xgoduck_bridge", executable="xgoduck_bridge", name="xgoduck_bridge", output="screen",
             parameters=[{"robot_url": LaunchConfiguration("robot_url"),
                          "enable_motion": False, "use_sim_time": False}]),
        Node(package="xgoduck_bridge", executable="xgoduck_tof", namespace="/xgoduck", name="tof", output="screen",
             condition=IfCondition(LaunchConfiguration("publish_tof")),
             parameters=[{"robot_url": LaunchConfiguration("robot_url"), "use_sim_time": False}]),
    ])
