"""Lightweight integration test: no Gazebo, TF or /scan. SIMULATED heat.
frame_player publishes thermal/image + thermal/range; hazard_detector publishes /hazard_event.
  ros2 launch hazard_ai lightweight.launch.py
  ros2 topic echo /hazard_event
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rate = ParameterValue(LaunchConfiguration("rate_hz"), value_type=float)
    return LaunchDescription([
        DeclareLaunchArgument("rate_hz", default_value="2.0"),
        DeclareLaunchArgument("lens", default_value="BAA"),
        Node(package="hazard_ai", executable="frame_player", name="frame_player", output="screen",
             parameters=[{"rate_hz": rate, "lens": LaunchConfiguration("lens")}]),
        Node(package="hazard_ai", executable="hazard_detector", name="hazard_detector", output="screen",
             parameters=[{"simulated": True}]),
    ])
