from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=PathJoinSubstitution(
            [FindPackageShare("hazard_ai"), "config", "sources.yaml"])),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(package="hazard_ai", executable="thermal_node", name="thermal_node", output="screen",
             parameters=[LaunchConfiguration("params"),
                         {"use_sim_time": LaunchConfiguration("use_sim_time")}]),
    ])
