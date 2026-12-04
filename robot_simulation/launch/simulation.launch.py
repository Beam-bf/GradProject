"""Launch exactly one robot backend."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    backend = LaunchConfiguration('backend').perform(context)
    render = LaunchConfiguration('render').perform(context)
    scenario = LaunchConfiguration('scenario').perform(context)
    if backend not in ('gazebo', 'fallback'):
        raise ValueError('backend must be gazebo or fallback')
    if render not in ('gui', 'headless'):
        raise ValueError('render must be gui or headless')
    if scenario not in ('normal', 'blocked'):
        raise ValueError('scenario must be normal or blocked')
    if scenario == 'blocked' and backend == 'gazebo':
        raise ValueError('The blocked scenario is available in the fallback backend')

    share = get_package_share_directory('hazardscout_sim')
    world = os.path.join(share, 'worlds', 'inspection.sdf')
    robot = Node(
        package='hazardscout_sim', executable='robot_sim', output='screen',
        parameters=[{'backend': backend, 'scenario': scenario, 'world': world,
                     'use_sim_time': backend == 'gazebo'}],
    )
    if backend == 'fallback':
        return [stop_on_exit(robot), robot]

    arguments = ['gz', 'sim', '-v', '3', '-r']
    if render == 'headless':
        arguments += ['-s', '--headless-rendering']
    simulator = ExecuteProcess(cmd=[*arguments, world], output='screen')
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}],
    )
    processes = [simulator, bridge, robot]
    return [*(stop_on_exit(process) for process in processes), *processes]


def stop_on_exit(process):
    return RegisterEventHandler(OnProcessExit(
        target_action=process, on_exit=[EmitEvent(event=Shutdown(
            reason='A simulation process exited'
        ))],
    ))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='fallback'),
        DeclareLaunchArgument('render', default_value='gui'),
        DeclareLaunchArgument('scenario', default_value='normal'),
        OpaqueFunction(function=setup),
    ])
