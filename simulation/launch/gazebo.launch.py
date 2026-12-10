"""Run the free robot on a flat ground plane in Gazebo."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess
from launch.actions import OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def _spawn_finished(event, context):
    if event.returncode != 0:
        raise RuntimeError(f'CatixBot could not be spawned (exit {event.returncode}).')
    return []


def _start(context):
    share = Path(get_package_share_directory('catixbot_description'))
    description = xacro.process_file(str(share / 'urdf/catixbot.xacro')).toxml()
    command = ['gz', 'sim', '-r', '-v', '3', str(share / 'worlds/flat_ground.sdf')]
    if LaunchConfiguration('gui').perform(context) == 'false':
        command.append('-s')
    gazebo = ExecuteProcess(cmd=command, output='screen')
    # The zero-pose feet are 74 mm below base_link; spawn just above the floor.
    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', 'catixbot', '-topic', 'robot_description',
                   '-name', 'catixbot', '-allow_renaming', 'false', '-z', '0.1'],
        parameters=[{'use_sim_time': True}])
    clock = '/world/catixbot/clock'
    resources = os.pathsep.join(filter(None, [
        str(share.parent), os.environ.get('GZ_SIM_RESOURCE_PATH', '')]))
    return [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resources),
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo,
            on_exit=[EmitEvent(event=Shutdown(reason='Gazebo exited.'))])),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=_spawn_finished)),
        gazebo,
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(description, value_type=str),
                         'use_sim_time': True}], output='screen'),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            arguments=[clock + '@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            remappings=[(clock, '/clock')], parameters=[{'use_sim_time': True}],
            output='screen'),
        spawn,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Open the Gazebo window; false runs physics without a display.'),
        OpaqueFunction(function=_start),
    ])
