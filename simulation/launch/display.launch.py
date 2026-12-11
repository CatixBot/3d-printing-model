"""Preview the model; joint states here are generated without physics."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    share = Path(get_package_share_directory('catixbot_description'))
    robot_description = xacro.process_file(str(share / 'urdf/catixbot.xacro')).toxml()
    gui = LaunchConfiguration('gui')
    zero_positions = {'zeros': {'front_left_hip_joint': 0.0, 'front_left_knee_joint': 0.0, 'front_right_hip_joint': 0.0, 'front_right_knee_joint': 0.0, 'rear_right_hip_joint': 0.0, 'rear_right_knee_joint': 0.0, 'rear_left_hip_joint': 0.0, 'rear_left_knee_joint': 0.0}}

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Use joint sliders; false publishes the zero pose.'),
        DeclareLaunchArgument(
            'rviz', default_value='true', choices=['true', 'false'],
            description='Open RViz to view the model.'),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(robot_description, value_type=str)}],
            output='screen'),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui', parameters=[zero_positions],
            condition=IfCondition(gui)),
        Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            parameters=[zero_positions], condition=UnlessCondition(gui)),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(share / 'rviz/catixbot.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
