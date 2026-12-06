"""Module C: mock Nav2 server (fixed copy) with our Nav2 params + RViz2.

The commander is started separately, so /pause_nav can be triggered from another terminal.

Usage (from the repository root, after `source /opt/ros/jazzy/setup.bash`):
    ros2 launch module_c_nav2/launch/module_c.launch.py
    python3 module_c_nav2/nav2_commander_task.py
    ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MOCK_SERVER = os.path.join(MODULE_DIR, 'mock_nav2_server.py')
NAV2_PARAMS = os.path.join(MODULE_DIR, 'config', 'nav2_params.yaml')
RVIZ_CONFIG = os.path.join(MODULE_DIR, 'rviz', 'module_c.rviz')


def generate_launch_description():
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),

        # Fixed copy of the provided mock (see the header of mock_nav2_server.py).
        ExecuteProcess(
            cmd=['python3', MOCK_SERVER, '--ros-args', '-p', f'params_file:={NAV2_PARAMS}'],
            name='mock_nav2_server',
            output='screen',
        ),

        # The mock publishes everything in "map" but no TF. An identity map -> odom
        # transform gives RViz a valid "map" frame (no "frame does not exist" error).
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_static_tf',
            arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
            output='screen',
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', RVIZ_CONFIG],
            condition=IfCondition(rviz),
            output='screen',
        ),
    ])
