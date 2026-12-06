"""Module A: mock sensors + IMU mounting transform + EKF (+ optional RViz2).

Usage (from the repository root, after `source /opt/ros/jazzy/setup.bash`):
    ros2 launch module_a_localization/launch/module_a.launch.py
    ros2 launch module_a_localization/launch/module_a.launch.py rviz:=false
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MODULE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO_ROOT = os.path.dirname(MODULE_DIR)

MOCK_SENSORS = os.path.join(REPO_ROOT, 'Resources', 'Greenswip_autonomy_sprint', 'mock_sensors.py')
EKF_PARAMS = os.path.join(MODULE_DIR, 'config', 'ekf.yaml')
RVIZ_CONFIG = os.path.join(MODULE_DIR, 'rviz', 'module_a.rviz')


def generate_launch_description():
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),

        # Provided mock sensor node, used unmodified: /wheel/odom and /imu/data at 20 Hz,
        # plus a static base_footprint -> base_link transform.
        ExecuteProcess(cmd=['python3', MOCK_SENSORS], name='mock_sensors', output='screen'),

        # A.4: the IMU messages are stamped "imu_link", but nothing published that frame.
        # Assumption (DEBUG_LOG.md, D2): IMU mounted at the base_link origin, axes aligned.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_link_static_tf',
            arguments=['--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
            output='screen',
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[EKF_PARAMS],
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
