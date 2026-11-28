"""Lanza omni_teleop.

  ros2 launch omni_teleop omni_teleop.launch.py
  ros2 launch omni_teleop omni_teleop.launch.py log_level:=debug
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory('omni_teleop'),
                               'config', 'omni_teleop.yaml')
    cfg = LaunchConfiguration('config')
    log_level = LaunchConfiguration('log_level')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_cfg),
        DeclareLaunchArgument('log_level', default_value='info'),

        Node(package='omni_teleop', executable='omni_teleop_node', name='omni_teleop',
             parameters=[cfg], output='screen', emulate_tty=True,
             arguments=['--ros-args', '--log-level', log_level],
             # Si el nodo muere NO se relanza solo: re-arrancar es decisión humana.
             respawn=False),
    ])
