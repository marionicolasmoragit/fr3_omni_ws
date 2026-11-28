"""Lanza omni_teleop (y opcionalmente los simuladores de banco).

  ros2 launch omni_teleop_v2 omni_teleop.launch.py
  ros2 launch omni_teleop_v2 omni_teleop.launch.py use_fake_omni:=true
  # banco de pruebas, SIN bridge:
  ros2 launch omni_teleop_v2 omni_teleop.launch.py use_fake_omni:=true use_fake_robot:=true
  ros2 launch omni_teleop_v2 omni_teleop.launch.py log_level:=debug
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(get_package_share_directory('omni_teleop_v2'),
                               'config', 'omni_teleop.yaml')
    cfg = LaunchConfiguration('config')
    log_level = LaunchConfiguration('log_level')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_cfg),
        DeclareLaunchArgument('use_fake_omni', default_value='false'),
        DeclareLaunchArgument('use_fake_robot', default_value='false',
                              description='SOLO banco de pruebas sin domain_bridge'),
        DeclareLaunchArgument('log_level', default_value='info'),

        Node(package='omni_teleop_v2', executable='omni_teleop_node', name='omni_teleop',
             parameters=[cfg], output='screen', emulate_tty=True,
             arguments=['--ros-args', '--log-level', log_level],
             # Si el nodo muere NO se relanza solo: re-arrancar es decisión humana.
             respawn=False),
        Node(package='omni_teleop_v2', executable='fake_omni', name='fake_omni',
             parameters=[cfg], output='screen', emulate_tty=True,
             condition=IfCondition(LaunchConfiguration('use_fake_omni'))),
        Node(package='omni_teleop_v2', executable='fake_robot_side', name='fake_robot_side',
             parameters=[cfg], output='screen', emulate_tty=True,
             condition=IfCondition(LaunchConfiguration('use_fake_robot'))),
    ])
