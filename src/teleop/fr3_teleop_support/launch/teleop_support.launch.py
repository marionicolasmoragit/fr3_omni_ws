import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(
        get_package_share_directory("fr3_teleop_support"), "config", "support_nodes.yaml")
    return LaunchDescription([
        Node(package="fr3_teleop_support", executable="wrench_feedback",
             name="wrench_feedback", parameters=[cfg], output="screen"),
        Node(package="fr3_teleop_support", executable="teleop_gate",
             name="teleop_gate", parameters=[cfg], output="screen"),
        Node(package="fr3_teleop_support", executable="gripper_button",
             name="gripper_button", parameters=[cfg], output="screen"),
    ])
