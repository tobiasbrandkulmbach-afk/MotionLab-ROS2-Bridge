"""Xbox controller on the motionlabserver: SDL game controller driver (/joy) + Motion Lab teleop."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("motionlab_teleop"), "config", "teleop.yaml")
    return LaunchDescription([
        Node(package="joy", executable="game_controller_node", name="xbox_joy",
             parameters=[{"device_id": 0, "deadzone": 0.10, "autorepeat_rate": 50.0}],
             remappings=[("joy", "/joy")]),
        Node(package="motionlab_teleop", executable="xbox_teleop", name="xbox_teleop", parameters=[cfg]),
    ])
