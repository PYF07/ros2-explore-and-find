"""Start the mission. Run this after the simulation is up."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('explore_and_find'), 'config', 'mission.yaml')
    return LaunchDescription([
        Node(
            package='explore_and_find',
            executable='mission_node',
            parameters=[config, {'use_sim_time': True}],
            output='screen',
        ),
    ])
