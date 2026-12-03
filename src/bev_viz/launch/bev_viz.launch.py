"""Launch the BEV visualization node standalone.

This launch does NOT start any perception/planning/control stack; it only
brings up the read-only BEV renderer. Use it alongside an already-running
simulation or real-vehicle pipeline.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("bev_viz"), "config", "bev_viz.yaml"
    )
    return LaunchDescription([
        Node(
            package="bev_viz",
            executable="node_bev_viz",
            name="node_bev_viz",
            output="screen",
            parameters=[config],
        ),
    ])
