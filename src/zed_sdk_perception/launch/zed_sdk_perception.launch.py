"""Launch the C++ ZED-SDK-direct perception node.

This is the REAL-VEHICLE backend. For Gazebo simulation, use the Python
node_yolo_detector instead. Switch from the outer loop launch via the
perception_backend argument.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("zed_sdk_perception"),
        "config",
        "zed_sdk_perception.yaml",
    )

    return LaunchDescription([
        Node(
            package="zed_sdk_perception",
            executable="zed_sdk_perception_node",
            name="zed_sdk_perception",
            output="screen",
            parameters=[config],
        )
    ])
