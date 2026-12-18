"""Launch cone_graph_slam node standalone.

Stage 2: g2o graph optimization. Run alongside an already-running sim.
g2o is installed offline at /home/lmr/extern/g2o_install (its shared libs ship
without RUNPATH, so we inject LD_LIBRARY_PATH here for transitive deps).

Stage 4: odom source switchable via launch arg.
  sim:        /ground_truth/odom     (eufs simulator ground truth, default)
  car:        /odometry/filtered     (CGI410 SBG EllipseD EKF output, real car)
  integrated: 自己积分 /ground_truth/wheel_twist (vx+wz) 产生 odom，
              对标 LART graph_slam，有积分漂移可被 SLAM 回环矫正。

Usage:
  ros2 launch cone_graph_slam cone_graph_slam.launch.py
  ros2 launch cone_graph_slam cone_graph_slam.launch.py odom_source:=car
  ros2 launch cone_graph_slam cone_graph_slam.launch.py odom_source:=integrated
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Topic map: source name -> odom topic
_ODOM_TOPICS = {
    "sim": "/ground_truth/odom",
    "car": "/odometry/filtered",
    "integrated": "",  # integrated 模式不消费外部 odom，自己积分
}


def _make_node(context, *args, **kwargs):
    # Resolve launch arg at runtime.
    source = LaunchConfiguration("odom_source").perform(context)
    odom_topic = _ODOM_TOPICS.get(source, _ODOM_TOPICS["sim"])
    integrated = (source == "integrated")

    config = os.path.join(
        get_package_share_directory("cone_graph_slam"), "config", "graph_slam.yaml"
    )

    g2o_lib = "/home/lmr/extern/g2o_install/lib"
    existing = os.environ.get("LD_LIBRARY_PATH", "")
    env = g2o_lib + (":" + existing if existing else "")

    # YAML provides defaults; we override odom_topic / integrated_odom based on launch arg.
    params = [config, {"integrated_odom": integrated}]
    if odom_topic:
        params.append({"odom_topic": odom_topic})

    return [
        Node(
            package="cone_graph_slam",
            executable="cone_graph_slam_node",
            name="cone_graph_slam_node",
            output="screen",
            parameters=params,
            additional_env={"LD_LIBRARY_PATH": env},
        ),
    ]


def generate_launch_description():
    odom_source_arg = DeclareLaunchArgument(
        "odom_source",
        default_value="sim",
        description=f"Odom source: {list(_ODOM_TOPICS.keys())}",
    )

    return LaunchDescription([
        odom_source_arg,
        OpaqueFunction(function=_make_node),
    ])
