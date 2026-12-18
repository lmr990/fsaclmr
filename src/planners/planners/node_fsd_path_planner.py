"""ROS2 wrapper for papalotis/ft-fsd-path-planning (FaSTTUBe competition planner).

Replaces uriney/ft_planner midline generation for trackdrive/autocross.
Consumes /mapping/cone_map (ConeWithIdArray) + TF pose, outputs
/planning/path_with_speeds (PathWithSpeeds).

Key advantage over uriney: virtual cone fallback when one side is sparse,
preventing the midline from hugging the inner wall.
"""

import time
import math
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from transforms3d.euler import euler2quat

from driverless_msgs.msg import ConeDetectionStamped, PathWithSpeeds
from driverless_common.common import QOS_COMMAND, QOS_LATEST, wrap_to_pi, yaw
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import Float32
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from planners.speed_profile import SpeedProfileParams, compute_curvatures, compute_speed_profile

# fsd_path_planning is pip-installed into ~/.local (fsd-path-planning 0.4.3.2).
from fsd_path_planning import PathPlanner, MissionTypes, ConeTypes


# Cone color indices from driverless_msgs/Cone.msg (must match the message def).
# uint8 BLUE=0, UNKNOWN=1, ORANGE_BIG=2, ORANGE_SMALL=3, YELLOW=4
_CONE_UNKNOWN = 1
_CONE_YELLOW = 4
_CONE_BLUE = 0
_CONE_ORANGE_SMALL = 3
_CONE_ORANGE_BIG = 2


class FsdPathPlannerNode(Node):
    def __init__(self):
        super().__init__("fsd_path_planner_node")

        # Parameters
        self.declare_parameter("map_frame", "track")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("cone_map_topic", "/mapping/cone_map")
        self.declare_parameter("path_topic", "/planning/midline_path")
        self.declare_parameter("path_speeds_topic", "/planning/path_with_speeds")
        self.declare_parameter("mission", "trackdrive")
        self.declare_parameter("planning_rate", 20.0)  # Hz

        # Speed profile params (mirrors ft_planner.yaml)
        self.declare_parameter("speed_cap", 5.0)
        self.declare_parameter("max_lateral_acc", 4.0)
        self.declare_parameter("max_accel", 3.0)
        self.declare_parameter("max_brake", 5.0)
        self.declare_parameter("min_speed", 1.0)
        self.declare_parameter("curvature_lookahead_m", 8.0)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.map_frame = g("map_frame")
        self.base_frame = g("base_frame")
        self.cone_map_topic = g("cone_map_topic")
        self.path_topic = g("path_topic")
        self.path_speeds_topic = g("path_speeds_topic")
        mission_name = g("mission")

        # Speed profile params
        sp = SpeedProfileParams(
            speed_cap=float(g("speed_cap")),
            max_lateral_acc=float(g("max_lateral_acc")),
            max_accel=float(g("max_accel")),
            max_brake=float(g("max_brake")),
            min_speed=float(g("min_speed")),
            curvature_lookahead_m=float(g("curvature_lookahead_m")),
            decel_to_stop_at_end=True,
        )
        self._speed_params = sp

        # Map mission string -> enum
        mission_map = {
            "none": MissionTypes.none,
            "acceleration": MissionTypes.acceleration,
            "skidpad": MissionTypes.skidpad,
            "autocross": MissionTypes.autocross,
            "trackdrive": MissionTypes.trackdrive,
        }
        mission_enum = mission_map.get(mission_name, MissionTypes.trackdrive)
        self.get_logger().info(f"Initialised fsd_path_planner with mission={mission_name}")

        # Create the planner (numba JIT compiles on first call)
        self._planner = PathPlanner(mission_enum)
        self._planner_lock = threading.Lock()

        # State
        self._cones = None  # ConeWithIdArray msg
        self._path_points = None  # (N,2) np array
        self._path_speeds = None
        self._path_curvatures = None

        # TF
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # Subscriptions
        self.create_subscription(
            ConeDetectionStamped, self.cone_map_topic, self._cone_map_cb, QOS_LATEST
        )

        # Publishers
        self._path_pub = self.create_publisher(Path, self.path_topic, 1)
        self._path_speeds_pub = self.create_publisher(PathWithSpeeds, self.path_speeds_topic, 1)

        # Planning timer
        dt = 1.0 / float(g("planning_rate"))
        self.create_timer(dt, self._planning_tick)

        self.get_logger().info(
            f"---FSD path planner initialised ({mission_name}, "
            f"cap={sp.speed_cap} m/s, lat_acc={sp.max_lateral_acc} m/s^2)---"
        )

    def _cone_map_cb(self, msg: ConeDetectionStamped):
        self._cones = msg
        self.get_logger().info(
            f"Received cone map: {len(msg.cones_with_cov)} cones",
            throttle_duration_sec=5.0,
        )

    def _fallback_midline(self, left_cones, right_cones, car_position):
        """Simple midline: pair left/right cones by proximity, take average.
        Returns (N,4) array [s, x, y, kappa=0]."""
        left_arr = np.array(left_cones, dtype=float)
        right_arr = np.array(right_cones, dtype=float)

        # For each left cone, find nearest right cone, take midpoint.
        midpoints = []
        for lc in left_arr:
            dists = np.linalg.norm(right_arr - lc, axis=1)
            nearest_idx = np.argmin(dists)
            midpoint = (lc + right_arr[nearest_idx]) / 2.0
            midpoints.append(midpoint)

        midpoints = np.array(midpoints)
        # Sort by distance from car for a sensible ordering
        dists_from_car = np.linalg.norm(midpoints - car_position, axis=1)
        order = np.argsort(dists_from_car)
        midpoints = midpoints[order]

        if len(midpoints) < 2:
            return np.zeros((0, 4))

        # Compute cumulative arc length
        diffs = np.diff(midpoints, axis=0)
        seg_lengths = np.linalg.norm(diffs, axis=1)
        s = np.concatenate([[0], np.cumsum(seg_lengths)])

        # Curvature = 0 (straight fallback)
        kappa = np.zeros(len(midpoints))

        return np.column_stack([s, midpoints[:, 0], midpoints[:, 1], kappa])

    def _planning_tick(self):
        if self._cones is None:
            return

        # Get vehicle pose from TF
        try:
            tf = self._tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
        except TransformException:
            return

        car_x = tf.transform.translation.x
        car_y = tf.transform.translation.y
        car_yaw = yaw(tf.transform.rotation)
        car_position = np.array([car_x, car_y])

        # Split cones by color into the 5 buckets fsd_path_planning expects
        # ConeDetectionStamped.cones_with_cov[].cone.location (geometry_msgs/Point)
        # and .color (uint8). Field is "location", NOT "position".
        unknown, left, right, orange_s, orange_b = [], [], [], [], []
        for cc in self._cones.cones_with_cov:
            c = cc.cone
            pt = [c.location.x, c.location.y]
            if c.color == _CONE_YELLOW:
                left.append(pt)
            elif c.color == _CONE_BLUE:
                right.append(pt)
            elif c.color == _CONE_ORANGE_SMALL:
                orange_s.append(pt)
            elif c.color == _CONE_ORANGE_BIG:
                orange_b.append(pt)
            else:
                unknown.append(pt)

        # Need at least a few cones on each side to plan
        if len(left) < 2 or len(right) < 2:
            self.get_logger().warn(
                f"Not enough cones: left={len(left)} right={len(right)} "
                f"unknown={len(unknown)}", throttle_duration_sec=5.0
            )
            return

        # fsd_path_planning ConeTypes (from source: utils/cone_types.py):
        #   UNKNOWN=0, RIGHT=YELLOW=1, LEFT=BLUE=2,
        #   START_FINISH_AREA=ORANGE_SMALL=3, START_FINISH_LINE=ORANGE_BIG=4
        # The library defines YELLOW as RIGHT and BLUE as LEFT — feed each
        # colour into the slot the library expects.
        cone_arrays = [
            np.array(unknown, dtype=float).reshape(-1, 2),
            np.array(left, dtype=float).reshape(-1, 2),    # YELLOW -> RIGHT slot
            np.array(right, dtype=float).reshape(-1, 2),   # BLUE -> LEFT slot
            np.array(orange_s, dtype=float).reshape(-1, 2),  # ORANGE_SMALL -> AREA
            np.array(orange_b, dtype=float).reshape(-1, 2), # ORANGE_BIG -> LINE
        ]

        # Call the planner (thread-safe)
        result = None
        try:
            with self._planner_lock:
                # PathPlanner expects car_direction as (2,) vector or yaw scalar
                result = self._planner.calculate_path_in_global_frame(
                    cone_arrays, car_position, car_yaw
                )
        except Exception as exc:
            self.get_logger().warn(f"Planner failed, using fallback midline: {exc}", throttle_duration_sec=5.0)

        # Fallback: if planner crashed (e.g. straight-line circle_fit div by zero),
        # generate a simple midline by pairing left/right cones and taking averages.
        if result is None or len(result) < 4:
            result = self._fallback_midline(left, right, car_position)

        xs = result[:, 1]
        ys = result[:, 2]
        kappas = result[:, 3]

        # Compute speed profile from curvatures
        # signature: compute_speed_profile(path (N,2), curvatures, params)
        speeds = compute_speed_profile(
            np.column_stack([xs, ys]), kappas, self._speed_params
        )

        # Store for publishing
        self._path_points = np.column_stack([xs, ys])
        self._path_speeds = speeds
        self._path_curvatures = kappas

        # Publish Path (nav_msgs)
        path_msg = Path()
        path_msg.header.frame_id = self.map_frame
        path_msg.header.stamp = self.get_clock().now().to_msg()
        for i in range(len(xs)):
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.header.stamp = path_msg.header.stamp
            ps.pose.position.x = float(xs[i])
            ps.pose.position.y = float(ys[i])
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self._path_pub.publish(path_msg)

        # Publish PathWithSpeeds
        pws = PathWithSpeeds()
        pws.header.frame_id = self.map_frame
        pws.header.stamp = self.get_clock().now().to_msg()
        for i in range(len(xs)):
            ps = PoseStamped()
            ps.header.frame_id = self.map_frame
            ps.pose.position.x = float(xs[i])
            ps.pose.position.y = float(ys[i])
            ps.pose.orientation.w = 1.0
            pws.poses.append(ps)
            pws.target_speeds.append(float(speeds[i]))
            pws.curvatures.append(float(kappas[i]))
        self._path_speeds_pub.publish(pws)

        self.get_logger().info(
            f"Published path: {len(xs)} points, v[0]={speeds[0]:.1f} v[-1]={speeds[-1]:.1f}",
            throttle_duration_sec=10.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = FsdPathPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
