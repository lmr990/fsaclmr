"""BEV visualization node.

Subscribes:
  - /mapping/cone_map     (driverless_msgs/ConeDetectionStamped, BEST_EFFORT)
  - /slam/cone_detection  (driverless_msgs/ConeDetectionStamped, BEST_EFFORT)
  - /planning/midline_path (nav_msgs/Path, RELIABLE -- publisher uses RELIABLE,
    so we must match with RELIABLE QoS; see §0 baseline measurement)
  - /tf, /tf_static (via tf2_ros.Buffer / TransformListener)

Publishes:
  - /bev_viz/image (sensor_msgs/Image, bgr8, rate_hz)

Design rules (from the spec):
  - Render frame fixed to ``base_link`` (X forward, Y left, REP-103).
  - Pixel mapping is hard-coded to avoid mirror:
        px = cx - y * scale
        py = cy - x * scale
  - If a TF lookup fails, skip that layer; throttle WARN (≤1 per 5 s).
  - Freshness: path > 1.0 s old -> skip path; cone layers > 2.0 s -> skip.
  - Never publish anything to control/planning/mapping topics.
"""

from __future__ import annotations

import math
import time
from collections import deque
from threading import Lock
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Image
from nav_msgs.msg import Path

from driverless_msgs.msg import ConeDetectionStamped, Cone
from driverless_common.common import QOS_LATEST

from cv_bridge import CvBridge

import tf2_ros
try:
    from tf_transformations import euler_from_quaternion
except ImportError:  # pragma: no cover - tf_transformations ships with tf2_ros
    euler_from_quaternion = None


# Cone color enum (driverless_msgs/Cone.msg)
BLUE = 0
UNKNOWN = 1
ORANGE_BIG = 2
ORANGE_SMALL = 3
YELLOW = 4

# BGR colors (OpenCV convention)
CONE_BGR = {
    BLUE: (200, 80, 0),         # blue
    YELLOW: (0, 220, 220),      # yellow
    ORANGE_BIG: (0, 120, 220),  # deep orange
    ORANGE_SMALL: (0, 180, 255),# light orange
    UNKNOWN: (160, 160, 160),   # gray
}

BG_BGR = (30, 21, 11)          # #0B1526 in BGR
GRID_BGR = (60, 50, 40)
PATH_BGR = (151, 220, 61)      # #3DDC97 in BGR
CAR_BGR = (255, 255, 255)


class BevVizNode(Node):
    def __init__(self) -> None:
        super().__init__("node_bev_viz")

        # use_sim_time is a built-in ROS parameter; do not declare it.
        # Set it via config yaml (use_sim_time: true) when running against sim.

        # ---------------- parameters ----------------
        self.declare_parameter("rate_hz", 15.0)
        self.declare_parameter("width", 1024)
        self.declare_parameter("height", 512)
        self.declare_parameter("forward_m", 35.0)
        self.declare_parameter("back_m", 8.0)
        self.declare_parameter("side_m", 45.5)
        # Padding (meters) around the whole scene so cones/path never touch
        # the pixel border. Also keeps the view "centered" with breathing room.
        self.declare_parameter("margin_m", 2.5)

        self.declare_parameter("show_map_layer", True)
        self.declare_parameter("show_frame_layer", True)
        self.declare_parameter("show_path_layer", True)
        self.declare_parameter("show_trajectory_layer", True)

        self.declare_parameter("map_topic", "/mapping/cone_map")
        self.declare_parameter("frame_topic", "/slam/cone_detection")
        self.declare_parameter("path_topic", "/planning/midline_path")
        self.declare_parameter("out_topic", "/bev_viz/image")

        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("fixed_frame", "track")

        self.declare_parameter("path_freshness_sec", 1.0)
        self.declare_parameter("cone_freshness_sec", 2.0)

        self.declare_parameter("traj_keep_sec", 30.0)
        self.declare_parameter("traj_sample_hz", 5.0)

        # ---------------- state ----------------
        self._lock = Lock()
        self._map_msg: Optional[ConeDetectionStamped] = None
        self._frame_msg: Optional[ConeDetectionStamped] = None
        self._path_msg: Optional[Path] = None
        # Wall-clock arrival time (monotonic) per message object
        self._recv_time: Dict[int, float] = {}

        self._bridge = CvBridge()
        # tf2_ros Buffer / listener with default QoS; /tf in this stack is
        # RELIABLE so the default listener profile works.
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self, spin_thread=True)

        # Trajectory history: points in fixed_frame (track)
        self._traj_points: Deque[Tuple[float, float]] = deque()
        self._last_traj_sample = 0.0

        # Throttled WARN
        self._last_warn: Dict[str, float] = {}

        # ---------------- subscriptions ----------------
        # Path is RELIABLE on the publisher side; match it, otherwise no messages arrive.
        path_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.create_subscription(ConeDetectionStamped, self.get_parameter("map_topic").value,
                                self._map_cb, QOS_LATEST)
        self.create_subscription(ConeDetectionStamped, self.get_parameter("frame_topic").value,
                                self._frame_cb, QOS_LATEST)
        self.create_subscription(Path, self.get_parameter("path_topic").value,
                                 self._path_cb, path_qos)

        # ---------------- publisher ----------------
        self._img_pub = self.create_publisher(Image, self.get_parameter("out_topic").value, 10)

        # ---------------- render timer ----------------
        rate = float(self.get_parameter("rate_hz").value)
        self._timer = self.create_timer(1.0 / rate, self._render_tick)

        self.get_logger().info(
            f"---BEV viz initialised: -> {self.get_parameter('out_topic').value} "
            f"@ {rate} Hz, base={self.get_parameter('base_frame').value}"
        )

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _remember(self, msg) -> None:
        self._recv_time[id(msg)] = time.monotonic()

    def _map_cb(self, msg: ConeDetectionStamped) -> None:
        with self._lock:
            self._map_msg = msg
            self._remember(msg)

    def _frame_cb(self, msg: ConeDetectionStamped) -> None:
        with self._lock:
            self._frame_msg = msg
            self._remember(msg)

    def _path_cb(self, msg: Path) -> None:
        with self._lock:
            self._path_msg = msg
            self._remember(msg)

    # ------------------------------------------------------------------
    # Throttled WARN
    # ------------------------------------------------------------------
    def _warn(self, key: str, msg: str) -> None:
        now = time.monotonic()
        last = self._last_warn.get(key, 0.0)
        if now - last > 5.0:
            self.get_logger().warn(msg)
            self._last_warn[key] = now

    # ------------------------------------------------------------------
    # TF helper: transform a point from src_frame to dst_frame at time
    # ------------------------------------------------------------------
    def _get_transform(self, dst_frame: str, src_frame: str, stamp) -> Optional[np.ndarray]:
        """Look up one transform and return a 3x3 homogeneous matrix (2D).

        Uses Time(0) (latest available) rather than the message stamp, because
        sim time and wall-clock can be offset; the buffer always has the latest
        TF entry and that is what we want for rendering.

        The yaw must come from a full-axis euler extraction, NOT from
        ``2*atan2(z, w)``: that shortcut only holds when x=y=0, and at the
        ±π wrap-around (z≈±1, w≈0) its sign flips while cos(yaw) matches,
        mirroring every cone sideways and making the scene look chaotic.
        """
        try:
            tf = self._tf_buffer.lookup_transform(
                dst_frame, src_frame, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1),
            )
            t = tf.transform.translation
            r = tf.transform.rotation
            if euler_from_quaternion is not None:
                _, _, yaw = euler_from_quaternion([r.x, r.y, r.z, r.w])
            else:
                # Fallback: full atan2 (inlined) to avoid the ±π sign bug.
                siny_cosp = 2.0 * (r.w * r.z + r.x * r.y)
                cosy_cosp = 1.0 - 2.0 * (r.y * r.y + r.z * r.z)
                yaw = math.atan2(siny_cosp, cosy_cosp)
            c, s = math.cos(yaw), math.sin(yaw)
            M = np.array([
                [c, -s, t.x],
                [s,  c, t.y],
                [0,  0,  1.0],
            ])
            return M
        except Exception as e:
            self._warn("tf", f"TF {src_frame} -> {dst_frame} failed: {e}")
            return None

    @staticmethod
    def _apply_2d(M: np.ndarray, x: float, y: float) -> Tuple[float, float]:
        """Apply 3x3 homogeneous matrix to a 2D point."""
        v = M @ np.array([x, y, 1.0])
        return float(v[0]), float(v[1])

    # ------------------------------------------------------------------
    # Render
    # ------------------------------------------------------------------
    def _render_tick(self) -> None:
        W = int(self.get_parameter("width").value)
        H = int(self.get_parameter("height").value)
        fwd = float(self.get_parameter("forward_m").value)
        back = float(self.get_parameter("back_m").value)
        side = float(self.get_parameter("side_m").value)
        margin = float(self.get_parameter("margin_m").value)
        base_frame = self.get_parameter("base_frame").value
        fixed_frame = self.get_parameter("fixed_frame").value

        # Total covered span (meters) including breathing margin on every side.
        span_x = (fwd + margin) + (back + margin)   # vertical axis (X forward)
        span_y = 2.0 * (side + margin)              # horizontal axis (Y left)
        # Uniform scale so cones/path never touch the pixel border.
        scale = min(W / span_y, H / span_x)

        # Car origin pixel: horizontally centered; vertically anchored so the
        # back-margin sits below the car and the forward-margin above it.
        cx = W / 2.0
        cy = H - (back + margin) * scale

        # ---- background + grid ----
        img = np.full((H, W, 3), BG_BGR, dtype=np.uint8)
        grid_step = int(5.0 * scale)
        for gx in range(0, W, grid_step):
            cv2.line(img, (gx, 0), (gx, H), GRID_BGR, 1)
        for gy in range(0, H, grid_step):
            cv2.line(img, (0, gy), (W, gy), GRID_BGR, 1)

        def to_px(x_m: float, y_m: float) -> Tuple[int, int]:
            px = int(round(cx - y_m * scale))
            py = int(round(cy - x_m * scale))
            return px, py

        now = time.monotonic()

        def _age_s(msg) -> float:
            return now - self._recv_time.get(id(msg), now - 1e9)

        # ---------------- map layer ----------------
        if self.get_parameter("show_map_layer").value:
            with self._lock:
                msg = self._map_msg
            if msg is not None:
                age = _age_s(msg)
                if age < float(self.get_parameter("cone_freshness_sec").value):
                    # One TF lookup for the whole layer, using the msg stamp.
                    M = self._get_transform(base_frame, msg.header.frame_id,
                                            msg.header.stamp)
                    if M is not None:
                        for cone in msg.cones:
                            x_b, y_b = self._apply_2d(M, cone.location.x,
                                                      cone.location.y)
                            px, py = to_px(x_b, y_b)
                            if not (0 <= px < W and 0 <= py < H):
                                continue
                            color = CONE_BGR.get(cone.color, CONE_BGR[UNKNOWN])
                            cv2.circle(img, (px, py), 7, color, -1)
                            cv2.circle(img, (px, py), 7, (255, 255, 255), 1)
                else:
                    self._warn("map_stale", f"map layer stale ({age:.1f}s), skipped")

        # ---------------- frame layer ----------------
        if self.get_parameter("show_frame_layer").value:
            with self._lock:
                msg = self._frame_msg
            if msg is not None:
                age = _age_s(msg)
                if age < float(self.get_parameter("cone_freshness_sec").value):
                    M = self._get_transform(base_frame, msg.header.frame_id,
                                            msg.header.stamp)
                    if M is not None:
                        for cone in msg.cones:
                            x_b, y_b = self._apply_2d(M, cone.location.x,
                                                      cone.location.y)
                            px, py = to_px(x_b, y_b)
                            if not (0 <= px < W and 0 <= py < H):
                                continue
                            color = CONE_BGR.get(cone.color, CONE_BGR[UNKNOWN])
                            cv2.circle(img, (px, py), 4, color, -1)
                else:
                    self._warn("frame_stale", f"frame layer stale ({age:.1f}s), skipped")

        # ---------------- path layer ----------------
        if self.get_parameter("show_path_layer").value:
            with self._lock:
                msg = self._path_msg
            if msg is not None:
                age = _age_s(msg)
                if age < float(self.get_parameter("path_freshness_sec").value):
                    M = self._get_transform(base_frame, msg.header.frame_id,
                                            msg.header.stamp)
                    if M is not None:
                        # Project every pose to pixel space (even out-of-frame),
                        # then clip each segment to the image rect so the path
                        # fades at the border instead of touching/crossing it.
                        pts_px: List[Tuple[int, int]] = []
                        for ps in msg.poses:
                            x_b, y_b = self._apply_2d(M, ps.pose.position.x,
                                                      ps.pose.position.y)
                            px, py = to_px(x_b, y_b)
                            pts_px.append((px, py))
                        rect = (0, 0, W, H)
                        for i in range(len(pts_px) - 1):
                            a = pts_px[i]
                            b = pts_px[i + 1]
                            # cv2.clipLine returns (False, p1, p2) if the whole
                            # segment is outside the rect.
                            ok, p1, p2 = cv2.clipLine(rect, a, b)
                            if ok:
                                cv2.line(img, p1, p2, PATH_BGR, 4,
                                         lineType=cv2.LINE_AA)
                else:
                    self._warn("path_stale", f"path stale ({age:.1f}s), skipped")

        # ---------------- trajectory layer ----------------
        if self.get_parameter("show_trajectory_layer").value:
            # Sample base_link origin in fixed_frame at traj_sample_hz.
            if now - self._last_traj_sample >= 1.0 / float(self.get_parameter("traj_sample_hz").value):
                M_fixed_from_base = self._get_transform(fixed_frame, base_frame, None)
                if M_fixed_from_base is not None:
                    # base_link origin in fixed_frame = M * [0,0,1]
                    self._traj_points.append((float(M_fixed_from_base[0, 2]),
                                              float(M_fixed_from_base[1, 2])))
                    max_pts = int(float(self.get_parameter("traj_keep_sec").value)
                                  * float(self.get_parameter("traj_sample_hz").value))
                    while len(self._traj_points) > max_pts:
                        self._traj_points.popleft()
                    self._last_traj_sample = now

            # Draw dashed line: stored points are in fixed_frame; project to
            # base_link with the current M_base_from_track (single lookup).
            traj_px: List[Tuple[int, int]] = []
            if self._traj_points:
                M_base_from_fixed = self._get_transform(base_frame, fixed_frame, None)
                if M_base_from_fixed is not None:
                    for (fx, fy) in self._traj_points:
                        x_b, y_b = self._apply_2d(M_base_from_fixed, fx, fy)
                        px, py = to_px(x_b, y_b)
                        if 0 <= px < W and 0 <= py < H:
                            traj_px.append((px, py))
            # dashed white: draw small segments every other point
            for i in range(0, len(traj_px) - 1, 2):
                cv2.line(img, traj_px[i], traj_px[i + 1], CAR_BGR, 1, lineType=cv2.LINE_AA)

        # ---------------- car marker ----------------
        # white triangle at origin pointing up (forward)
        car_pts = np.array([
            [int(cx), int(cy - 10)],
            [int(cx - 7), int(cy + 8)],
            [int(cx + 7), int(cy + 8)],
        ], dtype=np.int32)
        cv2.fillPoly(img, [car_pts], CAR_BGR)

        # ---------------- legend ----------------
        self._draw_legend(img, scale, W)

        # ---------------- publish ----------------
        img_msg = self._bridge.cv2_to_imgmsg(img, encoding="bgr8")
        img_msg.header.stamp = self.get_clock().now().to_msg()
        img_msg.header.frame_id = base_frame
        self._img_pub.publish(img_msg)

    def _draw_legend(self, img: np.ndarray, scale: float, W: int) -> None:
        font = cv2.FONT_HERSHEY_SIMPLEX
        font_s = 0.35
        color = (200, 200, 200)
        # Top-left corner: away from the car (bottom-center) and the forward
        # path arc, so the legend never overlaps cones or the midline.
        x0 = 12
        y0 = 24

        # 5 m scale bar
        bar_px = int(5.0 * scale)
        cv2.line(img, (x0, y0), (x0 + bar_px, y0), color, 1)
        cv2.putText(img, "5 m", (x0, y0 - 6), font, font_s, color, 1, cv2.LINE_AA)

        # MAP: white-ring dot
        cv2.circle(img, (x0 + 8, y0 + 20), 5, (200, 200, 200), -1)
        cv2.circle(img, (x0 + 8, y0 + 20), 5, (255, 255, 255), 1)
        cv2.putText(img, "MAP", (x0 + 18, y0 + 23), font, font_s, color, 1, cv2.LINE_AA)

        # FRAME: solid small dot
        cv2.circle(img, (x0 + 8, y0 + 38), 3, (160, 160, 160), -1)
        cv2.putText(img, "FRAME", (x0 + 18, y0 + 41), font, font_s, color, 1, cv2.LINE_AA)

        # PREDICTED: green line
        cv2.line(img, (x0, y0 + 54), (x0 + 16, y0 + 54), PATH_BGR, 2)
        cv2.putText(img, "PREDICTED", (x0 + 20, y0 + 57), font, font_s, color, 1, cv2.LINE_AA)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BevVizNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
