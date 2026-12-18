"""Vision page: live camera image with YOLO cone-detection overlay.

Subscribes to /yolo/annotated_image (published by node_yolo_detector or the
future C++ zed_sdk_perception node). Same subscription/render pattern as
BevPage: callback copies bytes into a locked numpy buffer, emits a payload-free
Qt signal, GUI thread pulls and converts to QPixmap.
"""

import time
import threading

import numpy as np

from PySide6.QtCore import Qt, Signal, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import QLabel, QPushButton, QVBoxLayout, QHBoxLayout, QWidget, QSizePolicy

from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from cqut_test_gui.logger import setup_logger

logger = setup_logger("cqut_test_gui.vision_page")

# YOLO publishes annotated image best-effort depth 1.
_VISION_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=2,
)

VISION_TOPIC = "/yolo/annotated_image"


class VisionPage(QWidget):
    """Displays the live camera image with YOLO detection boxes overlaid."""

    image_updated = Signal()

    def __init__(self, ros_manager, parent=None):
        super().__init__(parent)
        self._ros = ros_manager
        self._sub = None
        self._lock = threading.Lock()
        self._latest = None
        self._last_arrival = 0.0
        self._frame_count = 0

        layout = QVBoxLayout(self)

        # --- control bar ---
        ctrl = QHBoxLayout()
        self.lbl_status = QLabel("Camera: waiting for stream")
        self.lbl_status.setStyleSheet("color: #888;")
        ctrl.addWidget(self.lbl_status, stretch=1)
        self.lbl_fps = QLabel("FPS: -")
        ctrl.addWidget(self.lbl_fps)
        layout.addLayout(ctrl)

        # --- image area ---
        self.lbl_image = QLabel("No camera image yet.\n\n"
                                "1. Start the simulator via the Dashboard tab.\n"
                                "2. The YOLO node must be running.\n"
                                "3. Annotated camera feed appears here.")
        self.lbl_image.setAlignment(Qt.AlignCenter)
        self.lbl_image.setMinimumSize(320, 240)
        self.lbl_image.setSizePolicy(
            QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.lbl_image.setStyleSheet("color: #6c7a89;")
        layout.addWidget(self.lbl_image, stretch=1)

        # --- repaint timer (GUI thread) ---
        self._repaint_timer = QTimer(self)
        self._repaint_timer.setInterval(66)  # ~15 fps display
        self._repaint_timer.timeout.connect(self._pull_and_render)

    # ------------------------------------------------------------------
    # Subscription lifecycle
    # ------------------------------------------------------------------
    def start_subscription(self):
        if self._sub is not None:
            return
        if not self._ros.ros2_ok or self._ros.node is None:
            logger.warn("ROS2 not available; Vision subscription not started")
            return
        try:
            from sensor_msgs.msg import Image
            self._sub = self._ros.node.create_subscription(
                Image, VISION_TOPIC, self._on_image, _VISION_QOS)
            self.image_updated.connect(self._pull_and_render)
            self._repaint_timer.start()
            logger.info("Subscribed to %s", VISION_TOPIC)
        except Exception as exc:
            logger.error("Failed to subscribe to %s: %s", VISION_TOPIC, exc)

    def stop_subscription(self):
        if self._sub is not None and self._ros.node is not None:
            try:
                self._ros.node.destroy_subscription(self._sub)
            except Exception:
                pass
        self._sub = None
        self._repaint_timer.stop()

    # ------------------------------------------------------------------
    # ROS callback (spin thread)
    # ------------------------------------------------------------------
    def _on_image(self, msg):
        try:
            # annotated_image is published as bgr8 by cv_bridge.
            if msg.encoding in ("bgr8", "rgb8"):
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                    msg.height, msg.width, 3).copy()
            elif msg.encoding == "bgra8":
                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                    msg.height, msg.width, 4)[:, :, :3].copy()
            else:
                return
        except Exception:
            return
        with self._lock:
            self._latest = arr
            self._last_arrival = time.monotonic()
            self._frame_count += 1
        self.image_updated.emit()

    # ------------------------------------------------------------------
    # GUI thread: pull latest + repaint
    # ------------------------------------------------------------------
    def _pull_and_render(self):
        with self._lock:
            arr = self._latest
            age = time.monotonic() - self._last_arrival if self._last_arrival else None
        if arr is None:
            return

        h, w = arr.shape[:2]
        # Convert BGR -> RGB for QImage
        rgb = arr[:, :, ::-1].copy()
        qimg = QImage(rgb.data, w, h, w * 3, QImage.Format_RGB888)
        pix = QPixmap.fromImage(qimg)

        # Scale to fit while keeping aspect ratio
        scaled = pix.scaled(
            self.lbl_image.width(), self.lbl_image.height(),
            Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.lbl_image.setPixmap(scaled)

        # Update status + FPS
        if age is not None and age < 1.0:
            self.lbl_status.setText(f"Camera: live ({age*1000:.0f} ms ago)")
            self.lbl_status.setStyleSheet("color: #27ae60;")
        else:
            self.lbl_status.setText("Camera: stale")
            self.lbl_status.setStyleSheet("color: #e67e22;")

        # FPS over a 1s window
        now = time.monotonic()
        if not hasattr(self, "_fps_window_start"):
            self._fps_window_start = now
            self._fps_frame_count = 0
        self._fps_frame_count += 1
        if now - self._fps_window_start >= 1.0:
            fps = self._fps_frame_count / (now - self._fps_window_start)
            self.lbl_fps.setText(f"FPS: {fps:.1f}")
            self._fps_window_start = now
            self._fps_frame_count = 0
