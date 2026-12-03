"""BEV page: live birds-eye-view image from /bev_viz/image.

Design (matches vehicle_state.py):
  - Subscription runs on the RosManager node (rclpy spin thread).
  - The callback copies the image bytes into a numpy buffer guarded by a
    lock and emits a *payload-free* Qt signal. Passing Python objects across
    the spin thread into Qt corrupts CPython refcounts under PySide6.
  - The GUI thread pulls the latest numpy array inside the signal slot and
    converts it to a QPixmap.
"""

import time
import threading

import numpy as np

from PySide6.QtCore import Qt, Signal, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QLabel, QPushButton, QVBoxLayout, QHBoxLayout, QWidget, QGroupBox
)

from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from qutms_test_gui.logger import setup_logger

logger = setup_logger("qutms_test_gui.bev_page")

# bev_viz publishes best-effort; match it.
_BEV_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=2,
)

BEV_TOPIC = "/bev_viz/image"


class BevPage(QWidget):
    """Displays the BEV image stream and toggles the bev_viz node."""

    # Payload-free: see module docstring.
    image_updated = Signal()

    def __init__(self, ros_manager, bev_manager=None, parent=None):
        super().__init__(parent)
        self._ros = ros_manager
        self._bev_manager = bev_manager  # optional ProcessManager for bev_viz node
        self._sub = None
        self._lock = threading.Lock()
        self._latest = None          # numpy BGR array or None
        self._last_arrival = 0.0
        self._frame_count = 0

        layout = QVBoxLayout(self)

        # --- control bar ---
        ctrl = QHBoxLayout()
        self.btn_toggle = QPushButton("Start BEV node")
        self.btn_toggle.setCheckable(True)
        self.btn_toggle.clicked.connect(self._on_toggle_clicked)
        ctrl.addWidget(self.btn_toggle)

        self.lbl_status = QLabel("Image: waiting for stream")
        self.lbl_status.setStyleSheet("color: #888;")
        ctrl.addWidget(self.lbl_status, stretch=1)

        self.lbl_fps = QLabel("FPS: -")
        ctrl.addWidget(self.lbl_fps)
        layout.addLayout(ctrl)

        # --- image area ---
        self.lbl_image = QLabel("No BEV image yet.\n\n"
                                "1. Start the simulator via the Dashboard tab.\n"
                                "2. Click 'Start BEV node' above.\n"
                                "3. The birds-eye view appears here.")
        self.lbl_image.setAlignment(Qt.AlignCenter)
        self.lbl_image.setMinimumSize(640, 360)
        self.lbl_image.setStyleSheet("color: #6c7a89;")
        layout.addWidget(self.lbl_image, stretch=1)

        # --- legend / info ---
        info = QGroupBox("Layers")
        info_layout = QVBoxLayout(info)
        info_layout.addWidget(QLabel(
            "MAP: cone map (white-ringed dots)  ·  FRAME: live detections (small dots)  "
            "·  PREDICTED: green midline path  ·  white triangle = car (facing up = forward)"))
        layout.addWidget(info)

        # Pull the latest frame on a timer (GUI thread) so we repaint even if
        # the signal is missed, and to compute FPS.
        self._repaint_timer = QTimer(self)
        self._repaint_timer.setInterval(66)  # ~15 fps
        self._repaint_timer.timeout.connect(self._pull_and_render)

    # ------------------------------------------------------------------
    # Subscription lifecycle (called from main window when ROS is up)
    # ------------------------------------------------------------------
    def start_subscription(self):
        if self._sub is not None:
            return
        if not self._ros.ros2_ok or self._ros.node is None:
            logger.warn("ROS2 not available; BEV subscription not started")
            return
        try:
            from sensor_msgs.msg import Image
            self._sub = self._ros.node.create_subscription(
                Image, BEV_TOPIC, self._on_image, _BEV_QOS)
            self.image_updated.connect(self._pull_and_render)
            self._repaint_timer.start()
            logger.info("Subscribed to %s", BEV_TOPIC)
        except Exception as exc:
            logger.error("Failed to subscribe to %s: %s", BEV_TOPIC, exc)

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
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(
                msg.height, msg.width, 3).copy()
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
        qimg = QImage(arr.data, w, h, 3 * w, QImage.Format_BGR888)
        # KeepAspectRatio: the BEV node renders at 2:1 (1024x512) which matches
        # the tab aspect, so the image fills the width without bars or stretch.
        pix = QPixmap.fromImage(qimg).scaled(
            self.lbl_image.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.lbl_image.setPixmap(pix)

        if age is not None:
            color = "#33cc33" if age < 0.5 else "#cc6600"
            self.lbl_status.setText(f"Image: live ({age:.2f}s ago)")
            self.lbl_status.setStyleSheet(f"color: {color};")

    # ------------------------------------------------------------------
    # bev_viz node toggle (optional ProcessManager)
    # ------------------------------------------------------------------
    def _on_toggle_clicked(self, checked):
        if self._bev_manager is None:
            self.lbl_status.setText("BEV node manager not configured")
            return
        if checked:
            if self._bev_manager.is_running:
                return
            self.btn_toggle.setText("Stop BEV node")
            self._bev_manager.start(
                "ros2", ["launch", "bev_viz", "bev_viz.launch.py"])
        else:
            self.btn_toggle.setText("Start BEV node")
            self._bev_manager.stop()

    def sync_toggle_state(self, running: bool):
        """Called by main window when the bev process manager state changes."""
        self.btn_toggle.blockSignals(True)
        self.btn_toggle.setChecked(running)
        self.btn_toggle.setText("Stop BEV node" if running else "Start BEV node")
        self.btn_toggle.blockSignals(False)
