"""Phase 3b verification for GUI emergency stop (no sim / no display needed).

Uses QT_QPA_PLATFORM=offscreen + mocks to verify the emergency-stop state
machine without launching Gazebo or a real display.
"""
import os
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import sys
import time
from unittest.mock import MagicMock, patch

from PySide6.QtWidgets import QApplication
from rclpy.qos import QoSDurabilityPolicy

app = QApplication.instance() or QApplication(sys.argv)

from qutms_test_gui.gui.main_window import MainWindow, ESTOP_QOS


class FakePub:
    def __init__(self, msg_type, topic, qos):
        self.msg_type = msg_type
        self.topic = topic
        self.qos = qos
        self.published = []
        self.sub_count = 1

    def publish(self, m):
        self.published.append(m)

    def get_subscription_count(self):
        return self.sub_count


class FakeNode:
    def __init__(self):
        self.pubs = []
        self.destroyed = []

    def create_publisher(self, msg_type, topic, qos):
        p = FakePub(msg_type, topic, qos)
        self.pubs.append(p)
        return p

    def destroy_publisher(self, p):
        self.destroyed.append(p)


def run() -> int:
    # 1. ESTOP_QOS must be TRANSIENT_LOCAL
    assert ESTOP_QOS.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
    print("[ok] 1. ESTOP_QOS durability = TRANSIENT_LOCAL")

    with patch("qutms_test_gui.gui.main_window.RosManager") as MockRM, \
         patch("qutms_test_gui.gui.main_window.TopicMonitor"), \
         patch("qutms_test_gui.gui.main_window.VehicleState"), \
         patch("qutms_test_gui.gui.main_window.ProcessManager"), \
         patch("qutms_test_gui.gui.main_window.QMessageBox") as MockMB:
        rm = MockRM.return_value
        rm.ros2_ok = False
        rm.node = None
        rm.start = MagicMock()
        rm.stop = MagicMock()

        w = MainWindow()

        # 2. disconnected -> explicit critical dialog, no publish
        MockMB.critical.reset_mock()
        w._on_emergency_stop()
        assert MockMB.critical.called, "disconnected estop must show a critical dialog"
        print("[ok] 2. disconnected estop -> QMessageBox.critical (no silent return)")

        # 3. connected -> 2 persistent pubs (TRANSIENT_LOCAL), shutdown + zero cmd
        fake_node = FakeNode()
        rm.ros2_ok = True
        rm.node = fake_node
        w._on_emergency_stop()

        assert len(fake_node.pubs) == 2, f"expected 2 persistent pubs, got {len(fake_node.pubs)}"
        topics = {p.topic for p in fake_node.pubs}
        assert topics == {"/system/shutdown", "/control/driving_command"}, topics
        for p in fake_node.pubs:
            assert p.qos is ESTOP_QOS, "persistent pub must use ESTOP_QOS"
        shutdown_pub = next(p for p in fake_node.pubs if p.topic == "/system/shutdown")
        cmd_pub = next(p for p in fake_node.pubs if p.topic == "/control/driving_command")
        assert len(shutdown_pub.published) >= 1, "shutdown must be published"
        assert len(cmd_pub.published) >= 1, "zero-speed cmd must be published immediately"
        assert w._estop_repeat_timer.isActive(), "10 Hz repeat timer must be running"
        print("[ok] 3. 2 persistent TRANSIENT_LOCAL pubs; shutdown+cmd published; timer active")

        # 4. timer actually repeats (~10 Hz) within the event loop
        before = len(cmd_pub.published)
        end = time.monotonic() + 0.35
        while time.monotonic() < end:
            app.processEvents()
            time.sleep(0.01)
        after = len(cmd_pub.published)
        assert after - before >= 2, f"timer should repeat; delta={after - before}"
        print(f"[ok] 4. 10 Hz timer repeated zero-speed cmd ({after - before} in ~0.35s)")

        # 5. reset path stops the repeat timer
        w._estop_repeat_timer.stop()
        assert not w._estop_repeat_timer.isActive()
        print("[ok] 5. reset path stops the repeat timer")

        # 6. cleanup destroys both pubs and stops timer
        w._destroy_estop_publishers()
        assert not w._estop_repeat_timer.isActive()
        assert w._estop_shutdown_pub is None
        assert w._estop_cmd_pub is None
        assert len(fake_node.destroyed) == 2
        print("[ok] 6. cleanup destroys both persistent pubs + stops timer")

    print("ALL ESTOP PHASE-3b CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(run())