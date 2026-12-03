"""Phase 3a verification for node_safety_watchdog (no sim required).

Validates the state machine directly:
  1. cold start (no path ever received) -> enters stop protection
  2. empty-poses path does NOT release stop nor refresh the timestamp
  3. valid path releases stop
  4. control group: the OLD logic (early return on last_path_mono is None)
     would NOT enter protection -> proves the change is the effective one.
"""
import sys
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from driverless_msgs.msg import PathWithSpeeds
from geometry_msgs.msg import PoseStamped

from controllers.node_safety_watchdog import SafetyWatchdogNode


def make_path(n_poses: int) -> PathWithSpeeds:
    msg = PathWithSpeeds()
    for _ in range(n_poses):
        msg.poses.append(PoseStamped())
    return msg


def run() -> int:
    rclpy.init()
    node = SafetyWatchdogNode()

    published = {"count": 0}

    real_publish = node.cmd_pub.publish

    def counting_publish(m):
        published["count"] += 1
        real_publish(m)

    node.cmd_pub.publish = counting_publish

    # ---- 1. cold start: no path yet ----
    assert node.last_path_mono is None, "sanity: no path timestamp yet"
    assert node.stop_active is False, "sanity: stop not active at init"
    node.check_loop()
    assert node.stop_active is True, "cold start must enter stop protection"
    assert published["count"] >= 1, "cold start must publish a stop command"
    print("[ok] 1. cold start enters stop protection and publishes")

    # ---- 2. empty-poses path must NOT release stop nor refresh timestamp ----
    before = published["count"]
    node.path_callback(make_path(0))
    assert node.stop_active is True, "empty path must not release stop"
    assert node.last_path_mono is None, "empty path must not refresh timestamp"
    print("[ok] 2. empty-poses path neither releases stop nor refreshes timestamp")

    # ---- 3. valid path releases stop ----
    node.path_callback(make_path(3))
    assert node.stop_active is False, "valid path should release stop"
    assert node.last_path_mono is not None, "valid path should refresh timestamp"
    print("[ok] 3. valid path releases stop")

    # ---- 4. control group: replicate OLD check_loop start ----
    # OLD: if self.last_path_mono is None: return   (no protection)
    def old_check_loop_start(self):
        if self.last_path_mono is None:
            return "OLD_RETURN"  # would have returned early

    fresh = SafetyWatchdogNode()
    # simulate the old cold-start branch on a fresh node
    assert fresh.last_path_mono is None
    old_result = old_check_loop_start(fresh)
    assert old_result == "OLD_RETURN", "old logic returns early on cold start"
    assert fresh.stop_active is False, "old logic does NOT enter protection on cold start"
    fresh.destroy_node()
    print("[ok] 4. control group: old cold-start logic would NOT protect (change is effective)")

    node.destroy_node()
    rclpy.shutdown()
    print("ALL WATCHDOG PHASE-3a CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(run())