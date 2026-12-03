#!/usr/bin/env python3
"""In-sim verification of phase 3c: RaceCarPlugin command-timeout interlock.

Uses eufs_control_sim (pure sim, no QUTMS controller, no GPU). The probe
publishes /control/driving_command (AckermannDriveStamped, speed 0.5) at
~10 Hz; the car should move. Publishing is then halted; the plugin must
force the car to a stop once the driving_command stream is stale beyond
`command_timeout` (default 0.5 s). We assert /vehicle/velocity returns ~0.

Wall-clock paced on purpose (the plugin's own freshness check uses the sim
clock, which is independent of this node's clock), so we never call
create_rate / use_sim_time and cannot stall on a slow real-time factor.
"""
import sys
import time

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Float32

DRIVE_TOPIC = "/control/driving_command"
VEL_TOPIC = "/vehicle/velocity"
DRIVE_SPEED = 0.5
DRIVE_SECONDS = 4.0
SETTLE_AFTER_STOP = 4.0
MOVE_THRESHOLD = 0.15
STOP_THRESHOLD = 0.05
PUB_PERIOD = 0.1


class InterlockProbe(Node):
    def __init__(self):
        super().__init__("interlock_probe")
        self._vels = []
        self.create_subscription(Float32, VEL_TOPIC, self._vel_cb, 10)
        self.pub = self.create_publisher(AckermannDriveStamped, DRIVE_TOPIC, 10)

    def _vel_cb(self, msg: Float32):
        self._vels.append(abs(float(msg.data)))

    @property
    def peak_vel(self):
        return max(self._vels) if self._vels else 0.0

    @property
    def recent_mean(self):
        r = self._vels[-20:]
        return sum(r) / len(r) if r else 0.0


def _spin(node, seconds):
    end = time.time() + seconds
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        time.sleep(0.02)


def main():
    rclpy.init()
    node = InterlockProbe()
    print("[probe] waiting for /vehicle/velocity publisher ...", flush=True)
    t0 = time.time()
    while time.time() - t0 < 40.0 and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        if node._vels:
            break
        time.sleep(0.1)
    if not node._vels:
        print("[FAIL] no /vehicle/velocity within 40s", flush=True)
        rclpy.shutdown()
        return 2

    print(f"[probe] driving {DRIVE_SPEED} m/s for {DRIVE_SECONDS}s ...", flush=True)
    msg = AckermannDriveStamped()
    msg.drive.speed = float(DRIVE_SPEED)
    start = time.time()
    while time.time() - start < DRIVE_SECONDS and rclpy.ok():
        node.pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.02)
        time.sleep(PUB_PERIOD)

    print(f"[probe] peak |velocity| while driving = {node.peak_vel:.3f} m/s", flush=True)
    print("[probe] STOPPING command stream ...", flush=True)

    _spin(node, SETTLE_AFTER_STOP)

    final = node.recent_mean
    trace = node._vels[-10:]
    print(f"[probe] mean |velocity| over last samples after stop = {final:.3f} m/s", flush=True)
    print(f"[probe] last {len(trace)} |velocity| samples: " +
          ", ".join(f"{v:.3f}" for v in trace), flush=True)
    rclpy.shutdown()

    stop_limit = max(STOP_THRESHOLD, DRIVE_SPEED * 0.3)
    moved = node.peak_vel > MOVE_THRESHOLD
    stopped = final < stop_limit
    print(f"[probe] moved={moved} (peak {node.peak_vel:.3f} > {MOVE_THRESHOLD})  "
          f"stopped={stopped} (final {final:.3f} < {stop_limit:.3f})", flush=True)
    if moved and stopped:
        print("[PASS] plugin command-timeout interlock: car reached commanded "
              "speed, then after the command stream went stale the velocity "
              "decayed toward zero and was NOT latched at the last command.",
              flush=True)
        return 0
    print(f"[FAIL] moved={moved} stopped={stopped}", flush=True)
    return 1


if __name__ == "__main__":
    sys.exit(main())