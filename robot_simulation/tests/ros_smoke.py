"""Live ROS smoke test. Start a fresh, normal simulator before running."""

import argparse
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class Smoke(Node):
    def __init__(self):
        super().__init__('hazardscout_smoke_test')
        self.odom = None
        self.scan = None
        self.reason = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(String, '/hazardscout/stop_reason', self.on_reason, 10)

    def on_odom(self, msg):
        self.odom = msg

    def on_scan(self, msg):
        self.scan = msg

    def on_reason(self, msg):
        self.reason = msg.data

    def until(self, condition, duration, label):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return
        raise RuntimeError(f'Timed out waiting for {label}')

    def sample(self, duration, linear=None, angular=0.0):
        end = time.monotonic() + duration
        next_command = 0.0
        command = Twist()
        if linear is not None:
            command.linear.x, command.angular.z = linear, angular
        while time.monotonic() < end:
            now = time.monotonic()
            if linear is not None and now >= next_command:
                self.cmd.publish(command)
                next_command = now + 0.05
            rclpy.spin_once(self, timeout_sec=0.005)

    def snapshot(self):
        pose = self.odom.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return pose.position.x, pose.position.y, yaw

    def face(self, heading):
        end = time.monotonic() + 8.0
        while time.monotonic() < end:
            error = math.remainder(heading - self.snapshot()[2], math.tau)
            if abs(error) < 0.04:
                self.sample(0.15, 0.0)
                return
            self.sample(0.12, 0.0, max(-0.45, min(0.45, 2.5 * error)))
        raise RuntimeError('Could not align with the west wall')

    def validate(self):
        self.until(lambda: all((self.scan, self.odom, self.cmd.get_subscription_count())),
                   25, '/scan, /odom and /cmd_vel subscriber')
        self.until(lambda: self.tf.can_transform('odom', 'laser_frame', Time()),
                   10, 'odom to laser_frame')
        assert self.scan.header.frame_id == 'laser_frame'
        assert self.odom.header.frame_id == 'odom' and self.odom.child_frame_id == 'base_link'
        assert len(self.scan.ranges) >= 180
        assert any(math.isfinite(r) for r in self.scan.ranges)
        assert self.count_publishers('/scan') == self.count_publishers('/odom') == 1
        x0, y0, _ = self.snapshot()
        assert math.hypot(x0 - 1, y0 - 1) < 0.10, 'Start with a fresh simulation'
        print('PASS topics, reliable scan delivery, spawn origin and TF', flush=True)

        self.sample(2.0, 0.55)
        x1, y1, _ = self.snapshot()
        assert 0.08 < x1 - x0 < 0.50 and abs(y1 - y0) < 0.08
        self.sample(0.85, 0.0)
        self.until(lambda: self.reason == 'commanded_stop', 0.40, 'commanded stop')
        x2, y2, yaw2 = self.snapshot()
        self.sample(0.35, 0.0)
        assert math.dist((x2, y2), self.snapshot()[:2]) < 0.025
        print(f'PASS forward and commanded stop ({x1 - x0:.3f} m)', flush=True)

        self.sample(1.5, 0.0, 0.55)
        _, _, yaw3 = self.snapshot()
        assert 0.18 < math.remainder(yaw3 - yaw2, math.tau) < 1.35
        self.sample(1.4)
        self.until(lambda: self.reason == 'command_timeout', 1.0, 'command watchdog')
        assert abs(self.odom.twist.twist.angular.z) < 0.05
        print('PASS turning and command watchdog', flush=True)

        self.face(0.0)
        for _ in range(40):
            self.sample(0.3, -0.20)
            if self.reason == 'obstacle':
                break
        assert self.reason == 'obstacle', self.reason
        x4, y4, _ = self.snapshot()
        assert 0.21 < x4 < 0.60, (x4, y4)
        self.sample(0.6, -0.20)
        assert math.dist((x4, y4), self.snapshot()[:2]) < 0.035
        print(f'PASS kept clear of west wall under repeated reverse command (x={x4:.3f} m)',
              flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    rclpy.init()
    smoke = Smoke()
    try:
        smoke.validate()
    finally:
        if rclpy.ok():
            smoke.sample(0.2, 0.0)
            smoke.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
