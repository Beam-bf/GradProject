#!/usr/bin/env python3

import math
import csv
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


# Predefined route for the 5 x 5 m fallback simulation.
WAYPOINTS = [
    (1.0, 1.6),
    (1.0, 2.8),
    (1.0, 4.25),
    (2.5, 4.25)
]

GOAL_TOLERANCE = 0.08
OBSTACLE_LIMIT = 0.32
MAX_SPEED = 0.16
MAX_TURN = 0.7
SENSOR_TIMEOUT = 1.0
STARTUP_TIMEOUT = 10.0


def stamp_is_fresh(stamp, now_s):
    if stamp is None or not 0 <= stamp.nanosec < 1_000_000_000:
        return False
    t = stamp.sec + stamp.nanosec / 1e9
    return t > 0 and -0.2 <= now_s - t <= SENSOR_TIMEOUT


def forward_clearance(msg):
    # Strict policy for the enclosed fallback room: no unknown front rays.
    if not (math.isfinite(msg.angle_min) and
            math.isfinite(msg.angle_increment) and
            0 < abs(msg.angle_increment) <= 0.10 and
            0 <= msg.range_min < msg.range_max < math.inf):
        return None
    front = []
    angles = []
    for i, distance in enumerate(msg.ranges):
        angle = math.remainder(msg.angle_min + i * msg.angle_increment,
                               2 * math.pi)
        if abs(angle) <= 0.30:
            angles.append(angle)
            if not (math.isfinite(distance) and
                    msg.range_min <= distance <= msg.range_max):
                return None
            front.append(distance)
    if (not front or min(angles) > -0.20 or max(angles) < 0.20):
        return None
    return min(front)


def valid_pose(msg):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    return (all(math.isfinite(v) for v in values) and
            abs(math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
                - 1.0) < 0.01)


def angle_difference(target, current):
    return math.atan2(
        math.sin(target - current),
        math.cos(target - current)
    )


class WaypointNavigation(Node):

    def __init__(self):
        super().__init__("hazardscout_waypoints_v2")

        self.cmd_pub = self.create_publisher(
            Twist, "/cmd_vel", 10
        )

        self.create_subscription(
            Odometry, "/odom", self.on_odom, 10
        )

        self.create_subscription(
            LaserScan, "/scan", self.on_scan, qos_profile_sensor_data
        )

        self.x = None
        self.y = None
        self.heading = 0.0

        self.front_distance = None
        self.created = time.monotonic()
        self.odom_issue = "NO_ODOM"
        self.scan_issue = "NO_SCAN"
        self.odom_time = None
        self.scan_time = None
        self.odom_stamp = None
        self.scan_stamp = None
        self.pending_fault = None

        self.index = 0
        self.state = "WAITING"
        self.start_time = None
        self.waypoint_start = None

        self.log_path = (
            Path("evidence/navigation_v2")
            / f"run_{time.time_ns()}" / "mission_results.csv"
        )
        self.log_path.parent.mkdir(
            parents=True, exist_ok=False
        )

        with self.log_path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "waypoint", "goal_x", "goal_y",
                "actual_x", "actual_y",
                "position_error_m", "time_s", "status", "reason"
            ])

        self.create_timer(0.1, self.update)

        self.get_logger().info(
            f"HazardScout waypoint controller ready; results: {self.log_path}"
        )

    def on_odom(self, msg):
        now_s = self.get_clock().now().nanoseconds / 1e9
        if (msg.header.frame_id != "odom" or
                msg.child_frame_id != "base_link" or
                not valid_pose(msg) or
                not stamp_is_fresh(msg.header.stamp, now_s)):
            self.odom_time = None
            self.odom_issue = "INVALID_OR_STALE_ODOM"
            if self.state == "RUNNING":
                self.pending_fault = self.odom_issue
                self.stop()
            return
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.heading = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z))
        self.odom_stamp = msg.header.stamp
        self.odom_time = time.monotonic()
        self.odom_issue = ""

    def on_scan(self, msg):
        now_s = self.get_clock().now().nanoseconds / 1e9
        self.front_distance = forward_clearance(msg)
        if (msg.header.frame_id != "laser_frame" or
                self.front_distance is None or
                not stamp_is_fresh(msg.header.stamp, now_s)):
            self.scan_time = None
            self.scan_issue = "INVALID_OR_STALE_SCAN"
            if self.state == "RUNNING":
                self.pending_fault = self.scan_issue
                self.stop()
            return
        self.scan_stamp = msg.header.stamp
        self.scan_time = time.monotonic()
        self.scan_issue = ""

    def stop(self):
        self.cmd_pub.publish(Twist())

    def save_result(self, goal, error, elapsed, status, reason=""):
        with self.log_path.open("a", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                self.index + 1,
                goal[0], goal[1],
                round(self.x, 3) if self.x is not None and error is not None else "",
                round(self.y, 3) if self.y is not None and error is not None else "",
                round(error, 3) if error is not None else "",
                round(elapsed, 2),
                status, reason
            ])

    def fail(self, reason, goal, error, elapsed):
        self.state = "FAILED"
        self.stop()
        self.save_result(goal, error, elapsed, "FAILED", reason)
        self.get_logger().error(f"MISSION FAILED: {reason}")
        self.get_logger().info(f"Results saved: {self.log_path}")

    def update(self):
        if self.state in ("SUCCESS", "FAILED"):
            self.stop()
            return

        now = time.monotonic()
        if self.index >= len(WAYPOINTS):
            self.state = "SUCCESS"
            self.stop()
            self.get_logger().info(
                f"MISSION COMPLETE in {now-self.start_time:.1f} seconds")
            self.get_logger().info(f"Results saved: {self.log_path}")
            return

        now_s = self.get_clock().now().nanoseconds / 1e9
        reason = self.pending_fault or ""
        if not reason and (self.odom_time is None or
                now-self.odom_time > SENSOR_TIMEOUT or
                not stamp_is_fresh(self.odom_stamp, now_s)):
            reason = self.odom_issue or "ODOM_TIMEOUT"
        elif not reason and (self.scan_time is None or
                now-self.scan_time > SENSOR_TIMEOUT or
                not stamp_is_fresh(self.scan_stamp, now_s)):
            reason = self.scan_issue or "SCAN_TIMEOUT"
        if reason:
            self.stop()
            if self.state == "RUNNING" or now-self.created > STARTUP_TIMEOUT:
                goal = WAYPOINTS[self.index]
                elapsed = now-(self.waypoint_start or self.created)
                self.fail(reason, goal, None, elapsed)
            return

        if self.state == "WAITING":
            self.state = "RUNNING"
            self.start_time = now
            self.waypoint_start = now

            self.get_logger().info(
                "Starting HazardScout inspection mission"
            )

        goal = WAYPOINTS[self.index]

        dx = goal[0] - self.x
        dy = goal[1] - self.y

        distance = math.hypot(dx, dy)

        elapsed = now - self.waypoint_start

        if distance <= GOAL_TOLERANCE:
            self.stop()

            self.save_result(
                goal, distance, elapsed, "SUCCESS"
            )

            self.get_logger().info(
                f"Waypoint {self.index + 1} reached "
                f"(error={distance:.3f} m)"
            )

            self.index += 1
            self.waypoint_start = now
            return

        if elapsed > 90:
            self.fail(
                "Waypoint timeout",
                goal, distance, elapsed
            )
            return

        target_angle = math.atan2(dy, dx)
        error_angle = angle_difference(
            target_angle, self.heading
        )

        cmd = Twist()

        # Turn toward the waypoint before moving forward
        if abs(error_angle) > 0.35:
            cmd.angular.z = max(
                -MAX_TURN,
                min(MAX_TURN, 1.5 * error_angle)
            )
        else:
            # Check the LiDAR before driving forward
            if self.front_distance < OBSTACLE_LIMIT:
                self.fail("ROUTE_BLOCKED", goal, distance, elapsed)
                return

            cmd.linear.x = min(
                MAX_SPEED, max(0.06, 0.8 * distance)
            )

            cmd.angular.z = max(
                -0.35,
                min(0.35, 1.2 * error_angle)
            )

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = WaypointNavigation()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        if node.state in ("WAITING", "RUNNING") and node.index < len(WAYPOINTS):
            node.state = "FAILED"
            node.save_result(WAYPOINTS[node.index], None,
                             time.monotonic()-(node.waypoint_start or node.created),
                             "FAILED", "OPERATOR_OR_CONTEXT_SHUTDOWN")
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == "__main__":
    main()
