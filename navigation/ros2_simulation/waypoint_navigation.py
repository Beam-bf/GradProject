
#!/usr/bin/env python3

import math
import csv
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


# Safe predefined route for the 5 x 5 m simulation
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


def angle_difference(target, current):
    return math.atan2(
        math.sin(target - current),
        math.cos(target - current)
    )


class WaypointNavigation(Node):

    def __init__(self):
        super().__init__("hazardscout_waypoints")

        self.cmd_pub = self.create_publisher(
            Twist, "/cmd_vel", 10
        )

        self.create_subscription(
            Odometry, "/odom", self.on_odom, 10
        )

        self.create_subscription(
            LaserScan, "/scan", self.on_scan, 10
        )

        self.x = None
        self.y = None
        self.heading = 0.0

        self.front_distance = float("inf")
        self.odom_time = None
        self.scan_time = None

        self.index = 0
        self.state = "WAITING"
        self.start_time = None
        self.waypoint_start = None
        self.blocked_since = None

        self.log_path = (
            Path.home()
            / "HazardScout/evidence/dec03/mission_results.csv"
        )
        self.log_path.parent.mkdir(
            parents=True, exist_ok=True
        )

        with self.log_path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "waypoint", "goal_x", "goal_y",
                "actual_x", "actual_y",
                "position_error_m", "time_s", "status"
            ])

        self.create_timer(0.1, self.update)

        self.get_logger().info(
            "HazardScout waypoint controller ready"
        )

    def on_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        self.heading = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        self.odom_time = self.get_clock().now()

    def on_scan(self, msg):
        front = []

        for i, distance in enumerate(msg.ranges):
            angle = (
                msg.angle_min
                + i * msg.angle_increment
            )

            if abs(angle) <= 0.30:
                if (
                    math.isfinite(distance)
                    and msg.range_min <= distance <= msg.range_max
                ):
                    front.append(distance)

        self.front_distance = (
            min(front) if front else float("inf")
        )
        self.scan_time = self.get_clock().now()

    def stop(self):
        self.cmd_pub.publish(Twist())

    def save_result(self, goal, error, elapsed, status):
        with self.log_path.open("a", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                self.index + 1,
                goal[0], goal[1],
                round(self.x, 3),
                round(self.y, 3),
                round(error, 3),
                round(elapsed, 2),
                status
            ])

    def fail(self, reason, goal, error, elapsed):
        self.state = "FAILED"
        self.stop()
        self.save_result(goal, error, elapsed, "FAILED")
        self.get_logger().error(reason)

    def update(self):
        if self.state in ("SUCCESS", "FAILED"):
            return

        now = self.get_clock().now()

        if self.odom_time is None or self.scan_time is None:
            self.stop()
            return

        if (
            (now - self.odom_time).nanoseconds > 1_000_000_000
            or (now - self.scan_time).nanoseconds > 1_000_000_000
        ):
            self.stop()
            return

        if self.state == "WAITING":
            self.state = "RUNNING"
            self.start_time = now
            self.waypoint_start = now

            self.get_logger().info(
                "Starting HazardScout inspection mission"
            )

        if self.index >= len(WAYPOINTS):
            self.state = "SUCCESS"
            self.stop()
            elapsed = (
                now - self.start_time
            ).nanoseconds / 1e9

            self.get_logger().info(
                f"MISSION COMPLETE in {elapsed:.1f} seconds"
            )
            self.get_logger().info(
                f"Results saved: {self.log_path}"
            )
            return

        goal = WAYPOINTS[self.index]

        dx = goal[0] - self.x
        dy = goal[1] - self.y

        distance = math.hypot(dx, dy)

        elapsed = (
            now - self.waypoint_start
        ).nanoseconds / 1e9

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
            self.blocked_since = None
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
            self.blocked_since = None
        else:
            # Check the LiDAR before driving forward
            if self.front_distance < OBSTACLE_LIMIT:
                self.stop()

                if self.blocked_since is None:
                    self.blocked_since = now
                    self.get_logger().warn(
                        "Obstacle ahead - robot stopped"
                    )

                blocked_time = (
                    now - self.blocked_since
                ).nanoseconds / 1e9

                if blocked_time > 3:
                    self.fail(
                        "Mission stopped: route blocked",
                        goal, distance, elapsed
                    )
                return

            self.blocked_since = None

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
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == "__main__":
    main()
