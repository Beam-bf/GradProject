
#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class AutonomousNavigation(Node):

    def __init__(self):
        super().__init__("hazardscout_navigation")

        self.cmd_pub = self.create_publisher(
            Twist, "/cmd_vel", 10
        )

        self.create_subscription(
            Odometry, "/odom", self.odom_callback, 10
        )

        self.create_subscription(
            LaserScan, "/scan", self.scan_callback, 10
        )

        self.x = None
        self.y = None
        self.start_x = None
        self.start_y = None
        self.heading = None
        self.start_heading = None

        self.front_clearance = float("inf")
        self.last_scan_time = None
        self.last_odom_time = None

        self.goal_distance = 0.30
        self.speed = 0.10
        self.obstacle_distance = 0.35

        self.state = "WAITING"
        self.started_at = None

        self.timer = self.create_timer(
            0.1, self.control_loop
        )

        self.get_logger().info(
            "HazardScout autonomous navigation ready"
        )

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        self.x = p.x
        self.y = p.y

        self.heading = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        self.last_odom_time = self.get_clock().now()

    def scan_callback(self, msg):
        front = []

        for i, distance in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment

            if abs(angle) <= 0.30:
                if math.isfinite(distance):
                    if msg.range_min <= distance <= msg.range_max:
                        front.append(distance)

        self.front_clearance = (
            min(front) if front else float("inf")
        )
        self.last_scan_time = self.get_clock().now()

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def finish(self, state, message):
        self.state = state
        self.stop_robot()
        self.get_logger().info(message)

    def control_loop(self):
        if self.state in ("SUCCESS", "FAILED"):
            return

        now = self.get_clock().now()

        if self.last_odom_time is None or self.last_scan_time is None:
            return

        if (
            (now - self.last_odom_time).nanoseconds > 1_000_000_000
            or (now - self.last_scan_time).nanoseconds > 1_000_000_000
        ):
            self.stop_robot()
            return

        if self.state == "WAITING":
            self.start_x = self.x
            self.start_y = self.y
            self.start_heading = self.heading
            self.started_at = now
            self.state = "MOVING"
            self.get_logger().info(
                "Starting autonomous forward goal: 0.30 m"
            )

        elapsed = (now - self.started_at).nanoseconds / 1e9

        if elapsed > 10.0:
            self.finish("FAILED", "Goal failed: timeout")
            return

        dx = self.x - self.start_x
        dy = self.y - self.start_y

        progress = (
            dx * math.cos(self.start_heading)
            + dy * math.sin(self.start_heading)
        )

        if progress >= self.goal_distance - 0.01:
            self.finish(
                "SUCCESS",
                f"Goal reached! Progress: {progress:.3f} m"
            )
            return

        if self.front_clearance < self.obstacle_distance:
            self.finish(
                "FAILED",
                "Goal stopped: obstacle ahead"
            )
            return

        command = Twist()
        command.linear.x = self.speed

        heading_error = math.atan2(
            math.sin(self.start_heading - self.heading),
            math.cos(self.start_heading - self.heading)
        )

        command.angular.z = max(
            -0.3, min(0.3, 1.5 * heading_error)
        )

        self.cmd_pub.publish(command)


def main():
    rclpy.init()
    node = AutonomousNavigation()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

