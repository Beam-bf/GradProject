
#!/usr/bin/env python3

import math
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import LaserScan


ROOM_SIZE = 5.0

OBSTACLES = [
    (1.8, 1.5, 2.3, 3.8),
    (3.0, 0.8, 3.7, 2.5),
    (3.2, 3.3, 4.2, 3.8)
]


def is_occupied(x, y):
    if x <= 0 or x >= ROOM_SIZE:
        return True

    if y <= 0 or y >= ROOM_SIZE:
        return True

    for x1, y1, x2, y2 in OBSTACLES:
        if x1 <= x <= x2 and y1 <= y <= y2:
            return True

    return False


class SimulatedLidar(Node):

    def __init__(self):
        super().__init__("hazardscout_lidar")

        self.publisher = self.create_publisher(
            LaserScan, "/scan", 10
        )

        # Fixed robot position for the first experiment
        self.robot_x = 1.0
        self.robot_y = 1.0

        self.timer = self.create_timer(
            0.2, self.publish_scan
        )

        self.get_logger().info(
            "HazardScout simulated LiDAR started"
        )

    def publish_scan(self):
        scan = LaserScan()

        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "base_link"

        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2 * math.pi / 180

        scan.range_min = 0.05
        scan.range_max = 6.0

        scan.scan_time = 0.2
        scan.time_increment = scan.scan_time / 180

        ranges = []

        for i in range(181):
            angle = scan.angle_min + i * scan.angle_increment

            distance = scan.range_min

            while distance < scan.range_max:
                x = self.robot_x + distance * math.cos(angle)
                y = self.robot_y + distance * math.sin(angle)

                if is_occupied(x, y):
                    break

                distance += 0.025

            ranges.append(min(distance, scan.range_max))

        scan.ranges = ranges

        self.publisher.publish(scan)


def main():
    rclpy.init()

    node = SimulatedLidar()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
