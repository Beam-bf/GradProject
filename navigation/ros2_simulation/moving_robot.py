
#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TransformStamped
from tf2_ros import TransformBroadcaster


# ==========================================
# HAZARDSCOUT SIMULATION SETTINGS
# ==========================================

ROOM = 5.0
ROBOT_RADIUS = 0.12

OBSTACLES = [
    (1.8, 1.5, 2.3, 3.8),
    (3.0, 0.8, 3.7, 2.5),
    (3.2, 3.3, 4.2, 3.8)
]

LIDAR_RAYS = 180
LIDAR_MAX_RANGE = 6.0
LIDAR_MIN_RANGE = 0.05
LIDAR_STEP = 0.025

UPDATE_RATE = 10.0
COMMAND_TIMEOUT = 0.5


# ==========================================
# COLLISION DETECTION
# ==========================================

def occupied(x, y, radius=0.0):

    if x - radius <= 0 or x + radius >= ROOM:
        return True

    if y - radius <= 0 or y + radius >= ROOM:
        return True

    for x1, y1, x2, y2 in OBSTACLES:

        nearest_x = max(x1, min(x, x2))
        nearest_y = max(y1, min(y, y2))

        distance_squared = (
            (x - nearest_x) ** 2 +
            (y - nearest_y) ** 2
        )

        if distance_squared <= radius ** 2:
            return True

    return False


# ==========================================
# MOVING ROBOT ROS 2 NODE
# ==========================================

class MovingRobot(Node):

    def __init__(self):

        super().__init__("hazardscout_robot")

        # Initial robot pose
        self.x = 1.0
        self.y = 1.0
        self.heading = 0.0

        # Movement commands
        self.linear = 0.0
        self.angular = 0.0

        # ROS 2 publishers
        self.scan_pub = self.create_publisher(
            LaserScan, "/scan", 10
        )

        self.odom_pub = self.create_publisher(
            Odometry, "/odom", 10
        )

        # ROS 2 subscriber
        self.cmd_sub = self.create_subscription(
            Twist,
            "/cmd_vel",
            self.on_cmd,
            10
        )

        # TF broadcaster
        self.tf_pub = TransformBroadcaster(self)

        # Timers
        self.last_cmd = self.get_clock().now()

        self.timer = self.create_timer(
            1.0 / UPDATE_RATE,
            self.update
        )

        self.get_logger().info(
            "HazardScout moving robot started"
        )

    # ======================================
    # RECEIVE MOVEMENT COMMANDS
    # ======================================

    def on_cmd(self, msg):

        self.linear = max(
            -0.3,
            min(0.3, msg.linear.x)
        )

        self.angular = max(
            -1.0,
            min(1.0, msg.angular.z)
        )

        self.last_cmd = self.get_clock().now()

    # ======================================
    # MAIN SIMULATION UPDATE
    # ======================================

    def update(self):

        now = self.get_clock().now()

        # Stop if commands are no longer received
        elapsed = (
            now - self.last_cmd
        ).nanoseconds / 1e9

        if elapsed > COMMAND_TIMEOUT:
            self.linear = 0.0
            self.angular = 0.0

        dt = 1.0 / UPDATE_RATE

        # Update robot orientation
        self.heading += self.angular * dt

        self.heading = math.atan2(
            math.sin(self.heading),
            math.cos(self.heading)
        )

        # Calculate next position
        new_x = (
            self.x +
            self.linear * math.cos(self.heading) * dt
        )

        new_y = (
            self.y +
            self.linear * math.sin(self.heading) * dt
        )

        # Collision check
        if not occupied(
            new_x,
            new_y,
            radius=ROBOT_RADIUS
        ):
            self.x = new_x
            self.y = new_y
        else:
            self.linear = 0.0

        # ROS timestamp
        stamp = now.to_msg()

        # Quaternion from heading
        qz = math.sin(self.heading / 2.0)
        qw = math.cos(self.heading / 2.0)

        # Publish robot odometry
        self.publish_odometry(stamp, qz, qw)

        # Publish coordinate transformation
        self.publish_transform(stamp, qz, qw)

        # Publish simulated LiDAR scan
        self.publish_lidar(stamp)

    # ======================================
    # PUBLISH ODOMETRY
    # ======================================

    def publish_odometry(self, stamp, qz, qw):

        odom = Odometry()

        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = self.linear
        odom.twist.twist.angular.z = self.angular

        self.odom_pub.publish(odom)

    # ======================================
    # PUBLISH TF
    # ======================================

    def publish_transform(self, stamp, qz, qw):

        transform = TransformStamped()

        transform.header.stamp = stamp
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_link"

        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0

        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw

        self.tf_pub.sendTransform(transform)

    # ======================================
    # SIMULATED LIDAR
    # ======================================

    def publish_lidar(self, stamp):

        scan = LaserScan()

        scan.header.stamp = stamp
        scan.header.frame_id = "base_link"

        scan.angle_min = -math.pi
        scan.angle_increment = (
            2.0 * math.pi / LIDAR_RAYS
        )
        scan.angle_max = (
            scan.angle_min +
            (LIDAR_RAYS - 1) *
            scan.angle_increment
        )

        scan.range_min = LIDAR_MIN_RANGE
        scan.range_max = LIDAR_MAX_RANGE

        scan.scan_time = 1.0 / UPDATE_RATE
        scan.time_increment = (
            scan.scan_time / LIDAR_RAYS
        )

        ranges = []

        for i in range(LIDAR_RAYS):

            relative_angle = (
                scan.angle_min +
                i * scan.angle_increment
            )

            world_angle = (
                self.heading + relative_angle
            )

            distance = LIDAR_MIN_RANGE
            hit = False

            while distance <= LIDAR_MAX_RANGE:

                px = (
                    self.x +
                    distance * math.cos(world_angle)
                )

                py = (
                    self.y +
                    distance * math.sin(world_angle)
                )

                if occupied(px, py):
                    hit = True
                    break

                distance += LIDAR_STEP

            if hit:
                ranges.append(
                    min(distance, LIDAR_MAX_RANGE)
                )
            else:
                ranges.append(float("inf"))

        scan.ranges = ranges

        self.scan_pub.publish(scan)


# ==========================================
# START ROS 2 NODE
# ==========================================

def main():

    rclpy.init()

    node = MovingRobot()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
