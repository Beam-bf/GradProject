"""ROS transport, clock handling and guarded drive for both backends."""

import copy
import math
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .geometry import (
    ANGLE_MIN, ANGLE_STEP, BLOCKER, COMMAND_TIMEOUT, LIDAR_Z, Pose,
    RANGE_MAX, RANGE_MIN, RAY_COUNT, SENSOR_TIMEOUT, fallback_step, limits,
    obstructed, read_world, scan_points, scan_ranges,
)


def set_yaw(quaternion, yaw):
    quaternion.z, quaternion.w = math.sin(yaw / 2), math.cos(yaw / 2)


def get_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


class Robot(Node):
    def __init__(self):
        super().__init__('hazardscout_sim')
        backend = self.declare_parameter('backend', 'fallback').value
        self.gazebo = backend == 'gazebo'
        scenario = self.declare_parameter('scenario', 'normal').value
        self.spawn, self.boxes = read_world(self.declare_parameter('world', '').value)
        if scenario == 'blocked':
            self.boxes += (BLOCKER,)
        self.pose = self.spawn
        self.origin = None
        self.previous_tick = None
        self.previous_scan = None
        self.points = ()
        self.scan_arrival = self.odom_arrival = self.command_arrival = -math.inf
        self.scan_stamp = self.odom_stamp = None
        self.requested = (0.0, 0.0)
        self.stop_reason = None

        # Beamlak's controller requests reliable /scan and /odom.
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.status_pub = self.create_publisher(String, '/hazardscout/stop_reason', 10)
        self.tf_pub = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        if self.gazebo:
            self.drive = self.create_publisher(Twist, '/hazardscout/safe_cmd_vel', 10)
            self.create_subscription(LaserScan, '/hazardscout/gz_scan',
                                     self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/hazardscout/gz_odom',
                                     self.on_odom, qos_profile_sensor_data)

        sensor = TransformStamped()
        sensor.header.stamp = self.get_clock().now().to_msg()
        sensor.header.frame_id = 'base_link'
        sensor.child_frame_id = 'laser_frame'
        sensor.transform.translation.z = LIDAR_Z
        sensor.transform.rotation.w = 1.0
        self.static_tf.sendTransform(sensor)
        self.create_timer(0.02, self.tick)

    def on_command(self, msg):
        self.requested = limits(msg.linear.x, msg.angular.z)
        self.command_arrival = time.monotonic()

    def on_scan(self, msg):
        msg.header.frame_id = 'laser_frame'
        self.points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                  msg.range_min, msg.range_max)
        self.scan_arrival = time.monotonic() if self.points else -math.inf
        stamp = msg.header.stamp
        self.scan_stamp = stamp.sec + stamp.nanosec / 1e9
        self.scan_pub.publish(msg)

    def on_odom(self, msg):
        raw = msg.pose.pose
        if self.origin is None:
            self.origin = Pose(raw.position.x, raw.position.y, get_yaw(raw.orientation))
        origin = self.origin
        dx, dy = raw.position.x - origin.x, raw.position.y - origin.y
        heading = self.spawn.yaw - origin.yaw
        self.pose = Pose(
            self.spawn.x + dx * math.cos(heading) - dy * math.sin(heading),
            self.spawn.y + dx * math.sin(heading) + dy * math.cos(heading),
            get_yaw(raw.orientation) + heading,
        )
        self.odom_arrival = time.monotonic()
        self.odom_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        self.publish_odom(msg.header.stamp, msg.twist.twist.linear.x,
                          msg.twist.twist.angular.z)

    def publish_odom(self, stamp, linear, angular):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self.pose.x
        msg.pose.pose.position.y = self.pose.y
        set_yaw(msg.pose.pose.orientation, self.pose.yaw)
        msg.twist.twist.linear.x = linear
        msg.twist.twist.angular.z = angular
        self.odom_pub.publish(msg)
        transform = TransformStamped()
        transform.header = copy.deepcopy(msg.header)
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = self.pose.x
        transform.transform.translation.y = self.pose.y
        transform.transform.rotation = msg.pose.pose.orientation
        self.tf_pub.sendTransform(transform)

    def make_scan(self, stamp):
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.angle_min = ANGLE_MIN
        scan.angle_max = ANGLE_MIN + (RAY_COUNT - 1) * ANGLE_STEP
        scan.angle_increment = ANGLE_STEP
        scan.scan_time = 0.10
        scan.range_min, scan.range_max = RANGE_MIN, RANGE_MAX
        scan.ranges = list(scan_ranges(self.pose, self.boxes))
        self.on_scan(scan)

    def guard(self, now):
        wall_now = time.monotonic()
        linear, angular = self.requested
        if wall_now - self.command_arrival > COMMAND_TIMEOUT:
            return 0.0, 0.0, 'command_timeout'
        if not (linear or angular):
            return 0.0, 0.0, 'commanded_stop'
        if wall_now - self.scan_arrival > SENSOR_TIMEOUT:
            return 0.0, 0.0, 'scan_unavailable'
        if self.gazebo:
            if not -0.10 <= now - self.scan_stamp <= SENSOR_TIMEOUT:
                return 0.0, 0.0, 'scan_unavailable'
            if (wall_now - self.odom_arrival > SENSOR_TIMEOUT
                    or not -0.10 <= now - self.odom_stamp <= SENSOR_TIMEOUT):
                return 0.0, 0.0, 'odometry_unavailable'
        if obstructed(self.points, linear, angular):
            return 0.0, 0.0, 'obstacle'
        return linear, angular, 'driving'

    def tick(self):
        stamp = self.get_clock().now()
        now = stamp.nanoseconds / 1e9
        previous = self.previous_tick
        self.previous_tick = now
        if previous is not None and now < previous:
            self.command_arrival = -math.inf
            self.previous_scan = None
        if not self.gazebo and (
            self.previous_scan is None or now - self.previous_scan >= 0.099
        ):
            self.make_scan(stamp.to_msg())
            self.previous_scan = now
        linear, angular, reason = self.guard(now)
        if self.gazebo:
            command = Twist()
            command.linear.x, command.angular.z = linear, angular
            self.drive.publish(command)
        else:
            dt = min(0.05, max(0.0, now - previous)) if previous is not None else 0.0
            self.pose, actual_linear, actual_angular = fallback_step(
                self.pose, self.boxes, linear, angular, dt,
            )
            if (actual_linear, actual_angular) != (linear, angular):
                reason = 'footprint_collision'
            self.publish_odom(stamp.to_msg(), actual_linear, actual_angular)
        if reason != self.stop_reason:
            self.get_logger().info(f'Drive state: {reason}')
            self.stop_reason = reason
        self.status_pub.publish(String(data=reason))


def main():
    rclpy.init()
    robot = None
    try:
        robot = Robot()
        rclpy.spin(robot)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if robot is not None:
            robot.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
