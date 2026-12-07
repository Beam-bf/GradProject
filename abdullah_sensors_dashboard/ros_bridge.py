"""ROS 2 Jazzy bridge: publish a synthetic course, log shared hazard events."""
import argparse
from array import array
import json
import math
from pathlib import Path
import sys
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String
import tf2_ros

from dashboard import GasClassifier, Store, server, thermal_frame, to_json


class Bridge(Node):
    def __init__(self, store, demo_inputs, thermal_input):
        super().__init__("abdullah_sensors_dashboard")
        self.store = store
        self.gas = GasClassifier()
        self.create_subscription(String, "/hazard_event", self.on_event, 10)
        self.events = self.create_publisher(String, "/hazard_event", 10)
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        if demo_inputs:
            self.tick = 0
            self.thermal = self.create_publisher(Image, "/thermal/image", 10) if thermal_input else None
            self.distance = self.create_publisher(Float32, "/thermal/range", 10) if thermal_input else None
            self.image_timer = None
            self.create_timer(0.5, self.sample)

    def on_event(self, msg):
        try:
            self.store.add(json.loads(msg.data))
        except (ValueError, TypeError, RecursionError):
            self.get_logger().warning("Ignored malformed hazard event", throttle_duration_sec=5.0)

    def pose_at_observation(self):
        try:
            t = self.tf.lookup_transform("map", "base_link", rclpy.time.Time()).transform
        except tf2_ros.TransformException:
            return None
        x, y = t.translation.x, t.translation.y
        q = t.rotation
        components = (q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in (x, y, t.translation.z, *components)):
            return None
        norm = math.hypot(*components)
        if not math.isfinite(norm) or norm < 1e-6:
            return None
        qx, qy, qz, qw = (v / norm for v in components)
        yaw = math.atan2(2 * (qw*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz))
        return {"x": x, "y": y, "yaw": yaw}

    def sample(self):
        self.tick += 1
        case = (self.tick // 6) % 4
        event = self.gas.classify((.18, .82, None, .15)[case], self.pose_at_observation())
        if event is not None:
            self.events.publish(String(data=to_json(event)))
        if self.thermal is not None:
            self.distance.publish(Float32(data=1.0))
            # Give the teammate detector's range subscription time to receive the sample.
            if self.image_timer is not None:
                self.destroy_timer(self.image_timer)
            self.image_timer = self.create_timer(0.04, lambda: self.publish_frame(case))

    def publish_frame(self, case):
        self.destroy_timer(self.image_timer)
        self.image_timer = None
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "thermal_frame"
        msg.height, msg.width = 24, 32
        msg.encoding, msg.step = "32FC1", 128
        msg.is_bigendian = int(sys.byteorder == "big")
        msg.data = list(array("f", thermal_frame((31.0, 95.0, 42.0, 31.0)[case])).tobytes())
        self.thermal.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--demo-inputs", action="store_true")
    parser.add_argument("--thermal-input", action="store_true",
                        help="Publish generated frames; do not run another thermal publisher")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--log", type=Path, default=Path("evidence/abdullah_dashboard/live.sqlite3"))
    args, ros_args = parser.parse_known_args()
    if args.thermal_input and not args.demo_inputs:
        parser.error("--thermal-input requires --demo-inputs")
    rclpy.init(args=ros_args)
    store = Store(args.log)
    node = Bridge(store, args.demo_inputs, args.thermal_input)
    with server(store, args.port) as http:
        web = threading.Thread(target=http.serve_forever)
        web.start()
        print(f"Dashboard: http://127.0.0.1:{http.server_port}", flush=True)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            http.shutdown()
            web.join()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            store.close()


if __name__ == "__main__":
    main()
