"""ROS 2 Jazzy node "hazard_detector": heat picture in, /hazard_event out. NOT yet run inside ROS 2.

In:  thermal/image  sensor_msgs/Image, encoding 32FC1, 24 rows x 32 columns, degrees C
     thermal/range  std_msgs/Float32, metres to the hottest target (optional).
                    Each reading is used for at most one picture, and only when it
                    arrived at most range_max_age_s (default 0.2 s) before it and is
                    a finite number from 0.4 to 3.5 m. Otherwise the distance is unknown.
                    Float32 has no time stamp, so pairing is by arrival time. That is safe
                    when range_max_age_s is shorter than one player step (0.5 s at 2 Hz).
                    A stamped sensor_msgs/Range would be the full fix (team decision).
Out: hazard_event   std_msgs/String, one JSON event (format 0.1) for EVERY image
The decision itself is in detector.py (no ROS), so it is tested without ROS.
Run: ros2 launch hazard_ai lightweight.launch.py
"""
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

from hazard_event import to_json
from hazard_ai.detector import (Detector, MODEL_NAME, RangeHolder, default_model_path,
                                image_to_frame, to_event)


def model_file(given):
    """Parameter model_path, else the installed share/hazard_ai/model, else the source folder."""
    if given:
        return given
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("hazard_ai"), "model", MODEL_NAME + ".json")
        if os.path.exists(path):
            return path
    except Exception:
        pass
    return default_model_path()


class DetectorNode(Node):
    def __init__(self):
        super().__init__("hazard_detector")
        self.declare_parameter("simulated", True)
        self.declare_parameter("model_path", "")
        self.declare_parameter("range_max_age_s", 0.2)
        self.simulated = bool(self.get_parameter("simulated").value)
        self.detector = Detector(model_file(self.get_parameter("model_path").value))
        self.ranges = RangeHolder(float(self.get_parameter("range_max_age_s").value))
        self.last = None
        # sensor QoS (best effort) also accepts reliable publishers
        self.create_subscription(Image, "thermal/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(Float32, "thermal/range", self.on_range, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, "hazard_event", 10)
        self.get_logger().info("hazard_detector ready: cut-off {:.4f}, simulated={}".format(
            self.detector.cutoff, self.simulated))

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_range(self, msg):
        self.ranges.put(float(msg.data), self.now_s())

    def on_image(self, msg):
        frame = image_to_frame(msg.encoding, msg.height, msg.width, msg.step,
                               msg.is_bigendian, msg.data)
        if frame is None:
            self.get_logger().warning(
                "thermal/image must be 32FC1, 24 x 32; got {}, {} x {}. Sending NO_READING".format(
                    msg.encoding, msg.height, msg.width), throttle_duration_sec=5.0)
        r = self.detector.decide(frame, self.ranges.take(self.now_s()))      # frame None -> NO_READING
        note = "SIMULATED heat" if self.simulated else ""
        self.pub.publish(String(data=to_json(to_event(r, simulated=self.simulated, note=note))))
        if r["decision"] != self.last:
            self.get_logger().info("{} (p={}, distance={})".format(
                r["decision"], r["probability"] and round(r["probability"], 3), r["distance_m"]))
            self.last = r["decision"]


def main(args=None):
    rclpy.init(args=args)
    node = DetectorNode()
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
