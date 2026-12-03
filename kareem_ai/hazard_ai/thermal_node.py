"""ROS 2 Jazzy node: virtual heat camera on the robot -> /hazard_event (JSON, format 0.1).

SIMULATED HEAT. Real inputs: robot pose (TF map -> base frame, or /odom) and /scan.
Outputs: /hazard_event (std_msgs/String, one JSON event per message),
         /thermal/image (sensor_msgs/Image, 32FC1, 24 x 32, degrees C),
         /thermal/sources (visualization_msgs/MarkerArray, for RViz).
Run:  ros2 launch hazard_ai thermal.launch.py
"""
import math
import os

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener

import thermal_core
from hazard_event import make_event, to_json
from hazard_ai.view import Source, VirtualView


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def model_file(given):
    if given:
        return given
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("hazard_ai"), "model", "forest_v3.json")
        if os.path.exists(path):
            return path
    except Exception:          # not installed: running from the source folder
        pass
    return os.path.join(os.path.dirname(os.path.abspath(thermal_core.__file__)), "model", "forest_v3.json")


class ThermalNode(Node):
    def __init__(self):
        super().__init__("thermal_node")
        defaults = dict(lens="BAA", rate_hz=2.0, frames=5, camera_yaw=0.0, laser_yaw=0.0, seed=-1,
                        model_path="", sources_frame="map", base_frame="base_link", use_scan=True,
                        source_names=["hot_socket"], source_x=[2.0], source_y=[0.0],
                        source_temp_c=[150.0], source_size_cm=[10.0])
        loose = ParameterDescriptor(dynamic_typing=True)        # 2 and 2.0 both accepted
        for k, v in defaults.items():
            self.declare_parameter(k, v, loose)
        g = lambda k: self.get_parameter(k).value
        cols = [list(g("source_names"))] + [[float(v) for v in g(k)]
                                            for k in ("source_x", "source_y", "source_temp_c", "source_size_cm")]
        if len(set(len(c) for c in cols)) != 1:
            raise ValueError("source_names, source_x, source_y, source_temp_c and source_size_cm need the same length")
        self.sources = [Source(*row) for row in zip(*cols)]
        self.model = thermal_core.ForestModel(model_file(g("model_path")))
        seed = g("seed")
        self.view = VirtualView(self.model, g("lens"), float(g("camera_yaw")), float(g("laser_yaw")),
                                int(g("frames")), None if int(seed) < 0 else int(seed))
        self.frame_name, self.base_frame, self.use_scan = g("sources_frame"), g("base_frame"), bool(g("use_scan"))
        self.odom, self.scan, self.last = None, None, None

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.pub_event = self.create_publisher(String, "hazard_event", 10)
        self.pub_image = self.create_publisher(Image, "thermal/image", 10)
        self.pub_marks = self.create_publisher(MarkerArray, "thermal/sources", 10)
        self.create_timer(1.0 / max(float(g("rate_hz")), 0.1), self.tick)
        self.get_logger().info("SIMULATED HEAT: {} typed-in hot spots, lens {}, cut-off {:.3f}".format(
            len(self.sources), g("lens"), self.model.cutoff))

    def on_odom(self, msg):
        self.odom = msg

    def on_scan(self, msg):
        self.scan = dict(angle_min=msg.angle_min, angle_increment=msg.angle_increment,
                         range_min=msg.range_min, range_max=msg.range_max, ranges=list(msg.ranges))

    def pose(self):
        """(x, y, yaw) of the robot in the frame the hot spots are written in, or None."""
        try:
            t = self.tf.lookup_transform(self.frame_name, self.base_frame, Time())
            r = t.transform.translation
            return r.x, r.y, yaw_of(t.transform.rotation)
        except TransformException:
            pass
        if self.odom is not None and self.odom.header.frame_id == self.frame_name:
            p = self.odom.pose.pose
            return p.position.x, p.position.y, yaw_of(p.orientation)
        return None

    def tick(self):
        pose, frame = self.pose(), self.frame_name
        if pose is None:
            self.get_logger().warning(
                "no {} -> {} pose yet. With Nav2 + AMCL, set '2D Pose Estimate' in RViz; or run SLAM; "
                "or set sources_frame to odom".format(self.frame_name, self.base_frame), throttle_duration_sec=10.0)
            return
        r = self.view.look(pose, self.sources, self.scan if self.use_scan else None)
        r2 = lambda v, n: None if v is None else round(v, n)
        note = "SIMULATED heat; seen: " + (", ".join(r["seen"]) or "nothing")
        e = make_event("thermal", r["decision"], simulated=True, probability=r2(r["probability"], 3),
                       max_temp_c=r2(r["max_temp_c"], 1), distance_m=r2(r["distance_m"], 2),
                       robot_pose=dict(x=round(pose[0], 3), y=round(pose[1], 3), yaw=round(pose[2], 3)),
                       model="forest_v3", note=note, frame_id=frame)
        self.pub_event.publish(String(data=to_json(e)))
        if r["decision"] != self.last:
            self.get_logger().info("{} (p={:.2f}, {})".format(r["decision"], r["probability"], note))
            self.last = r["decision"]
        now = self.get_clock().now().to_msg()
        img = Image(height=24, width=32, encoding="32FC1", is_bigendian=0, step=32 * 4,
                    data=r["image"].astype("<f4").tobytes())
        img.header.stamp, img.header.frame_id = now, self.base_frame
        self.pub_image.publish(img)
        self.pub_marks.publish(self.markers(r["seen"], frame, now))

    def markers(self, seen, frame, now):
        out = MarkerArray()
        for i, s in enumerate(self.sources):
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, now
            m.ns, m.id, m.type, m.action = "virtual_heat", i, Marker.CYLINDER, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = s.x, s.y, 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = max(s.size_cm / 100.0, 0.1)
            m.scale.z = 0.3
            hot = s.temp_c >= 60
            m.color.r, m.color.g, m.color.b = (1.0, 0.2, 0.0) if hot else (1.0, 0.8, 0.0)
            m.color.a = 1.0 if s.name in seen else 0.4
            out.markers.append(m)
        return out


def main(args=None):
    rclpy.init(args=args)
    node = ThermalNode()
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
