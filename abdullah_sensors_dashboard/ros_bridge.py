"""ROS 2 Jazzy bridge: publish a synthetic course, log shared hazard events."""
import argparse
from array import array
import json
import math
from pathlib import Path
import sys
import threading
import time
from collections import deque
from datetime import datetime
from uuid import uuid4

import rclpy
from rclpy.node import Node
from rclpy.clock import ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String
import tf2_ros

from dashboard import GasClassifier, Store, server, thermal_frame, to_json
from live_state import LiveState, compose_pose
from navigation_view import MAX_PATH_POINTS, grid_record, matches_reference_grid, read_saved_route, wire_pose


class Bridge(Node):
    def __init__(self, store, demo_inputs, thermal_input, args):
        super().__init__("abdullah_sensors_dashboard")
        self.store = store
        self.gas = GasClassifier()
        self.live = LiveState(stale_after={"thermal": args.sensor_timeout, "gas": args.sensor_timeout,
                                          "map": 30, "pose": args.pose_timeout, "path": args.path_timeout})
        self.integrated = args.integrated
        self.frame = None
        self.grid = None
        self.base_frame = args.base_frame
        self.map_id = args.map_id or str(uuid4())
        self.sensor_timeout, self.pose_timeout, self.path_timeout = (
            args.sensor_timeout, args.pose_timeout, args.path_timeout)
        self.saved_route = read_saved_route(args.route_file, args.route_map) if args.route_file else None
        self.saved_route_matches = False
        self.nav_path = None
        self.odom = None
        self.trail = deque(maxlen=800)
        self.gas_source = args.gas_source
        self.trace_out = args.latency_trace
        self.first_high = None
        self.last_frame = None
        self.last_frame_status = None
        self.last_thermal_decision = None
        self.create_subscription(String, "/hazard_event", self.on_event, 20)
        self.events = self.create_publisher(String, "/hazard_event", 10) if demo_inputs else None
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf, self)
        if self.integrated:
            durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, args.map_topic, self.on_map, durable)
            self.create_subscription(NavPath, args.path_topic, self.on_path, 10)
            self.create_subscription(Odometry, args.odom_topic, self.on_odom, qos_profile_sensor_data)
            self.create_subscription(Image, args.thermal_topic, self.on_image, qos_profile_sensor_data)
            self.create_timer(0.25, self.refresh_navigation)
            self.get_logger().info("Integrated mode: no dashboard thermal source. Map ID: " + self.map_id)
        if demo_inputs:
            self.tick = 0
            self.thermal = self.create_publisher(Image, "/thermal/image", 10) if thermal_input else None
            self.distance = self.create_publisher(Float32, "/thermal/range", 10) if thermal_input else None
            self.image_timer = None
            self.create_timer(0.5, self.sample)

    def time_at(self, stamp):
        clock = self.get_clock().clock_type
        return rclpy.time.Time.from_msg(stamp, clock_type=clock)

    def fresh(self, stamp, limit, allow_zero=False):
        t = self.time_at(stamp).nanoseconds
        if not t:
            return allow_zero
        return -0.5 <= (self.get_clock().now().nanoseconds - t) / 1e9 <= limit

    def get_transform(self, target, source, when=None, max_age=None):
        try:
            found = self.tf.lookup_transform(target, source, rclpy.time.Time() if when is None else when)
            if max_age is not None and not self.fresh(found.header.stamp, max_age, allow_zero=True):
                return None
            return wire_pose(found.transform.translation, found.transform.rotation)
        except (tf2_ros.TransformException, ValueError, OverflowError):
            return None

    def project(self, pose, source, target, when=None):
        if not pose or not source or not target:
            return None
        if source == target:
            return pose
        transform = self.get_transform(target, source, when)
        return compose_pose(transform, pose) if transform else None

    def on_map(self, msg):
        try:
            grid = grid_record(msg)
        except (ValueError, OverflowError):
            self.live.note("map", "invalid", "Invalid occupancy grid; keeping last usable map")
            return
        if grid["frame_id"] != self.frame:
            self.trail.clear()
        self.frame, self.grid = grid["frame_id"], grid
        self.saved_route_matches = self.saved_route is not None and matches_reference_grid(grid, self.saved_route[0])
        self.live.set_map(grid)
        self.live.note("map", detail="Occupancy grid in " + self.frame)

    def on_odom(self, msg):
        self.odom = (msg, time.monotonic())

    def on_path(self, msg):
        if not msg.poses or len(msg.poses) > MAX_PATH_POINTS:
            self.nav_path = None
            self.live.note("path", "invalid", "Empty or oversized live planner path")
            return
        self.nav_path = (msg, time.monotonic())

    def on_image(self, img):
        if (img.width, img.height, img.encoding, img.step, len(img.data)) != (32, 24, "32FC1", 128, 3072):
            self.last_frame = None
            self.last_frame_status = ("invalid", "Expected 32×24 32FC1 thermal camera frames")
            self.live.note("thermal", *self.last_frame_status)
            return
        try:
            if not self.fresh(img.header.stamp, self.sensor_timeout):
                self.last_frame = None
                self.last_frame_status = ("stale", "Thermal image timestamp outside freshness window")
                self.live.note("thermal", *self.last_frame_status)
                return
        except (ValueError, OverflowError):
            self.last_frame = None
            self.last_frame_status = ("invalid", "Invalid thermal frame timestamp")
            self.live.note("thermal", *self.last_frame_status)
            return
        self.last_frame = time.monotonic()
        self.last_frame_status = None
        self.update_thermal_health()

    def update_thermal_health(self, watchdog=False):
        image = self.last_frame
        result = self.last_thermal_decision
        now = time.monotonic()
        if image is None:
            return
        if now - image >= self.sensor_timeout:
            self.live.note("thermal", "stale", "No recent virtual camera frames")
        elif result is None:
            self.live.note("thermal", "missing", "Camera frames present; waiting for classifier")
        elif now - result[0] >= self.sensor_timeout:
            self.live.note("thermal", "stale", "No recent classifier decisions")
        elif watchdog:
            # Avoid implying new input during periodic health checks.
            return
        elif result[1] == "NO_READING":
            self.live.note("thermal", "invalid", "Classifier reported NO_READING")
        else:
            self.live.note("thermal", detail="Virtual camera and classifier reporting")

    def on_event(self, msg):
        try:
            event = json.loads(msg.data)
            # Validation is centralized in Store; no malformed event may change health or telemetry.
            pose = event.get("robot_pose") if isinstance(event, dict) else None
            observation = None
            if self.frame and isinstance(pose, dict) and isinstance(event.get("frame_id"), str):
                source = event["frame_id"]
                if source == self.frame:
                    xy = pose
                elif self.get_clock().clock_type == ClockType.SYSTEM_TIME or not self.get_parameter("use_sim_time").value:
                    dt = datetime.fromisoformat(event["timestamp"])
                    when = (rclpy.time.Time(nanoseconds=round(dt.timestamp()*1e9),
                                             clock_type=self.get_clock().clock_type)
                            if dt.utcoffset() is not None else None)
                    xy = self.project(pose, source, self.frame, when) if when and when.nanoseconds else None
                else:
                    # Schema 0.1 event time is UTC, not ROS simulation time.
                    xy = None
                if xy is not None:
                    observation = dict(**xy, frame_id=self.frame)
            if self.store.add(event, observation=observation, map_id=self.map_id) and event["kind"] == "thermal":
                self.last_thermal_decision = (time.monotonic(), event["decision"])
                if self.integrated:
                    self.update_thermal_health()
                else:
                    self.live.note("thermal", "invalid" if event["decision"] == "NO_READING" else "live",
                                   "Legacy simulated classifier")
        except (ValueError, TypeError, KeyError, RecursionError, OverflowError, AttributeError):
            self.get_logger().warning("Ignored malformed hazard event", throttle_duration_sec=5.0)

    def current_pose(self):
        if not self.frame:
            return None
        pose = self.get_transform(self.frame, self.base_frame, max_age=self.pose_timeout)
        if pose is not None:
            return pose
        if not self.odom:
            return None
        msg, received = self.odom
        if (time.monotonic() - received > self.pose_timeout
                or msg.child_frame_id != self.base_frame
                or not self.fresh(msg.header.stamp, self.pose_timeout)):
            return None
        return self.project(wire_pose(msg.pose.pose.position, msg.pose.pose.orientation),
                            msg.header.frame_id, self.frame, self.time_at(msg.header.stamp))

    def live_plan(self):
        if not self.nav_path or not self.frame:
            return None
        msg, received = self.nav_path
        if time.monotonic() - received > self.path_timeout or not self.fresh(
                msg.header.stamp, self.path_timeout, allow_zero=True):
            return None
        points = []
        for item in msg.poses:
            xy = item.pose.position
            src = item.header.frame_id or msg.header.frame_id
            stamp = item.header.stamp
            if not (stamp.sec or stamp.nanosec):
                stamp = msg.header.stamp
            if not (math.isfinite(xy.x) and math.isfinite(xy.y)):
                return None
            value = self.project(dict(x=xy.x,y=xy.y,yaw=0.0), src, self.frame, self.time_at(stamp))
            if not value:
                return None
            points.append(dict(x=value["x"],y=value["y"]))
        return points

    def refresh_navigation(self):
        self.update_thermal_health(watchdog=True)
        pose = self.current_pose()
        self.live.set_robot(pose)
        self.live.note("pose", "live" if pose is not None else "missing",
                       "Robot position in " + self.frame if pose is not None else "No fresh map-to-base pose")
        if pose is not None:
            prior = self.trail[-1] if self.trail else None
            if prior is None or math.hypot(pose["x"]-prior["x"], pose["y"]-prior["y"]) >= .035:
                self.trail.append(dict(x=pose["x"],y=pose["y"]))
        plan = self.live_plan()
        if plan:
            self.live.set_path(plan, "Live ROS navigation plan")
            self.live.note("path", detail="Current planner path")
        elif self.saved_route_matches:
            self.live.set_path(self.saved_route[1], "Saved A* route (not a live plan)")
            self.live.note("path", detail="Saved route; live grid matches reference geometry and cells")
        elif len(self.trail) > 1:
            self.live.set_path(list(self.trail), "Measured robot trail (not a plan)")
            reason = "Saved route not overlaid: reference map geometry or cells differ" if self.saved_route else "No current planner path; showing the measured trail"
            self.live.note("path", detail=reason)
        else:
            self.live.set_path([], None)
            self.live.note("path", "missing", "Waiting for a matching plan or robot trail")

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
        start_ms = time.time_ns() / 1e6
        pose = self.current_pose() if self.integrated else self.pose_at_observation()
        if self.gas_source:
            x, y, radius = self.gas_source
            ratio = math.hypot(pose["x"] - x, pose["y"] - y) / radius if pose is not None else None
            signal = None if ratio is None else math.exp(-0.5 * min(ratio, 40.0)**2)
        else:
            signal = (.18, .82, None, .15)[case]
        if signal is not None and signal >= 0.7:
            if self.first_high is None:
                self.first_high = start_ms
        else:
            self.first_high = None
        self.live.note("gas", "missing" if signal is None else "live",
                       "No synthetic gas reading" if signal is None else
                       "Spatial unitless simulation" if self.gas_source else "Scripted unitless simulation")
        event = self.gas.classify(signal, pose, self.frame or "map")
        if event is not None:
            self.events.publish(String(data=to_json(event)))
            if self.trace_out is not None:
                trace = dict(kind="gas", event_id=event["event_id"], decision=event["decision"],
                             input_epoch_ms=start_ms, first_high_epoch_ms=self.first_high)
                with self.trace_out.open("a", encoding="utf-8") as out:
                    out.write(json.dumps(trace) + "\n")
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
    parser.add_argument("--integrated", action="store_true", help="Use Kareem's external thermal node, map, TF and navigation")
    parser.add_argument("--map-topic", default="/map")
    parser.add_argument("--path-topic", default="/plan")
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--thermal-topic", default="/thermal/image")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--map-id", help="Reuse only for the same localized map/session identity")
    parser.add_argument("--route-file", type=Path, help="Beamlak tracking_route.json, not a live plan")
    parser.add_argument("--route-map", type=Path, help="Reference PGM occupancy map YAML used to plan saved route")
    parser.add_argument("--gas-source", nargs=3, type=float, metavar=("X", "Y", "RADIUS"))
    parser.add_argument("--sensor-timeout", type=float, default=3)
    parser.add_argument("--pose-timeout", type=float, default=2)
    parser.add_argument("--path-timeout", type=float, default=10)
    parser.add_argument("--latency-trace", type=Path, help="Optional local trace of synthetic gas input times")
    args, ros_args = parser.parse_known_args()
    if args.integrated and args.thermal_input:
        parser.error("Integrated mode uses Kareem's camera and rejects --thermal-input")
    if bool(args.route_file) != bool(args.route_map) or (args.route_file and not args.integrated):
        parser.error("--route-file and --route-map must be used together in integrated mode")
    if any(not math.isfinite(v) or v <= 0 for v in (args.sensor_timeout,args.pose_timeout,args.path_timeout)):
        parser.error("Freshness timeouts must be finite and positive")
    if args.gas_source and (not args.integrated or not args.demo_inputs
                            or not all(math.isfinite(v) for v in args.gas_source)
                            or not 0.05 <= args.gas_source[2] <= 100
                            or any(abs(v) > 10000 for v in args.gas_source[:2])):
        parser.error("--gas-source requires integrated demo mode, finite map coordinates and radius 0.05–100 m")
    if args.latency_trace:
        args.latency_trace.parent.mkdir(parents=True, exist_ok=True)
        args.latency_trace.touch()
    if args.thermal_input and not args.demo_inputs:
        parser.error("--thermal-input requires --demo-inputs")
    rclpy.init(args=ros_args)
    store = Store(args.log)
    node = Bridge(store, args.demo_inputs, args.thermal_input, args)
    with server(store, args.port, lambda: node.live.snapshot(store, node.map_id)) as http:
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
