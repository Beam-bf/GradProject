"""Offline tests of controller logic; mocked ROS, not transport/robot validation."""
import csv
import importlib.util
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import types
import unittest
from unittest.mock import patch

NS = types.SimpleNamespace

class Twist:
    def __init__(self):
        self.linear = NS(x=0.0, y=0.0, z=0.0)
        self.angular = NS(x=0.0, y=0.0, z=0.0)

class Publisher:
    def __init__(self):
        self.sent = []
    def publish(self, msg):
        self.sent.append((msg.linear.x, msg.angular.z))

class Node:
    def __init__(self, name):
        self.publisher = Publisher()
    def create_publisher(self, *args):
        return self.publisher
    def create_subscription(self, *args):
        return None
    def create_timer(self, *args):
        return None
    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=time.time_ns()))
    def get_logger(self):
        return NS(info=lambda *a: None, error=lambda *a: None)

mock_modules = {
    'rclpy': NS(), 'rclpy.node': NS(Node=Node),
    'rclpy.executors': NS(ExternalShutdownException=RuntimeError),
    'rclpy.qos': NS(qos_profile_sensor_data=object()),
    'geometry_msgs': NS(), 'geometry_msgs.msg': NS(Twist=Twist),
    'nav_msgs': NS(), 'nav_msgs.msg': NS(Odometry=object),
    'sensor_msgs': NS(), 'sensor_msgs.msg': NS(LaserScan=object),
}
spec = importlib.util.spec_from_file_location('controller', Path(__file__).with_name('waypoint_navigation_v2.py'))
c = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, mock_modules):
    spec.loader.exec_module(c)

def stamp(age=0):
    n = time.time_ns() - int(age * 1e9)
    return NS(sec=n//10**9, nanosec=n%10**9)

def scan(start=-math.pi, distance=2.0, age=0):
    return NS(angle_min=start, angle_increment=math.tau/360,
              range_min=.05, range_max=6.0, ranges=[distance]*360,
              header=NS(frame_id='laser_frame', stamp=stamp(age)))

def odom(x=1., y=1., heading=math.pi/2, age=0):
    return NS(header=NS(frame_id='odom', stamp=stamp(age)),
              child_frame_id='base_link',
              pose=NS(pose=NS(position=NS(x=x,y=y,z=0.),
                    orientation=NS(x=0.,y=0.,z=math.sin(heading/2),w=math.cos(heading/2)))))

class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.old = os.getcwd()
        os.chdir(self.tmp.name)
        self.n = c.WaypointNavigation()
    def tearDown(self):
        os.chdir(self.old)
        self.tmp.cleanup()
    def start(self):
        self.n.on_odom(odom())
        self.n.on_scan(scan())
        self.n.update()
        self.assertEqual(self.n.state, 'RUNNING')
    def failure(self, reason):
        self.assertEqual(self.n.state, 'FAILED')
        self.assertEqual(self.n.publisher.sent[-1], (0.,0.))
        with self.n.log_path.open() as f:
            self.assertEqual(list(csv.DictReader(f))[-1]['reason'], reason)
    def test_wrapped_scan(self):
        s = scan(0.)
        s.ranges[350] = .21
        self.assertEqual(c.forward_clearance(s), .21)
    def test_signed_scan(self):
        s = scan()
        s.ranges[175] = .24
        self.assertEqual(c.forward_clearance(s), .24)
    def test_invalid_scan(self):
        for d in (float('nan'), float('inf'), -1., 0.01, 8.):
            self.assertIsNone(c.forward_clearance(scan(distance=d)))
    def test_missing_sector(self):
        s = scan(0.); s.ranges = s.ranges[:20]
        self.assertIsNone(c.forward_clearance(s))
    def test_no_sensor_startup(self):
        self.n.created -= 11
        self.n.update()
        self.failure('NO_ODOM')
    def test_valid_motion(self):
        self.start()
        self.assertGreater(self.n.publisher.sent[-1][0], 0.)
    def test_blocked(self):
        self.start()
        self.n.on_scan(scan(distance=.25))
        self.n.update()
        self.failure('ROUTE_BLOCKED')
    def test_invalid_scan_latches_even_after_recovery(self):
        self.start()
        self.n.on_scan(scan(distance=float('nan')))
        self.n.on_scan(scan())
        self.n.update()
        self.failure('INVALID_OR_STALE_SCAN')
        self.n.update()
        self.failure('INVALID_OR_STALE_SCAN')
    def test_stale_source_stamp(self):
        self.start()
        self.n.on_scan(scan(age=2.))
        self.n.update()
        self.failure('INVALID_OR_STALE_SCAN')
    def test_missing_scan_after_start(self):
        self.start()
        self.n.scan_time -= 2
        self.n.update()
        self.failure('SCAN_TIMEOUT')
    def test_invalid_pose(self):
        self.start()
        self.n.on_odom(odom(x=float('nan')))
        self.n.update()
        self.failure('INVALID_OR_STALE_ODOM')
    def test_invalid_quaternion(self):
        self.start()
        m = odom(); m.pose.pose.orientation = NS(x=0.,y=0.,z=0.,w=0.)
        self.n.on_odom(m); self.n.update()
        self.failure('INVALID_OR_STALE_ODOM')
    def test_unique_logs(self):
        second = c.WaypointNavigation()
        self.assertNotEqual(self.n.log_path, second.log_path)
    def test_completed_waypoints(self):
        self.start()
        for x,y in c.WAYPOINTS:
            self.n.on_odom(odom(x,y)); self.n.on_scan(scan()); self.n.update()
        self.n.update()
        self.assertEqual(self.n.state, 'SUCCESS')
        with self.n.log_path.open() as f:
            self.assertEqual([r['status'] for r in csv.DictReader(f)], ['SUCCESS']*4)

if __name__ == '__main__':
    unittest.main(verbosity=2)
