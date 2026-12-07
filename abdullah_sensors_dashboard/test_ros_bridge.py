"""Focused pose validation, optional when ROS Jazzy is not installed."""
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

try:
    from ros_bridge import Bridge, tf2_ros
except ModuleNotFoundError as exc:
    if exc.name not in {"rclpy", "sensor_msgs", "std_msgs", "tf2_ros"}:
        raise
    Bridge = tf2_ros = None


@unittest.skipUnless(Bridge is not None, "ROS 2 bridge dependencies are not installed")
class BridgePoseTests(unittest.TestCase):
    def observe(self, xyz=(1.25, -.75, 0.), quat=(0., 0., 0., 1.)):
        tf = Mock()
        tf.lookup_transform.return_value = SimpleNamespace(transform=SimpleNamespace(
            translation=SimpleNamespace(**dict(zip("xyz", xyz))),
            rotation=SimpleNamespace(**dict(zip("xyzw", quat))),
        ))
        return Bridge.pose_at_observation(SimpleNamespace(tf=tf))

    def test_missing_tf_reports_no_pose(self):
        tf = Mock()
        tf.lookup_transform.side_effect = tf2_ros.LookupException("missing fixture")
        self.assertIsNone(Bridge.pose_at_observation(SimpleNamespace(tf=tf)))

    def test_finite_map_pose_and_yaw(self):
        half_sqrt = math.sqrt(.5)
        pose = self.observe(quat=(0., 0., half_sqrt, half_sqrt))
        self.assertEqual((pose["x"], pose["y"]), (1.25, -.75))
        self.assertAlmostEqual(pose["yaw"], math.pi / 2)

    def test_nonfinite_pose_or_unusable_quaternion_reports_no_pose(self):
        for xyz, quat in [
            ((math.inf, 0., 0.), (0., 0., 0., 1.)),
            ((0., math.nan, 0.), (0., 0., 0., 1.)),
            ((0., 0., -math.inf), (0., 0., 0., 1.)),
            ((0., 0., 0.), (0., 0., math.nan, 1.)),
            ((0., 0., 0.), (0., 0., math.inf, 1.)),
            ((0., 0., 0.), (0., 0., 0., 1e-12)),
        ]:
            with self.subTest(xyz=xyz, quat=quat):
                self.assertIsNone(self.observe(xyz, quat))


    def test_thermal_watchdog_checks_both_streams_without_refreshing_good_status(self):
        node = SimpleNamespace(last_frame=8.0, last_thermal_decision=(8.5, "HAZARD"),
                               sensor_timeout=3, live=Mock())
        with patch("ros_bridge.time.monotonic", return_value=10.0):
            Bridge.update_thermal_health(node, watchdog=True)
        node.live.note.assert_not_called()
        with patch("ros_bridge.time.monotonic", return_value=11.1):
            Bridge.update_thermal_health(node, watchdog=True)
        node.live.note.assert_called_once_with("thermal", "stale", "No recent virtual camera frames")
        node.live.reset_mock()
        node.last_frame, node.last_thermal_decision = 13.0, (10.0, "SAFE")
        with patch("ros_bridge.time.monotonic", return_value=13.1):
            Bridge.update_thermal_health(node, watchdog=True)
        node.live.note.assert_called_once_with("thermal", "stale", "No recent classifier decisions")
