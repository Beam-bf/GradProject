"""Repeatable geometry checks and offline replay of Beamlak's controller.

The replay uses the controller source in navigation/ with just the ROS transport
and clock substituted. It cannot exercise DDS, TF, SLAM, or Gazebo.
"""

import argparse
import csv
import hashlib
import math
from pathlib import Path
from runpy import run_path
import sys
from tempfile import TemporaryDirectory
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

from hazardscout_sim.geometry import (
    ANGLE_MIN, ANGLE_STEP, BLOCKER, Pose, RANGE_MAX, RANGE_MIN, RAY_COUNT,
    ROBOT_RADIUS, advance, fallback_step, limits, obstructed, overlaps,
    read_world, scan_points, scan_ranges,
)

ROOT = Path(__file__).resolve().parents[1]


def verify_geometry(spawn, boxes):
    assert len(boxes) == 7 and spawn == Pose(1.0, 1.0, 0.0)
    assert not overlaps(spawn, boxes)
    ranges = list(scan_ranges(spawn, boxes))
    assert len(ranges) == RAY_COUNT
    assert math.isclose(ranges[0], 1.0)
    assert math.isclose(ranges[90], 1.0)
    assert math.isclose(ranges[180], 2.0)
    assert math.isclose(ranges[270], 4.0)
    assert limits(4, -8) == (0.2, -0.8)
    assert limits(float('nan'), 0.5) == (0.0, 0.0)
    assert math.isclose(advance(spawn, 0.2, 0, 1).x, 1.2)
    assert math.isclose(advance(spawn, 0, 0.8, 1).yaw, 0.8)
    assert advance(spawn, 0, 0, 1) == spawn
    assert obstructed(((0.33, 0.0),), 0.2, 0.0)
    assert obstructed(((-0.33, 0.0),), -0.2, 0.0)
    assert not obstructed(((0.30, 0.0),), -0.2, 0.0)
    assert not obstructed(((0.45, 0.0),), 0.2, 0.0)
    # One oversized step would cross the western wall if only endpoints were checked.
    assert fallback_step(spawn, boxes, -0.2, 0, 8) == (spawn, 0.0, 0.0)
    assert fallback_step(Pose(1.56, 2, 0), boxes, 0.2, 0, 0.25)[1:] == (0.0, 0.0)
    print('PASS geometry, cardinal lidar ranges, command limits, turn, zero, '
          'forward/reverse clearance, and swept wall/obstacle collision')


class Stamp:
    def __init__(self, ns):
        self.nanoseconds = ns

    def __sub__(self, other):
        return Stamp(self.nanoseconds - other.nanoseconds)


class Twist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0)
        self.angular = SimpleNamespace(z=0.0)


class OfflineNode:
    def __init__(self, name):
        self.ns = 0
        self.command = Twist()

    def publish(self, command):
        self.command = command

    def create_publisher(self, *args):
        return self

    def create_subscription(self, *args):
        pass

    def create_timer(self, *args):
        pass

    def get_clock(self):
        return SimpleNamespace(now=lambda: Stamp(self.ns))

    def get_logger(self):
        return SimpleNamespace(info=print, warn=print, error=print)


def replay(controller, spawn, boxes, blocked, output):
    modules = {
        'rclpy': {},
        'rclpy.node': {'Node': OfflineNode},
        'geometry_msgs.msg': {'Twist': Twist},
        'nav_msgs.msg': {'Odometry': object},
        'sensor_msgs.msg': {'LaserScan': object},
    }
    stubs = {}
    for name, attrs in modules.items():
        stubs[name] = ModuleType(name)
        vars(stubs[name]).update(attrs)
    with TemporaryDirectory() as temp, patch.dict(sys.modules, stubs):
        namespace = run_path(str(controller))
        with patch.object(Path, 'home', return_value=Path(temp)):
            nav = namespace['WaypointNavigation']()
        pose = spawn
        checkpoints = [(0.0, pose.x, pose.y, pose.yaw)]
        for tick in range(1000):
            nav.ns = tick * 100_000_000
            position = SimpleNamespace(x=pose.x, y=pose.y)
            yaw = SimpleNamespace(x=0, y=0, z=math.sin(pose.yaw / 2),
                                  w=math.cos(pose.yaw / 2))
            nav.on_odom(SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(
                position=position, orientation=yaw,
            ))))
            ranges = list(scan_ranges(pose, boxes))
            nav.on_scan(SimpleNamespace(
                ranges=ranges, angle_min=ANGLE_MIN, angle_increment=ANGLE_STEP,
                range_min=RANGE_MIN, range_max=RANGE_MAX,
            ))
            nav.update()
            if nav.state in ('SUCCESS', 'FAILED'):
                break
            linear, angular = limits(nav.command.linear.x, nav.command.angular.z)
            points = scan_points(ranges, ANGLE_MIN, ANGLE_STEP, RANGE_MIN, RANGE_MAX)
            if obstructed(points, linear, angular):
                linear, angular = 0.0, 0.0
            for _ in range(5):
                pose, _, _ = fallback_step(pose, boxes, linear, angular, 0.02)
            assert not overlaps(pose, boxes)
            checkpoints.append(((tick + 1) / 10, pose.x, pose.y, pose.yaw))
        with nav.log_path.open(newline='') as stream:
            rows = list(csv.DictReader(stream))
        assert nav.state == ('FAILED' if blocked else 'SUCCESS'), nav.state
        assert nav.command.linear.x == nav.command.angular.z == 0.0
        if blocked:
            front = min(ranges[175:186])
            assert [row['status'] for row in rows] == ['FAILED']
            assert front > ROBOT_RADIUS
            print(f'PASS blocked route: controller stopped at {front:.3f} m '
                  f'LiDAR clearance ({front - ROBOT_RADIUS:.3f} m beyond footprint)')
        else:
            assert len(rows) == len(namespace['WAYPOINTS']) == 4
            assert all(row['status'] == 'SUCCESS' for row in rows)
            mean = sum(float(row['position_error_m']) for row in rows) / len(rows)
            print(f'PASS normal route: 4/4, {tick / 10:.1f} s virtual time, mean error {mean:.4f} m')
        prefix = 'blocked' if blocked else 'normal'
        (output / f'{prefix}_mission.csv').write_bytes(nav.log_path.read_bytes())
        with (output / f'{prefix}_trace.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_s', 'x_m', 'y_m', 'yaw_rad'])
            writer.writerows(tuple(round(value, 5) for value in row) for row in checkpoints)
    return pose


def verify_guard_stop(spawn, boxes):
    pose = spawn
    # Drive toward the nearest west wall with no waypoint-controller stop.
    for _ in range(500):
        points = scan_points(scan_ranges(pose, boxes), ANGLE_MIN, ANGLE_STEP,
                             RANGE_MIN, RANGE_MAX)
        if obstructed(points, -0.20, 0.0):
            break
        pose, actual_linear, _ = fallback_step(pose, boxes, -0.20, 0, 0.02)
        assert actual_linear == -0.20, 'Hit geometry before the LiDAR guard stopped'
    else:
        raise AssertionError('Guard failed to stop')
    assert pose.x > ROBOT_RADIUS
    print(f'PASS independent LiDAR guard: wall clearance {pose.x:.3f} m '
          f'({pose.x - ROBOT_RADIUS:.3f} m beyond footprint)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', type=Path, default=ROOT.parent /
                        'navigation/ros2_simulation/waypoint_navigation.py')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    spawn, boxes = read_world(ROOT / 'worlds/inspection.sdf')
    verify_geometry(spawn, boxes)
    verify_guard_stop(spawn, boxes)
    print('Controller SHA-256:', hashlib.sha256(args.controller.read_bytes()).hexdigest())
    replay(args.controller, spawn, boxes, False, args.output)
    replay(args.controller, spawn, boxes + (BLOCKER,), True, args.output)


if __name__ == '__main__':
    main()
