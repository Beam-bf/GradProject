
#!/usr/bin/env python3

import csv
import json
import math
import time
from pathlib import Path

import waypoint_navigation_v2 as controller

ROOT = Path(__file__).resolve().parents[2]

ROUTE_FILE = (
    ROOT / "navigation/results/map_based_astar"
    / "tracking_route.json"
)

with open(ROUTE_FILE) as f:
    plan = json.load(f)

if plan["inflated_map_segment_check"] != "PASS":
    raise RuntimeError("Route validation failed")

ROUTE = [tuple(p) for p in plan["tracking_waypoints"]]

if len(ROUTE) < 2:
    raise RuntimeError("Empty navigation route")

# Simulation-only assumption:
# Saved map and simulator odom frames are nominally aligned.

controller.WAYPOINTS = ROUTE[1:]
controller.GOAL_TOLERANCE = 0.03
controller.MAX_SPEED = 0.10

MAX_PATH_DEVIATION = 0.06
START_TOLERANCE = 0.03


def segment_distance(p, a, b):
    vx = b[0] - a[0]
    vy = b[1] - a[1]

    length_squared = vx*vx + vy*vy

    if length_squared == 0:
        return math.dist(p, a)

    t = (
        (p[0]-a[0])*vx +
        (p[1]-a[1])*vy
    ) / length_squared

    t = max(0.0, min(1.0, t))

    nearest = (
        a[0] + t*vx,
        a[1] + t*vy
    )

    return math.dist(p, nearest)


class AStarNavigation(controller.WaypointNavigation):

    def __init__(self):
        super().__init__()

        self.trajectory_path = (
            self.log_path.parent / "trajectory.csv"
        )

        with self.trajectory_path.open("w") as f:
            csv.writer(f).writerow([
                "time_s", "x_m", "y_m",
                "heading_rad", "state"
            ])

        self.get_logger().info(
            "A* route controller ready"
        )

    def on_odom(self, msg):
        super().on_odom(msg)

        if self.odom_time is None:
            return

        if self.state in ("SUCCESS", "FAILED"):
            return

        with self.trajectory_path.open("a") as f:
            csv.writer(f).writerow([
                time.monotonic() - self.created,
                self.x,
                self.y,
                self.heading,
                self.state
            ])

    def update(self):

        if (
            self.state in ("WAITING", "RUNNING")
            and self.x is not None
            and self.y is not None
            and self.index < len(controller.WAYPOINTS)
        ):
            pose = (self.x, self.y)
            goal = controller.WAYPOINTS[self.index]

            if self.state == "WAITING":

                if math.dist(pose, ROUTE[0]) > START_TOLERANCE:
                    self.fail(
                        "START_POSITION_MISMATCH",
                        goal, None, 0.0
                    )
                    return

            else:
                deviation = segment_distance(
                    pose,
                    ROUTE[self.index],
                    ROUTE[self.index + 1]
                )

                if deviation > MAX_PATH_DEVIATION:
                    self.fail(
                        "PATH_DEVIATION_LIMIT",
                        goal,
                        math.dist(pose, goal),
                        time.monotonic() - self.waypoint_start
                    )
                    return

        super().update()


if __name__ == "__main__":
    controller.WaypointNavigation = AStarNavigation
    controller.main()
