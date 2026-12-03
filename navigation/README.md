# HazardScout — LiDAR, SLAM & Autonomous Navigation

## Overview

This module implements the LiDAR, mapping, and autonomous navigation components of HazardScout GP1 using ROS 2 Jazzy and a lightweight Python-based 2D robot simulator.

## Implemented Features

- A* path-planning prototype
- Simulated 360-degree LiDAR scanning
- Occupancy-grid mapping
- Synthetic odometry-error experiment
- ROS 2 LaserScan publishing (`/scan`)
- Robot movement control (`/cmd_vel`)
- Odometry and coordinate transformations (`/odom`, `/tf`)
- SLAM Toolbox mapping
- Autonomous goal navigation
- Four-waypoint inspection mission
- Obstacle-triggered stopping
- CSV-based mission evaluation

## Technologies

Ubuntu 24.04, ROS 2 Jazzy, Python 3, SLAM Toolbox, NumPy, Matplotlib, and Pygame.

## Experimental Results

| Metric | Result |
|---|---|
| Waypoints reached | 4/4 |
| Mission duration | 34.2 seconds |
| Average waypoint position error | 0.0765 m |
| Obstacle-triggered stopping | Demonstrated |

Results were obtained from a simplified simulated robot using simulated odometry.

## Limitations

The current implementation uses a lightweight 2D simulation rather than a Gazebo physics environment. Autonomous waypoint following and obstacle-triggered stopping are implemented, but full Nav2 path planning, dynamic obstacle avoidance, and replanning have not yet been demonstrated.

## Next Steps

- Integrate with the team's virtual robot simulation.
- Improve SLAM mapping quality.
- Integrate obstacle-aware path planning.
- Connect robot position and mission progress to the HazardScout dashboard.
- Conduct additional navigation performance tests.

