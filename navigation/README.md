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

## Integrated Simulation — December 7, 2026

The navigation subsystem was successfully integrated with Kidus's HazardScout fallback robot simulator using ROS 2 Jazzy, SLAM Toolbox and RViz.

### Experimental Results

| Metric | Preliminary Simulation | Integrated Simulation |
|---|---:|---:|
| Waypoints reached | 4/4 | 4/4 |
| Waypoint completion | 100% | 100% |
| Mission duration | 34.2 s | 35.9 s |
| Mean waypoint error | 0.0765 m | 0.078 m |

### Evidence

- `results/preliminary/` — Initial SLAM maps and navigation experiment.
- `results/integrated/` — Integrated SLAM map, mission CSV and execution log.

Three supplementary video demonstrations were also recorded, covering interactive LiDAR, occupancy-grid reconstruction and integrated autonomous navigation.

### Limitations

The integrated experiment uses a lightweight planar robot surrogate with idealised odometry. It demonstrates functional software integration but does not establish physical JetHexa performance, Gazebo physics validation, independent localisation accuracy or automatic obstacle replanning.

Physical validation and further navigation improvements are planned for GP2.
