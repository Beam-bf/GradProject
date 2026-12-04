# GP1 verification results

## Live ROS 2 Jazzy on hosted Ubuntu 24.04

| Check | Lightweight fallback |
| --- | --- |
| ROS graph and TF | Reliable scan and odometry, one publisher for each, correct spawn and transform chain |
| Motion and stops | Forward, explicit stop, measured turn, command timeout and sustained reverse wall stop passed |
| Clear mission | 4/4 waypoints, 34.2 s, 0.0767 m mean reported waypoint error |
| SLAM Toolbox | Exported 101 × 101 occupancy grid at 0.05 m per cell |
| Blocked mission | Expected route-blocked error on waypoint 1. Logged at (1.000, 1.000) m with a 4.8 s waypoint time. |

[Passing fallback job, including map PGM/YAML, CSVs and logs](https://github.com/KidusEyob20/GradProject/actions/runs/47354744940/artifacts/15851826699)

## Gazebo Harmonic

- Reliable scan, odometry and TF, forward motion, explicit stop, turning, command watchdog and the reverse wall-stop test all passed.
- The clear mission reached 4/4 waypoints in 35.2 s with pose-derived odometry. Mean reported final waypoint error was 0.0765 m.
- SLAM Toolbox exported a 115 × 163 occupancy grid at 0.05 m per cell. Its visible distortion makes the fallback map the clearer GP1 presentation sample.
- The first run timed out on waypoint 1 while SLAM logged clock jumps. Separate ROS domains, Gazebo transport partitions and process groups resolved that interference. The intentionally blocked-course mission is exercised on the lightweight backend.

[Passing Gazebo job, including map PGM/YAML, waypoint CSV and logs](https://github.com/KidusEyob20/GradProject/actions/runs/47356645259/artifacts/15852268111)

## Offline regression replay

The deterministic replay uses the original Beamlak controller from commit 417796e4968abdc67c5c55df110afcfc5ccc3071 and the simulator’s motion, collision and ray-casting functions. The original [clear mission](normal_mission.csv), [blocked mission](blocked_mission.csv), and [terminal record](offline_terminal.log) are preserved as baseline evidence. After moving the test obstacle closer, the hosted offline replay reported 0.257 m LiDAR clearance on the blocked course, about 0.047 m beyond the footprint. The standalone reverse-guard test stopped 0.372 m from the wall, about 0.162 m beyond the footprint.
