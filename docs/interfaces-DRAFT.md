# HazardScout GP1 shared interfaces (DRAFT 0.1)

Status: draft from Beamlak's setup message (1 Dec). Owners confirm their part, then we remove DRAFT.

## Common setup

| Item | Agreed |
|---|---|
| OS | Ubuntu 24.04 (VM is fine) |
| ROS | ROS 2 Jazzy |
| Simulator | Gazebo Harmonic (`ros_gz`), subject to `setup/check_setup.sh` passing on every computer |
| Navigation | Nav2, SLAM Toolbox |
| Code | one GitHub repo, one folder per person's module |

Install: `bash setup/install_jazzy.sh`. Check: `bash setup/check_setup.sh` and post the RESULT line.

## Robot and navigation (Kidus and Beamlak to confirm)

| Topic | Type | Publisher | Notes |
|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | simulated LiDAR | frame `base_scan` in the Nav2 TB3 sim |
| `/odom` | `nav_msgs/msg/Odometry` | simulated robot | `odom` -> `base_footprint` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2 or teleop | plain Twist (Jazzy default) |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM Toolbox | |
| TF | `map -> odom -> base_footprint -> base_link` | AMCL (or SLAM Toolbox with `slam:=True`), robot | our own robot model may differ |

## Hazard detection and reporting (Kareem and Abdullah)

| Topic | Type | Publisher | Notes |
|---|---|---|---|
| `/hazard_event` | `std_msgs/msg/String`, one JSON object | Kareem `hazard_ai` (thermal), Abdullah (gas, to confirm) | format 0.1 below |
| `/thermal/image` | `sensor_msgs/msg/Image`, `32FC1`, 24 x 32, deg C | Kareem (`thermal_node` or `frame_player`) | `thermal_node`: for display only. Lightweight run: input to `hazard_detector` (wrong size or encoding gives a NO_READING event) |
| `/thermal/range` | `std_msgs/msg/Float32`, metres | Kareem `frame_player` (later: a real range source) | distance to the hottest target, optional. No time stamp, so `hazard_detector` pairs it by arrival: each reading is used once, only when at most 0.2 s old (`range_max_age_s`) and 0.4 to 3.5 m. Without it, a flagged target gives MOVE_CLOSER, never HAZARD. A stamped `sensor_msgs/Range` would be safer (team decision) |
| `/thermal/sources` | `visualization_msgs/msg/MarkerArray` | Kareem | typed-in hot spots, for RViz |

Event format 0.1: see `kareem_ai/README.md` and `kareem_ai/hazard_event.py` (has a `check()` function).
`simulated` is `true` while heat is simulated; the dashboard must show this. `robot_pose` is where the
robot was, in `frame_id` (normally `map`), not where the hazard is. `source` says who sent it.

Open questions for Abdullah: same topic for gas events, and where does the gas reading go (a new field)? Show SAFE events or only alarms? Rate (now 2 per second)?

## Known limits

- Heat is SIMULATED (typed-in hot spots). The MLX90640 arrives next semester.
- The real JetHexa runs ROS 1 Melodic on Ubuntu 18.04, so this ROS 2 code targets simulation only (not yet run inside ROS 2), unless the team adds a bridge or migrates the robot.
