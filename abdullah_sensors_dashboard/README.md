# HazardScout GP1: Abdullah's sensors and dashboard

Scope: simulated thermal and gas input, event classification and time-stamped logging, and a loopback web dashboard. No edits to robot control, navigation, SLAM, or Kareem's thermal classifier. The physical sensor lab check is **not performed** by this module.

## Team environment

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Python, Nav2, and SLAM Toolbox. The repository's `setup/install_jazzy.sh` and `setup/check_setup.sh` set up and verify the full team environment on Ubuntu. PR #1's own waypoint demo is not a Nav2-driven mission even though Nav2 is part of the team stack. This dashboard is read-only with respect to robot control and doesn't publish `/cmd_vel`.

### Standalone dashboard replay (no ROS needed)

From the repo root:

```bash
python3 abdullah_sensors_dashboard/dashboard.py --replay
```

Open http://127.0.0.1:8765 on the machine running the command. The demo replays Kareem's supplied thermal events and generates five gas-state events. The gas positions in replay are labeled fixtures, not measurements. `/events.json` returns the newest 100 entries, while SQLite persists the full log by default at `evidence/abdullah_dashboard/events.sqlite3`. Use `--log` to choose a different file.

### Live event flow on ROS 2 Jazzy

From the repo root, build the teammate dependency as-is:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths kareem_ai --packages-select hazard_ai
source install/setup.bash
export ROS_DOMAIN_ID=77
ros2 run hazard_ai hazard_detector
```

In a second terminal, from the same repo and ROS domain:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=77
python3 abdullah_sensors_dashboard/ros_bridge.py --demo-inputs --thermal-input
```

This sends synthetic 32 × 24 `32FC1` Celsius frames and a fixture range of 1 m to the existing detector. Don't run its frame player or another thermal publisher at the same time. If the team's own thermal source is already running, omit `--thermal-input`. Omit both flags to use the module as a dashboard and logger only. If your simulator uses ROS simulation time, align clocks across the detector, dashboard bridge, and the corresponding simulator/SLAM launch for that ROS domain.

Both the teammate thermal detector and this module's gas producer publish the draft 0.1 `/hazard_event` JSON on `std_msgs/msg/String`. Gas values are unitless 0–1 demo inputs, **not ppm**. The demo rule flags a first high reading for checking, two consecutive high readings as HAZARD, a low reading as SAFE, and invalid/missing input as NO_READING. The index stays in the note so no unapproved event schema field is added. Gas state transitions and all valid upstream thermal events are logged; duplicate event IDs are ignored. Simulated gas events can carry the robot pose from `map → base_link` when available; otherwise pose is null. The dashboard does not invent a missing location.

### Checks

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s abdullah_sensors_dashboard -v
```

The dashboard is intentionally bound to loopback and isn't intended for deployment as a public service. None of the synthetic signals, thresholds, or playback poses establish physical accuracy or operation as a safety alarm.

To verify the ROS event-to-dashboard path without a simulator or another publisher running:

```bash
bash abdullah_sensors_dashboard/smoke_ros.sh
```

The smoke test starts the detector and dashboard in an isolated local ROS domain, verifies both sensor types at the HTTP endpoint and writes a JSON result and logs. This does not verify robot movement, Gazebo rendering, Nav2 or physical sensors.

## Final report and handoff

See the [final handoff](evidence/final/TEAM-HANDOFF.md) for the report section, dashboard screenshots, validation logs, and the fallback inspection mission runbook. Source ROS 2 Jazzy before running the unit suite if you want to include the three ROS-specific pose checks.

## Integrated map and pose-coupled thermal mode

Use `--integrated --demo-inputs` alongside Kareem's single `thermal_node`; this mode rejects the legacy `--thermal-input` flag. The dashboard displays the occupancy map, a fresh robot pose, live plan or explicitly labelled saved route/travelled trail, map-scoped confirmed **robot observation** positions, and data-source health. Existing SQLite event logs and the standalone/legacy demo still work. See the [team interface and reproduction steps](evidence/upgrade/TEAM-INTERFACE.md) and [new verification evidence](evidence/upgrade/RESULTS.md).
