# HazardScout GP1: dashboard on the fallback mission

**Team reproduction, not a change to navigation.** Beamlak leads the combined run and reviews PR #2; Kidus starts the fallback backend; Abdullah runs the dashboard and captures events. This is the proposed run contract, not an agreement confirmed by the teammates.

## Use both PRs

PR #2 (Abdullah's sensor/dashboard module) and PR #1 (Kidus's simulator) were separate PRs against `beamlak-navigation`. If both have landed, use the combined team commit. Otherwise Beamlak can prepare a disposable local integration branch, without pushing or changing either PR:

```bash
# From a clean team-repo clone. Use a fresh integration branch.
git fetch origin refs/pull/1/head:refs/heads/gp1-kidus-test
git fetch origin refs/pull/2/head:refs/heads/gp1-abdullah-test
git switch -c gp1-combined-test gp1-kidus-test
git merge --no-edit gp1-abdullah-test
```

Record `git rev-parse HEAD` and both PR SHAs. Reviewed inputs for this run: Kidus PR #1 `d1d71ecb24f6686148d3b03183788de2e0552fea`, Abdullah PR #2 `2ae81f51822dc37b4b76e6ce935ad21c0ea613b2` (the I/O code and UI matched the local integration checkout used in the test).

## Test contract

| Item | Value |
| --- | --- |
| Runtime | Ubuntu 24.04 with ROS 2 Jazzy; use fallback (not Gazebo) for this test |
| Domain | `ROS_DOMAIN_ID=79` if free; set the same value for all nodes. `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` only when all nodes share the same host. |
| Events | `/hazard_event` is `std_msgs/msg/String`; each message contains a single version 0.1 JSON object |
| Event owners | `hazard_detector` is the only thermal-event producer; the dashboard bridge publishes synthetic gas events and subscribes to both. |
| Thermal input owners | In this run the bridge alone supplies `/thermal/image` and `/thermal/range`; do not start Kareem's frame player, another detector, thermal publisher or replay. If the team uses another live input source, omit `--thermal-input` from the bridge and confirm that only one input producer remains. |
| Clock | `use_sim_time:=false`; fallback and Nav/SLAM use ROS system time; event producer and SQLite receipt stamps use the same host's UTC wall clock. |
| Position | SLAM Toolbox supplies `map → odom`; Kidus's backend supplies `odom → base_link`. The gas bridge samples the latest `map → base_link` transform. XYZ notation here is planar `x`, `y` in m plus `yaw` in rad, not a source location. Thermal detector events have `robot_pose: null`. A missing transform also yields null. |

## Run in separate terminals

Source `/opt/ros/jazzy/setup.bash` from a clean shell and build:

```bash
colcon build --base-paths robot_simulation kareem_ai --packages-select hazardscout_sim hazard_ai
```

In every terminal, from the repo root, source underlay and `install/setup.bash`, then export the chosen domain.

1. Kidus: `ros2 launch hazardscout_sim simulation.launch.py backend:=fallback`
2. Beamlak: `ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$(pwd)/navigation/ros2_simulation/slam_params.yaml" use_sim_time:=false`
3. Abdullah: `ros2 run hazard_ai hazard_detector --ros-args -p use_sim_time:=false`
4. Abdullah: `python3 abdullah_sensors_dashboard/ros_bridge.py --demo-inputs --thermal-input --log /tmp/hazardscout-mission.sqlite3 --ros-args -p use_sim_time:=false`. Open `http://127.0.0.1:8765`. Choose a fresh SQLite filename for each run.
5. Beamlak: wait for `/map` and `ros2 run tf2_ros tf2_echo map base_link`. Start `HOME="$(mktemp -d)" python3 navigation/ros2_simulation/waypoint_navigation.py --ros-args -p use_sim_time:=false`, and collect the waypoint CSV from that temporary home. As a convenience for evidence collection, assign the temporary directory to a shell variable before launching the controller.

Confirm the dashboard logs both simulated sources while the robot moves. Save `/events.json`, SQLite, dashboard screenshots, and mission CSV/log, and if possible capture odometry alongside UTC events. A route-completion and event-observation result in this setup is evidence for fallback software integration only. It does not establish full Gazebo, Nav2, physical sensors, physical navigation, or actual hazard localization.
