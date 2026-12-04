# HazardScout GP1 simulation

This ROS 2 Jazzy package supplies a 5 × 5 m inspection room and a differential-drive surrogate for Hiwonder JetHexa. The Gazebo Harmonic model has two driven wheels, a rear caster, collision geometry and a simulated 360° LiDAR. The lightweight ROS backend uses the same SDF walls, obstacles and spawn pose with a circular footprint and ideal odometry. Both are software-integration surrogates. JetHexa gait dynamics, sensors and hardware validation are GP2 work.

## Preflight on Kidus's Windows laptop

Run these commands in an ordinary Windows PowerShell session:

```powershell
wsl --list --verbose
Get-PSDrive -PSProvider FileSystem | Select-Object Name,Free
Get-CimInstance Win32_ComputerSystem | Select-Object TotalPhysicalMemory
Get-CimInstance Win32_VideoController | Select-Object Name,DriverVersion
```

Open the installed Ubuntu 24.04 distro by its listed name. Inside Ubuntu:

```bash
cat /etc/os-release
free -h
df -h "$HOME" /
uname -m
test -f /opt/ros/jazzy/setup.bash && echo 'Jazzy is installed'
command -v gz && gz sim --versions
command -v glxinfo && glxinfo -B
printf 'DISPLAY=%s WAYLAND_DISPLAY=%s\n' "${DISPLAY:-}" "${WAYLAND_DISPLAY:-}"
```

While developing the package, Windows reported Intel Iris Xe graphics, approximately 16 GiB available to the host process, and approximately 1.4 GiB free on C: and 78 GiB on D:. The session received an access-denied error from WSL, so the installed distro, Linux storage and GPU acceleration could not be verified. Keep the WSL disk on a volume with ample free space before installing Gazebo. If the OpenGL renderer shows only software rendering or Gazebo fails to publish scans, use the fallback for the first integration run.

If Ubuntu 24.04 is missing, see [Microsoft's WSL setup instructions](https://learn.microsoft.com/windows/wsl/install). Use the distro listed by `wsl --list --online`. If Jazzy is missing, follow the [ROS Jazzy Ubuntu deb instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) through installation of `ros-jazzy-ros-base`. Then install the remaining packages inside Ubuntu:

```bash
sudo apt update
sudo apt install python3-colcon-common-extensions ros-jazzy-slam-toolbox ros-jazzy-rviz2 ros-jazzy-nav2-map-server
# Optional, after the storage and graphics preflight. Jazzy pairs with Harmonic.
sudo apt install ros-jazzy-ros-gz mesa-utils
```

[Gazebo setup for ROS 2 Jazzy](https://gazebosim.org/docs/harmonic/ros_installation/)

## Build and launch

From the repository checkout containing `navigation/` and `robot_simulation/`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths robot_simulation --packages-select hazardscout_sim
source install/setup.bash

# Choose one backend per ROS domain.
ros2 launch hazardscout_sim simulation.launch.py backend:=fallback
# Or use Gazebo Harmonic:
ros2 launch hazardscout_sim simulation.launch.py backend:=gazebo
# Gazebo without GUI, with EGL/Ogre2 LiDAR rendering:
ros2 launch hazardscout_sim simulation.launch.py backend:=gazebo render:=headless
```

The fallback needs no Gazebo, graphics stack or extra Python libraries. Use RViz for its live map and scan. The Gazebo backend requires a working GPU LiDAR rendering path in either GUI or headless mode. Use an isolated ROS domain if more than one group is testing. Export the same `ROS_DOMAIN_ID` in every terminal.

## Run the end-to-end check

From the repository root with Jazzy and the built overlay sourced, run one backend at a time:

```bash
ROS_DOMAIN_ID=77 bash robot_simulation/tests/live_validation.bash fallback evidence/laptop-fallback
# With Gazebo Harmonic and headless GPU LiDAR support:
ROS_DOMAIN_ID=81 bash robot_simulation/tests/live_validation.bash gazebo evidence/laptop-gazebo
```

The runner uses consecutive ROS domains beginning at the supplied ID, captures the mission CSV and exports the SLAM map. It also runs the blocked-course check for the fallback. Stop any interactive simulator before running the script.

## Integrate Beamlak's navigation

Use the repository root as the working directory for every command. Source the same ROS underlay and overlay in each terminal. Stop Beamlak's `moving_robot.py` and `simulated_lidar.py` before starting this launch. Keep one command publisher active at a time.

| Interface | Contract |
| --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist`. Linear x and angular z only, with limits of ±0.20 m/s and ±0.80 rad/s. |
| `/scan` | Reliable `sensor_msgs/msg/LaserScan`, nominal 10 Hz, frame `laser_frame`. |
| `/odom` | Reliable `nav_msgs/msg/Odometry`, pose in `odom`, child `base_link`. Both backends start at (1.0, 1.0, 0.0) so the original waypoints still line up. |
| `/tf`, `/tf_static` | The simulator owns `odom → base_link → laser_frame`; SLAM Toolbox owns `map → odom`. |
| `/clock` | Gazebo backend only. Its sensor stamps, odometry and TF share the Gazebo clock. The fallback uses the ROS system clock. |
| `/hazardscout/stop_reason` | Reports the current drive state, including command timeout, scan loss and obstacle stops. |

The ROS bridge keeps Gazebo transport on private topic names and exposes no competing TF. The drive guard stops on stale commands (0.5 s), missing or stale sensor data, or obstacles in the projected travel path. The fallback also checks its swept footprint against room geometry. Gazebo has physics collision bodies and uses the scan to stop before contact. Its ROS odometry uses Gazebo’s simulated planar pose. Wheel-derived odometry remains available on Gazebo transport for comparison. The hosted Gazebo run saved an occupancy grid with visible distortion, so use the fallback map for the presentation when map clarity matters.

Run the ROS motion and interface checks in a second terminal while the simulator is up. Use a fresh launch for this test before starting any mission:

```bash
mkdir -p evidence/gp1
set -o pipefail
python3 robot_simulation/tests/ros_smoke.py | tee evidence/gp1/ros_smoke.log
```

Restart the simulation after the smoke test so the waypoint mission starts at (1, 1). In a second terminal use Beamlak's original SLAM Toolbox config:

```bash
export SIM_TIME=false        # Change to true for the Gazebo backend
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$(pwd)/navigation/ros2_simulation/slam_params.yaml" \
  use_sim_time:="$SIM_TIME"
```

In a third terminal wait for `/map` and check the transform chain, then start the mission. A separate temporary home directory protects Beamlak's existing CSV from being overwritten by the original controller.

```bash
export SIM_TIME=false        # Change to true for the Gazebo backend
mkdir -p evidence/gp1
ros2 topic info /scan -v
ros2 topic info /odom -v
ros2 run tf2_ros tf2_echo map laser_frame --ros-args -p use_sim_time:="$SIM_TIME"
# Stop tf2_echo with Ctrl+C after the transform appears.
RUN_HOME="$(mktemp -d)"
HOME="$RUN_HOME" python3 navigation/ros2_simulation/waypoint_navigation.py \
  --ros-args -p use_sim_time:="$SIM_TIME" | tee evidence/gp1/mission.log
# Press Ctrl+C after MISSION COMPLETE or a reported waypoint failure.
cp "$RUN_HOME/HazardScout/evidence/dec03/mission_results.csv" evidence/gp1/mission.csv
ros2 run nav2_map_server map_saver_cli -f evidence/gp1/inspection_map \
  --ros-args -p use_sim_time:="$SIM_TIME" -p save_map_timeout:=10.0
rviz2 --ros-args -p use_sim_time:="$SIM_TIME"
```

In RViz, select `map` as the Fixed Frame and add `Map` on `/map`, `LaserScan` on `/scan`, `Odometry` on `/odom`, and `TF`. Record the mission and map in the same take. Save the generated map image and YAML and the mission CSV. The `nav2_map_server` command exports the map only. The waypoint controller drives toward each target directly and stops when blocked. This launch does not use a Nav2 controller or global planner.

For an expected blocked mission, stop the normal simulator and mission, start `backend:=fallback scenario:=blocked`, and rerun the waypoint controller in a new temporary home. Save its `FAILED` CSV as `evidence/gp1/blocked_mission.csv`. The blocker is across the first leg. Use a closed course and the fresh simulator world for the separate direct-drive safety smoke test.

## Reproduce the offline evidence

```bash
PYTHONPATH=robot_simulation python3 robot_simulation/tests/offline_replay.py \
  --output evidence/offline_replay
```

See [evidence/results.md](evidence/results.md) for the live hosted run and baseline offline results. The offline harness exercises the original waypoint controller with scripted message delivery and a deterministic clock. The hosted fallback run also verified live ROS topics, TF, motion and watchdog stops, the blocked mission, and a fresh SLAM occupancy map. For the presentation, record the live RViz map and mission on the target laptop.
