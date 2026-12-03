#!/usr/bin/env bash
# Everyone runs this and posts the RESULT line in the group:  bash setup/check_setup.sh
# 1) tools present  2) headless Gazebo + Nav2 TB3 sim: /scan and /odom have data, and the robot moves on /cmd_vel.
if [ ! -f /opt/ros/jazzy/setup.bash ]; then echo "FAIL: ROS 2 Jazzy not installed"; exit 1; fi
source /opt/ros/jazzy/setup.bash
pass=0; fail=0
ok()  { echo "PASS: $1"; pass=$((pass+1)); }
bad() { echo "FAIL: $1"; fail=$((fail+1)); }
. /etc/os-release; [ "${VERSION_ID:-}" = "24.04" ] && ok "Ubuntu 24.04" || bad "Ubuntu is ${PRETTY_NAME:-unknown}"
[ "${ROS_DISTRO:-}" = "jazzy" ] && ok "ROS 2 Jazzy" || bad "ROS_DISTRO=${ROS_DISTRO:-none}"
for p in ros_gz_sim nav2_bringup nav2_minimal_tb3_sim slam_toolbox; do
  ros2 pkg prefix "$p" >/dev/null 2>&1 && ok "package $p" || bad "package $p missing"
done
gz sim --versions >/dev/null 2>&1 && ok "Gazebo $(gz sim --versions 2>/dev/null | head -1)" || bad "gz sim not found"
python3 -c "import numpy" 2>/dev/null && ok "python3 numpy" || bad "python3 numpy missing"

if ros2 topic list 2>/dev/null | grep -qx /scan; then
  echo "A simulator is already running. Close it (or reboot) and run this again."; exit 1
fi
echo "Starting the headless simulator test (up to 4 minutes, please wait)..."
LOG=$(mktemp)
setsid ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=False >"$LOG" 2>&1 &
PID=$!
stop_sim() { kill -INT -- -"$PID" 2>/dev/null; sleep 5; kill -KILL -- -"$PID" 2>/dev/null; }
trap 'stop_sim' EXIT INT TERM
got() { timeout 5 ros2 topic echo --once "$1" --field "$2" 2>/dev/null; }
for t in /scan /odom; do
  seen=no
  for _ in $(seq 1 36); do got "$t" header.frame_id >/dev/null && { seen=yes; break; }; sleep 2; done
  [ "$seen" = yes ] && ok "$t has data" || bad "$t has no data"
done
ros2 topic list 2>/dev/null | grep -qx /cmd_vel && ok "topic /cmd_vel" || bad "topic /cmd_vel not seen"
timeout 6 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}" >/dev/null 2>&1 &
moved=no
for _ in $(seq 1 5); do
  v=$(got /odom twist.twist.linear.x | head -1)
  awk -v v="${v:-0}" 'BEGIN{exit !(v > 0.02)}' && { moved=yes; break; }
done
wait 2>/dev/null
[ "$moved" = yes ] && ok "robot moves on /cmd_vel" || bad "robot did not move on /cmd_vel"
echo "Simulator log: $LOG"
echo "RESULT: $pass passed, $fail failed"
echo "Next (needs a screen): ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False"
