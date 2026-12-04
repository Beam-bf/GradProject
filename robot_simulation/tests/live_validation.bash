#!/usr/bin/env bash
# Run from the repository root with Jazzy and the built overlay sourced.
set -eo pipefail
backend=${1:-fallback}
output=${2:-evidence/gp1-validation}
mkdir -p "$output"
output="$(cd "$output" && pwd)"
first_domain=${ROS_DOMAIN_ID:-61}
phase=0
export PYTHONUNBUFFERED=1
sim_time=false
if [[ "$backend" == gazebo ]]; then sim_time=true; fi
pids=()
cleanup() {
  local pid
  for pid in "${pids[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  if (( ${#pids[@]} )); then sleep 1; fi
  for pid in "${pids[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
  pids=()
}
trap cleanup EXIT
start_sim() {
  local scenario=$1 name=$2
  export ROS_DOMAIN_ID=$((first_domain + phase))
  phase=$((phase + 1))
  GZ_PARTITION="hazardscout_${BASHPID}_${name}" setsid ros2 launch hazardscout_sim simulation.launch.py backend:="$backend" \
    render:=headless scenario:="$scenario" >"$output/$name.log" 2>&1 &
  pids+=("$!")
}
wait_log() {
  local path=$1 pattern=$2 end=$((SECONDS + $3))
  while (( SECONDS < end )); do
    if grep -Fq "$pattern" "$path"; then return; fi
    sleep 0.5
  done
  cat "$path"
  return 1
}
run_controller() {
  local name=$1 expected=$2 run_home
  run_home="$(mktemp -d "$output/home.XXXXXX")"
  HOME="$run_home" setsid python3 navigation/ros2_simulation/waypoint_navigation.py \
    --ros-args -p use_sim_time:="$sim_time" >"$output/$name.log" 2>&1 &
  local controller_pid=$!
  pids+=("$controller_pid")
  local result="$run_home/HazardScout/evidence/dec03/mission_results.csv"
  if ! wait_log "$output/$name.log" "$expected" 105; then
    if [[ -f "$result" ]]; then
      cp "$result" "$output/$name.csv"
      cat "$output/$name.csv"
    fi
    timeout 5 ros2 topic echo /odom nav_msgs/msg/Odometry --once --field pose.pose || true
    for log in "$output/${name}_simulator.log" "$output/slam.log"; do
      if [[ -f "$log" ]]; then tail -n 45 "$log"; fi
    done
    return 1
  fi
  cp "$result" "$output/$name.csv"
  cat "$output/$name.log" "$output/$name.csv"
}
start_sim normal smoke_simulator
timeout 65 python3 robot_simulation/tests/ros_smoke.py | tee "$output/ros_smoke.log"
cleanup

start_sim normal mission_simulator
setsid ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$(pwd)/navigation/ros2_simulation/slam_params.yaml" \
  use_sim_time:="$sim_time" >"$output/slam.log" 2>&1 &
pids+=("$!")
timeout 55 ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --field info.width \
  --qos-durability transient_local >"$output/map_width.txt"
run_controller mission 'MISSION COMPLETE'
test "$(grep -c SUCCESS "$output/mission.csv")" -eq 4
timeout 25 ros2 run nav2_map_server map_saver_cli -f "$output/inspection_map" --ros-args \
  -p use_sim_time:="$sim_time" -p save_map_timeout:=12.0 | tee "$output/map_saver.log"
test -s "$output/inspection_map.yaml"
test -s "$output/inspection_map.pgm"
cleanup

if [[ "$backend" == fallback ]]; then
  start_sim blocked blocked_simulator
  run_controller blocked 'Mission stopped: route blocked'
  test "$(grep -c FAILED "$output/blocked.csv")" -eq 1
fi
