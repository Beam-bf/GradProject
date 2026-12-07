#!/usr/bin/env bash
set -eo pipefail
repo="$(cd "$(dirname "$0")/../../../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$repo/install/setup.bash"
export PYTHONPATH="$repo/kareem_ai:${PYTHONPATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-193}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
run="${1:?Specify a fresh output directory}"
if [[ -e "$run/browser-ready" || -e "$run/events.sqlite3" ]]; then echo "Choose a fresh output directory"; exit 2; fi
mkdir -p "$run"
export HAZARD_THERMAL_TRACE="$run/thermal-input.jsonl"
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 --frame-id map --child-frame-id base_link >"$run/tf.log" 2>&1 & tf=$!
python3 "$repo/abdullah_sensors_dashboard/ros_bridge.py" --integrated --demo-inputs --port 0 --log "$run/events.sqlite3" --latency-trace "$run/gas-input.jsonl" >"$run/bridge.log" 2>&1 & bridge=$!
trap 'for p in "${thermal:-}" "${bridge:-}" "${tf:-}"; do if [[ $p ]]; then kill -TERM "$p" 2>/dev/null || true; fi; done; wait || true' EXIT
for i in {1..50}; do grep -q "^Dashboard: " "$run/bridge.log" && break; kill -0 "$bridge"; sleep .2; done
sed -n 's/^Dashboard: //p' "$run/bridge.log" > "$run/url.txt"
test -s "$run/url.txt"
for i in {1..150}; do test -s "$run/browser-ready" && break; kill -0 "$bridge"; sleep .2; done
test -s "$run/browser-ready"
python3 "$repo/abdullah_sensors_dashboard/evidence/upgrade/tools/timed_thermal.py" --ros-args -p source_x:="[0.8]" -p use_scan:=false -p seed:=15 >"$run/thermal.log" 2>&1 & thermal=$!
wait "$thermal"
