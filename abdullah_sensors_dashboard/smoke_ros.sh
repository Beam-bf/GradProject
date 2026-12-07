#!/usr/bin/env bash
# Run from an isolated ROS domain. Builds the teammate dependency without modifying it.
set -eo pipefail
module=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$module/.." && pwd)
evidence=$(mkdir -p "${1:-./evidence/abdullah_dashboard/smoke}" && cd "${1:-./evidence/abdullah_dashboard/smoke}" && pwd)
scratch=$(mktemp -d)
cleanup() {
  for pid in "${det:-}" "${dash:-}"; do
    if [[ -n "$pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
  done
  wait "${det:-}" "${dash:-}" 2>/dev/null || true
  rm -rf -- "$scratch"
}
trap cleanup EXIT
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONDONTWRITEBYTECODE=1
cd "$scratch"
colcon build --base-paths "$repo/kareem_ai" --packages-select hazard_ai > "$evidence/build.log" 2>&1 || { cat "$evidence/build.log"; exit 1; }
source install/setup.bash
ros2 run hazard_ai hazard_detector > "$evidence/detector.log" 2>&1 & det=$!
python3 "$module/ros_bridge.py" --demo-inputs --thermal-input --port 0 --log "$scratch/events.sqlite3" > "$evidence/dashboard.log" 2>&1 & dash=$!
python3 - "$evidence" <<'PY'
from datetime import datetime
import json
from pathlib import Path
import re
import sys
import time
from urllib.request import urlopen

out = Path(sys.argv[1])
gas, thermal = set(), set()
deadline = time.monotonic() + 25
while time.monotonic() < deadline:
    try:
        match = re.search(r"Dashboard: (http://127\.0\.0\.1:\d+)", (out / "dashboard.log").read_text())
        if not match:
            time.sleep(.3)
            continue
        with urlopen(match[1] + "/events.json", timeout=1) as response:
            entries = json.load(response)
    except OSError:
        time.sleep(.3)
        continue
    gas = {row["event"]["decision"] for row in entries if row["event"]["kind"] == "gas"}
    thermal = {row["event"]["decision"] for row in entries if row["event"]["kind"] == "thermal"}
    if gas == {"SAFE", "MOVE_CLOSER", "HAZARD", "NO_READING"} and {"SAFE", "HAZARD"} <= thermal:
        assert all(row["event"]["simulated"] for row in entries)
        delays = [(datetime.fromisoformat(row["received_at"]) -
                   datetime.fromisoformat(row["event"]["timestamp"])).total_seconds() for row in entries]
        report = {"event_count": len(entries), "gas_states": sorted(gas), "thermal_states": sorted(thermal),
                  "all_simulated": True, "max_event_to_database_seconds": max(delays)}
        (out / "result.json").write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2))
        break
    time.sleep(.3)
else:
    raise SystemExit(f"Missing expected states. Gas: {sorted(gas)}; thermal: {sorted(thermal)}. See logs.")
PY
