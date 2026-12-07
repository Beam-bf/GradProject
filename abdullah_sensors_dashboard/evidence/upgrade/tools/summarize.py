"""Conventional medians and nearest-rank p95 from measured event-UUID rows."""
import json
import math
from pathlib import Path
from statistics import median
import sys


def summary(rows, field):
    values = sorted(row[field] for row in rows if row[field] is not None)
    if not values:
        return {"n": 0}
    return dict(n=len(values), min=values[0], median=median(values),
                p95_nearest_rank=values[math.ceil(.95 * len(values)) - 1], max=values[-1])


p = Path(sys.argv[1])
raw = json.loads(p.read_text())
data = {"method": "Actual synthetic input generation/classification start (same host, ROS 2 Jazzy) to independently observed Chromium DOM row with exact event UUID",
        "poll_cadence_ms": 250, "browser": "Chrome Headless Shell 142.0.7444.175",
        "assertions_passed": raw["passed"], "mobile_dimensions": raw["dimensions"],
        "clock_best": raw["clock_best"], "browser_errors": raw["errors"], "measurements": {}}
for kind in ("thermal", "gas"):
    rows = [x for x in raw["matched_rows"] if x["path"] == kind]
    confirmed = [x for x in rows if x["decision"] == "HAZARD"]
    data["measurements"][kind] = {
        "all_input_to_dom_ms": summary(rows, "input_to_dom_ms"),
        "all_input_to_double_raf_ms": summary(rows, "input_to_double_raf_ms"),
        "hazard_input_to_dom_ms": summary(confirmed, "input_to_dom_ms"),
        "hazard_input_to_double_raf_ms": summary(confirmed, "input_to_double_raf_ms"),
        "first_high_to_hazard_dom_ms": summary(confirmed, "first_high_to_dom_ms"),
    }
out = p.with_name("latency-summary.json")
out.write_text(json.dumps(data, indent=2) + "\n")
print(json.dumps(data, indent=2))
