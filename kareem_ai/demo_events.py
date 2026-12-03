"""Prints one simulated event per line. No ROS needed.
  python3 demo_events.py > example_events.jsonl"""
from hazard_event import make_event, to_json
from virtual_thermal import VirtualThermal

vt = VirtualThermal("BAB", seed=3)
for target in ("hot", "warm"):
    for d in (2.0, 1.0, 0.2):
        r = vt.check(target, d)
        print(to_json(make_event("thermal", r["decision"], simulated=True, model="forest_v3",
                                 probability=r["probability"] and round(r["probability"], 3),
                                 max_temp_c=r["max_c"] and round(r["max_c"], 1), distance_m=d,
                                 note="pretend {} target".format(target))))
