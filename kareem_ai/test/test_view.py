"""No ROS, no pytest needed:  python3 test/test_view.py   (from kareem_ai/). pytest also works if installed."""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

import numpy as np
import thermal_core
from hazard_event import check, make_event, to_json
from hazard_ai.view import Source, VirtualView

MODEL = thermal_core.ForestModel(os.path.join(HERE, "model", "forest_v3.json"))
HOT = Source("hot", 0, 0, 150, 10)
WARM = Source("warm", 0, 0, 45, 40)


def at(src, x, y):
    return Source(src.name, x, y, src.temp_c, src.size_cm)


def decide(src, dist, bearing_deg=0.0, scan=None, n=15, lens="BAA"):
    b = math.radians(bearing_deg)
    v = VirtualView(MODEL, lens, seed=1)
    s = at(src, dist * math.cos(b), dist * math.sin(b))
    return [v.look((0.0, 0.0, 0.0), [s], scan)["decision"] for _ in range(n)]


def share(ds, d):
    return ds.count(d) / float(len(ds))


def test_hot_close_is_hazard():
    assert share(decide(HOT, 0.8), "HAZARD") >= 0.9


def test_hot_far_is_move_closer():
    assert share(decide(HOT, 2.0), "MOVE_CLOSER") >= 0.9


def test_nothing_in_view_is_safe():
    assert share(decide(HOT, 0.8, bearing_deg=180), "SAFE") >= 0.9


def test_warm_radiator_is_safe():
    assert share(decide(WARM, 1.5), "SAFE") >= 0.8


def test_out_of_range_not_seen():
    v = VirtualView(MODEL, seed=1)
    assert v.visible((0, 0, 0), [at(HOT, 4.0, 0)]) == []


def test_left_spot_shows_on_left_columns():
    v = VirtualView(MODEL, seed=1)
    r = v.look((0, 0, 0), [at(HOT, 0.8 * math.cos(0.6), 0.8 * math.sin(0.6))])
    col = int(np.argmax(r["image"].max(axis=0)))
    assert col < 12


def test_robot_pose_and_heading_used():
    v = VirtualView(MODEL, seed=1)
    s = at(HOT, 5.0, 5.8)                     # 0.8 m straight ahead of a robot at (5, 5) facing +y
    assert v.visible((5.0, 5.0, math.pi / 2), [s])
    assert not v.visible((5.0, 5.0, -math.pi / 2), [s])


def scan_wall(at_m):
    n = 360
    return dict(angle_min=-math.pi, angle_increment=2 * math.pi / n, range_min=0.1, range_max=12.0,
                ranges=[at_m] * n)


def test_wall_in_scan_hides_spot():
    assert share(decide(HOT, 2.0, scan=scan_wall(0.6)), "SAFE") >= 0.9


def test_wall_behind_spot_does_not_hide_it():
    assert share(decide(HOT, 0.8, scan=scan_wall(3.0)), "HAZARD") >= 0.9


def test_event_is_valid_json():
    v = VirtualView(MODEL, seed=1)
    r = v.look((1.0, 2.0, 0.3), [at(HOT, 1.8, 2.2)])
    e = make_event("thermal", r["decision"], True, probability=round(r["probability"], 3),
                   max_temp_c=round(r["max_temp_c"], 1), distance_m=round(r["distance_m"], 2),
                   robot_pose=dict(x=1.0, y=2.0, yaw=0.3), model="forest_v3", frame_id="odom")
    assert check(json.loads(to_json(e))) == []
    assert json.loads(to_json(e))["frame_id"] == "odom"


def sector_scan(n, angle_min, wall_at_deg, wall_m=0.6, far=8.0, width_deg=6):
    inc = 2 * math.pi / n
    rs = []
    for i in range(n):
        a = math.degrees(math.atan2(math.sin(angle_min + i * inc), math.cos(angle_min + i * inc)))
        diff = abs((a - wall_at_deg + 180) % 360 - 180)
        rs.append(wall_m if diff <= width_deg / 2.0 else far)
    return dict(angle_min=angle_min, angle_increment=inc, range_min=0.1, range_max=12.0, ranges=rs)


def test_scan_direction_and_seam():
    v = VirtualView(MODEL, seed=1)
    for angle_min, n in ((-math.pi, 360), (0.0, 360)):          # 0.0 = TB3 LiDAR, seam straight ahead
        for bearing in (0.0, 30.0, -30.0):
            b = math.radians(bearing)
            s = at(HOT, 2.0 * math.cos(b), 2.0 * math.sin(b))
            assert not v.visible((0, 0, 0), [s], sector_scan(n, angle_min, bearing))
            assert v.visible((0, 0, 0), [s], sector_scan(n, angle_min, -bearing + 90))


def test_laser_mounted_backwards():
    v = VirtualView(MODEL, laser_yaw=math.pi, seed=1)
    s = at(HOT, 2.0, 0.0)
    assert not v.visible((0, 0, 0), [s], sector_scan(360, -math.pi, 180.0))   # laser's 180 deg = robot's front
    assert v.visible((0, 0, 0), [s], sector_scan(360, -math.pi, 0.0))


def test_warm_object_close_does_not_confirm_far_hot_spot():
    v = VirtualView(MODEL, seed=1)
    srcs = [at(HOT, 3.0, 0.3), at(WARM, 0.7, -0.2)]
    ds = [v.look((0, 0, 0), srcs) for _ in range(10)]
    assert all(r["decision"] == "MOVE_CLOSER" and r["source"] == "hot" for r in ds)
    assert all(abs(r["distance_m"] - math.hypot(3.0, 0.3)) < 1e-6 for r in ds)


def test_warm_object_does_not_hide_hot_spot():
    v = VirtualView(MODEL, seed=1)
    srcs = [at(HOT, 2.0, 0.0), Source("big_warm", 1.2, 0.6, 45, 80)]
    assert all(v.look((0, 0, 0), srcs)["decision"] == "MOVE_CLOSER" for _ in range(10))


def test_even_frames_use_true_median():
    v = VirtualView(MODEL, frames=4, seed=1)
    r = v.look((0, 0, 0), [at(HOT, 0.8, 0)])
    assert r["decision"] == "HAZARD"


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_")]
    for n, f in tests:
        f()
        print("ok", n)
    print("{} passed".format(len(tests)))
