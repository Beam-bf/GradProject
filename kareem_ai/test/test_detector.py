"""Detector tests. No ROS, no pytest needed:  python3 test/test_detector.py   (from kareem_ai/)
pytest also works if installed:  python3 -m pytest test
All heat pictures are SIMULATED."""
import json
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

import numpy as np
from hazard_event import check, to_json
from hazard_ai.approach import STEPS, ScriptedFrames
from hazard_ai.detector import CONFIRM_M, Detector, RangeHolder, image_to_frame, to_event

DET = Detector()


def decisions(target, dist_m, given_m="same", n=20, lens="BAA"):
    """n decisions for fresh pictures of target at dist_m. given_m = distance passed to the detector."""
    frames = ScriptedFrames(lens, seed=7)
    given = dist_m if given_m == "same" else given_m
    return [DET.decide(frames.frame(target, dist_m), given)["decision"] for _ in range(n)]


def test_hot_close_with_distance_is_hazard():
    assert set(decisions("hot", 0.8)) == {"HAZARD"}


def test_hot_far_is_move_closer():
    assert set(decisions("hot", 2.0)) == {"MOVE_CLOSER"}


def test_hot_without_distance_is_move_closer():
    assert set(decisions("hot", 0.8, given_m=None)) == {"MOVE_CLOSER"}


def test_bad_distance_counts_as_unknown():
    for bad in (float("nan"), float("inf"), -1.0, "abc", True, 0.1, 50.0):   # 0.1, 50: outside 0.4-3.5 m
        assert set(decisions("hot", 0.8, given_m=bad, n=3)) == {"MOVE_CLOSER"}


def test_warm_is_safe():
    assert set(decisions("warm", 0.8)) == {"SAFE"}


def test_wrong_shape_is_no_reading():
    for f in (np.full((32, 24), 23.0), np.full((24, 31), 23.0), None, "text"):
        r = DET.decide(f, 0.8)
        assert r["decision"] == "NO_READING" and r["probability"] is None


def test_mostly_missing_frame_is_no_reading():
    f = np.full((24, 32), np.nan)
    f[0, :5] = 23.0
    assert DET.decide(f, 0.8)["decision"] == "NO_READING"


def test_event_from_decision_is_valid():
    frames = ScriptedFrames("BAA", seed=7)
    for target, d, given in (("hot", 0.8, 0.8), ("hot", 2.0, 2.0), ("warm", 0.8, None)):
        e = to_event(DET.decide(frames.frame(target, d), given), simulated=True, note="test")
        assert check(json.loads(to_json(e))) == []
    e = to_event(DET.decide(None, None))
    assert check(json.loads(to_json(e))) == [] and e["decision"] == "NO_READING"


def test_scripted_approach_never_hazard_beyond_1m():
    for lens in ("BAA", "BAB"):
        frames = ScriptedFrames(lens, seed=3)
        for _ in range(3):                                   # three full loops
            for target, d in STEPS:
                r = DET.decide(frames.frame(target, d), d)
                if d > CONFIRM_M:
                    assert r["decision"] != "HAZARD", (lens, target, d)


def test_warm_flagged_far_cleared_close():
    """Pins the demo behaviour: the warm target is MOVE_CLOSER far away and SAFE when close."""
    for d in (3.0, 2.5, 2.0, 1.5):
        assert set(decisions("warm", d)) == {"MOVE_CLOSER"}, d
    for d in (1.0, 0.8, 0.5):
        assert set(decisions("warm", d)) == {"SAFE"}, d


def test_image_to_frame_decodes_and_rejects():
    f = np.arange(24 * 32, dtype=np.float32).reshape(24, 32)
    for big in (0, 1):
        data = f.astype(">f4" if big else "<f4").tobytes()
        assert np.array_equal(image_to_frame("32FC1", 24, 32, 128, big, data), f)
    good = f.astype("<f4").tobytes()
    assert image_to_frame("16UC1", 24, 32, 128, 0, good) is None        # wrong encoding
    assert image_to_frame("32FC1", 32, 24, 96, 0, good) is None         # wrong size
    assert image_to_frame("32FC1", 24, 32, 132, 0, good) is None        # wrong step
    assert image_to_frame("32FC1", 24, 32, 128, 0, good[:-4]) is None   # short data


def test_range_holder_freshness():
    h = RangeHolder(max_age_s=0.2)
    assert h.take(1.0) is None                       # nothing yet
    h.put(0.8, 1.0)
    assert h.take(1.1) == 0.8                        # fresh
    assert h.take(1.1) is None                       # used once only
    h.put(0.8, 1.0)
    assert h.take(1.5) is None                       # too old
    for bad in (float("nan"), float("inf"), 0.1, 50.0):
        h.put(bad, 1.0)
        assert h.take(1.05) is None


def test_previous_step_range_never_gives_far_hazard():
    """Each picture arrives BEFORE its own range (worst order), at 2 Hz.
    The held range is then the previous step's, 0.5 s old, so it must be ignored."""
    for lens in ("BAA", "BAB"):
        frames, h = ScriptedFrames(lens, seed=5), RangeHolder()
        t = 0.0
        for _ in range(3):
            for target, d in STEPS:
                r = DET.decide(frames.frame(target, d), h.take(t))
                if d > CONFIRM_M:
                    assert r["decision"] != "HAZARD", (lens, target, d)
                h.put(d, t + 0.01)                   # this step's range arrives late
                t += 0.5


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_")]
    for n, f in tests:
        f()
        print("ok", n)
    print("{} passed".format(len(tests)))
