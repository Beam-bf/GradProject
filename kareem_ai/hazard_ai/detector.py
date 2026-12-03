"""One heat picture (+ optional distance) in, one decision out. numpy only, no ROS.

Decision rule (the reference rule for the ROS 2 detector node):
  picture unusable (wrong size, too many missing pixels) -> NO_READING
  model probability below the cut-off                    -> SAFE
  flagged, and distance known and at most CONFIRM_M       -> HAZARD
  flagged, but farther away or distance unknown           -> MOVE_CLOSER
A distance counts as known only when it is a finite number from MIN_M to MAX_M
(the range the model was trained on). Anything else is treated as unknown.
This rule judges ONE picture. virtual_thermal.py and view.py (the offline demos)
use the middle value of several pictures, so they flicker less near the cut-off.
The model was trained on SIMULATED pictures only.
"""
import math
import os

import numpy as np

import thermal_core
from hazard_event import make_event

CONFIRM_M = 1.0          # a flagged spot is only called HAZARD this close (metres)
MIN_M, MAX_M = 0.4, 3.5  # distance range the model was trained on (metres)
MODEL_NAME = "forest_v3"
ROWS, COLS = 24, 32


def default_model_path():
    """model/forest_v3.json beside thermal_core.py (the source folder layout)."""
    here = os.path.dirname(os.path.abspath(thermal_core.__file__))
    return os.path.join(here, "model", MODEL_NAME + ".json")


def known_distance(d):
    """d as a float when it is finite and from MIN_M to MAX_M, else None (unknown)."""
    if isinstance(d, bool):
        return None
    try:
        d = float(d)
    except (TypeError, ValueError):
        return None
    return d if math.isfinite(d) and MIN_M <= d <= MAX_M else None


def image_to_frame(encoding, height, width, step, is_bigendian, data):
    """Fields of a sensor_msgs/Image -> 24 x 32 numpy array, or None when size or encoding is wrong."""
    if encoding != "32FC1" or height != ROWS or width != COLS:
        return None
    if step != COLS * 4 or len(data) != ROWS * COLS * 4:
        return None
    dtype = ">f4" if is_bigendian else "<f4"
    return np.frombuffer(bytes(data), dtype=dtype).reshape(ROWS, COLS).astype(np.float32)


class RangeHolder(object):
    """Keeps the last distance reading so it can be paired with the next picture.

    A reading is used at most once, and only when it arrived at most max_age_s
    before the picture. So a picture never gets the distance of an older step:
    with the 2 Hz player one step lasts 0.5 s, and the default 0.2 s is shorter.
    If no fresh reading is there, the distance is unknown (MOVE_CLOSER, the safe side).
    """

    def __init__(self, max_age_s=0.2):
        self.max_age_s = float(max_age_s)
        self.value, self.t_s = None, None

    def put(self, value, t_s):
        self.value, self.t_s = value, t_s

    def take(self, now_s):
        value, t_s = self.value, self.t_s
        self.value, self.t_s = None, None                 # use each reading once
        if t_s is None or not (0.0 <= now_s - t_s <= self.max_age_s):
            return None
        return known_distance(value)


class Detector(object):
    def __init__(self, model_path=None):
        self.model = thermal_core.ForestModel(model_path or default_model_path())
        self.cutoff = self.model.cutoff

    def decide(self, frame, distance_m=None):
        """frame: 24 x 32 temperatures in degrees C. distance_m: metres to the hottest target, or None."""
        d = known_distance(distance_m)
        f, ok = thermal_core.clean_frame_v3(frame)
        if not ok:
            return dict(decision="NO_READING", probability=None, max_temp_c=None, distance_m=d)
        p = float(self.model.hazard_probability(f))
        if p < self.cutoff:
            decision = "SAFE"
        elif d is not None and d <= CONFIRM_M:
            decision = "HAZARD"
        else:
            decision = "MOVE_CLOSER"
        return dict(decision=decision, probability=p, max_temp_c=float(f.max()), distance_m=d)


def to_event(result, simulated=True, note=""):
    """Turn a decide() result into a /hazard_event (format 0.1). robot_pose is unknown here."""
    r = lambda v, n: None if v is None else round(v, n)
    return make_event("thermal", result["decision"], simulated=simulated,
                      probability=r(result["probability"], 3), max_temp_c=r(result["max_temp_c"], 1),
                      distance_m=r(result["distance_m"], 2), robot_pose=None, model=MODEL_NAME, note=note)
