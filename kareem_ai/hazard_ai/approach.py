"""The scripted SIMULATED approach used by frame_player_node. numpy only, no ROS.

Hot target (150 C, 10 cm) at 3.0 ... 0.5 m, then warm target (45 C, 20 cm) at the
same distances, then it repeats. The temperatures are typed in (virtual_thermal.TARGETS).
"""
import numpy as np

from virtual_thermal import TARGETS, VirtualThermal

DISTANCES_M = (3.0, 2.5, 2.0, 1.5, 1.0, 0.8, 0.5)
TARGET_ORDER = ("hot", "warm")
STEPS = [(t, d) for t in TARGET_ORDER for d in DISTANCES_M]     # one full loop


class ScriptedFrames(VirtualThermal):
    """VirtualThermal's picture maker without loading a model (the detector node decides).
    Skipping the model load also lets it run from an installed ROS package."""

    def __init__(self, lens="BAA", seed=None):
        self.lens, self.model = lens, None
        self.rng = np.random.RandomState(seed)


def describe(target, distance_m):
    temp_c, size_cm = TARGETS[target]
    return "{} target {:.0f} C, {:.0f} cm, at {:.1f} m".format(target, temp_c, size_cm, distance_m)
