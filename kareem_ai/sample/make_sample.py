"""One SIMULATED input frame and the event the detector gives for it.
  python3 sample/make_sample.py     (from kareem_ai/; needs numpy and matplotlib)
Writes input_frame.csv (24 rows x 32 columns, degrees C), input_frame.png and output_event.json.
event_id and timestamp change on every run; everything else is fixed by SEED.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from hazard_ai.approach import ScriptedFrames
from hazard_ai.detector import Detector, to_event
from virtual_thermal import TARGETS

SEED, LENS, TARGET, DIST_M = 42, "BAB", "hot", 0.8       # BAB = narrow lens (55 x 35 deg)

frame = ScriptedFrames(LENS, seed=SEED).frame(TARGET, DIST_M)
np.savetxt(os.path.join(HERE, "input_frame.csv"), frame, fmt="%.2f", delimiter=",")
frame = np.loadtxt(os.path.join(HERE, "input_frame.csv"), delimiter=",")   # decide on exactly what the CSV holds

result = Detector().decide(frame, DIST_M)
event = to_event(result, simulated=True, note="SIMULATED heat; sample frame from sample/make_sample.py")
with open(os.path.join(HERE, "output_event.json"), "w") as fh:
    json.dump(event, fh, indent=2, sort_keys=True)
    fh.write("\n")

temp_c, size_cm = TARGETS[TARGET]
fig, ax = plt.subplots(figsize=(7, 5))
im = ax.imshow(frame, cmap="inferno")
fig.colorbar(im, ax=ax, label="degrees C")
ax.set_title("SIMULATED frame: hot target {:.0f} C, {:.0f} cm, at {} m, narrow lens\n"
             "Detector decision: {} (probability {:.3f})".format(
                 temp_c, size_cm, DIST_M, result["decision"], result["probability"]), fontsize=10)
ax.set_xlabel("column (32)")
ax.set_ylabel("row (24)")
fig.tight_layout()
fig.savefig(os.path.join(HERE, "input_frame.png"), dpi=120)
print(json.dumps(event, indent=2, sort_keys=True))
