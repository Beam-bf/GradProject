"""Virtual heat camera: REAL or typed-in distance in, SIMULATED heat picture out,
then the v3 model decides. The target's temperature is typed into TARGETS below,
so this tests the decision chain. It does NOT detect real heat.

  python3 virtual_thermal.py --target hot  --distances 2.5 2 1.5 1 0.5
  python3 virtual_thermal.py --target warm --ask
  python3 virtual_thermal.py --sweep

Robot code can call VirtualThermal().check("hot", distance_m).
Needs numpy only. Written for Python 3.6+ (no new numpy random functions).
"""
import argparse
import csv
import os
import time
import numpy as np

import mlx_sim
from thermal_core import clean_frame_v3, load_model
from hazard_ai.detector import CONFIRM_M, MIN_M, MAX_M   # one home for these distances

# temperature C, width and height cm: chosen by us, fixed before the demo
TARGETS = {"hot": (150.0, 10.0), "warm": (45.0, 20.0)}
ROOM_C, NOISE_C = 23.0, 0.3
HERE = os.path.dirname(os.path.abspath(__file__))


class VirtualThermal(object):
    def __init__(self, lens="BAA", seed=None, model="v3"):
        self.lens, self.model = lens, load_model(model)
        self.rng = np.random.RandomState(seed)

    def frame(self, target, distance_m):
        temp, size = TARGETS[target]
        w, h = mlx_sim.pixel_footprint_cm(distance_m, self.lens)
        obj = dict(t=temp, h=size / h, w=size / w, flicker=0.0,
                   cy=12 + self.rng.uniform(-1, 1), cx=16 + self.rng.uniform(-1, 1))
        scene = dict(bg=np.full((24, 32), ROOM_C), noise=NOISE_C, objects=[obj])
        return clean_frame_v3(mlx_sim.render(self.rng, scene))[0]

    def check(self, target, distance_m, frames=5):
        """Middle value of 5 frames -> SAFE, MOVE_CLOSER, HAZARD or NO_READING."""
        try:
            distance_m = float("nan") if isinstance(distance_m, bool) else float(distance_m)
        except (TypeError, ValueError):
            distance_m = float("nan")
        if frames < 1:
            raise ValueError("frames must be 1 or more")
        out = dict(target=target, distance_m=distance_m, lens=self.lens, simulated_heat=True)
        if not (np.isfinite(distance_m) and MIN_M <= distance_m <= MAX_M):
            out.update(decision="NO_READING", max_c=None, probability=None, decision_ms=None)
            return out
        fs = [self.frame(target, distance_m) for _ in range(frames)]
        t0 = time.time()
        p = float(np.median([self.model.hazard_probability(f) for f in fs]))
        ms = (time.time() - t0) * 1000 / frames
        if p < self.model.cutoff:
            d = "SAFE"
        else:
            d = "HAZARD" if distance_m <= CONFIRM_M else "MOVE_CLOSER"
        out.update(decision=d, max_c=float(np.median([f.max() for f in fs])),
                   probability=p, decision_ms=ms)
        return out


def show(r):
    if r["decision"] == "NO_READING":
        print("distance must be {} to {} m".format(MIN_M, MAX_M))
    else:
        print("{:4.2f} m  simulated reading {:5.1f}C  probability {:.2f}  {:11s} ({:.1f} ms per frame)".format(
            r["distance_m"], r["max_c"], r["probability"], r["decision"], r["decision_ms"]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", choices=sorted(TARGETS), default="hot")
    ap.add_argument("--distances", type=float, nargs="+", default=[2.5, 2.0, 1.5, 1.0, 0.5])
    ap.add_argument("--ask", action="store_true", help="type distances one at a time")
    ap.add_argument("--sweep", action="store_true", help="100 checks per distance, saves a table")
    ap.add_argument("--lens", choices=["BAA", "BAB"], default="BAA")
    a = ap.parse_args()
    print("SIMULATED HEAT: target temperatures are typed in, not measured")
    if a.sweep:
        vt, rows = VirtualThermal(a.lens, seed=11), []
        for t in sorted(TARGETS):
            for d in (0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 2.5, 3.0):
                got = [vt.check(t, d) for _ in range(100)]
                row = [t, a.lens, d, round(float(np.median([g["max_c"] for g in got])), 1)]
                row += [sum(g["decision"] == k for g in got) for k in ("SAFE", "MOVE_CLOSER", "HAZARD")]
                rows.append(row)
                print("{:5s} {} {:.2f} m  reads {:5.1f}C   SAFE {:3d}  MOVE_CLOSER {:3d}  HAZARD {:3d}".format(*row))
        folder = os.path.join(HERE, "results", "virtual_v1")
        if not os.path.isdir(folder):
            os.makedirs(folder)
        with open(os.path.join(folder, "sweep_{}.csv".format(a.lens)), "w") as fh:
            csv.writer(fh, lineterminator="\n").writerows(
                [["target", "lens", "distance_m", "median_simulated_max_c", "safe", "move_closer", "hazard"]] + rows)
        return
    vt = VirtualThermal(a.lens)
    print("target: {} ({:.0f}C, {:.0f} cm)".format(a.target, *TARGETS[a.target]))
    if not a.ask:
        for d in a.distances:
            show(vt.check(a.target, d))
        return
    while True:
        try:
            s = input("distance in metres (Enter to stop): ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not s:
            break
        try:
            show(vt.check(a.target, float(s)))
        except ValueError:
            print("type a number, for example 1.5")


if __name__ == "__main__":
    main()
