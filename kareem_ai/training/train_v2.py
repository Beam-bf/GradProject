"""Version 2: Model B (random forest) trained on 16,000 SIMULATED rooms.

Usage:  .venv/bin/python train_v2.py
Output: model/forest_v2.json, results/v2/metrics.json, results/v2/*.png
Version 1 files are not touched.

Train, validation and test rooms come from separate random seeds, so no room is
shared. The cut-off is chosen on validation only. All detectors, including the
unchanged v1 models, are scored on the same test rooms.
"""
import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sklearn.ensemble import RandomForestClassifier
from sklearn.metrics import confusion_matrix

import mlx_sim
from make_dataset import CLASS_MIX
from thermal_core import FEATURES, ForestModel, TinyModel, clean_frame, features, threshold_detect
from train_eval import cutoff_for_recall, score

SEEDS = {"train": (16000, 1601), "val": (4000, 1602), "test": (5000, 1603)}
FRAMES_PER_ROOM = 2
TARGET_RECALL = 0.95


def make(n_rooms, seed, keep_frames=False):
    rng = np.random.default_rng(seed)
    X, cls, room, dist, lens, frames = [], [], [], [], [], []
    dropped = 0
    for s in range(n_rooms):
        c = int(rng.choice(5, p=CLASS_MIX))
        ln = "BAA" if rng.random() < 0.5 else "BAB"
        scene = mlx_sim.make_scene(rng, c, ln)
        for _ in range(FRAMES_PER_ROOM):
            f, ok = clean_frame(mlx_sim.add_defects(rng, mlx_sim.render(rng, scene)))
            if not ok:
                dropped += 1
                continue
            X.append(features(f)); cls.append(c); room.append(s)
            dist.append(scene["distance_m"]); lens.append(ln)
            if keep_frames:
                frames.append(f)
    cls = np.array(cls)
    return {"X": np.array(X), "cls": cls, "y": (cls >= mlx_sim.HAZARD_FROM).astype(int),
            "room": np.array(room), "dist": np.array(dist), "lens": np.array(lens),
            "frames": frames, "dropped": dropped}


def export(rf, cut, path):
    trees = []
    for e in rf.estimators_:
        t = e.tree_
        v = t.value[:, 0, :]
        trees.append({"f": t.feature.tolist(), "t": t.threshold.tolist(),
                      "l": t.children_left.tolist(), "r": t.children_right.tolist(),
                      "p": (v[:, 1] / v.sum(axis=1)).tolist()})
    json.dump({"version": 2, "features": FEATURES, "cutoff": cut, "trees": trees,
               "trained_on": f"{SEEDS['train'][0]} simulated rooms, seed {SEEDS['train'][1]}"},
              open(path, "w"))


def room_interval(y, pred, room, n=500):
    """95% interval from resampling whole rooms (frames in a room are alike)."""
    rng = np.random.default_rng(0)
    R = room.max() + 1
    parts = [np.bincount(room[m], minlength=R) for m in
             ((y == 1), (y == 1) & (pred == 0), (y == 0), (y == 0) & (pred == 1))]
    miss, fa = [], []
    for _ in range(n):
        w = rng.integers(R, size=R)
        a, b, c, d = (p[w].sum() for p in parts)
        miss.append(b / a); fa.append(d / c)
    return {"missed_95ci": np.percentile(miss, [2.5, 97.5]).round(4).tolist(),
            "false_alarm_95ci": np.percentile(fa, [2.5, 97.5]).round(4).tolist()}


def main():
    tr, va, te = make(*SEEDS["train"]), make(*SEEDS["val"]), make(*SEEDS["test"], keep_frames=True)
    rf = RandomForestClassifier(n_estimators=60, max_depth=8, class_weight="balanced",
                                random_state=0, n_jobs=-1).fit(tr["X"], tr["y"])
    pv, pt = rf.predict_proba(va["X"])[:, 1], rf.predict_proba(te["X"])[:, 1]
    cut = cutoff_for_recall(va["y"], pv, TARGET_RECALL)
    os.makedirs("results/v2", exist_ok=True)
    export(rf, cut, "model/forest_v2.json")

    forest, tiny = ForestModel("model/forest_v2.json"), TinyModel("model/tiny_model.json")
    # v1 Model B was never exported: rebuild it exactly from the v1 training split
    d = np.load("data/sim_v1.npz")
    a, b = d["split"] == "train", d["split"] == "val"
    rf1 = RandomForestClassifier(n_estimators=60, max_depth=8, class_weight="balanced",
                                 random_state=0).fit(d["features"][a], d["hazard"][a])
    cut1 = cutoff_for_recall(d["hazard"][b].astype(int), rf1.predict_proba(d["features"][b])[:, 1], 0.95)
    preds = {
        "rules": np.array([threshold_detect(f) > 0 for f in te["frames"]]).astype(int),
        "model_A_v1": np.array([tiny.is_hazard(f) for f in te["frames"]]).astype(int),
        "model_B_v1": (rf1.predict_proba(te["X"])[:, 1] >= cut1).astype(int),
        "model_B_v2": (pt >= cut).astype(int),
    }
    y, cls, dist = te["y"], te["cls"], te["dist"]
    out = {"warning": "SIMULATED frames only; real sensor performance is unknown",
           "seeds": SEEDS, "frames": {k: len(v["y"]) for k, v in (("train", tr), ("val", va), ("test", te))},
           "cutoff": cut, "detectors": {}}
    for name, p in preds.items():
        out["detectors"][name] = {
            **score(y, p), **room_interval(y, p, te["room"]),
            "flagged_by_class": {mlx_sim.CLASSES[c]: round(float(p[cls == c].mean()), 4) for c in range(5)},
            "overheat_recall_by_distance": {f"{lo}-{hi}m": round(float(
                p[(cls == 3) & (dist >= lo) & (dist < hi)].mean()), 4)
                for lo, hi in ((0.4, 1), (1, 2), (2, 3.5))},
            "overheat_recall_by_lens": {ln: round(float(
                p[(cls == 3) & (te["lens"] == ln)].mean()), 4) for ln in ("BAA", "BAB")}}
    out["tradeoff_model_B_v2"] = {str(t): {k: score(y, (pt >= cutoff_for_recall(va["y"], pv, t)).astype(int))[k]
                                           for k in ("recall", "false_alarm_rate")} for t in (.9, .95, .97, .99)}
    # same-miss-rate comparison: both forests re-tuned on the same validation rooms
    pv1, pt1 = rf1.predict_proba(va["X"])[:, 1], rf1.predict_proba(te["X"])[:, 1]
    out["model_B_v1_retuned_same_validation"] = {
        str(t): {k: score(y, (pt1 >= cutoff_for_recall(va["y"], pv1, t)).astype(int))[k]
                 for k in ("recall", "false_alarm_rate")} for t in (.9, .95, .97, .99)}
    check = np.array([forest.hazard_probability(f) for f in te["frames"]])
    out["export_max_abs_diff"] = float(np.abs(check - pt).max())
    out["export_decisions_differ"] = int(((check >= cut) != (pt >= cut)).sum())

    fig, axes = plt.subplots(1, 4, figsize=(15, 3.8))
    for ax, (name, p) in zip(axes, preds.items()):
        cm = confusion_matrix(y, p, labels=[0, 1])
        ax.imshow(cm, cmap="Blues")
        for (i, j), v in np.ndenumerate(cm):
            ax.text(j, i, str(v), ha="center", va="center", color="white" if v > cm.max() / 2 else "black")
        ax.set_xticks([0, 1], ["safe", "hazard"]); ax.set_yticks([0, 1], ["safe", "hazard"])
        ax.set_xlabel("predicted"); ax.set_ylabel("actual"); ax.set_title(name.replace("_", " "))
    fig.suptitle("Same 5,000 test rooms (SIMULATED MLX90640 frames)")
    fig.tight_layout(); fig.savefig("results/v2/confusion_matrices_v2.png", dpi=150)
    json.dump(out, open("results/v2/metrics.json", "w"), indent=2)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
