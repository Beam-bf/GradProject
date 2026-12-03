"""Version 3: same forest and 16,000 SIMULATED rooms as v2, with the fixed cleaning
and 20,000 validation rooms. Writes model/forest_v3.json and results/v3/metrics.json.
Needs data/sim_v1.npz (make_dataset.py) and model/forest_v2.json (train_v2.py).
"""
import json
import os
import numpy as np
from sklearn.ensemble import RandomForestClassifier

import mlx_sim
import train_v2 as t2
from thermal_core import ForestModel, clean_frame_v3, features, load_model, threshold_detect
from train_eval import cutoff_for_recall, score

t2.clean_frame = clean_frame_v3
SEEDS = {"train": (16000, 1601), "val": (20000, 1702), "test": (10000, 1703)}


def fast_cut(p, w, target=.95):
    """Highest cut-off whose weighted recall reaches the target (p sorted high to low)."""
    c = np.cumsum(w)
    return p[min(np.searchsorted(c, target * c[-1]), len(p) - 1)]


def forest(X, y):
    return RandomForestClassifier(n_estimators=60, max_depth=8, class_weight="balanced",
                                  random_state=0, n_jobs=-1).fit(X, y)


def main():
    tr, va = t2.make(*SEEDS["train"]), t2.make(*SEEDS["val"])
    te = t2.make(*SEEDS["test"], keep_frames=True)
    rf = forest(tr["X"], tr["y"])
    pv, pt = rf.predict_proba(va["X"])[:, 1], rf.predict_proba(te["X"])[:, 1]
    cut = cutoff_for_recall(va["y"], pv, .95)
    os.makedirs("results/v3", exist_ok=True)
    t2.SEEDS = SEEDS
    t2.export(rf, cut, "model/forest_v3.json")
    m = json.load(open("model/forest_v3.json")); m["version"] = 3
    json.dump(m, open("model/forest_v3.json", "w"))
    fm, y, cls = ForestModel("model/forest_v3.json"), te["y"], te["cls"]
    pe = np.array([fm.hazard_probability(f) for f in te["frames"]])

    d = np.load("data/sim_v1.npz"); a = d["split"] == "train"
    rf1 = forest(d["features"][a], d["hazard"][a])
    p1 = rf1.predict_proba(te["X"])[:, 1]
    cut1 = cutoff_for_recall(d["hazard"][d["split"] == "val"].astype(int),
                             rf1.predict_proba(d["features"][d["split"] == "val"])[:, 1], .95)
    v1, v2 = load_model("v1"), load_model("v2")
    preds = {"rules": np.array([threshold_detect(f) > 0 for f in te["frames"]]),
             "model_A_v1": np.array([v1.is_hazard(f) for f in te["frames"]]), "model_B_v1": p1 >= cut1,
             "model_B_v2": np.array([v2.is_hazard(f) for f in te["frames"]]), "model_B_v3": pt >= cut}
    out = {"warning": "SIMULATED frames only", "seeds": SEEDS, "test_frames": len(y), "cutoff": cut,
           "export_max_abs_diff": float(np.abs(pe - pt).max()), "detectors": {}}
    for k, p in preds.items():
        out["detectors"][k] = {**score(y, p.astype(int)), "flagged_by_class": {
            mlx_sim.CLASSES[c]: round(float(p[cls == c].mean()), 4) for c in range(5)}}
    # diagnostic only: equal miss rate ON THE TEST ROOMS, forest v1 training data vs v3
    out["false_alarms_at_equal_test_miss"] = {str(miss): {
        n: score(y, (p >= cutoff_for_recall(y, p, 1 - miss)).astype(int))["false_alarm_rate"]
        for n, p in (("v1_B", p1), ("v3_B", pt))} for miss in (.05, .03, .01)}
    # uncertainty including the choice of cut-off: resample validation AND test rooms
    rng, M, F = np.random.default_rng(0), [], []
    h = va["y"] == 1; o = np.argsort(-pv[h]); ps, rs = pv[h][o], va["room"][h][o]
    nv, nt = SEEDS["val"][0], SEEDS["test"][0]
    for _ in range(500):
        w = np.bincount(rng.integers(nv, size=nv), minlength=nv)
        c = fast_cut(ps, w[rs])
        u = np.bincount(rng.integers(nt, size=nt), minlength=nt)[te["room"]]
        M.append(u[(y == 1) & (pt < c)].sum() / u[y == 1].sum())
        F.append(u[(y == 0) & (pt >= c)].sum() / u[y == 0].sum())
    out["interval95_with_cutoff_choice"] = {"missed": np.percentile(M, [2.5, 97.5]).round(4).tolist(),
                                            "false_alarm": np.percentile(F, [2.5, 97.5]).round(4).tolist()}
    # stress test: SAFE hot things that the simulator never shows as safe
    rng, out["safe_hot_objects_flagged"] = np.random.default_rng(9), {}
    for name, (t0, t1, s0, s1) in {"just-boiled kettle, 85-100C, 15-25cm": (85, 100, 15, 25),
                                   "lamp or tool, 80-220C, 2-12cm": (80, 220, 2, 12)}.items():
        hit, rule = [], []
        for i in range(1500):
            lens = ("BAA", "BAB")[i % 2]
            s = mlx_sim.make_scene(rng, 0, lens)
            pw, ph = mlx_sim.pixel_footprint_cm(rng.uniform(.5, 3.5), lens)
            s["objects"].append({"t": rng.uniform(t0, t1), "h": rng.uniform(s0, s1) / ph,
                                 "w": rng.uniform(s0, s1) / pw, "cy": rng.uniform(2, 22),
                                 "cx": rng.uniform(2, 30), "flicker": 0})
            f, _ = clean_frame_v3(mlx_sim.render(rng, s))
            hit.append(fm.is_hazard(f)); rule.append(threshold_detect(f) > 0)
        out["safe_hot_objects_flagged"][name] = {"v3": float(np.mean(hit)), "rules": float(np.mean(rule))}
    json.dump(out, open("results/v3/metrics.json", "w"), indent=2)
    print(json.dumps(out))


if __name__ == "__main__":
    main()
