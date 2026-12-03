"""Train the small ML models and compare them with the threshold detector.

Usage:  .venv/bin/python train_eval.py [data/sim_v1.npz]
Output: results/metrics.json, results/*.png, model/tiny_model.json

Three detectors are scored on the SAME held-out test set:
  1. threshold rules (no training at all)
  2. logistic regression on 11 features (the one exported to the robot)
  3. random forest on the same features (a stronger reference)
"""
import json
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sklearn.ensemble import RandomForestClassifier
from sklearn.linear_model import LogisticRegression
from sklearn.metrics import (average_precision_score, confusion_matrix,
                             precision_recall_fscore_support)
from sklearn.preprocessing import StandardScaler

from thermal_core import FEATURES, TinyModel, threshold_detect

CLASSES = ["normal", "person", "warm_object", "overheat", "fire"]
TARGET_RECALL = 0.95        # missing a fire is worse than a false alarm


def score(y, pred):
    p, r, f1, _ = precision_recall_fscore_support(y, pred, average="binary", zero_division=0)
    tn, fp, fn, tp = confusion_matrix(y, pred, labels=[0, 1]).ravel()
    return {"precision": round(float(p), 3), "recall": round(float(r), 3),
            "f1": round(float(f1), 3), "false_alarm_rate": round(fp / (fp + tn), 3),
            "tp": int(tp), "fp": int(fp), "fn": int(fn), "tn": int(tn)}


def cutoff_for_recall(y, prob, target):
    """Highest probability cut-off that still catches `target` of the hazards."""
    for c in np.sort(np.unique(prob))[::-1]:
        if ((prob >= c) & (y == 1)).sum() / max((y == 1).sum(), 1) >= target:
            return float(c)
    return 0.5


def main(path):
    d = np.load(path)
    X, y, cls, split = d["features"], d["hazard"].astype(int), d["cls"], d["split"]
    frames = d["frames"]
    tr, va, te = split == "train", split == "val", split == "test"
    out = {"data": path, "n_train": int(tr.sum()), "n_val": int(va.sum()),
           "n_test": int(te.sum()), "features": FEATURES, "detectors": {}}

    # 1. threshold rules
    th_pred = np.array([threshold_detect(f) > 0 for f in frames[te]]).astype(int)
    out["detectors"]["threshold"] = score(y[te], th_pred)

    # 2. logistic regression (cut-off chosen on the validation part only)
    sc = StandardScaler().fit(X[tr])
    lr = LogisticRegression(max_iter=2000, class_weight="balanced").fit(sc.transform(X[tr]), y[tr])
    cut = cutoff_for_recall(y[va], lr.predict_proba(sc.transform(X[va]))[:, 1], TARGET_RECALL)
    lr_prob = lr.predict_proba(sc.transform(X[te]))[:, 1]
    lr_pred = (lr_prob >= cut).astype(int)
    out["detectors"]["logistic_regression"] = {
        **score(y[te], lr_pred), "cutoff": round(cut, 4),
        "pr_auc": round(float(average_precision_score(y[te], lr_prob)), 3)}

    # 3. random forest
    rf = RandomForestClassifier(n_estimators=60, max_depth=8, class_weight="balanced",
                                random_state=0).fit(X[tr], y[tr])
    rf_cut = cutoff_for_recall(y[va], rf.predict_proba(X[va])[:, 1], TARGET_RECALL)
    rf_prob = rf.predict_proba(X[te])[:, 1]
    rf_pred = (rf_prob >= rf_cut).astype(int)
    out["detectors"]["random_forest"] = {
        **score(y[te], rf_pred), "cutoff": round(rf_cut, 4),
        "pr_auc": round(float(average_precision_score(y[te], rf_prob)), 3)}
    out["rf_feature_importance"] = {n: round(float(v), 3) for n, v in
                                    sorted(zip(FEATURES, rf.feature_importances_), key=lambda t: -t[1])}

    # where do the errors come from? (per class, on the test part)
    preds = {"threshold": th_pred, "logistic_regression": lr_pred, "random_forest": rf_pred}
    out["flagged_rate_by_class"] = {
        name: {CLASSES[c]: round(float(p[cls[te] == c].mean()), 3) for c in range(5)}
        for name, p in preds.items()}

    # detection range: recall for overheating parts, by distance
    dist = d["distance_m"][te]
    bins = [(0.4, 1.0), (1.0, 2.0), (2.0, 3.5)]
    out["overheat_recall_by_distance_m"] = {
        name: {f"{a}-{b}": round(float(p[(cls[te] == 3) & (dist >= a) & (dist < b)].mean()), 3)
               for a, b in bins} for name, p in preds.items()}

    # export the logistic regression so the robot needs only numpy
    os.makedirs("model", exist_ok=True)
    json.dump({"features": FEATURES, "mean": sc.mean_.tolist(), "scale": sc.scale_.tolist(),
               "coef": lr.coef_[0].tolist(), "intercept": float(lr.intercept_[0]),
               "cutoff": cut, "trained_on": path}, open("model/tiny_model.json", "w"), indent=1)
    tiny = TinyModel("model/tiny_model.json")
    check = np.array([tiny.hazard_probability(f) for f in frames[te][:300]])
    out["export_max_abs_diff"] = float(np.abs(check - lr_prob[:300]).max())

    # figures
    os.makedirs("results", exist_ok=True)
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.8))
    for ax, (name, p) in zip(axes, preds.items()):
        cm = confusion_matrix(y[te], p, labels=[0, 1])
        ax.imshow(cm, cmap="Blues")
        for (i, j), v in np.ndenumerate(cm):
            ax.text(j, i, str(v), ha="center", va="center",
                    color="white" if v > cm.max() / 2 else "black", fontsize=13)
        ax.set_xticks([0, 1], ["safe", "hazard"]); ax.set_yticks([0, 1], ["safe", "hazard"])
        ax.set_xlabel("predicted"); ax.set_ylabel("actual")
        ax.set_title(name.replace("_", " "))
    fig.suptitle("Test set confusion matrices (SIMULATED MLX90640 frames)")
    fig.tight_layout(); fig.savefig("results/confusion_matrices.png", dpi=150); plt.close(fig)

    fig, axes = plt.subplots(1, 5, figsize=(15, 3.2))
    for c, ax in enumerate(axes):
        idx = np.nonzero(te & (cls == c))[0][3]
        im = ax.imshow(frames[idx], cmap="inferno")
        ax.set_title(f"{CLASSES[c]}\nmax {frames[idx].max():.0f} C"); ax.axis("off")
        fig.colorbar(im, ax=ax, fraction=0.035)
    fig.suptitle("Example simulated 32x24 frames, one per class")
    fig.tight_layout(); fig.savefig("results/example_frames.png", dpi=150); plt.close(fig)

    json.dump(out, open("results/metrics.json", "w"), indent=2)
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "data/sim_v1.npz")
