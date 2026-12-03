"""Train and test on the real (public) TA images after shrinking to 32 x 24.

Usage:  python3 train_ta.py   (run from kareem_ai/training/, after prepare_ta.py)
Output: results/ta_metrics.json, results/ta_examples.png

Question this answers: at MLX90640 resolution, with NO temperature information
(only the pattern of bright and dark), can a small model tell a scene with a
heat anomaly from a scene without one?

Because the values are brightness, every feature here is "relative": it is
measured in units of the frame's own spread, so the camera's contrast setting
does not matter.

Train = the dataset's own train folder, test = its valid folder.
"""
import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from sklearn.ensemble import RandomForestClassifier
from sklearn.linear_model import LogisticRegression
from sklearn.metrics import balanced_accuracy_score, confusion_matrix, roc_auc_score
from sklearn.model_selection import KFold, cross_val_predict
from sklearn.pipeline import make_pipeline
from sklearn.preprocessing import StandardScaler

REL_FEATURES = ["z_max", "z_top5", "z_p99", "frac_over_2sd", "frac_over_3sd",
                "z_max_grad", "peak_sharpness", "skew", "hot_spread", "z_min"]


def relative_features(f):
    med = np.median(f)
    sd = f.std() + 1e-6
    z = (f - med) / sd
    flat = np.sort(z.ravel())
    gy, gx = np.gradient(z)
    r, c = np.unravel_index(int(np.argmax(z)), z.shape)
    neigh = z[max(r - 1, 0):r + 2, max(c - 1, 0):c + 2]
    hot = z > 2
    if hot.any():
        ys, xs = np.nonzero(hot)
        spread = (np.ptp(ys) + 1) * (np.ptp(xs) + 1)
    else:
        spread = 0
    return [flat[-1], flat[-5:].mean(), np.percentile(z, 99), hot.mean(), (z > 3).mean(),
            np.hypot(gx, gy).max(), flat[-1] - (neigh.sum() - flat[-1]) / max(neigh.size - 1, 1),
            float(((z - z.mean()) ** 3).mean()), spread, flat[0]]


def best_cutoff(y, prob):
    cuts = np.quantile(prob, np.linspace(0.02, 0.98, 97))
    return float(max(cuts, key=lambda c: balanced_accuracy_score(y, prob >= c)))


def report(y, prob, cut):
    pred = (prob >= cut).astype(int)
    tn, fp, fn, tp = confusion_matrix(y, pred, labels=[0, 1]).ravel()
    return {"roc_auc": round(float(roc_auc_score(y, prob)), 3),
            "recall": round(tp / (tp + fn), 3), "false_alarm_rate": round(fp / (fp + tn), 3),
            "balanced_accuracy": round(float(balanced_accuracy_score(y, pred)), 3),
            "tp": int(tp), "fp": int(fp), "fn": int(fn), "tn": int(tn)}, pred


def main():
    d = np.load("data/ta_32x24.npz")
    frames, y, split, box = d["frames"], d["hazard"].astype(int), d["split"], d["biggest_box_px"]
    X = np.array([relative_features(f) for f in frames], dtype=np.float32)
    tr, te = split == "train", split == "valid"
    out = {"data": "TA dataset shrunk to 32x24 (brightness only, real camera images)",
           "n_train": int(tr.sum()), "n_test": int(te.sum()),
           "test_hazard_share": round(float(y[te].mean()), 3),
           "features": REL_FEATURES, "detectors": {}}

    models = {
        "logistic_regression": make_pipeline(StandardScaler(),
                                             LogisticRegression(max_iter=3000, class_weight="balanced")),
        "random_forest": RandomForestClassifier(n_estimators=150, max_depth=10, min_samples_leaf=3,
                                                class_weight="balanced", random_state=0),
    }
    preds = {}
    for name, m in models.items():
        # pick the cut-off using only the training part (5 folds, no shuffling)
        cv = cross_val_predict(m, X[tr], y[tr], cv=KFold(5), method="predict_proba")[:, 1]
        cut = best_cutoff(y[tr], cv)
        m.fit(X[tr], y[tr])
        prob = m.predict_proba(X[te])[:, 1]
        out["detectors"][name], preds[name] = report(y[te], prob, cut)

    # does the size of the anomaly (after shrinking) decide whether we see it?
    rf = preds["random_forest"]
    bt = box[te]
    out["rf_recall_by_anomaly_size_px"] = {
        k: {"n": int(m.sum()), "recall": round(float(rf[m].mean()), 3)}
        for k, m in {"under_1": (y[te] == 1) & (bt < 1),
                     "1_to_4": (y[te] == 1) & (bt >= 1) & (bt < 4),
                     "over_4": (y[te] == 1) & (bt >= 4)}.items()}
    out["rf_feature_importance"] = {n: round(float(v), 3) for n, v in sorted(
        zip(REL_FEATURES, models["random_forest"].feature_importances_), key=lambda t: -t[1])}

    os.makedirs("results", exist_ok=True)
    idx = np.nonzero(te)[0]
    picks = ([i for i in idx if y[i] == 1 and box[i] >= 4][:2] +
             [i for i in idx if y[i] == 1 and box[i] < 1][:2] + [i for i in idx if y[i] == 0][:2])
    fig, axes = plt.subplots(1, 6, figsize=(16, 2.9))
    for ax, i in zip(axes, picks):
        ax.imshow(frames[i], cmap="inferno"); ax.axis("off")
        ax.set_title("no anomaly" if y[i] == 0 else f"anomaly, {box[i]:.1f} px", fontsize=10)
    fig.suptitle("Real TA images shrunk to 32x24 (brightness, not temperature)")
    fig.tight_layout(); fig.savefig("results/ta_examples.png", dpi=150); plt.close(fig)

    json.dump(out, open("results/ta_metrics.json", "w"), indent=2)
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
