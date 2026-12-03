"""Write RESULTS.md from metrics_v3.json and ta_metrics.json. No number is typed by hand.
  python3 make_results.py      (standard library only)
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
m = json.load(open(os.path.join(HERE, "metrics_v3.json")))
ta = json.load(open(os.path.join(HERE, "ta_metrics.json")))
DET = [("rules", "Temperature rules (baseline, no training)"),
       ("model_A_v1", "Model A v1 (logistic regression)"),
       ("model_B_v3", "Model B v3 (random forest, in use)")]
SCENES = ["normal", "person", "warm_object", "overheat", "fire"]
pct = lambda v: "{:.1f}%".format(100.0 * v)
div = lambda a, b: a / float(b) if b else 0.0

lines = [
    "# Model results (SIMULATED test data)", "",
    "Made by `make_results.py` from `metrics_v3.json` (copied from `train_v3.py` output). Do not edit by hand.", "",
    "**All numbers below come from SIMULATED heat pictures. They are not real-world detection rates.**", "",
    "Test set: {:,} frames from {:,} simulated rooms (seed {}), none used for training or for setting the cut-off. "
    "Model B v3 cut-off: {:.4f}.".format(m["test_frames"], m["seeds"]["test"][0], m["seeds"]["test"][1], m["cutoff"]), "",
    "## Hazard detection (hazard = overheat or fire)", "",
    "| Detector | TP | FP | FN | TN | Precision | Recall | F1 | Hazards missed | False-alarm rate |",
    "|---|---|---|---|---|---|---|---|---|---|",
]
for k, name in DET:
    d = m["detectors"][k]
    lines.append("| {} | {:,} | {:,} | {:,} | {:,} | {} | {} | {} | {:,} ({}) | {} |".format(
        name, d["tp"], d["fp"], d["fn"], d["tn"], pct(d["precision"]), pct(d["recall"]), pct(d["f1"]),
        d["fn"], pct(div(d["fn"], d["tp"] + d["fn"])), pct(d["false_alarm_rate"])))

lines += ["", "## Both decision classes", "",
          "| Detector | Hazard precision | Hazard recall | Safe precision | Safe recall |", "|---|---|---|---|---|"]
for k, name in (DET[0], DET[2]):
    d = m["detectors"][k]
    lines.append("| {} | {} | {} | {} | {} |".format(
        name, pct(div(d["tp"], d["tp"] + d["fp"])), pct(div(d["tp"], d["tp"] + d["fn"])),
        pct(div(d["tn"], d["tn"] + d["fn"])), pct(div(d["tn"], d["tn"] + d["fp"]))))

lines += ["", "## Share of frames flagged as hazard, per scene type", "",
          "Normal, person and warm_object are safe scenes (lower is better). Overheat and fire are hazards (higher is better).", "",
          "| Detector | " + " | ".join(SCENES) + " |", "|---|" + "---|" * len(SCENES)]
for k, name in (DET[0], DET[2]):
    f = m["detectors"][k]["flagged_by_class"]
    lines.append("| {} | {} |".format(name, " | ".join(pct(f[s]) for s in SCENES)))

iv = m["interval95_with_cutoff_choice"]
lines += ["", "## Uncertainty (Model B v3)", "",
          "95% interval from resampling whole rooms, including the choice of cut-off: hazards missed {} to {}, "
          "false alarms {} to {}.".format(pct(iv["missed"][0]), pct(iv["missed"][1]),
                                         pct(iv["false_alarm"][0]), pct(iv["false_alarm"][1])),
          "", "## Stress test: safe hot objects that never appear as safe in the training data", "",
          "| Object | Model B v3 flags | Rules flag |", "|---|---|---|"]
for name, v in m["safe_hot_objects_flagged"].items():
    lines.append("| {} | {} | {} |".format(name, pct(v["v3"]), pct(v["rules"])))
lines += ["", "Model B v3 flags almost all of these safe hot objects as hazards. Real lab data is needed to fix this."]

lr, rf = ta["detectors"]["logistic_regression"], ta["detectors"]["random_forest"]
lines += ["", "## Real-image check (separate model)", "",
          "On the public TA dataset of real thermal camera images (brightness, not temperature), a separate small model "
          "reached ROC-AUC {:.2f} (random forest) and {:.2f} (logistic regression) on {:,} test images. "
          "0.5 is guessing, so this is close to guessing.".format(rf["roc_auc"], lr["roc_auc"], ta["n_test"]), "",
          "Dataset: Thermal Anomalies (TA) dataset, Mendeley Data, https://doi.org/10.17632/pjh49p8c3r, licence CC BY-NC 4.0. "
          "The images are not in this repo. Our counts on the shrunk 32 x 24 set: `ta_32x24_summary.json`. "
          "Scripts: `training/prepare_ta.py` and `training/train_ta.py`.", ""]

open(os.path.join(HERE, "RESULTS.md"), "w").write("\n".join(lines))
print("wrote RESULTS.md")
