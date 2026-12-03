# Model results (SIMULATED test data)

Made by `make_results.py` from `metrics_v3.json` (copied from `train_v3.py` output). Do not edit by hand.

**All numbers below come from SIMULATED heat pictures. They are not real-world detection rates.**

Test set: 19,897 frames from 10,000 simulated rooms (seed 1703), none used for training or for setting the cut-off. Model B v3 cut-off: 0.2336.

## Hazard detection (hazard = overheat or fire)

| Detector | TP | FP | FN | TN | Precision | Recall | F1 | Hazards missed | False-alarm rate |
|---|---|---|---|---|---|---|---|---|---|
| Temperature rules (baseline, no training) | 5,452 | 2,335 | 1,677 | 10,433 | 70.0% | 76.5% | 73.1% | 1,677 (23.5%) | 18.3% |
| Model A v1 (logistic regression) | 6,873 | 4,794 | 256 | 7,974 | 58.9% | 96.4% | 73.1% | 256 (3.6%) | 37.5% |
| Model B v3 (random forest, in use) | 6,771 | 1,966 | 358 | 10,802 | 77.5% | 95.0% | 85.4% | 358 (5.0%) | 15.4% |

## Both decision classes

| Detector | Hazard precision | Hazard recall | Safe precision | Safe recall |
|---|---|---|---|---|
| Temperature rules (baseline, no training) | 70.0% | 76.5% | 86.2% | 81.7% |
| Model B v3 (random forest, in use) | 77.5% | 95.0% | 96.8% | 84.6% |

## Share of frames flagged as hazard, per scene type

Normal, person and warm_object are safe scenes (lower is better). Overheat and fire are hazards (higher is better).

| Detector | normal | person | warm_object | overheat | fire |
|---|---|---|---|---|---|
| Temperature rules (baseline, no training) | 0.0% | 12.4% | 47.0% | 58.5% | 99.9% |
| Model B v3 (random forest, in use) | 0.4% | 16.1% | 33.5% | 91.1% | 100.0% |

## Uncertainty (Model B v3)

95% interval from resampling whole rooms, including the choice of cut-off: hazards missed 4.1% to 5.9%, false alarms 12.9% to 17.9%.

## Stress test: safe hot objects that never appear as safe in the training data

| Object | Model B v3 flags | Rules flag |
|---|---|---|
| just-boiled kettle, 85-100C, 15-25cm | 100.0% | 81.1% |
| lamp or tool, 80-220C, 2-12cm | 96.8% | 50.4% |

Model B v3 flags almost all of these safe hot objects as hazards. Real lab data is needed to fix this.

## Real-image check (separate model)

On the public TA dataset of real thermal camera images (brightness, not temperature), a separate small model reached ROC-AUC 0.53 (random forest) and 0.62 (logistic regression) on 1,250 test images. 0.5 is guessing, so this is close to guessing.

Dataset: Thermal Anomalies (TA) dataset, Mendeley Data, https://doi.org/10.17632/pjh49p8c3r, licence CC BY-NC 4.0. The images are not in this repo. Our counts on the shrunk 32 x 24 set: `ta_32x24_summary.json`. Scripts: `training/prepare_ta.py` and `training/train_ta.py`.
