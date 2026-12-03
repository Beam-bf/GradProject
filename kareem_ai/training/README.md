# Training scripts (all data SIMULATED)

The four `make_dataset` / `train_*` scripts are exact copies of the scripts in Kareem's working folder.
All training and test data for them comes from the simulator `mlx_sim.py`. No real MLX90640 data is used.
`prepare_ta.py` and `train_ta.py` are the separate real-image check (see the end of this page).

| Script | What it does | Writes |
|---|---|---|
| `make_dataset.py` | Makes 3,000 simulated scenes (4 frames each), cleans them and splits them 70/15/15 by scene. | `data/sim_v1.npz`, `data/sim_v1_summary.json` |
| `train_eval.py` | Scores the temperature rules, a logistic regression (Model A) and a random forest on the v1 test scenes. | `model/tiny_model.json`, `results/metrics.json`, 2 images |
| `train_v2.py` | Model B v2: random forest on 16,000 simulated rooms. | `model/forest_v2.json`, `results/v2/` |
| `train_v3.py` | Model B v3 (the one in use): same forest, fixed cleaning, cut-off set on 20,000 other rooms, test on 10,000 other rooms. | `model/forest_v3.json`, `results/v3/metrics.json` |

Run them in this order. Each one needs files from the ones before it.

## How to run

Needs Python 3 with numpy, scikit-learn and matplotlib. The scripts import `mlx_sim.py` and
`thermal_core.py` from the folder above, and write `data/`, `model/` and `results/` in the folder you run them from.

```
cd training
PYTHONPATH=.. python3 make_dataset.py
PYTHONPATH=.. python3 train_eval.py
PYTHONPATH=.. python3 train_v2.py
PYTHONPATH=.. python3 train_v3.py
```

This writes a new `training/model/forest_v3.json`. It does not touch `../model/forest_v3.json`, which the nodes use.
`train_v3.py` also scores Model A v1 and Model B v2. It loads them from `../model/` (`tiny_model.json`, `forest_v2.json`), not from `training/model/`.
The slide image `results/confusion_v3.png` is drawn by a separate slide script from the saved numbers, not by these scripts.

## Reproducibility test (2 December 2026)

Method: `mlx_sim.py`, `thermal_core.py` and the four scripts were copied into one empty scratch folder
and run in order (Python 3.12.12, numpy 2.5.5, scikit-learn 1.9.1, matplotlib 3.11.2, on a Mac).

| Script | Run time |
|---|---|
| `make_dataset.py` | 8 s |
| `train_eval.py` | 4 s |
| `train_v2.py` | 29 s |
| `train_v3.py` | 47 s |

Result:

- `model/tiny_model.json`, `model/forest_v2.json` and `data/sim_v1_summary.json`: byte-identical to the originals.
- `model/forest_v3.json`: NOT byte-identical, but the same trees. All 60 trees have the same structure and the same
  split values and leaf values. Only the stored cut-off differs, in the 17th digit
  (0.23361090406147098 against 0.233610904061471; the two numbers are neighbours in computer arithmetic).
- `results/v3/metrics.json`: every count, rate and interval is the same. Only the cut-off digits and a
  rounding-size check value (`export_max_abs_diff`, about 2e-16 against 3e-16) differ.
- Most likely reason: the forest adds up its 60 tree votes on several processor threads (`n_jobs=-1`),
  so the order of the additions can change from run to run, which changes the last digit.
  All test counts (TP, FP, FN, TN) for every detector came out the same on the 19,897 test frames.

## Real-image check (TA dataset, separate model)

| Script | What it does | Writes |
|---|---|---|
| `prepare_ta.py` | Shrinks the public TA thermal images to 32 x 24 brightness frames and labels them from their YOLO boxes. | `data/ta_32x24.npz`, `data/ta_32x24_summary.json` |
| `train_ta.py` | Trains and tests a small brightness-only model on those frames. | `results/ta_metrics.json`, `results/ta_examples.png` |

- The dataset is NOT in this repo. Download "TA dataset" from Mendeley Data (https://doi.org/10.17632/pjh49p8c3r,
  licence CC BY-NC 4.0) and unzip it so this folder exists: `training/data/ta_raw/unzipped/TA dataset/Thermal images (ours)/`.
- Pixel values are brightness (0 to 255), not temperature.
- Run from `training/`: `python3 prepare_ta.py`, then `python3 train_ta.py` (needs numpy, pillow, scikit-learn, matplotlib).
  They write `training/data/` and `training/results/` (both git-ignored) and do not overwrite `../results/ta_metrics.json`.
- Saved results: `../results/ta_metrics.json` and `../results/ta_32x24_summary.json`.
