# Kareem's AI part: deliverables for the review

All heat data is SIMULATED. The MLX90640 sensor arrives next semester.
Paths are inside `kareem_ai/`.

| # | Requested | Files | Status |
|---|---|---|---|
| 1 | Trained model, training script, dataset-generation script | `model/forest_v3.json`; `training/train_v3.py` (+ `train_v2.py`, `train_eval.py`); `training/make_dataset.py`; simulator `mlx_sim.py`; guide `training/README.md` | Done. Re-run on 2 Dec in a clean folder: same 60 trees; only the stored cut-off differs in its 17th digit (reason in `training/README.md`). |
| 2 | Confusion matrix, per-class precision/recall, threshold-baseline comparison | `results/RESULTS.md` (made by `results/make_results.py`), `results/confusion_v3.png`, `results/metrics_v3.json` | Done, on simulated test rooms only. |
| 3 | How training and testing were separated | `docs/train-test-separation.md` | Done, with a leakage audit: no leakage found. |
| 4 | ROS 2 node source and run instructions | `hazard_ai/detector_node.py`, `hazard_ai/frame_player_node.py`, `hazard_ai/detector.py`, `launch/lightweight.launch.py`, `README.md` | Code and no-ROS tests done (28 tests pass: 15 + 13). NOT yet run inside ROS 2. |
| 5 | One sample input frame and one output event | `sample/input_frame.csv`, `sample/input_frame.png`, `sample/output_event.json` (made by `sample/make_sample.py`) | Done. Simulated frame. |
| 6 | Evidence of the JetHexa inference time | `evidence/jethexa-timing/timing.txt`, `time_on_robot.py`, `HOW-MEASURED.md` | Done. Plain Python on the robot, not ROS. |

## Answers to the three points

1. **Synthetic data.** Agreed. Every result is labelled SIMULATED. We will not claim a 95% real-world
   detection rate. On real thermal images (public TA dataset) a separate small model was close to guessing,
   and in a simulated stress test the model flags almost all safe hot objects (kettle, lamp). Real lab captures decide the real numbers.
2. **Leakage.** No leakage found. We split by room, not by frame. v3 training (16,000 rooms), cut-off
   (20,000 rooms) and test (10,000 rooms) come from separate seeds, and both frames of a room stay in one set.
   The cut-off used validation rooms only, and the forest settings were never tuned. An audit rebuilt all sets
   and got the same cut-off and test result. It found 0 duplicate rows or room setups across sets. Test frames
   are no closer to training frames than one training room is to another (a same-room frame is 4 times closer).
   Caveats: different simulated rooms (mostly empty ones) can look almost the same, which makes scores
   optimistic; one test-label table is diagnostic only; earlier test results were seen while v1 to v3 were
   built (small risk); the 95% interval ignores retraining and the simulator-to-reality gap; the demo targets
   and the 1 m limit were chosen after v3; v3 detects heat, not danger; one simulator made every set.
   Details: `docs/train-test-separation.md`.
3. **Gazebo not needed.** Agreed. `lightweight.launch.py` runs a frame player (scripted simulated approach,
   no Gazebo, TF or scan) and the detector node, which publishes `/hazard_event`. The Gazebo node
   (`thermal_node`) stays as a later step.

## /hazard_event format (proposal 0.1)

`std_msgs/String`, one JSON object per message. Fields and checker: `README.md` and `hazard_event.py`.
Sample: `sample/output_event.json`.

## Not done yet

- Never run inside ROS 2 (no ROS on Kareem's computer yet). Next step: `colcon build` and the lightweight launch on a team Ubuntu 24.04 + Jazzy machine.
- Event format 0.1 awaits Abdullah's confirmation.
- Gas events are not produced by this package.
- `thermal/range` is a plain `std_msgs/Float32` with no time stamp. The detector pairs it with a picture by
  arrival time (at most 0.2 s old, used once), which is safe at the 2 Hz demo rate. A stamped
  `sensor_msgs/Range` is the full fix and needs a team decision.
- `package.xml` and `setup.py` still hold a placeholder maintainer email and license TODO, for Kareem to choose.

## Added in branch `kareem-ai-v2` (3 Dec)

- Fix: `model/tiny_model.json` (Model A v1) and `model/forest_v2.json` (Model B v2). `training/train_v3.py` loads both;
  without them the documented training run stopped at `train_v3.py`. Checked: the four training scripts now run in order
  in a clean copy, and v3 gives the same test result (5.0% missed, 15.4% false alarms). The 28 no-ROS tests still pass.
- `training/prepare_ta.py`, `training/train_ta.py`: the scripts behind the real-image check in `results/RESULTS.md`.
  The dataset itself is not in the repo (download steps in `training/README.md`).
- `results/ta_32x24_summary.json`: our counts on the shrunk TA images, with the dataset source and licence.
- `results/summary_v2.png` / `.pdf` (one-page summary) and `results/pipeline_v1.png` (one-slide pipeline diagram). Both say SIMULATED.
- `capture_mlx90640.py`: lab capture tool for when the sensor arrives. Not yet tested on the real sensor.
