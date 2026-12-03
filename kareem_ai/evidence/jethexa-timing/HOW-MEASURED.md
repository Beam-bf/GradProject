# How the JetHexa decision time was measured

Files here: `time_on_robot.py` (the script that ran) and `timing.txt` (its saved output, unchanged).
The first lines of `timing.txt` are the robot's own start-up banner; the last two lines are the result.

- Date: 30 November 2026.
- Where: on the JetHexa's own computer, reached over SSH. It ran as plain Python, not inside ROS.
- Computer (from `timing.txt`): aarch64, Python 3.6.9, numpy 1.19.4.
- Input: 300 SIMULATED frames = 2 targets (hot, warm) x 5 distances (0.5, 1.0, 1.5, 2.0, 2.5 m) x 30, narrow lens.
- Warm-up: the first 20 frames were run once before timing started.
- Timer: `time.perf_counter` around cleaning (`clean_frame_v3`) plus the hazard check (model v3) for each frame.
- Not timed: making the frames. ROS message handling was also not included.

## Result (copied from `timing.txt`)

| Measure | Time per frame |
|---|---|
| Median | 4.1 ms |
| 95% of frames under | 4.4 ms |
| Worst | 5.4 ms |

## Limits

- The heat pictures were simulated. The time is real, but real sensor frames may take a little longer to clean
  (the simulated frames were already clean, so the repair step had little to do).
- The robot runs ROS 1 Melodic. This test did not measure the ROS 2 node.
