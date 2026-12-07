# GP1 motion disturbance experiment

This offline experiment extends `navigation/python_prototypes/odometry_experiment.py`. It uses the clear-route trajectory and SDF collision geometry from the simulator verification, independent position and yaw random walks, and synthetic LiDAR range noise. The mapping and patrol use separate paths through the software. The added disturbances are applied only when projecting scans into the experimental occupancy grid. The existing ROS waypoint controller, SLAM Toolbox settings, and simulator behavior are unchanged.

## Reproduce

Run from the repository root with Python 3 and NumPy available. No ROS graph or Gazebo launch is needed.

```bash
PYTHONPATH=robot_simulation python3 robot_simulation/tests/offline_replay.py --output evidence/replay
PYTHONPATH=robot_simulation python3 robot_simulation/tests/motion_disturbance.py \
  --trace evidence/replay/normal_trace.csv --output evidence/disturbance
```

`trials.csv` records all 100 condition-by-seed comparisons. `summary.csv` reports means and sample standard deviations. `experiment.json` records parameter values and SHA-256 hashes of the input trace and SDF. The PGM files show seed 0 for each condition plus the SDF reference. The ideal control is deterministic and its identical output is included in each seed group for paired comparisons.

## Parameters and interpretation

| Input | Injected disturbance |
| --- | --- |
| Planar position | Independent Gaussian increments on x and y, 0.025 m standard deviation per axis and sample |
| Heading | Gaussian yaw increments, 0.012 rad standard deviation per sample |
| LiDAR range | Zero-mean Gaussian error with 0.03 m standard deviation on each valid return, clipped to the sensor range |

The pose walks start at zero. Clear-route true poses and ray casts are reused in all conditions. The combined condition reuses the same error arrays as the separate conditions within a seed. The 70 scan poses use every fifth offline replay sample plus the final archived pose, with 90 beams per scan. The map origin is (−0.10, −0.10) m and resolution is 0.05 m. Ray cells vote free and returns vote occupied after a 0.25-cell offset into the hit surface. A cell is classified as occupied if it has a hit and three times the hit count equals or exceeds the free count. This is a direct projection mapper. It does not run SLAM Toolbox or correct the input poses.

Endpoint RMSE measures displacement against the same ground-truth scan returns projected with ideal pose and range. Known-cell mismatch compares cells classified as occupied or free against SDF collision geometry. Coverage reports the proportion classified. Occupied IoU divides occupied intersection by occupied union across the grid. The geometry reference contains solid walls and obstacles, while the mapper observes their surfaces. Ideal IoU is therefore limited by observation geometry. Unmatched interior cells and the spread of noisy endpoints can affect overlap. The report uses mismatch and endpoint error alongside IoU.

The injected errors are experimental inputs. GP2 physical comparison requires time-synchronized LiDAR, IMU, odometry and an independent pose reference from actual JetHexa trials. The experiment does not establish physical gait, slip, balance, clearance, endurance, or a SLAM Toolbox response to the disturbances.
