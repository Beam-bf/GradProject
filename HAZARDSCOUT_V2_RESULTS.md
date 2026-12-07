# HazardScout V2 live validation

## Revisions and environment

The validation ran on 8 December 2026 Dubai time. The [validation branch](https://github.com/KidusEyob20/GradProject/tree/kidus-hazardscout-v2-validation) starts from Beamlak's Navigation V2 commit `fc9d0d883a31ef3189ec4aacc0a9a9b75bf8a919`. The workflow restores `robot_simulation` from the original simulator commit `30651ef7ca394ed55207578984df47618bb79539` and applies the checked-in [source patch](hazardscout-v2-source.patch) in the runner. The patch matches the locally verified artifact byte for byte (SHA-256 `66fa50cfda70a7ada52b9460dcbdb2860343c580e598d551dd689d56ee9f8509`). The previous simulator branch and Beamlak's navigation files were preserved.

The [main Actions run](https://github.com/KidusEyob20/GradProject/actions/runs/47910129079) executed commit `46a4e4324ca7b7057c1f149e4823cc15cfe54ecc`. The [stationary scan follow-up](https://github.com/KidusEyob20/GradProject/actions/runs/47911325554) executed `4b1f3f1e96f9ba4e41e15ebab8bf04c3ebbbd7ea`. Both used GitHub-hosted Ubuntu 24.04 runners with the `ros:jazzy-ros-base` container. The main run logged container digest `sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c`, Python 3.12.3, SLAM Toolbox 2.8.5, Nav2 Map Server 1.3.14, and ROS–Gazebo bridge 1.0.25.

## Live safety and navigation

| Fallback trial | Pre-event travel | Event to rest | Event-to-rest travel | Minimum modeled footprint clearance | Sample / scan rate |
| --- | ---: | ---: | ---: | ---: | ---: |
| Obstacle inserted during forward motion | 0.1615 m | 143.95 ms | 0.0280 m | 0.1605 m | 50.43 / 10.09 Hz |
| Last command followed by command silence | 0.1920 m | 515.30 ms | 0.1000 m | 0.5028 m | 50.00 / 10.10 Hz |

The watchdog triggered 15.30 ms after its 500 ms deadline. Maximum sampled tick intervals were 24.10 ms and 23.69 ms, respectively. Each scenario was executed once in the nominal kinematic fallback. The distance and clearance are simulator ground truth with a circular footprint and ideal braking at the first zero-motion tick. The evidence establishes live ROS message and simulator behavior. Physical and Gazebo braking are separate experiments.

Navigation V2 passed 4/4 waypoints, extended coverage passed 8/8 including the return to base, and the committed A* route passed 3/3 tracking goals. The A* execution reused Beamlak's committed plan with its nominal map-to-odom alignment assumption. The 14 existing Navigation V2 unit tests and the simulator's new safety, disturbance, and map-scoring tests passed in the hosted fallback job. [Fallback logs](https://github.com/KidusEyob20/GradProject/actions/runs/47910129079/job/146945027373) · [CSV and JSON artifact](https://github.com/KidusEyob20/GradProject/actions/runs/47910129079/artifacts/16100259503)

## Gazebo mapping investigation

| Backend | Waypoints | Map cells at 5 cm | Known room area | Occupied surface RMSE | Scan RMSE while stationary / moving | Scan receive rate |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Fallback | 4/4 | 100 × 100 | 68.95% | 0.0181 m | <0.001 / 0.0706 m | 10.00 Hz |
| Gazebo Harmonic | 4/4 | 115 × 164 | 34.75% | 0.8001 m | 0.9074 / 1.0018 m | 10.00 Hz |

The Gazebo rate was 0.9999 simulated scan-stamp seconds per wall second. The map error measures occupied pixels against the nearest nominal SDF surface without registering the maps, so it includes any global offset. The range error compares matched scan and planar pose against SDF ray intersections. The [Gazebo logs](https://github.com/KidusEyob20/GradProject/actions/runs/47910129079/job/146945027427) and [Gazebo artifact](https://github.com/KidusEyob20/GradProject/actions/runs/47910129079/artifacts/16100277329) preserve the maps and timing data.

The follow-up ran without SLAM and left both backends unchanged. Gazebo's stationary range RMSE was 0.0105 m at spawn and 1.3015 m after a 52° turn and settle. The fallback stayed below 0.001 m at both headings. Searching a constant angular shift and both scan directions still left 1.0141 m RMSE for Gazebo after the turn. The mismatch is therefore visible in the LiDAR/planar-pose pair before SLAM. The test does not isolate the Gazebo sensor/render pose, 3D body attitude, or the published planar pose. The physical cause and repair remain open. [Stationary scan run](https://github.com/KidusEyob20/GradProject/actions/runs/47911325554) · [Fallback raw scans](https://github.com/KidusEyob20/GradProject/actions/runs/47911325554/artifacts/16101920143) · [Gazebo raw scans](https://github.com/KidusEyob20/GradProject/actions/runs/47911325554/artifacts/16101540519)

## SLAM Toolbox disturbance pilot

| Fallback profile, seed 0 | Waypoints | Known room area | Occupied surface RMSE |
| --- | ---: | ---: | ---: |
| Ideal | 4/4 | 68.54% | 0.0159 m |
| Position drift | 4/4 | 71.30% | 0.0180 m |
| Yaw drift | 4/4 | 68.83% | 0.0136 m |
| LiDAR noise | 4/4 | 71.83% | 0.0393 m |
| Combined | 4/4 | 71.30% | 0.0413 m |

The position and yaw profile coefficients were 0.025 in their respective model units, and the range noise standard deviation was 0.030 m. All five profiles ran the same goals with closed-loop feedback. This is one seed and one run per profile. The effect includes changes to the executed trajectory. Multiple paired seeds or command replay would be required to estimate sensitivity independently of control feedback. [Disturbance logs](https://github.com/KidusEyob20/GradProject/actions/runs/47910129079/job/146945026694) · [Disturbance artifact](https://github.com/KidusEyob20/GradProject/actions/runs/47910129079/artifacts/16100249547)

## Reproduction

The branch stores the simulator changes as a patch. From a clean checkout of this validation branch on Ubuntu 24.04 with the ROS dependencies installed, the [main workflow](.github/workflows/hazardscout-v2-live.yml) performs these steps. The [stationary workflow](.github/workflows/hazardscout-v2-scan-geometry.yml) records the second experiment and raw scans independently.

```bash
git fetch --no-tags https://github.com/KidusEyob20/GradProject.git 30651ef7ca394ed55207578984df47618bb79539
git checkout FETCH_HEAD -- robot_simulation
git apply --check --exclude='.github/*' hazardscout-v2-source.patch
git apply --exclude='.github/*' hazardscout-v2-source.patch
source /opt/ros/jazzy/setup.bash
colcon build --base-paths robot_simulation --packages-select hazardscout_sim
source install/setup.bash
ROS_DOMAIN_ID=81 bash robot_simulation/tests/experimental_validation.bash safety evidence/live-safety
ROS_DOMAIN_ID=84 bash robot_simulation/tests/experimental_validation.bash navigation evidence/live-v2
ROS_DOMAIN_ID=88 bash robot_simulation/tests/experimental_validation.bash mapping evidence/mapping-fallback fallback
ROS_DOMAIN_ID=89 LIBGL_ALWAYS_SOFTWARE=1 EGL_PLATFORM=surfaceless bash robot_simulation/tests/experimental_validation.bash mapping evidence/mapping-gazebo gazebo
ROS_DOMAIN_ID=90 HAZARDSCOUT_SEED=0 bash robot_simulation/tests/experimental_validation.bash disturbances evidence/disturbances-seed-0
```
