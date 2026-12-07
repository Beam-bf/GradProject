# Abdullah module verification

- Baseline: [PR #1](https://github.com/Beam-bf/GradProject/pull/1), head `d1d71ecb24f6686148d3b03183788de2e0552fea`.
- Environment for these results: Ubuntu 24.04.5 LTS, ROS 2 Jazzy, Python 3.12.3, official `ros:jazzy-ros-base` amd64 image digest `sha256:313e3181d9a2c5251c0dc5fa1abef400c40fd61321302b1b3b649ef3e2f77dcb`.
- Unit/integration tests: 3 passed, covering synthetic thermal frame shape, gas persistence and missing readings, replay, valid event handling, duplicate rejection, HTTP retrieval, and log persistence after reopening.
- Live ROS smoke run: existing thermal detector and the new bridge published and received real ROS 2 messages using **simulated sensor values**. The dashboard API returned 16 events, including all four gas states and thermal SAFE and HAZARD. The largest observed event-to-database interval in that one run was 0.003 s, not a browser or hardware latency measurement. See [raw summary](ros2-smoke.json).
- Physical thermal/gas sensors and physical robot behavior were not tested. No real temperature, gas concentration, hazard position, or safety performance is inferred.

## Shared simulation environment preflight (December 7, 2026)

The team setup check recognized Ubuntu 24.04, ROS 2 Jazzy, Python/NumPy, Gazebo Harmonic 8.15.0, Nav2 bringup and its TB3 simulator package, and SLAM Toolbox. This was a package and executable check, not proof of a complete native install: the rootless cloud runtime rejected some OS-level package setup steps.

The headless Gazebo run was blocked in this cloud environment. Gazebo and its bridge exited before the scan/odometry checks could run; a separate launch confirmed an `Operation not permitted` failure during Gazebo's network transport initialization. No full Gazebo or Nav2 mission pass is claimed. The unchanged GP1 ROS fallback built and published `/scan` (`laser_frame`) and `/odom` (`odom`) in the cloud. That is a topic smoke check, not a navigation validation. The results for Abdullah's dashboard above are unchanged.

## Final sensing and dashboard validation (December 7, 2026)

- Six automated checks passed on ROS 2 Jazzy after adding defensive handling for missing/invalid robot transforms. The prior version stopped on an injected infinite translation. After the fix the bridge kept receiving events under NaN and infinite translation injection, with null robot poses.
- The unchanged smoke script produced 16 simulated events: gas SAFE, MOVE_CLOSER, HAZARD and NO_READING; thermal SAFE and HAZARD. The maximum observed producer-to-SQLite interval was 0.005 s in this run. The independent pre-fix rerun had 15 events with the same state coverage as the earlier 16-event result.
- A separate live ROS probe on the corrected bridge compared 15 HTTP rows with SQLite, verified UTC timestamps and database integrity, saw a null pose before TF was available and a known fixture pose after TF was provided, and verified that invalid pose payloads were rejected.
- A combined fallback run completed 4/4 waypoints in 34.2 s and logged 80 events; 12 gas and 59 thermal events matched moving odometry. This is a fallback software result and does not verify Gazebo, Nav2, or physical sensor accuracy.
- See [handoff and evidence](final/TEAM-HANDOFF.md) for the report, architecture, screenshots, event export, validation output and reproducibility steps.
