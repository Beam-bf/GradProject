# Abdullah module verification

- Baseline: [PR #1](https://github.com/Beam-bf/GradProject/pull/1), head `d1d71ecb24f6686148d3b03183788de2e0552fea`.
- Environment for these results: Ubuntu 24.04.5 LTS, ROS 2 Jazzy, Python 3.12.3, official `ros:jazzy-ros-base` amd64 image digest `sha256:313e3181d9a2c5251c0dc5fa1abef400c40fd61321302b1b3b649ef3e2f77dcb`.
- Unit/integration tests: 3 passed, covering synthetic thermal frame shape, gas persistence and missing readings, replay, valid event handling, duplicate rejection, HTTP retrieval, and log persistence after reopening.
- Live ROS smoke run: existing thermal detector and the new bridge published and received real ROS 2 messages using **simulated sensor values**. The dashboard API returned 16 events, including all four gas states and thermal SAFE and HAZARD. The largest observed event-to-database interval in that one run was 0.003 s, not a browser or hardware latency measurement. See [raw summary](ros2-smoke.json).
- Physical thermal/gas sensors and physical robot behavior were not tested. No real temperature, gas concentration, hazard position, or safety performance is inferred.
