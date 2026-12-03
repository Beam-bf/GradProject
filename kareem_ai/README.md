# Kareem: heat detection AI

Simulated heat only. The heat sensor arrives next semester.

- `python3 demo_events.py`: prints example events (needs numpy, no ROS)
- `python3 virtual_thermal.py --target hot --lens BAB`: live demo
- `hazard_event.py`: the event format, with a checker Abdullah can import

## Event format, PROPOSAL 0.1 (Abdullah to confirm)

Topic `/hazard_event`, type `std_msgs/msg/String`, one JSON object per message.

| Field | Meaning |
|---|---|
| event_id, timestamp | unique id, UTC time |
| kind | thermal, gas or combined |
| decision | SAFE, MOVE_CLOSER, HAZARD, NO_READING |
| severity | none, check, standard, high (high = combined hazard) |
| simulated | true while the heat data is simulated. The dashboard must show it |
| probability, max_temp_c, distance_m | numbers, or null when unknown |
| robot_pose | x, y (m) and yaw (rad) in the `map` frame, or null. It is where the ROBOT was, not where the hazard is |
| model, note, source, schema_version, frame_id | extra information |

Questions for Abdullah: same topic for gas events? Show SAFE events or only alarms? Same 5 s time start as the report (event creation)?

## ROS 2 package `hazard_ai` (Jazzy, simulation)

A virtual heat camera rides on the simulated robot. It uses the robot's real pose (TF from the hot spots' frame, normally `map`, to `base_link`; with Nav2 + AMCL set '2D Pose Estimate' first) and `/scan` (walls hide hot spots), draws a SIMULATED 32 x 24 heat picture of the typed-in hot spots in `config/sources.yaml`, runs model v3 and publishes `/hazard_event` 2 times a second.

```
cd ~/gp_ws && colcon build --packages-select hazard_ai && source install/setup.bash
ros2 launch hazard_ai thermal.launch.py          # with the Gazebo sim running
ros2 topic echo /hazard_event
```

### Lightweight run (no Gazebo, TF or /scan)

`frame_player` plays a scripted SIMULATED approach (hot 150 C target from 3.0 m to 0.5 m, then a warm 45 C one)
on `thermal/image` and `thermal/range`. `hazard_detector` (`detector_node.py`, rule in `detector.py`) turns
each picture into one `/hazard_event`. HAZARD only when the flagged target is 1 m or closer.
Expected: hot is MOVE_CLOSER beyond 1 m, then HAZARD. The warm target is ALSO flagged far away
(MOVE_CLOSER at 1.5 to 3.0 m) and cleared (SAFE) at 1 m or closer.
Rule notes: `detector.py` is the reference rule for this node. It judges one picture; `virtual_thermal.py`
and `view.py` use the middle value of several. A distance counts only when it is 0.4 to 3.5 m; otherwise
it is unknown and a flagged target gives MOVE_CLOSER (`virtual_thermal.py` says NO_READING instead).
A `thermal/range` reading is used once, and only when at most `range_max_age_s` (0.2 s) old.

```
cd ~/gp_ws && colcon build --packages-select hazard_ai && source install/setup.bash
ros2 launch hazard_ai lightweight.launch.py      # options: rate_hz:=2.0 lens:=BAA (or BAB)
ros2 topic echo /hazard_event                    # in a second terminal
```

Review pack for the team: `DELIVERABLES.md`.

Other files: `capture_mlx90640.py` is the lab capture tool for when the sensor arrives (`--source sim` runs without a sensor). It is NOT yet tested on the real sensor, and the i2c mode may need a newer Python than the robot's 3.6.9. One-page summary: `results/summary_v2.png` (and `.pdf`); pipeline slide: `results/pipeline_v1.png`. Both say SIMULATED heat data.

Tests without ROS or pytest, from this folder: `python3 test/test_view.py` and `python3 test/test_detector.py`
(needs numpy). With pytest installed, `python3 -m pytest test` also works.
Status: logic tested without ROS; not yet run inside ROS 2.
Prepared with AI assistance (Claude).
