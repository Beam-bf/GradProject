# GP1 dashboard upgrade: team interface and rerun

The original GP1 evidence remains in the parent [evidence folder](../). This upgrade is confined to `abdullah_sensors_dashboard/`; no changes to simulator, SLAM, path planner or classifier. These are verified interfaces and a proposed team demo setup, not a record of teammate sign-off.

## Components and sources

| Owner | Interface in the tested setup |
| --- | --- |
| Kidus | `hazardscout_sim` fallback backend provides `/scan`, `/odom`, and odom → robot TF. |
| Beamlak | SLAM Toolbox provides transient-local `nav_msgs/msg/OccupancyGrid` on `/map` and map → odom. A live `nav_msgs/msg/Path` can be received on `/plan` (override `--path-topic`). The supplied GP1 controllers consume saved routes and do not publish that topic. |
| Kareem | Run **one** pose-coupled `thermal_node`. It publishes `/thermal/image` and thermal JSON on `/hazard_event` (`std_msgs/msg/String`, schema 0.1). Its virtual source-marker topic is not displayed as estimated locations. |
| Abdullah | `ros_bridge.py --integrated --demo-inputs` subscribes to the above inputs, publishes only synthetic gas events, and serves a read-only dashboard. Integrated mode rejects `--thermal-input`; do not also launch the old detector, frame player, or replay publisher. |

The map viewport uses the occupancy grid's frame, origin (including yaw), resolution and lower-left grid coordinates. It uses a fresh map-to-base TF or fresh odometry projected at its timestamp. The bridge preserves each producer's raw schema; an overlay is a **robot observation position**, not the hazard source. If an observation is in a different frame, it is projected at the event timestamp only when the event/TF clock bases align. If this transform is unavailable, the raw event still logs with no transformed marker. In a simulation-clock run, schema 0.1's UTC event timestamp cannot safely drive a cross-frame ROS lookup, so those overlays are omitted. Same-frame observations still work. The thermal health badge monitors both a correctly formed, freshly stamped camera stream and classifier decisions; it is not a hardware diagnostic.

Confirmed observations remain independent of the recent-event table and of the robot's current position. Each run defaults to a new map identity. To reopen compatible map markers after restart, keep the same database, `--map-id`, and matching localization/map frame; never reuse a map ID for a different map or reset coordinate alignment. If no reliable map/session match exists, still use the SQLite event log. Unpositioned events are not retrospectively pinned to a guessed pose.

### Which path is shown?

1. A fresh ROS planner path transformed into the displayed grid frame.
2. An optional saved Beamlak A* tracking route, explicitly labelled **not a live plan**. Both the map geometry and decoded trinary occupancy cells must match its specified reference PGM. The evaluator does not treat a saved route as safe to execute.
3. The measured robot trail if neither is available. It shows where the robot went, not where it will go.

## Rerun: Ubuntu 24.04 / ROS 2 Jazzy

Pin team inputs for reproducibility: Kidus PR #1 `30651ef7ca394ed55207578984df47618bb79539`, Beamlak `beamlak-navigation-v2` at `fc9d0d883a31ef3189ec4aacc0a9a9b75bf8a919`, Kareem `kareem-ai-v2` at `ea1e4305832397a184e370c655ca1f45a21a45d2`, and the descendant Abdullah PR #2 commit containing this handoff. Checkout/merge in a disposable local branch, **without pushing team branches**. Do not resolve new upstream conflicts by overwriting teammate modules. This PR remains against the team's existing target; testing both V2 contributors does not silently merge their branches into it.

From the combined checkout:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths robot_simulation kareem_ai --packages-select hazardscout_sim hazard_ai
source install/setup.bash
export ROS_DOMAIN_ID=95 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Use an unused domain and repeat underlay/overlay sourcing and environment variables in every terminal. Use `LOCALHOST` only if all components run on the same computer. This ROS fallback run uses the system clock, `use_sim_time:=false`. Run each line in its own terminal, starting the waypoint node after the map, robot pose, and virtual camera are ready:

```bash
ros2 launch hazardscout_sim simulation.launch.py backend:=fallback
ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$(pwd)/navigation/ros2_simulation/slam_params.yaml" use_sim_time:=false
ros2 launch hazard_ai thermal.launch.py params:="$(pwd)/abdullah_sensors_dashboard/evidence/upgrade/tools/thermal-waypoint-demo.yaml" use_sim_time:=false
python3 abdullah_sensors_dashboard/ros_bridge.py --integrated --demo-inputs --log /tmp/hazardscout-new-run.sqlite3 --ros-args -p use_sim_time:=false
python3 navigation/ros2_simulation/waypoint_navigation_v2.py --ros-args -p use_sim_time:=false
```

Open `http://127.0.0.1:8765` on the robot/test host. Use a fresh database for an independent mission. Check `ros2 topic info /thermal/image -v` for a single virtual camera publisher and `ros2 topic info /hazard_event -v` for that node and the gas bridge. Capture `/state.json` and SQLite, retain the controller CSV, and use odometry timestamps when establishing the robot was moving during observed events.

For optional saved-route display append:

```bash
--route-file navigation/results/map_based_astar/tracking_route.json --route-map navigation/results/coverage_extended/inspection_map.yaml
```

For a separate pose-coupled gas simulation append `--gas-source 1.0 2.60 0.65`. The values are source x/y in the active grid's map frame and Gaussian radius in metres. The index is normalized 0–1 and **not ppm**. No valid robot pose gives no sample; two consecutive high samples are still needed for a confirmed gas alert.

## Limits

No hardware sensors, physical hazards, source localization, cloud Gazebo mission, or full autonomy are inferred. Browser timing is a same-host synthetic fixture, not an end-user latency SLA. Navigation outcomes are independent of the read-only dashboard, which publishes neither robot goals nor velocity.
