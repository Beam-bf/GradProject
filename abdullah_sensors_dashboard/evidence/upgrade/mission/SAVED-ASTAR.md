# Separate saved-map A* test

The archived route was executed on Kidus's ROS fallback simulator, not recalculated on the independent live SLAM map. The dashboard displayed the route only after exact comparison with the archived map. Use these commands only for the matching fallback room with nominal map/odometry alignment. The fixed identity transform is an explicit simulation fixture, not a localization step.

Reuse the pinned ROS underlay and combined source build from the [team interface](../TEAM-INTERFACE.md). Choose an unused domain such as 101. Use `use_sim_time:=false` in the fallback and do not run SLAM Toolbox concurrently with the fixed fixture. From the repo root, start separate terminals for the simulator, map server, TF and bridge:

```bash
ros2 launch hazardscout_sim simulation.launch.py backend:=fallback
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$(pwd)/navigation/results/coverage_extended/inspection_map.yaml"
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --yaw 0 --pitch 0 --roll 0 --frame-id map --child-frame-id odom
python3 abdullah_sensors_dashboard/ros_bridge.py --integrated --demo-inputs \
  --route-file navigation/results/map_based_astar/tracking_route.json \
  --route-map navigation/results/coverage_extended/inspection_map.yaml \
  --gas-source 3.45 0.55 0.65 --port 18900 --log /tmp/hazardscout-astar-new.sqlite3
```

Configure and activate `/map_server` with `ros2 lifecycle set /map_server configure` and `ros2 lifecycle set /map_server activate`. Verify `/state.json` shows the 101 × 101 grid with its exact saved route and indicates the robot is at (1 m, 1 m, 0 rad) before motion. If these conditions are not true, stop the test and do not assume that coordinates align. Activate only Kareem's camera. Run the original Beamlak route executor from the root:

```bash
ros2 launch hazard_ai thermal.launch.py params:="$(pwd)/abdullah_sensors_dashboard/evidence/upgrade/tools/thermal-saved-route.yaml" use_sim_time:=false
python3 navigation/ros2_simulation/execute_astar.py --ros-args -p use_sim_time:=false
```

Verified: 3/3 destination waypoints in 63.3 s, 132 simulated events logged, with 19 thermal and 1 gas HAZARD during measured motion. Four saved route points include the starting position. A stale timestamp on a static map reflects publication age, not deletion of the map. The dashboard map shows robot observation positions, not locations of real or inferred sources. The [recorded-state screenshot](recorded-astar-route.png) was rendered from the captured end-of-run response. Other evidence: [raw report](astar-report.json), [destination metrics](astar-mission.csv).
