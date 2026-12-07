# Abdullah's HazardScout GP1 handoff

**Team review:** [PR #2](https://github.com/Beam-bf/GradProject/pull/2) targets `beamlak-navigation`. Beamlak leads review/merge and the combined mission; Kidus owns the simulator; Abdullah supplies the sensor/dashboard evidence and report section. No changes to teammate-owned modules are part of this handoff.

## Evidence map

- `Abdullah-Report.md`: Final hazard sensing and dashboard report prose.
- `dashboard-architecture.png`: Diagram for the report or slides.
- `dashboard-thermal-and-gas.png`: Browser capture of the dashboard reopening the stored baseline fallback-run ROS events; motion is verified separately.
- `validation/`: Standalone smoke run, automated test output, a separate ROS/SQLite probe and representative JSON events.
- `mission/`: Baseline result; the `mission/final/` directory contains the patched mission results and runbook.

For the complete launch and evidence procedure, see [fallback mission runbook](mission/final/TEAM-RUNBOOK.md).

## Shared interface for the combined demo

| Item | Configuration |
|---|---|
| Event topic and type | `/hazard_event`, `std_msgs/msg/String`; one JSON schema 0.1 object per message |
| Gas event publisher | Abdullah's `ros_bridge.py --demo-inputs`; include `--thermal-input` only if no other node is feeding the detector |
| Thermal event publisher | Exactly one `hazard_detector`, not a second classifier or a replay event publisher |
| Position source | Existing TF, `map ← odom ← base_link` when available; the latest map pose is a sampling position and can be null |
| Event time | ISO 8601 UTC wall time; the database has separate UTC `received_at`; ROS headers and timers use the ROS node's clock |
| ROS discovery | Agree on one unused `ROS_DOMAIN_ID` for all components, e.g. 79 on a single machine; use `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` for that arrangement |

On the team machine, open the dashboard using the localhost link printed by the bridge. Record at least one thermal and one gas event while `/odom` shows motion; retain the event log, odometry, and mission output rather than using a dashboard screenshot alone as motion evidence. Use a team-selected domain if 79 is in use. Do not claim a Gazebo/Nav2 pass from a lightweight fallback result.
