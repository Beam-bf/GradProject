# GP1 fallback mission rerun with invalid-position guard

On December 7, 2026, the official Kidus fallback simulator, Beamlak's unchanged waypoint controller and SLAM Toolbox, Kareem's single thermal detector, and Abdullah's guarded bridge ran together on Ubuntu 24.04 / ROS 2 Jazzy using isolated ROS domain 85. The only executable code delta from the separate domain-79 baseline was the Abdullah bridge invalid-position guard in the validation checkout (SHA-256 `e444088c89467cd143652ebe9ec34884310c495090450b2229a933cb15edfc13`). This ordinary-TF rerun verifies that coordinated mission logging still works with the change; deliberate invalid TF is a separate focused validation.

- Waypoints: **4/4**. Mission controller: `MISSION COMPLETE in 34.2 seconds`. Mean waypoint error from rounded CSV: 0.0770 m.
- Stored simulated events: **80**. gas HAZARD: 3, gas MOVE_CLOSER: 3, gas NO_READING: 3, gas SAFE: 4, thermal HAZARD: 18, thermal SAFE: 49.
- Events during measured linear movement: **12 gas** and **59 thermal**. Criterion: event timestamp within mission window, nearest measured simulated /odom stamp within 150 ms and abs(odom.twist.twist.linear.x) > 0.02 m/s.
- Gas HAZARD example: 2026-12-07T15:35:32.558+00:00 UTC, matched with odometry showing 0.16 m/s, absolute alignment gap 0.0033 s.
- Thermal HAZARD example: 2026-12-07T15:35:32.102+00:00 UTC, matched with odometry showing 0.16 m/s, absolute alignment gap 0.0009 s.
- Gas map sampling pose: 12/13; thermal pose present: 0. Event-to-SQLite interval observed: 0.000 to 0.004 s. These are host-local timestamp observations, not browser latency or platform performance.

The ROS graph showed two event publishers (one thermal detector and one dashboard gas bridge) and one thermal image and one thermal range publisher. This demonstrates simulated fallback integration, not Gazebo, Nav2, physical hardware, calibrated gas concentration, or hazard-source localization. JSON exports, database, ROS graph evidence, mission CSV/log, odometry, and test harness are included. The team runbook uses the combined checkout and remains the preferred guide for reproducing this test on the target machine. The pose guard does not provide stale-transform detection or physical calibration.
