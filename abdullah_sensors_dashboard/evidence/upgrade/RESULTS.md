# Dashboard upgrade verification

## Integrated ROS mission · live SLAM and pose-coupled thermal AI

Kidus's fallback simulator, Beamlak's V2 waypoint controller and SLAM Toolbox, Kareem's single pose-coupled `thermal_node` with Random Forest V3, and the updated dashboard ran together in isolated domain 99 on Ubuntu 24.04 / ROS 2 Jazzy. Beamlak's controller reached **4 of 4 waypoints in 34.2 s**. The dashboard stored **83 simulated events**. Of these, **12 thermal and 3 gas HAZARD decisions** matched measured linear motion (nearest odometry sample no more than 150 ms from the event and absolute linear speed above 0.02 m/s). Individual gas and thermal examples both matched 0.16 m/s. These joins show concurrence; they are not latency measurements.

The live grid was 100 × 100 at 0.05 m/cell. The dashboard reported 109 measured trail points and retained 15 confirmed observation markers by mission end. These are robot sampling positions. The saved A* plan intentionally did not overlay the new grid because it did not match the archived reference map. The ROS graph confirmed `/thermal/image` had one publisher and `/hazard_event` had the thermal node and gas bridge.

- [Live desktop screenshot](mission/live-dashboard.png) and [live mobile screenshot](mission/live-mobile.png), taken while connected to the running mission.
- [Thermal and gas HAZARD table](mission/recorded-hazard-rows.png), rendered in Chromium afterward from the unmodified captured mission endpoint.
- [Mission summary](mission/waypoint-report.json), [waypoint CSV](mission/waypoint-mission.csv), [event export](mission/waypoint-events.json), and [thermal publisher graph](mission/thermal-publishers.txt). The evidence archive includes the mission SQLite database, odometry and captured browser state.

## Saved-map A* scenario

A separate domain-101 test served Beamlak's original 101 × 101 archived map via Nav2 map_server. The dashboard established exact grid-content and geometry matching and labelled the four-point route **Saved A* route (not a live plan)**. The test used an explicit fixed map-to-odom alignment for Kidus's fallback simulator and verified the expected start pose (1, 1, 0) before motion. The unmodified Beamlak A* route executor then reached **3 of 3 destination waypoints in 63.3 s**. The database recorded **132 simulated events**; **19 thermal and 1 gas HAZARD** matched movement. This separately exercises spatial gas generation, saved-route display and route tracking, not live SLAM localization or replanning.

See [saved-route verification and commands](mission/SAVED-ASTAR.md), [captured dashboard route](mission/recorded-astar-route.png), [raw summary](mission/astar-report.json), and [controller results](mission/astar-mission.csv). The route image is the real browser interface rendered afterward against the recorded endpoint, not a live screenshot.

## Input-to-browser alerts · same-host synthetic benchmark

| Path | Matched samples | Median | Maximum |
| --- | ---: | ---: | ---: |
| Thermal input → HAZARD row | 53 | 57.4 ms | 80.5 ms |
| Gas input → row, all emitted decisions | 10 | 107.0 ms | 116.8 ms |
| Decisive gas sample → HAZARD row | 3 | 107.0 ms | 116.8 ms |
| First high gas sample → HAZARD row, including persistence | 3 | 607.3 ms | 616.8 ms |

The thermal clock starts immediately before the real `VirtualView.look` call on Kareem's node, including virtual frame generation and classification. The gas clock starts immediately before sampling/classification. The probe joins each producer to a visible Chromium DOM row by the event UUID, with a separate two-animation-frame checkpoint. This includes ROS delivery, validation, persistence, HTTP polling and UI rendering. It is not a browser timestamp inferred from SQLite. The browser and producers were on the same host; the probe checked clock alignment (best round trip 0.74 ms, estimated offset −0.08 ms). The 250 ms polling phase and workload matter; these specific steady-state values do not bound future cases, and no physical display or sensor was timed. Static timing fixture uses one seeded virtual hot spot, not the navigation session.

See [browser timing results](latency/latency-summary.json), [raw browser joins](latency/browser-latency.json), and the two input traces. In a fresh output directory on the same host, source and build the pinned ROS overlay (see [team runbook](TEAM-INTERFACE.md)), then run:

```bash
# Terminal 1, isolated from any other thermal source:
ROS_DOMAIN_ID=194 bash abdullah_sensors_dashboard/evidence/upgrade/tools/run-latency-fixture.sh /tmp/hazard-latency-new

# Terminal 2, with Playwright installed and trusted Chromium available (set CHROMIUM_PATH if not using Playwright's Chromium):
out=/tmp/hazard-latency-new
PROBE_HAZARDS_PER_PATH=3 node abdullah_sensors_dashboard/evidence/upgrade/tools/probe.cjs \
  "$(cat "$out/url.txt")" "$out" "$out/thermal-input.jsonl,$out/gas-input.jsonl" 50
```

## Regression and spatial gas

- **16/16 automated ROS Jazzy tests passed**: invalid/duplicate events, missing or non-finite transforms, stale thermal inputs, map-axis handling, outdated path/map mismatch, and SQLite writes surviving reopen. [Test output](jazzy-tests.txt).
- The original, unchanged [smoke test](legacy-smoke.json) returned all four gas states and thermal SAFE/HAZARD among 16 simulated events. Producer-to-database time in that legacy check was at most 2 ms; this does **not** measure browser alert latency.
- [Spatial gas fixture](spatial-gas.json): synthetic source at (0,0), radius 0.65 m; the 3 m pose produced SAFE, the source-centre pose produced MOVE_CLOSER then HAZARD, expired TF produced NO_READING with no pose, and the confirmed map marker remained. There were no calibrated readings. The spatial fixture is separate from the mission's deterministic scripted gas sequence.

See [team interface and commands](TEAM-INTERFACE.md). No real heat/fire, gas concentration, hazard-source localization or Gazebo/hardware operation was validated.
