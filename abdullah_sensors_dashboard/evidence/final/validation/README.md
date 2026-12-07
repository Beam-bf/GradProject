# Validation evidence

- `automated-tests.txt`: six tests passed under ROS 2 Jazzy (three existing checks plus three ROS pose checks). Without ROS, the three ROS-specific tests skip.
- `ros-smoke-result.json`: unchanged smoke script after the pose fix; domain 79 and localhost discovery. `ros-smoke-before-fix.json` records independent pre-fix domain 77; the prior 16-event run remains in the parent evidence directory.
- `probe-result.json` and `events-export.json`: separate final live ROS run, domain 192; the saved API snapshot matches the corresponding SQLite rows. A TF fixture supplied (1.25 m, −0.75 m, 0 rad) after the initial no-TF phase. These are fixture coordinates, not coordinates from the inspection route.
- `sample-gas-event.json` and `sample-thermal-event.json`: raw schema 0.1 events from the independent probe.
- `invalid-transform-before-fix.txt` and `invalid-transform-live.txt`: on isolated domains 80 and 81, the dynamic test published NaN and infinite translations separately. The corrected bridge kept running for both, and SQLite retained all four gas decisions with null pose.
- `dashboard-validation.png`: actual dashboard rendering of the reopened pre-fix independent ROS database (domain 78), with the same dashboard UI, not a static illustration or a physical sensor result.
