
#!/usr/bin/env python3

import os
import re
import time
import signal
import shutil
import tempfile
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
os.chdir(ROOT)

base = ROOT / "evidence"
base.mkdir(exist_ok=True)

OUT = Path(tempfile.mkdtemp(
    prefix="astar_repeatability_",
    dir=base
))

TRIALS = 3

def stop_process(process):
    if process is None:
        return

    if process.poll() is not None:
        return

    os.killpg(process.pid, signal.SIGINT)

    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def run_trial(number):
    folder = OUT / f"trial_{number:02d}"
    folder.mkdir()

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(91 + number)
    env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

    simulator = None
    controller = None

    print(f"\nSTARTING TRIAL {number}", flush=True)

    try:
        with open(folder / "simulator.log", "w") as log:
            simulator = subprocess.Popen(
                [
                    "ros2", "launch", "hazardscout_sim",
                    "simulation.launch.py",
                    "backend:=fallback"
                ],
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True
            )

        time.sleep(5)
        # Verify that simulator odometry is available.
        subprocess.run(
            ["ros2", "topic", "echo", "/odom", "nav_msgs/msg/Odometry", "--once"],
            env=env,
            stdout=subprocess.DEVNULL,
            stderr=None,
            timeout=30,
            check=True
        )

        log_path = folder / "controller.log"

        with open(log_path, "w") as log:
            controller = subprocess.Popen(
                [
                    "python3", "-u",
                    "navigation/ros2_simulation/execute_astar.py"
                ],
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True
            )

        deadline = time.monotonic() + 150

        while time.monotonic() < deadline:
            text = log_path.read_text()

            match = re.search(
                r"Results saved:\s*(\S+mission_results\.csv)",
                text
            )

            if match:
                csv_path = Path(match.group(1))

                if not csv_path.is_absolute():
                    csv_path = ROOT / csv_path

                for file in csv_path.parent.glob("*.csv"):
                    shutil.copy2(file, folder / file.name)

                success = "MISSION COMPLETE" in text

                status = (
                    "SUCCESS" if success else "FAILED"
                )

                duration = re.search(
                    r"MISSION COMPLETE in ([0-9.]+)",
                    text
                )

                print(f"Trial {number}: {status}")

                if duration:
                    print(
                        "Duration:",
                        duration.group(1), "seconds"
                    )

                return success

            if controller.poll() is not None:
                break

            time.sleep(0.5)

        print(f"Trial {number}: INCOMPLETE")
        return False

    except Exception as error:
        print(f"Trial {number}: ERROR — {error}")
        return False

    finally:
        stop_process(controller)
        stop_process(simulator)


revision = subprocess.check_output(
    ["git", "rev-parse", "HEAD"],
    text=True
).strip()

(OUT / "experiment_config.txt").write_text(
    f"Navigation commit: {revision}\n"
    "Simulator source revision: d1d71ec\n"
    "Backend: fallback\n"
    f"Trials: {TRIALS}\n"
    "Goal: (4.5, 2.9)\n"
    "Goal tolerance: 0.03 m\n"
    "Path deviation limit: 0.06 m\n"
)

results = []

for number in range(1, TRIALS + 1):
    results.append(run_trial(number))
    time.sleep(3)

summary = (
    f"Successful trials: {sum(results)}/{TRIALS}\n"
    f"Success rate: {100 * sum(results)/TRIALS:.1f}%\n"
)

(OUT / "summary.txt").write_text(summary)

print("\nFINAL REPEATABILITY RESULTS")
print("=" * 40)
print(summary)
print("Evidence saved to:", OUT)
