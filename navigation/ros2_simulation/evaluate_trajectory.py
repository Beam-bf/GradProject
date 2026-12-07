
import csv
import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT / "navigation/results"
OUT = RESULTS / "astar_execution"

with open(RESULTS / "map_based_astar/tracking_route.json") as f:
    plan = json.load(f)

planned = np.array(plan["tracking_waypoints"])

with open(OUT / "trajectory.csv") as f:
    rows = list(csv.DictReader(f))

actual = np.array([
    [float(r["x_m"]), float(r["y_m"])]
    for r in rows
])

if len(actual) < 2 or not np.isfinite(actual).all():
    raise RuntimeError("Invalid trajectory data")


def point_segment_distance(p, a, b):
    v = b - a
    denominator = np.dot(v, v)

    if denominator == 0:
        return np.linalg.norm(p - a)

    t = np.clip(
        np.dot(p - a, v) / denominator,
        0, 1
    )

    return np.linalg.norm(p - (a + t * v))


errors = np.array([
    min(
        point_segment_distance(p, a, b)
        for a, b in zip(planned, planned[1:])
    )
    for p in actual
])

planned_length = np.linalg.norm(
    np.diff(planned, axis=0), axis=1
).sum()

actual_length = np.linalg.norm(
    np.diff(actual, axis=0), axis=1
).sum()

metrics = {
    "trajectory_samples": len(actual),
    "planned_distance_m": float(planned_length),
    "executed_distance_m": float(actual_length),
    "mean_path_deviation_m": float(errors.mean()),
    "max_path_deviation_m": float(errors.max()),
    "rmse_path_deviation_m": float(
        np.sqrt(np.mean(errors ** 2))
    ),
    "final_goal_error_m": float(
        np.linalg.norm(actual[-1] - planned[-1])
    )
}

with open(OUT / "trajectory_metrics.json", "w") as f:
    json.dump(metrics, f, indent=4)

for key, value in metrics.items():
    print(f"{key}: {value:.4f}")

# Load the actual SLAM map
map_dir = RESULTS / "coverage_extended"

with open(map_dir / "inspection_map.yaml") as f:
    cfg = yaml.safe_load(f)

image = np.array(
    Image.open(map_dir / cfg["image"]).convert("L")
)

res = float(cfg["resolution"])
ox, oy, yaw = cfg["origin"]

if abs(yaw) > 1e-8:
    raise ValueError("Rotated map origin not supported")

height, width = image.shape

fig, ax = plt.subplots(figsize=(9, 8))

ax.imshow(
    np.flipud(image),
    cmap="gray",
    vmin=0,
    vmax=255,
    origin="lower",
    extent=[
        ox, ox + width * res,
        oy, oy + height * res
    ]
)

ax.plot(
    planned[:, 0], planned[:, 1],
    "--", color="blue", linewidth=3,
    label="Planned A* route"
)

ax.plot(
    actual[:, 0], actual[:, 1],
    color="red", linewidth=1.8,
    label="Executed trajectory"
)

ax.scatter(
    *planned[0], color="green",
    s=90, label="Start", zorder=5
)

ax.scatter(
    *planned[-1], color="orange",
    s=90, label="Goal", zorder=5
)

ax.set_title(
    "HazardScout — Planned vs Executed Trajectory"
)

ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_aspect("equal")
ax.grid(alpha=0.15)
ax.legend(loc="upper left")

fig.savefig(
    OUT / "trajectory_comparison.png",
    dpi=300, bbox_inches="tight"
)

plt.close(fig)

print("\nResults saved:", OUT)
