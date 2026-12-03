
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Simulation parameters
ROOM = 5.0
RES = 0.05
N = int(ROOM / RES)
RAYS = 90
RAY_STEP = 0.025
MAX_RANGE = 6.5

obstacles = [
    (1.8, 1.5, 2.3, 3.8),
    (3.0, 0.8, 3.7, 2.5),
    (3.2, 3.3, 4.2, 3.8)
]

Path("results").mkdir(exist_ok=True)


def occupied(x, y):
    if x <= 0 or x >= ROOM or y <= 0 or y >= ROOM:
        return True

    return any(
        x1 <= x <= x2 and y1 <= y <= y2
        for x1, y1, x2, y2 in obstacles
    )


def build_trajectory():
    # Safe, predefined route through the simulated room
    waypoints = [
        (1.0, 1.0),
        (1.0, 4.4),
        (4.5, 4.4),
        (4.5, 1.0)
    ]

    positions = []

    for start, end in zip(waypoints[:-1], waypoints[1:]):
        for t in np.linspace(0, 1, 15, endpoint=False):
            x = start[0] + t * (end[0] - start[0])
            y = start[1] + t * (end[1] - start[1])
            positions.append((x, y))

    positions.append(waypoints[-1])
    return np.array(positions)


def lidar_scan(x, y):
    measurements = []

    for angle in np.linspace(
        0, 2 * math.pi, RAYS, endpoint=False
    ):
        distance = RAY_STEP

        while distance < MAX_RANGE:
            px = x + distance * math.cos(angle)
            py = y + distance * math.sin(angle)

            if occupied(px, py):
                break

            distance += RAY_STEP

        measurements.append(
            (angle, min(distance, MAX_RANGE))
        )

    return measurements


def cell_at(x, y):
    c = int(x / RES)
    r = int(y / RES)

    if 0 <= r < N and 0 <= c < N:
        return (r, c)

    return None


def reconstruct_map(scans, poses, headings):
    # -1 = unknown, 0 = free, 1 = occupied
    grid = np.full((N, N), -1, dtype=np.int8)

    for measurements, (x, y), heading in zip(
        scans, poses, headings
    ):
        for angle, distance in measurements:
            world_angle = angle + heading

            # Mark traversed cells as free
            for d in np.arange(0, distance, RES / 2):
                px = x + d * math.cos(world_angle)
                py = y + d * math.sin(world_angle)
                cell = cell_at(px, py)

                if cell is not None and grid[cell] != 1:
                    grid[cell] = 0

            # Mark obstacle hit (if within sensor range)
            if distance < MAX_RANGE:
                px = x + distance * math.cos(world_angle)
                py = y + distance * math.sin(world_angle)
                cell = cell_at(px, py)

                if cell is not None:
                    grid[cell] = 1

    return grid


def make_noisy_poses(true_poses, seed=42):
    rng = np.random.default_rng(seed)

    # Accumulating position and heading errors
    position_error = np.cumsum(
        rng.normal(0, 0.025, size=true_poses.shape),
        axis=0
    )

    heading_error = np.cumsum(
        rng.normal(0, 0.012, size=len(true_poses))
    )

    estimated_poses = true_poses + position_error
    return estimated_poses, heading_error


def ground_truth_grid():
    result = np.zeros((N, N), dtype=np.int8)

    for r in range(N):
        for c in range(N):
            x = (c + 0.5) * RES
            y = (r + 0.5) * RES
            result[r, c] = int(occupied(x, y))

    return result


def map_error(grid, truth):
    known = grid != -1

    if not known.any():
        return float("nan"), 0

    mismatch = np.mean(grid[known] != truth[known])
    coverage = np.mean(known)

    return mismatch * 100, coverage * 100


# Run simulation
true_poses = build_trajectory()
true_headings = np.zeros(len(true_poses))

scans = [
    lidar_scan(x, y)
    for x, y in true_poses
]

estimated_poses, noisy_headings = make_noisy_poses(
    true_poses
)

ideal_map = reconstruct_map(
    scans, true_poses, true_headings
)

noisy_map = reconstruct_map(
    scans, estimated_poses, noisy_headings
)

truth = ground_truth_grid()

ideal_error, ideal_coverage = map_error(ideal_map, truth)
noisy_error, noisy_coverage = map_error(noisy_map, truth)

# Visualisation
from matplotlib.colors import ListedColormap, BoundaryNorm

cmap = ListedColormap(["#9ca3af", "white", "#263238"])
norm = BoundaryNorm([-1.5, -0.5, 0.5, 1.5], cmap.N)

fig, axes = plt.subplots(1, 3, figsize=(15, 5))

maps = [truth, ideal_map, noisy_map]
titles = [
    "Ground Truth",
    "Perfect Position",
    "Noisy Position Estimate"
]

for ax, grid, title in zip(axes, maps, titles):
    ax.imshow(
        grid,
        origin="lower",
        extent=[0, ROOM, 0, ROOM],
        cmap=cmap,
        norm=norm,
        interpolation="nearest"
    )
    ax.set_title(title)
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")

axes[0].plot(
    true_poses[:, 0], true_poses[:, 1],
    color="#0d9488", linewidth=1.5
)

fig.suptitle(
    "HazardScout - Effect of Pose Error on LiDAR Mapping"
)

fig.tight_layout()
fig.savefig("results/odometry_comparison.png", dpi=180)
plt.close(fig)

np.save("results/ideal_map.npy", ideal_map)
np.save("results/noisy_map.npy", noisy_map)

print("\nHazardScout Odometry Experiment")
print("--------------------------------")
print(f"Scan positions: {len(scans)}")
print(f"Simulated rays per scan: {RAYS}")
print(
    f"Perfect pose: error={ideal_error:.2f}%, "
    f"coverage={ideal_coverage:.2f}%"
)
print(
    f"Noisy pose:   error={noisy_error:.2f}%, "
    f"coverage={noisy_coverage:.2f}%"
)
print("Results saved in results/")

