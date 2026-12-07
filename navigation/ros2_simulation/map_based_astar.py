
#!/usr/bin/env python3

import heapq
import math
import json
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

ROOT = Path(__file__).resolve().parents[2]

MAP_DIR = ROOT / "navigation/results/coverage_extended"
OUT = ROOT / "navigation/results/map_based_astar"

ROBOT_RADIUS = 0.21
SAFETY_MARGIN = 0.07

START = (1.0, 1.0)
GOAL = (4.5, 2.9)


def inflate_obstacles(blocked, resolution):
    # Additional allowance for grid discretisation
    clearance = (
        ROBOT_RADIUS + SAFETY_MARGIN
        + math.sqrt(2) * resolution
    )

    n = math.ceil(clearance / resolution)
    h, w = blocked.shape

    padded = np.pad(
        blocked, n,
        constant_values=True
    )

    inflated = blocked.copy()

    for dr in range(-n, n + 1):
        for dc in range(-n, n + 1):

            if math.hypot(dr, dc) * resolution <= clearance:
                inflated |= padded[
                    n + dr:n + dr + h,
                    n + dc:n + dc + w
                ]

    return inflated


def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(blocked, start, goal):
    h, w = blocked.shape

    def valid(cell):
        r, c = cell
        return (
            0 <= r < h
            and 0 <= c < w
            and not blocked[r, c]
        )

    if not valid(start) or not valid(goal):
        return None

    queue = [(heuristic(start, goal), 0, start)]
    costs = {start: 0}
    parent = {}

    while queue:
        _, cost, current = heapq.heappop(queue)

        if cost != costs[current]:
            continue

        if current == goal:
            path = [current]

            while current in parent:
                current = parent[current]
                path.append(current)

            return path[::-1]

        for dr, dc in [
            (1, 0), (-1, 0),
            (0, 1), (0, -1)
        ]:
            neighbor = (
                current[0] + dr,
                current[1] + dc
            )

            if not valid(neighbor):
                continue

            new_cost = cost + 1

            if new_cost < costs.get(
                neighbor, float("inf")
            ):
                costs[neighbor] = new_cost
                parent[neighbor] = current

                heapq.heappush(queue, (
                    new_cost + heuristic(neighbor, goal),
                    new_cost,
                    neighbor
                ))

    return None


def run_tests():
    grid = np.zeros((10, 10), dtype=bool)

    path = astar(grid, (1, 1), (8, 8))
    assert path is not None
    assert len(path) - 1 == 14

    print("PASS: Clear route")

    grid[1:9, 4] = True
    path = astar(grid, (1, 1), (8, 8))

    assert path is not None
    assert all(not grid[p] for p in path)
    assert len(path) - 1 > 14

    print("PASS: Obstacle detour")

    grid[:, 4] = True
    assert astar(grid, (1, 1), (8, 8)) is None

    print("PASS: Completely blocked route")

    assert astar(grid, (1, 1), (5, 4)) is None

    print("PASS: Occupied destination")

    grid = np.zeros((40, 40), dtype=bool)
    grid[15, 15] = True

    inflated = inflate_obstacles(grid, 0.05)

    assert inflated[15, 19]
    assert inflated[0, 15]
    assert not inflated[15, 25]

    print("PASS: Obstacle and boundary inflation")


def main():
    run_tests()

    OUT.mkdir(parents=True, exist_ok=True)

    with open(MAP_DIR / "inspection_map.yaml") as f:
        cfg = yaml.safe_load(f)

    resolution = float(cfg["resolution"])
    ox, oy, yaw = cfg["origin"]

    if abs(yaw) > 1e-8:
        raise ValueError(
            "Rotated map origin not supported"
        )

    if cfg.get("mode") != "trinary":
        raise ValueError("Expected trinary map")

    image = np.array(
        Image.open(
            MAP_DIR / cfg["image"]
        ).convert("L")
    )

    probability = image.astype(float) / 255.0

    if not cfg.get("negate", 0):
        probability = 1.0 - probability

    # Unknown and occupied cells are both blocked.
    free = probability < cfg["free_thresh"]

    # Convert image rows into upward world Y.
    free = np.flipud(free)

    blocked = ~free

    inflated = inflate_obstacles(
        blocked, resolution
    )

    height, width = free.shape

    def world_to_grid(x, y):
        col = math.floor((x - ox) / resolution)
        row = math.floor((y - oy) / resolution)
        return row, col

    def grid_to_world(cell):
        row, col = cell
        return (
            ox + (col + 0.5) * resolution,
            oy + (row + 0.5) * resolution
        )

    start = world_to_grid(*START)
    goal = world_to_grid(*GOAL)

    path = astar(inflated, start, goal)

    world_path = (
        [grid_to_world(p) for p in path]
        if path else []
    )

    length = (
        (len(path) - 1) * resolution
        if path else None
    )

    result = {
        "status": "PATH FOUND" if path else "NO SAFE PATH",
        "requested_start": START,
        "requested_goal": GOAL,
        "resolution_m": resolution,
        "map_origin": [ox, oy, yaw],
        "robot_radius_m": ROBOT_RADIUS,
        "safety_margin_m": SAFETY_MARGIN,
        "path_cells": len(world_path),
        "planned_distance_m": length,
        "path_coordinates": world_path
    }

    with open(OUT / "planned_path.json", "w") as f:
        json.dump(result, f, indent=4)

    print("\nHAZARDSCOUT MAP-BASED A*")
    print("=" * 40)
    print("Status:", result["status"])
    print("Start:", START)
    print("Goal:", GOAL)
    print("Path cells:", len(world_path))
    print("Planned distance (m):", length)

    # Visualise the collision-aware planning grid
    display = np.zeros(free.shape, dtype=int)
    display[inflated] = 1
    display[blocked] = 2

    fig, ax = plt.subplots(figsize=(8, 8))

    ax.imshow(
        display,
        origin="lower",
        extent=[
            ox, ox + width * resolution,
            oy, oy + height * resolution
        ],
        cmap=ListedColormap([
            "white", "#efbd65", "#333333"
        ]),
        vmin=0,
        vmax=2,
        interpolation="nearest"
    )

    ax.plot(
        [START[0], GOAL[0]],
        [START[1], GOAL[1]],
        "r--", linewidth=1.5,
        label="Direct route"
    )

    if world_path:
        px, py = zip(*world_path)

        ax.plot(
            px, py,
            color="blue",
            linewidth=2.5,
            label="A* planned path"
        )

    ax.scatter(
        *START, color="green",
        s=100, label="Start", zorder=5
    )

    ax.scatter(
        *GOAL, color="red",
        s=100, label="Goal", zorder=5
    )

    ax.set_title(
        "HazardScout — Occupancy Map-Based A*\n"
        + result["status"]
    )

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_aspect("equal")
    ax.legend(loc="upper center")

    fig.text(
        0.5, 0.02,
        "Black: occupied/unknown | Orange: inflated exclusion zone",
        ha="center", fontsize=9
    )

    fig.savefig(
        OUT / "planned_path.png",
        dpi=300, bbox_inches="tight"
    )

    plt.close(fig)

    print("Results saved to:", OUT)


if __name__ == "__main__":
    main()
