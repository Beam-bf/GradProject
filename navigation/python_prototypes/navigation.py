
import heapq
import csv
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

GRID_SIZE = 20
CELL_SIZE = 0.25  # Each cell represents 0.25 m
OUTPUT_DIR = Path("results")
OUTPUT_DIR.mkdir(exist_ok=True)


def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar(grid, start, goal):
    rows, cols = grid.shape

    if grid[start] or grid[goal]:
        return None

    queue = [(heuristic(start, goal), 0, start)]
    best_cost = {start: 0}
    parent = {}

    while queue:
        _, cost, current = heapq.heappop(queue)

        if cost != best_cost[current]:
            continue

        if current == goal:
            path = [current]
            while current in parent:
                current = parent[current]
                path.append(current)
            return path[::-1]

        for dr, dc in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            neighbor = (current[0] + dr, current[1] + dc)

            if not (
                0 <= neighbor[0] < rows
                and 0 <= neighbor[1] < cols
            ):
                continue

            if grid[neighbor] == 1:
                continue

            new_cost = cost + 1

            if new_cost < best_cost.get(neighbor, float("inf")):
                best_cost[neighbor] = new_cost
                parent[neighbor] = current
                priority = new_cost + heuristic(neighbor, goal)
                heapq.heappush(
                    queue, (priority, new_cost, neighbor)
                )

    return None


def create_scenario(name):
    grid = np.zeros((GRID_SIZE, GRID_SIZE), dtype=int)
    start = (2, 2)
    goal = (17, 17)

    if name == "clear_path":
        pass

    elif name == "obstacle_avoidance":
        grid[4:15, 6:9] = 1
        grid[10:13, 12:18] = 1

    elif name == "blocked_goal":
        # A complete obstacle wall separates start and goal.
        grid[10, :] = 1

    return grid, start, goal


def run_scenario(name):
    grid, start, goal = create_scenario(name)
    path = astar(grid, start, goal)

    fig, ax = plt.subplots(figsize=(7, 7))

    ax.imshow(
        grid,
        cmap="Greys",
        origin="lower",
        extent=[0, 5, 0, 5],
        interpolation="nearest"
    )

    if path:
        x = [(c + 0.5) * CELL_SIZE for r, c in path]
        y = [(r + 0.5) * CELL_SIZE for r, c in path]
        ax.plot(x, y, "b-", linewidth=2, label="A* Path")
        steps = len(path) - 1
        distance = steps * CELL_SIZE
        result = "PATH FOUND"
    else:
        steps = None
        distance = None
        result = "NO PATH"

    ax.scatter(
        [(start[1] + 0.5) * CELL_SIZE],
        [(start[0] + 0.5) * CELL_SIZE],
        color="green", s=110, label="Start"
    )
    ax.scatter(
        [(goal[1] + 0.5) * CELL_SIZE],
        [(goal[0] + 0.5) * CELL_SIZE],
        color="red", s=110, label="Goal"
    )

    ax.set_title(f"HazardScout — {name.replace('_', ' ').title()}")
    ax.set_xlabel("X (meters)")
    ax.set_ylabel("Y (meters)")
    ax.set_xlim(0, 5)
    ax.set_ylim(0, 5)
    ax.grid(alpha=0.2)
    ax.legend()

    filename = OUTPUT_DIR / f"{name}.png"
    fig.savefig(filename, dpi=200)
    plt.close(fig)

    print(f"{name}: {result}, steps={steps}, distance={distance}")

    return {
        "scenario": name,
        "result": result,
        "steps": steps if steps is not None else "",
        "path_distance_m": distance if distance is not None else ""
    }


scenarios = [
    "clear_path",
    "obstacle_avoidance",
    "blocked_goal"
]

results = [run_scenario(name) for name in scenarios]

with open(OUTPUT_DIR / "results.csv", "w", newline="") as f:
    writer = csv.DictWriter(
        f,
        fieldnames=["scenario", "result", "steps", "path_distance_m"]
    )
    writer.writeheader()
    writer.writerows(results)

print("\nAll three scenarios completed.")
print("Results saved in:", OUTPUT_DIR.resolve())

