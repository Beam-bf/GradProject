
import json
import math
import numpy as np
import yaml
from PIL import Image

from map_based_astar import (
    ROOT, MAP_DIR, OUT, inflate_obstacles
)

with open(OUT / "planned_path.json") as f:
    plan = json.load(f)

if plan["status"] != "PATH FOUND":
    raise RuntimeError("No valid path available")

with open(MAP_DIR / "inspection_map.yaml") as f:
    cfg = yaml.safe_load(f)

res = float(cfg["resolution"])
ox, oy, yaw = cfg["origin"]

if abs(yaw) > 1e-8:
    raise ValueError("Rotated map not supported")

image = np.asarray(
    Image.open(MAP_DIR / cfg["image"]).convert("L")
)

prob = image.astype(float) / 255.0

if not cfg.get("negate", 0):
    prob = 1.0 - prob

free = np.flipud(prob < cfg["free_thresh"])
blocked = inflate_obstacles(~free, res)

height, width = blocked.shape


def intersects_box(a, b, xmin, ymin, xmax, ymax):
    lo, hi = 0.0, 1.0

    for p, d, mn, mx in [
        (a[0], b[0]-a[0], xmin, xmax),
        (a[1], b[1]-a[1], ymin, ymax)
    ]:
        if abs(d) < 1e-12:
            if p < mn or p > mx:
                return False
        else:
            t0, t1 = sorted(
                ((mn-p)/d, (mx-p)/d)
            )
            lo = max(lo, t0)
            hi = min(hi, t1)

            if lo > hi:
                return False

    return True


def clear_segment(a, b):
    for x, y in (a, b):
        if not (
            ox <= x < ox + width * res
            and oy <= y < oy + height * res
        ):
            return False

    c0 = max(0, math.floor(
        (min(a[0], b[0])-ox)/res)-1)
    c1 = min(width-1, math.floor(
        (max(a[0], b[0])-ox)/res)+1)

    r0 = max(0, math.floor(
        (min(a[1], b[1])-oy)/res)-1)
    r1 = min(height-1, math.floor(
        (max(a[1], b[1])-oy)/res)+1)

    for r in range(r0, r1+1):
        for c in range(c0, c1+1):
            if not blocked[r, c]:
                continue

            x = ox + c*res
            y = oy + r*res

            if intersects_box(
                a, b, x, y, x+res, y+res
            ):
                return False

    return True


points = [tuple(plan["requested_start"])]

points.extend(
    tuple(p) for p in plan["path_coordinates"]
)

points.append(tuple(plan["requested_goal"]))

# Check every original path segment.
for a, b in zip(points, points[1:]):
    if not clear_segment(a, b):
        raise RuntimeError(
            f"Unsafe original segment: {a} -> {b}"
        )

# Greedy line-of-sight simplification.
route = [points[0]]
i = 0

while i < len(points)-1:
    j = len(points)-1

    while j > i and not clear_segment(
        points[i], points[j]
    ):
        j -= 1

    if j == i:
        raise RuntimeError("No safe segment")

    route.append(points[j])
    i = j

# Independently recheck simplified segments.
assert all(
    clear_segment(a, b)
    for a, b in zip(route, route[1:])
)

length = sum(
    math.dist(a, b)
    for a, b in zip(route, route[1:])
)

result = {
    "frame_id": "map",
    "original_grid_points": plan["path_cells"],
    "tracking_waypoints": route,
    "planned_distance_m": length,
    "inflated_map_segment_check": "PASS"
}

with open(OUT / "tracking_route.json", "w") as f:
    json.dump(result, f, indent=4)

print("PATH VALIDATION: PASS")
print("Original grid points:", plan["path_cells"])
print("Simplified route points:", len(route))
print("Simplified distance:", round(length, 3), "m")

for i, p in enumerate(route):
    print(f"Point {i}: ({p[0]:.3f}, {p[1]:.3f})")

print("Results saved:", OUT / "tracking_route.json")
