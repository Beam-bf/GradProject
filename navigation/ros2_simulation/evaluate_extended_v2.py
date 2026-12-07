
from pathlib import Path
import json
import numpy as np
import yaml
from PIL import Image

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[2]
MAP_DIR = ROOT / "navigation/results/controlled_mapping/extended_v2"
OUT = ROOT / "navigation/results/controlled_mapping/extended_v2/evaluation"
OUT.mkdir(parents=True, exist_ok=True)

# Actual simulator obstacle coordinates
BOXES = [
    (1.8, 1.5, 2.3, 3.8),
    (3.0, 0.8, 3.7, 2.5),
    (3.2, 3.3, 4.2, 3.8)
]

ROOM = 5.0
TOLERANCE = 0.10

# Load SLAM map metadata
with open(MAP_DIR / "inspection_map.yaml") as f:
    cfg = yaml.safe_load(f)

res = float(cfg["resolution"])
ox, oy, yaw = cfg["origin"]

if abs(yaw) > 1e-8:
    raise ValueError("Rotated map origin requires transformation")

if cfg.get("mode") != "trinary":
    raise ValueError("Expected a trinary occupancy map")

image = np.array(
    Image.open(MAP_DIR / cfg["image"]).convert("L")
)

prob = image.astype(float) / 255.0

if not cfg.get("negate", 0):
    prob = 1.0 - prob

# -1 = unknown, 0 = free, 1 = occupied
slam = np.full(image.shape, -1, dtype=int)
slam[prob < cfg["free_thresh"]] = 0
slam[prob > cfg["occupied_thresh"]] = 1

height, width = slam.shape

# Common comparison grid
# Includes room boundaries
pad = 2 * res
axis = np.arange(
    -pad + res / 2,
    ROOM + pad,
    res
)

X, Y = np.meshgrid(axis, axis)

# Transform world coordinates into PGM indices.
# Assumes nominal map/world alignment.
cols = np.floor((X - ox) / res).astype(int)
rows = height - 1 - np.floor(
    (Y - oy) / res
).astype(int)

valid = (
    (rows >= 0) & (rows < height) &
    (cols >= 0) & (cols < width)
)

observed = np.full(X.shape, -1, dtype=int)
observed[valid] = slam[rows[valid], cols[valid]]

# Distance to a reference wall segment
def segment_distance(ax, ay, bx, by):
    vx, vy = bx - ax, by - ay

    t = np.clip(
        ((X - ax) * vx + (Y - ay) * vy)
        / (vx * vx + vy * vy),
        0, 1
    )

    return np.hypot(
        X - (ax + t * vx),
        Y - (ay + t * vy)
    )


# Reference obstacle surfaces and room walls
segments = []

for x1, y1, x2, y2 in [(0, 0, ROOM, ROOM)] + BOXES:
    segments.extend([
        (x1, y1, x2, y1),
        (x2, y1, x2, y2),
        (x2, y2, x1, y2),
        (x1, y2, x1, y1)
    ])

distance = np.full(X.shape, np.inf)

for segment in segments:
    distance = np.minimum(
        distance,
        segment_distance(*segment)
    )

# Reference surface band: half-cell diagonal
reference_boundary = distance <= res / np.sqrt(2)

# Ground-truth free space
reference_free = (
    (X > 0) & (X < ROOM) &
    (Y > 0) & (Y < ROOM)
)

for x1, y1, x2, y2 in BOXES:
    inside = (
        (X >= x1) & (X <= x2) &
        (Y >= y1) & (Y <= y2)
    )
    reference_free &= ~inside

reference_free &= ~reference_boundary

predicted = observed == 1
matched = predicted & (distance <= TOLERANCE)

reference_points = np.column_stack((
    X[reference_boundary],
    Y[reference_boundary]
))

predicted_points = np.column_stack((
    X[predicted],
    Y[predicted]
))

def ratio(n, d):
    return float(n / d) if d else None

def percentage(n, d):
    value = ratio(n, d)
    return None if value is None else 100 * value

# Reference boundary recall within tolerance
recall = 0

if len(predicted_points):
    hits = 0

    for p in reference_points:
        d = np.linalg.norm(
            predicted_points - p,
            axis=1
        )

        if d.min() <= TOLERANCE:
            hits += 1

    recall = percentage(hits, len(reference_points))

# Strict boundary-cell IoU
intersection = np.sum(
    predicted & reference_boundary
)

union = np.sum(
    predicted | reference_boundary
)

metrics = {
    "resolution_m": res,
    "boundary_tolerance_m": TOLERANCE,
    "alignment": "Nominal identity map/world alignment",
    "observed_map_percent": percentage(
        np.sum(slam != -1), slam.size
    ),
    "unknown_map_percent": percentage(
        np.sum(slam == -1), slam.size
    ),
    "free_space_coverage_percent": percentage(
        np.sum(reference_free & (observed == 0)),
        np.sum(reference_free)
    ),
    "boundary_precision_percent": percentage(
        np.sum(matched), np.sum(predicted)
    ),
    "boundary_recall_percent": recall,
    "boundary_iou": ratio(intersection, union),
    "mean_boundary_error_m": (
        float(distance[predicted].mean())
        if np.any(predicted) else None
    )
}

with open(OUT / "map_metrics.json", "w") as f:
    json.dump(metrics, f, indent=4)

print("\nHAZARDSCOUT SLAM EVALUATION")
print("=" * 45)

for key, value in metrics.items():
    if isinstance(value, float):
        print(f"{key}: {value:.4f}")
    else:
        print(f"{key}: {value}")

# Generate report-quality comparison
fig, axes = plt.subplots(
    1, 3,
    figsize=(15, 5),
    constrained_layout=True
)

def draw_reference(ax, filled=True):
    ax.add_patch(Rectangle(
        (0, 0), ROOM, ROOM,
        fill=False,
        edgecolor="black",
        linewidth=2
    ))

    for x1, y1, x2, y2 in BOXES:
        ax.add_patch(Rectangle(
            (x1, y1),
            x2 - x1,
            y2 - y1,
            facecolor="black" if filled else "none",
            edgecolor="black",
            linewidth=1.5
        ))

# Panel A: ground truth
draw_reference(axes[0])

axes[0].scatter(
    1, 1,
    color="green",
    label="Start",
    s=45
)

axes[0].set_title("(a) Reference environment")
axes[0].legend(loc="lower right")

# Panel B: actual SLAM map
cmap = ListedColormap([
    "#b0b0b0", "white", "black"
])

axes[1].imshow(
    np.flipud(slam),
    origin="lower",
    extent=[
        ox, ox + width * res,
        oy, oy + height * res
    ],
    cmap=cmap,
    vmin=-1,
    vmax=1,
    interpolation="nearest"
)

axes[1].set_title("(b) SLAM occupancy map")

# Panel C: geometric agreement
draw_reference(axes[2], filled=False)

axes[2].scatter(
    X[matched], Y[matched],
    color="green",
    s=5,
    label="Within 10 cm"
)

unmatched = predicted & ~matched

axes[2].scatter(
    X[unmatched], Y[unmatched],
    color="red",
    s=5,
    label="Outside 10 cm"
)

axes[2].set_title("(c) Boundary comparison")
axes[2].legend(loc="lower right", fontsize=8)

for ax in axes:
    ax.set_xlim(-0.15, 5.15)
    ax.set_ylim(-0.15, 5.15)
    ax.set_aspect("equal")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")

fig.suptitle(
    "HazardScout — Quantitative SLAM Evaluation",
    fontsize=15,
    fontweight="bold"
)

fig.savefig(
    OUT / "slam_comparison.png",
    dpi=300,
    bbox_inches="tight"
)

plt.close(fig)

print("\nResults saved to:")
print(OUT)
