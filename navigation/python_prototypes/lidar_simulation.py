
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Simulated 5 x 5 metre indoor environment
ROOM_SIZE = 5.0
RESOLUTION = 0.02

# Robot position in metres
robot_x, robot_y = 1.0, 1.0

# Obstacles defined as (x_min, y_min, x_max, y_max)
obstacles = [
    (1.8, 1.5, 2.3, 3.8),
    (3.0, 0.8, 3.7, 2.5),
    (3.2, 3.3, 4.2, 3.8)
]


def is_occupied(x, y):
    # Room walls
    if x <= 0 or x >= ROOM_SIZE or y <= 0 or y >= ROOM_SIZE:
        return True

    # Indoor obstacles
    for xmin, ymin, xmax, ymax in obstacles:
        if xmin <= x <= xmax and ymin <= y <= ymax:
            return True

    return False


def simulate_lidar(x, y, num_rays=180, max_range=6.0):
    angles = np.linspace(0, 2 * np.pi, num_rays, endpoint=False)
    distances = []
    hit_points = []

    for angle in angles:
        distance = RESOLUTION

        while distance <= max_range:
            px = x + distance * np.cos(angle)
            py = y + distance * np.sin(angle)

            if is_occupied(px, py):
                break

            distance += RESOLUTION

        measured = min(distance, max_range)
        distances.append(measured)

        hit_points.append((
            x + measured * np.cos(angle),
            y + measured * np.sin(angle)
        ))

    return angles, np.array(distances), np.array(hit_points)


angles, distances, hits = simulate_lidar(robot_x, robot_y)

fig, ax = plt.subplots(figsize=(8, 8))

# Draw room
ax.plot(
    [0, 5, 5, 0, 0],
    [0, 0, 5, 5, 0],
    color="black", linewidth=3
)

# Draw obstacles
for xmin, ymin, xmax, ymax in obstacles:
    rect = plt.Rectangle(
        (xmin, ymin),
        xmax - xmin,
        ymax - ymin,
        color="gray"
    )
    ax.add_patch(rect)

# Show simulated LiDAR rays
for point in hits:
    ax.plot(
        [robot_x, point[0]],
        [robot_y, point[1]],
        color="cyan",
        alpha=0.14,
        linewidth=0.7
    )

# Show detected obstacle positions
ax.scatter(
    hits[:, 0], hits[:, 1],
    color="red", s=6, label="LiDAR detections"
)

# Robot
ax.scatter(
    robot_x, robot_y,
    color="blue", s=140, label="Robot"
)

ax.set_xlim(-0.2, 5.2)
ax.set_ylim(-0.2, 5.2)
ax.set_aspect("equal")
ax.set_title("HazardScout — Simulated 2D LiDAR Scanning")
ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.grid(alpha=0.2)
ax.legend()

plt.savefig("lidar_scan.png", dpi=200)
plt.close()

print("Simulated LiDAR scan completed!")
print(f"Number of rays: {len(distances)}")
print(f"Minimum distance: {distances.min():.2f} m")
print(f"Maximum distance: {distances.max():.2f} m")
print("Saved: lidar_scan.png")
