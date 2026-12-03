
import math
import pygame

pygame.init()

# Simulation settings
SIZE = 650
ROOM = 5.0
SCALE = 120
MARGIN = 25
FPS = 30

screen = pygame.display.set_mode((SIZE, SIZE))
pygame.display.set_caption("HazardScout - Interactive LiDAR")
clock = pygame.time.Clock()
font = pygame.font.SysFont(None, 23)

# Obstacles in metres: xmin, ymin, xmax, ymax
obstacles = [
    (1.8, 1.5, 2.3, 3.8),
    (3.0, 0.8, 3.7, 2.5),
    (3.2, 3.3, 4.2, 3.8)
]

robot_x, robot_y = 1.0, 1.0
heading = 0.0
robot_radius = 0.12
move_speed = 0.7
turn_speed = 1.8

# Simulated 360-degree LiDAR
NUM_RAYS = 90
RAY_STEP = 0.025
MAX_RANGE = 6.0


def pixels(x, y):
    return (
        int(MARGIN + x * SCALE),
        int(MARGIN + (ROOM - y) * SCALE)
    )


def occupied(x, y, radius=0.0):
    if (x - radius <= 0 or x + radius >= ROOM or
            y - radius <= 0 or y + radius >= ROOM):
        return True

    for x1, y1, x2, y2 in obstacles:
        nearest_x = max(x1, min(x, x2))
        nearest_y = max(y1, min(y, y2))

        if ((x - nearest_x) ** 2 +
                (y - nearest_y) ** 2 <= radius ** 2):
            return True

    return False


def lidar_scan(x, y):
    hits = []
    ranges = []

    for i in range(NUM_RAYS):
        angle = i * 2 * math.pi / NUM_RAYS
        distance = RAY_STEP
        hit = None

        while distance <= MAX_RANGE:
            px = x + distance * math.cos(angle)
            py = y + distance * math.sin(angle)

            if occupied(px, py):
                hit = (px, py)
                break

            distance += RAY_STEP

        ranges.append(
            min(distance, MAX_RANGE)
        )

        if hit is not None:
            hits.append(hit)

    return hits, ranges


running = True

while running:
    dt = min(clock.tick(FPS) / 1000.0, 0.1)

    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                running = False

    keys = pygame.key.get_pressed()

    if keys[pygame.K_a] or keys[pygame.K_LEFT]:
        heading += turn_speed * dt

    if keys[pygame.K_d] or keys[pygame.K_RIGHT]:
        heading -= turn_speed * dt

    movement = 0.0

    if keys[pygame.K_w] or keys[pygame.K_UP]:
        movement += move_speed * dt

    if keys[pygame.K_s] or keys[pygame.K_DOWN]:
        movement -= move_speed * dt

    new_x = robot_x + movement * math.cos(heading)
    new_y = robot_y + movement * math.sin(heading)

    if not occupied(new_x, new_y, robot_radius):
        robot_x, robot_y = new_x, new_y

    hits, ranges = lidar_scan(robot_x, robot_y)

    # Draw room
    screen.fill((240, 244, 248))

    room_rect = pygame.Rect(
        MARGIN, MARGIN, ROOM * SCALE, ROOM * SCALE
    )

    pygame.draw.rect(
        screen, (255, 255, 255), room_rect
    )

    pygame.draw.rect(
        screen, (30, 40, 55), room_rect, 3
    )

    # Draw obstacles
    for x1, y1, x2, y2 in obstacles:
        top_left = pixels(x1, y2)

        rect = pygame.Rect(
            top_left[0],
            top_left[1],
            (x2 - x1) * SCALE,
            (y2 - y1) * SCALE
        )

        pygame.draw.rect(
            screen, (90, 100, 115), rect
        )

    robot_pos = pixels(robot_x, robot_y)

    # Visualize LiDAR measurements
    for hit in hits:
        end = pixels(*hit)

        pygame.draw.line(
            screen, (175, 220, 230),
            robot_pos, end, 1
        )

        pygame.draw.circle(
            screen, (220, 65, 65), end, 3
        )

    # Robot body
    pygame.draw.circle(
        screen, (30, 100, 230),
        robot_pos, int(robot_radius * SCALE)
    )

    # Heading indicator
    front = pixels(
        robot_x + 0.22 * math.cos(heading),
        robot_y + 0.22 * math.sin(heading)
    )

    pygame.draw.line(
        screen, (255, 195, 45),
        robot_pos, front, 4
    )

    info = (
        f"X: {robot_x:.2f} m   "
        f"Y: {robot_y:.2f} m   "
        f"Nearest scan: {min(ranges):.2f} m"
    )

    screen.blit(
        font.render(info, True, (20, 30, 45)),
        (25, 4)
    )

    screen.blit(
        font.render(
            "W/S: Move  A/D: Turn  ESC: Exit",
            True, (20, 30, 45)
        ),
        (25, 630)
    )

    pygame.display.flip()

pygame.quit()
