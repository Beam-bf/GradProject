
import math
import pygame
import numpy as np

pygame.init()

ROOM = 5.0
SCALE = 100
MARGIN = 30
GRID_RES = 0.05
GRID_N = int(ROOM / GRID_RES)

WIDTH, HEIGHT = 1120, 600
screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("HazardScout - Live LiDAR Mapping")
clock = pygame.time.Clock()
font = pygame.font.SysFont(None, 23)

obstacles = [
    (1.8, 1.5, 2.3, 3.8),
    (3.0, 0.8, 3.7, 2.5),
    (3.2, 3.3, 4.2, 3.8)
]

x, y, heading = 1.0, 1.0, 0.0
robot_radius = 0.12

# -1 = unexplored, 0 = free, 1 = occupied
occupancy = np.full((GRID_N, GRID_N), -1, dtype=np.int8)

NUM_RAYS = 120
RAY_STEP = 0.025
MAX_RANGE = 6.0


def occupied(px, py, radius=0.0):
    if (px - radius <= 0 or px + radius >= ROOM or
            py - radius <= 0 or py + radius >= ROOM):
        return True

    for x1, y1, x2, y2 in obstacles:
        nx = max(x1, min(px, x2))
        ny = max(y1, min(py, y2))
        if (px - nx)**2 + (py - ny)**2 <= radius**2:
            return True

    return False


def grid_cell(px, py):
    c = int(px / GRID_RES)
    r = int(py / GRID_RES)
    if 0 <= r < GRID_N and 0 <= c < GRID_N:
        return r, c
    return None


def scan_and_map():
    hits = []

    for i in range(NUM_RAYS):
        angle = i * 2 * math.pi / NUM_RAYS
        distance = RAY_STEP
        hit = False
        last_point = (x, y)

        while distance <= MAX_RANGE:
            px = x + distance * math.cos(angle)
            py = y + distance * math.sin(angle)
            last_point = (px, py)

            if occupied(px, py):
                hit = True
                break

            cell = grid_cell(px, py)
            if cell:
                r, c = cell
                if occupancy[r, c] != 1:
                    occupancy[r, c] = 0

            distance += RAY_STEP

        if hit:
            cell = grid_cell(*last_point)
            if cell:
                occupancy[cell] = 1
            hits.append(last_point)

    return hits


def to_pixel(px, py, offset_x):
    return (
        int(offset_x + px * SCALE),
        int(MARGIN + (ROOM - py) * SCALE)
    )


def draw_robot(offset):
    pos = to_pixel(x, y, offset)
    pygame.draw.circle(screen, (20, 105, 220), pos, 12)
    tip = to_pixel(
        x + 0.22 * math.cos(heading),
        y + 0.22 * math.sin(heading),
        offset
    )
    pygame.draw.line(screen, (255, 185, 35), pos, tip, 4)


running = True

while running:
    dt = min(clock.tick(20) / 1000.0, 0.1)

    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_ESCAPE:
                running = False
            if event.key == pygame.K_r:
                occupancy.fill(-1)

    keys = pygame.key.get_pressed()

    if keys[pygame.K_a] or keys[pygame.K_LEFT]:
        heading += 1.8 * dt
    if keys[pygame.K_d] or keys[pygame.K_RIGHT]:
        heading -= 1.8 * dt

    movement = 0.0
    if keys[pygame.K_w] or keys[pygame.K_UP]:
        movement += 0.7 * dt
    if keys[pygame.K_s] or keys[pygame.K_DOWN]:
        movement -= 0.7 * dt

    nx = x + movement * math.cos(heading)
    ny = y + movement * math.sin(heading)

    if not occupied(nx, ny, robot_radius):
        x, y = nx, ny

    hits = scan_and_map()

    screen.fill((228, 233, 238))

    # Left: known simulation environment
    left = 30
    pygame.draw.rect(
        screen, (255, 255, 255),
        (left, MARGIN, 500, 500)
    )

    for x1, y1, x2, y2 in obstacles:
        top = to_pixel(x1, y2, left)
        rect = (
            top[0], top[1],
            (x2 - x1) * SCALE,
            (y2 - y1) * SCALE
        )
        pygame.draw.rect(screen, (95, 105, 120), rect)

    pos = to_pixel(x, y, left)
    for hit in hits:
        end = to_pixel(*hit, left)
        pygame.draw.line(
            screen, (180, 220, 232), pos, end, 1
        )
        pygame.draw.circle(
            screen, (225, 55, 55), end, 2
        )

    draw_robot(left)

    # Right: map constructed from LiDAR measurements
    right = 590

    colors = {
        -1: (145, 150, 155),  # Unknown
         0: (255, 255, 255),  # Free
         1: (35, 40, 45)      # Occupied
    }

    cell_size = SCALE * GRID_RES

    for r in range(GRID_N):
        for c in range(GRID_N):
            px = right + c * cell_size
            py = MARGIN + (GRID_N - 1 - r) * cell_size
            pygame.draw.rect(
                screen,
                colors[int(occupancy[r, c])],
                (int(px), int(py),
                 math.ceil(cell_size), math.ceil(cell_size))
            )

    draw_robot(right)

    title = font.render(
        "LEFT: Simulator World       RIGHT: Sensor-Built Map",
        True, (25, 35, 45)
    )
    screen.blit(title, (35, 5))

    help_text = font.render(
        "W/S: Move    A/D: Rotate    R: Reset Map    ESC: Exit",
        True, (25, 35, 45)
    )
    screen.blit(help_text, (35, 555))

    pygame.display.flip()

pygame.quit()
