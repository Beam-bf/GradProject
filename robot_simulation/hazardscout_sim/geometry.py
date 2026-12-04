"""Shared geometry for the fallback and ROS command guard."""

from dataclasses import dataclass
import math
from xml.etree import ElementTree

ROBOT_RADIUS = 0.21
LIDAR_Z = 0.20
MAX_LINEAR = 0.20
MAX_ANGULAR = 0.80
COMMAND_TIMEOUT = 0.50
SENSOR_TIMEOUT = 0.40
ANGLE_MIN = -math.pi
RAY_COUNT = 360
ANGLE_STEP = math.tau / RAY_COUNT
RANGE_MIN = 0.05
RANGE_MAX = 6.0
BLOCKER = (0.74, 1.25, 1.26, 1.46)


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float


def read_world(path):
    """Read the spawn and axis-aligned wall/obstacle collisions from the SDF."""
    world = ElementTree.parse(path).getroot().find('world')
    model = world.find("model[@name='hazardscout_surrogate']")
    x, y, _, _, _, yaw = map(float, model.findtext('pose').split())
    boxes = []
    for item in world.findall('model'):
        if not item.attrib['name'].startswith(('wall_', 'obstacle_')):
            continue
        cx, cy, _, roll, pitch, heading = map(float, item.findtext('pose').split())
        if roll or pitch or heading:
            raise ValueError('Fallback requires axis-aligned box models')
        width, depth, _ = map(
            float, item.findtext('link/collision/geometry/box/size').split()
        )
        boxes.append((cx - width / 2, cy - depth / 2,
                      cx + width / 2, cy + depth / 2))
    return Pose(x, y, yaw), tuple(boxes)


def limits(linear, angular):
    if not math.isfinite(linear) or not math.isfinite(angular):
        return 0.0, 0.0
    return (max(-MAX_LINEAR, min(MAX_LINEAR, linear)),
            max(-MAX_ANGULAR, min(MAX_ANGULAR, angular)))


def advance(pose, linear, angular, duration):
    half_turn = angular * duration / 2
    displacement = linear * duration
    if half_turn:
        displacement *= math.sin(half_turn) / half_turn
    return Pose(
        pose.x + displacement * math.cos(pose.yaw + half_turn),
        pose.y + displacement * math.sin(pose.yaw + half_turn),
        math.remainder(pose.yaw + 2 * half_turn, math.tau),
    )


def overlaps(pose, boxes, radius=ROBOT_RADIUS):
    for xmin, ymin, xmax, ymax in boxes:
        dx = pose.x - max(xmin, min(xmax, pose.x))
        dy = pose.y - max(ymin, min(ymax, pose.y))
        if dx * dx + dy * dy <= radius * radius:
            return True
    return False


def ray_entry(x, y, dx, dy, bounds):
    """Return first ray/box intersection distance using two slab intervals."""
    low, high = 0.0, math.inf
    for origin, direction, near, far in ((x, dx, bounds[0], bounds[2]),
                                         (y, dy, bounds[1], bounds[3])):
        if abs(direction) < 1e-12:
            if not near <= origin <= far:
                return math.inf
            continue
        a, b = (near - origin) / direction, (far - origin) / direction
        low, high = max(low, min(a, b)), min(high, max(a, b))
        if low > high:
            return math.inf
    return low


def scan_ranges(pose, boxes):
    for index in range(RAY_COUNT):
        heading = pose.yaw + ANGLE_MIN + index * ANGLE_STEP
        dx, dy = math.cos(heading), math.sin(heading)
        distance = min(ray_entry(pose.x, pose.y, dx, dy, box) for box in boxes)
        yield max(RANGE_MIN, distance) if distance <= RANGE_MAX else math.inf


def scan_points(ranges, start, step, low, high):
    return tuple(
        (distance * math.cos(start + index * step),
         distance * math.sin(start + index * step))
        for index, distance in enumerate(ranges)
        if math.isfinite(distance) and low <= distance <= high
    )


def obstructed(points, linear, angular):
    """Check translation in either direction over a short braking horizon."""
    if not linear:
        return False
    margin = 0.045
    for index in range(1, 9):
        pose = advance(Pose(0.0, 0.0, 0.0), linear, angular, index * 0.075)
        for x, y in points:
            # Allow moving away from a point already inside the safety margin.
            along = x * pose.x + y * pose.y
            if along <= 0:
                continue
            if (x - pose.x) ** 2 + (y - pose.y) ** 2 <= (ROBOT_RADIUS + margin) ** 2:
                return True
    return False


def fallback_step(pose, boxes, linear, angular, duration):
    candidate = advance(pose, linear, angular, duration)
    # The ROS loop caps dt at 0.05 s. Subdivide standalone steps as well.
    count = max(1, math.ceil(abs(linear) * duration / 0.01))
    for index in range(1, count + 1):
        if overlaps(advance(pose, linear, angular, duration * index / count), boxes):
            return pose, 0.0, 0.0
    return candidate, linear, angular
