"""Thread-safe ROS-to-browser display state and planar coordinate helpers."""
import math
import threading
import time


SENSORS = ("thermal", "gas", "map", "pose", "path")
STALE_AFTER = {"thermal": 3.0, "gas": 3.0, "map": 15.0, "pose": 2.0, "path": 10.0}


def finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def yaw_normalize(yaw):
    return math.atan2(math.sin(yaw), math.cos(yaw))


def normalized_pose(pose):
    if not isinstance(pose, dict) or not all(finite(pose.get(k)) for k in ("x", "y", "yaw")):
        return None
    return {"x": float(pose["x"]), "y": float(pose["y"]), "yaw": yaw_normalize(pose["yaw"])}


def pose2d(x, y, quat_xyzw):
    """Extract yaw from a valid finite quaternion; return None for missing or invalid data."""
    try:
        qx, qy, qz, qw = quat_xyzw
    except (TypeError, ValueError):
        return None
    if not all(map(finite, (x, y, qx, qy, qz, qw))):
        return None
    norm = math.hypot(qx, qy, qz, qw)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    qx, qy, qz, qw = (v / norm for v in (qx, qy, qz, qw))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return {"x": float(x), "y": float(y), "yaw": yaw}


def compose_pose(transform, pose):
    """Return target-frame pose for target<-source transform and a source-frame pose."""
    t, p = normalized_pose(transform), normalized_pose(pose)
    if t is None or p is None:
        return None
    c, s = math.cos(t["yaw"]), math.sin(t["yaw"])
    return normalized_pose({"x": t["x"] + c * p["x"] - s * p["y"],
                            "y": t["y"] + s * p["x"] + c * p["y"],
                            "yaw": t["yaw"] + p["yaw"]})


def normalized_grid(grid, revision):
    if not isinstance(grid, dict):
        return None
    frame = grid.get("frame_id")
    width, height = grid.get("width"), grid.get("height")
    resolution = grid.get("resolution")
    origin = normalized_pose(grid.get("origin"))
    if (not isinstance(frame, str) or not frame.strip()
            or type(width) is not int or type(height) is not int
            or not 0 < width or not 0 < height or width * height > 1_000_000
            or not finite(resolution) or resolution <= 0 or origin is None):
        return None
    try:
        data = tuple(grid.get("data"))
    except TypeError:
        return None
    if len(data) != width * height or not all(type(v) is int and -1 <= v <= 100 for v in data):
        return None
    return {"frame_id": frame, "width": width, "height": height, "resolution": float(resolution),
            "origin": origin, "data": data, "revision": revision}


class LiveState:
    def __init__(self, stale_after=None, clock=time.monotonic):
        self._clock = clock
        self._lock = threading.Lock()
        self._threshold = dict(STALE_AFTER)
        if stale_after:
            for name, threshold in stale_after.items():
                if name not in SENSORS or not finite(threshold) or threshold <= 0:
                    raise ValueError("invalid freshness threshold")
                self._threshold[name] = threshold
        self._health = {}
        self._map = None
        self._robot = None
        self._path = ()
        self._path_source = None
        self._revision = 0

    def _record(self, name, state, detail):
        self._health[name] = (state, self._clock(), detail)

    def note(self, sensor, state="live", detail=""):
        if sensor not in SENSORS or state not in {"live", "missing", "invalid", "stale"}:
            raise ValueError("unrecognized telemetry sensor/state")
        with self._lock:
            self._record(sensor, state, str(detail))

    def set_map(self, grid):
        """Hold last valid map while marking malformed/missing updates as unavailable."""
        candidate = normalized_grid(grid, revision=0)
        with self._lock:
            if candidate is None:
                self._record("map", "missing" if grid is None else "invalid",
                             "No occupancy grid" if grid is None else "Invalid occupancy grid")
                return False
            if self._map is None or candidate["frame_id"] != self._map["frame_id"]:
                self._robot, self._path, self._path_source = None, (), None
                self._record("pose", "missing", "Waiting for pose in the grid frame")
                self._record("path", "missing", "Waiting for path in the grid frame")
            # Identical geometry and cells do not trigger another browser canvas bitmap.
            current = self._map
            same = current is not None and all(current[k] == v for k, v in candidate.items() if k != "revision")
            if not same:
                self._revision += 1
                candidate["revision"] = self._revision
                self._map = candidate
            self._record("map", "live", "OccupancyGrid")
            return True

    def set_robot(self, pose_or_none):
        pose = normalized_pose(pose_or_none)
        with self._lock:
            self._robot = pose
            state = "live" if pose is not None else "missing" if pose_or_none is None else "invalid"
            self._record("pose", state, "Grid-frame robot pose" if pose is not None else "No valid grid-frame robot pose")
            return pose is not None

    def set_path(self, points, source):
        def valid_point(p):
            return isinstance(p, dict) and finite(p.get("x")) and finite(p.get("y"))

        valid = isinstance(points, (list, tuple)) and len(points) <= 10_000 and all(map(valid_point, points))
        with self._lock:
            if not valid or (points and (not isinstance(source, str) or not source.strip())):
                self._path, self._path_source = (), None
                self._record("path", "invalid", "Invalid grid-frame route")
                return False
            self._path = tuple({"x": float(p["x"]), "y": float(p["y"])} for p in points)
            self._path_source = source if points else None
            self._record("path", "live" if points else "missing", source if points else "No grid-frame route")
            return bool(points)

    def snapshot(self, store, map_id):
        with self._lock:
            now = self._clock()
            health = {}
            for sensor in SENSORS:
                if sensor not in self._health:
                    health[sensor] = {"state": "missing", "age_s": None, "detail": ""}
                    continue
                state, received, detail = self._health[sensor]
                age = max(0.0, now - received)
                if state == "live" and age >= self._threshold[sensor]:
                    state = "stale"
                health[sensor] = {"state": state, "age_s": round(age, 3), "detail": detail}
            grid = self._map
            robot = self._robot if grid and health["pose"]["state"] == "live" else None
            path = self._path if grid and health["path"]["state"] == "live" else ()
            source = self._path_source if path else None
        frame = grid["frame_id"] if grid else None
        # The map ID, not just a reused frame name such as 'map', selects retained markers.
        observations = store.observations(map_id, frame) if frame else []
        events = store.latest_with_observations(map_id) if map_id else store.latest()
        return {"map": grid, "robot": robot, "path": path, "path_source": source,
                "observations": observations, "health": health, "events": events}
