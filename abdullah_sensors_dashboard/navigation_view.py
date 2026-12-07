"""Read-only occupancy geometry and saved-route helpers for the dashboard."""
import json
import math
from pathlib import Path

from live_state import pose2d

MAX_CELLS = 1000000
MAX_PATH_POINTS = 5000


def wire_pose(translation, rotation):
    if not math.isfinite(translation.z):
        return None
    return pose2d(translation.x, translation.y, (rotation.x, rotation.y, rotation.z, rotation.w))


def grid_record(msg):
    info = msg.info
    w, h = info.width, info.height
    origin = wire_pose(info.origin.position, info.origin.orientation)
    if (not msg.header.frame_id or not w or not h or w * h > MAX_CELLS
            or len(msg.data) != w * h or not math.isfinite(info.resolution)
            or info.resolution <= 0 or origin is None
            or any(n < -1 or n > 100 for n in msg.data)):
        raise ValueError("Invalid or oversized occupancy grid")
    return dict(frame_id=msg.header.frame_id, width=w, height=h, resolution=info.resolution,
                origin=origin, data=list(msg.data))


def read_saved_route(route_file, map_yaml):
    # map_server's saved PGM + YAML, never execute configuration contents.
    import yaml
    route = json.loads(Path(route_file).read_text())
    meta = yaml.safe_load(Path(map_yaml).read_text())
    origin = list(meta["origin"])
    image = (Path(map_yaml).parent / meta["image"]).resolve()
    w, h, cells = load_trinary_pgm(image, meta)
    resolution = float(meta["resolution"])
    points = route["tracking_waypoints"]
    frame = route["frame_id"]
    if (not isinstance(frame, str) or not frame or not 2 <= len(points) <= MAX_PATH_POINTS
            or len(origin) != 3 or not w or not h or w*h > MAX_CELLS
            or not math.isfinite(resolution) or resolution <= 0
            or not all(math.isfinite(float(v)) for v in origin)
            or not all(len(p) == 2 and all(math.isfinite(float(v)) for v in p) for p in points)):
        raise ValueError("Invalid saved route geometry")
    if route.get("inflated_map_segment_check") != "PASS":
        raise ValueError("Use a tracking route with a passing inflated-map segment check")
    return (dict(frame_id=frame, width=w, height=h, resolution=resolution,
                 origin=dict(zip(("x", "y", "yaw"), map(float, origin))), data=cells),
            [dict(x=float(x), y=float(y)) for x,y in points])


def equivalent_geometry(a, b):
    if a is None or b is None:
        return False
    angle = a["origin"]["yaw"] - b["origin"]["yaw"]
    return (all(a[k] == b[k] for k in ("frame_id", "width", "height"))
            and math.isclose(a["resolution"], b["resolution"], abs_tol=1e-7)
            and all(math.isclose(a["origin"][k], b["origin"][k], abs_tol=1e-4) for k in ("x","y"))
            and abs(math.atan2(math.sin(angle), math.cos(angle))) < 1e-4)


def load_trinary_pgm(path, meta):
    """Read ROS map_server trinary PGM. Translate image top rows to ROS grid bottom rows."""
    if meta.get("mode", "trinary") != "trinary":
        raise ValueError("Saved route reference requires trinary occupancy mode")
    with Path(path).open("rb") as stream:
        raw = stream.read(8 * MAX_CELLS + 8192)
        if stream.read(1):
            raise ValueError("Saved map file exceeds dashboard limits")
    ws = b" \t\r\n\v\f"
    i = 0

    def token():
        nonlocal i
        while i < len(raw):
            if raw[i] in ws:
                i += 1
            elif raw[i] == ord("#"):
                i = raw.find(b"\n", i)
                if i < 0:
                    i = len(raw)
            else:
                break
        begin = i
        while i < len(raw) and raw[i] not in ws and raw[i] != ord("#"):
            i += 1
        if begin == i:
            raise ValueError("Incomplete PGM")
        return raw[begin:i]

    magic = token()
    w, h, maximum = (int(token()) for _ in range(3))
    if magic not in (b"P5", b"P2") or not 0 < w*h <= MAX_CELLS or not 0 < maximum <= 255:
        raise ValueError("Unsupported PGM occupancy map")
    if magic == b"P5":
        if i >= len(raw) or raw[i] not in ws:
            raise ValueError("Missing PGM header delimiter")
        skip = 2 if raw[i:i+2] == b"\r\n" else 1
        pixels = raw[i+skip:]
    else:
        pixels = [int(token()) for _ in range(w*h)]
    if len(pixels) != w*h or any(not 0 <= p <= maximum for p in pixels):
        raise ValueError("Invalid PGM pixel count or range")
    negate = int(meta.get("negate", 0))
    free, occupied = float(meta["free_thresh"]), float(meta["occupied_thresh"])
    if negate not in (0, 1) or not 0 <= free < occupied <= 1:
        raise ValueError("Invalid occupancy thresholds")

    def classify(p):
        occupancy = p/maximum if negate else (maximum-p)/maximum
        return 100 if occupancy > occupied else 0 if occupancy < free else -1

    return w, h, [classify(p) for row in range(h-1,-1,-1) for p in pixels[row*w:(row+1)*w]]


def matches_reference_grid(live, reference):
    return equivalent_geometry(live, reference) and live["data"] == reference["data"]
