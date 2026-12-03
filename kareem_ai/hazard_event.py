"""HazardScout shared event, PROPOSAL 0.1 (Kareem's AI -> Abdullah's dashboard).
Standard library only, so any module can import it. One event = one JSON object."""
import json
import math
import uuid
from datetime import datetime, timezone

VERSION = "0.1"
DECISIONS = ("SAFE", "MOVE_CLOSER", "HAZARD", "NO_READING")
KINDS = ("thermal", "gas", "combined")
SEVERITY = {"SAFE": "none", "NO_READING": "none", "MOVE_CLOSER": "check", "HAZARD": "standard"}


def make_event(kind, decision, simulated, probability=None, max_temp_c=None, distance_m=None,
               robot_pose=None, model=None, note="", frame_id="map", source="thermal_ai"):
    """robot_pose = {"x": m, "y": m, "yaw": rad} in frame_id (normally map), or None if unknown."""
    e = dict(schema_version=VERSION, event_id=str(uuid.uuid4()),
             timestamp=datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
             source=source, kind=kind, decision=decision,
             severity="high" if kind == "combined" and decision == "HAZARD" else SEVERITY.get(decision),
             simulated=simulated, probability=probability, max_temp_c=max_temp_c,
             distance_m=distance_m, frame_id=frame_id, robot_pose=robot_pose, model=model, note=note)
    problems = check(e)
    if problems:
        raise ValueError("; ".join(problems))
    return e


def check(e):
    """List of problems. Empty list = valid."""
    bad = []
    num = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
    keys = ("schema_version", "event_id", "timestamp", "source", "kind", "decision", "severity", "simulated",
            "probability", "max_temp_c", "distance_m", "frame_id", "robot_pose", "model", "note")
    if not isinstance(e, dict):
        return ["event must be an object"]
    bad += ["missing " + k for k in keys if k not in e] + ["unknown field " + k for k in e if k not in keys]
    if bad:
        return bad
    if e["schema_version"] != VERSION: bad.append("wrong schema_version")
    if e["kind"] not in KINDS: bad.append("bad kind")
    if e["decision"] not in DECISIONS: bad.append("bad decision")
    if e["severity"] not in ("none", "check", "standard", "high"): bad.append("bad severity")
    for k in ("source", "frame_id"):
        if not isinstance(e[k], str) or not e[k]: bad.append(k + " must be text")
    if not isinstance(e["simulated"], bool): bad.append("simulated must be true or false")
    for k in ("probability", "max_temp_c", "distance_m"):
        if e[k] is not None and not num(e[k]): bad.append(k + " must be a number or null")
    if num(e["probability"]) and not 0 <= e["probability"] <= 1: bad.append("probability must be 0 to 1")
    if num(e["distance_m"]) and e["distance_m"] < 0: bad.append("distance_m must not be negative")
    if e["decision"] in ("HAZARD", "MOVE_CLOSER") and not num(e["probability"]) and e["kind"] == "thermal":
        bad.append("a thermal alarm needs a probability")
    p = e["robot_pose"]
    if p is not None and not (isinstance(p, dict) and set(p) == {"x", "y", "yaw"} and all(num(v) for v in p.values())):
        bad.append("robot_pose must be null or x, y, yaw numbers")
    if not _has_zone(e["timestamp"]): bad.append("bad timestamp or no time zone")
    return bad


def _has_zone(ts):
    """ISO time with a time zone. Works on Python 3.6 (the robot) too."""
    if not isinstance(ts, str):
        return False
    t = ts[:-1] + "+00:00" if ts.endswith("Z") else ts
    if len(t) > 6 and t[-3] == ":" and t[-6] in "+-":
        t = t[:-3] + t[-2:]
    for f in ("%Y-%m-%dT%H:%M:%S.%f%z", "%Y-%m-%dT%H:%M:%S%z"):
        try:
            datetime.strptime(t, f)
            return True
        except ValueError:
            pass
    return False


def to_json(e):
    return json.dumps(e, allow_nan=False, sort_keys=True)
