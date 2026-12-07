"""HazardScout GP1 dashboard. Python standard library; loopback only."""
import argparse
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import sqlite3
import sys
import threading

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "kareem_ai"))
from hazard_event import check, make_event, to_json


def thermal_frame(hotspot_c):
    """Return row-major 32 x 24 synthetic temperatures, not sensor readings."""
    if not math.isfinite(hotspot_c):
        raise ValueError("Expected a finite synthetic temperature")
    return [22.0 + (hotspot_c - 22.0) * math.exp(-((x - 15) ** 2 + (y - 11) ** 2) / 18)
            for y in range(24) for x in range(32)]


class GasClassifier:
    """Demo-only normalized gas signal; no concentration or calibrated thresholds."""
    def __init__(self):
        self.hot = 0
        self.decision = None

    def classify(self, value, pose=None, frame="map"):
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or not 0 <= value <= 1):
            self.hot, decision, note = 0, "NO_READING", "No valid synthetic gas signal"
        elif value >= 0.7:
            self.hot += 1
            decision = "HAZARD" if self.hot >= 2 else "MOVE_CLOSER"
            note = f"Synthetic gas index {value:.2f}/1.00; demo threshold, not ppm"
        else:
            self.hot, decision = 0, "SAFE"
            note = f"Synthetic gas index {value:.2f}/1.00; demo threshold, not ppm"
        if decision == self.decision:
            return None
        self.decision = decision
        return make_event("gas", decision, True, robot_pose=pose, frame_id=frame,
                          note=note, source="abdullah_gas_demo")


class Store:
    def __init__(self, path):
        self.path = str(path)
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(self.path, check_same_thread=False)
        self.lock = threading.Lock()
        self.db.execute("""CREATE TABLE IF NOT EXISTS events (
            seq INTEGER PRIMARY KEY, event_id TEXT NOT NULL UNIQUE,
            received_at TEXT NOT NULL, payload TEXT NOT NULL)""")
        self.db.commit()

    def add(self, event):
        problems = check(event)
        if problems:
            raise ValueError("; ".join(problems))
        if not isinstance(event["event_id"], str) or not event["event_id"]:
            raise ValueError("event_id must be nonempty text")
        received_at = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        with self.lock, self.db:
            cur = self.db.execute("INSERT OR IGNORE INTO events(event_id,received_at,payload) VALUES(?,?,?)",
                                  (event["event_id"], received_at, to_json(event)))
            return cur.rowcount == 1

    def latest(self, limit=100):
        with self.lock:
            rows = self.db.execute("SELECT received_at,payload FROM events ORDER BY seq DESC LIMIT ?",
                                   (min(1000, max(1, limit)),)).fetchall()
        return [dict(received_at=ts, event=json.loads(p)) for ts, p in rows]

    def close(self):
        self.db.close()


def server(store, port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                body, content = (HERE / "index.html").read_bytes(), "text/html; charset=utf-8"
            elif self.path == "/events.json":
                body, content = json.dumps(store.latest(), allow_nan=False).encode(), "application/json"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "no-referrer")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_):
            pass
    return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def replay(store):
    for line in (HERE.parent / "kareem_ai" / "example_events.jsonl").read_text().splitlines():
        if line.strip():
            store.add(json.loads(line))
    gas = GasClassifier()
    for value in (None, .16, .80, .84, .13):
        event = gas.classify(value, {"x": 1.0, "y": 1.0, "yaw": 0.0}, "demo_fixture")
        if event is not None:
            event["note"] += " | Position is a fixture"
            store.add(event)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--log", type=Path, default=Path("evidence/abdullah_dashboard/events.sqlite3"))
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--replay", action="store_true", help="Replay teammate samples and synthetic gas")
    args = parser.parse_args()
    store = Store(args.log)
    try:
        if args.replay:
            replay(store)
        with server(store, args.port) as http:
            print("Dashboard: http://127.0.0.1:" + str(http.server_port), flush=True)
            http.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        store.close()


if __name__ == "__main__":
    main()
