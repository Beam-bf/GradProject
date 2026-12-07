import json
import math
from pathlib import Path
import sqlite3
import tempfile
import threading
import unittest
from urllib.request import urlopen

from dashboard import Store, make_event, server
from live_state import LiveState, compose_pose, pose2d


def grid(frame="map"):
    return dict(frame_id=frame, width=2, height=2, resolution=.05,
                origin=dict(x=-1., y=3., yaw=math.pi / 2), data=[-1, 0, 70, 100])


class LiveStateTests(unittest.TestCase):
    def setUp(self):
        self.time = 1.0
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.db = Path(self.tmp.name) / "events.sqlite3"
        self.store = Store(self.db)
        self.addCleanup(self.store.close)
        self.live = LiveState(clock=lambda: self.time)

    def snapshot(self):
        return self.live.snapshot(self.store, "inspection-A")

    def test_planar_rotation_and_bad_transform(self):
        tf = pose2d(10., 1., [0., 0., 2 ** .5, 2 ** .5])
        result = compose_pose(tf, dict(x=2., y=1., yaw=math.pi))
        self.assertAlmostEqual(result["x"], 9.)
        self.assertAlmostEqual(result["y"], 3.)
        self.assertAlmostEqual(result["yaw"], -math.pi / 2)
        self.assertIsNone(pose2d(1., 2., [0., 0., 0., 0.]))
        self.assertIsNone(pose2d(math.inf, 2., [0., 0., 0., 1.]))
        self.assertIsNone(pose2d(1., 2., [0., 0., math.nan, 1.]))
        self.assertIsNone(compose_pose(tf, {"x": True, "y": 0., "yaw": 0.}))
        self.assertIsNone(compose_pose(None, dict(x=2., y=1., yaw=0.)))

    def test_freshness_hides_stale_overlays_and_retains_grid(self):
        self.assertEqual(self.snapshot()["health"]["thermal"]["state"], "missing")
        self.assertTrue(self.live.set_map(grid()))
        self.assertTrue(self.live.set_robot(dict(x=1., y=2., yaw=.2)))
        self.assertTrue(self.live.set_path([dict(x=1., y=2.), dict(x=1., y=3.)], "/plan"))
        self.live.note("thermal", detail="Camera images received")
        self.live.note("gas", "invalid", "Missing synthetic sample")
        self.time += 3.01
        s = self.snapshot()
        self.assertEqual(s["health"]["thermal"]["state"], "stale")
        self.assertEqual(s["health"]["gas"]["state"], "invalid")
        self.assertEqual(s["health"]["pose"]["state"], "stale")
        self.assertIsNone(s["robot"])
        self.assertEqual(s["path_source"], "/plan")
        self.assertEqual(s["map"]["origin"]["yaw"], math.pi/2)
        self.time += 15.0
        s = self.snapshot()
        self.assertEqual(s["health"]["map"]["state"], "stale")
        self.assertEqual(s["health"]["path"]["state"], "stale")
        self.assertFalse(s["path"])
        self.assertIsNone(s["path_source"])
        self.assertIsNotNone(s["map"])

    def test_grid_change_drops_incompatible_pose_and_route(self):
        self.assertTrue(self.live.set_map(grid()))
        self.live.set_robot(dict(x=1., y=2., yaw=.2))
        self.live.set_path([dict(x=1., y=2.), dict(x=1., y=3.)], "/plan")
        revision = self.snapshot()["map"]["revision"]
        self.live.set_map(grid())
        self.assertEqual(self.snapshot()["map"]["revision"], revision)
        broken = grid()
        broken["data"] = [-1]
        self.assertFalse(self.live.set_map(broken))
        self.assertEqual(self.snapshot()["health"]["map"]["state"], "invalid")
        self.assertEqual(self.snapshot()["map"]["revision"], revision)
        self.assertTrue(self.live.set_map(grid("survey")))
        snapshot = self.snapshot()
        self.assertNotEqual(snapshot["map"]["revision"], revision)
        self.assertIsNone(snapshot["robot"])
        self.assertFalse(snapshot["path"])
        self.assertEqual(snapshot["health"]["pose"]["state"], "missing")

    def test_observation_remains_after_robot_moves_and_reopen(self):
        self.live.set_map(grid())
        self.live.set_robot(dict(x=1., y=2., yaw=.2))
        observation = dict(x=1., y=2., yaw=.2, frame_id="map")
        hazard = make_event("gas", "HAZARD", True, frame_id="odom")
        self.assertTrue(self.store.add(hazard, observation, "inspection-A"))
        self.assertFalse(self.store.add(hazard, dict(observation, x=99.), "inspection-A"))
        for _ in range(101):
            self.store.add(make_event("gas", "SAFE", True), observation, "inspection-A")
        self.live.set_robot(dict(x=5., y=6., yaw=.5))
        s = self.snapshot()
        self.assertNotIn(hazard["event_id"], [r["event"]["event_id"] for r in s["events"]])
        self.assertEqual(s["robot"]["x"], 5.)
        self.assertEqual(len(s["observations"]), 1)
        self.assertEqual(s["observations"][0]["event_id"], hazard["event_id"])
        self.assertEqual(s["observations"][0]["x"], 1.)
        self.assertEqual(self.store.observations("inspection-A", "odom"), [])
        self.assertEqual(self.store.observations("inspection-B", "map"), [])
        reopened = Store(self.db)
        try:
            self.assertEqual(reopened.observations("inspection-A", "map"), s["observations"])
            self.assertEqual(reopened.latest(102)[-1]["event"], hazard)
        finally:
            reopened.close()

    def test_invalid_payload_and_metadata_do_not_enter_the_database(self):
        with self.assertRaises(ValueError):
            self.store.add([])
        hazard = make_event("gas", "HAZARD", True)
        with self.assertRaises(ValueError):
            self.store.add(dict(hazard, note={"text": "malformed"}))
        with self.assertRaises(ValueError):
            self.store.add(dict(hazard, robot_pose={"x": float("inf"), "y": 0., "yaw": 0.}))
        with self.assertRaises(ValueError):
            self.store.add(hazard, dict(x=float("nan"), y=1., yaw=0., frame_id="map"), "inspection-A")
        with self.assertRaises(ValueError):
            self.store.add(hazard, dict(x=0., y=1., yaw=0., frame_id="map"))
        self.assertEqual(self.store.latest(), [])
        self.assertEqual(self.store.observations("inspection-A", "map"), [])

    def test_state_api_uses_store_and_standalone_has_no_invented_map(self):
        hazard = make_event("gas", "HAZARD", True)
        self.store.add(hazard, dict(x=0., y=1., yaw=0., frame_id="map"), "inspection-A")
        self.live.set_map(grid())
        for callback in (None, self.snapshot):
            with self.subTest(standalone=callback is None), server(self.store, 0, callback) as http:
                worker = threading.Thread(target=http.serve_forever)
                worker.start()
                try:
                    base = f"http://127.0.0.1:{http.server_port}"
                    with urlopen(base + "/state.json", timeout=3) as response:
                        s = json.load(response)
                    self.assertEqual(s["events"][0]["event"], hazard)
                    self.assertEqual(s["map"] is None, callback is None)
                    if callback:
                        self.assertEqual(s["observations"][0]["x"], 0.)
                finally:
                    http.shutdown()
                    worker.join()

    def test_existing_events_only_database_can_open_without_losing_events(self):
        path = Path(self.tmp.name) / "legacy.sqlite3"
        event = make_event("thermal", "SAFE", True)
        with sqlite3.connect(path) as database:
            database.execute("CREATE TABLE events (seq INTEGER PRIMARY KEY, event_id TEXT NOT NULL UNIQUE,"
                             " received_at TEXT NOT NULL, payload TEXT NOT NULL)")
            database.execute("INSERT INTO events (event_id,received_at,payload) VALUES (?,?,?)",
                             (event["event_id"], event["timestamp"], json.dumps(event)))
        upgraded = Store(path)
        try:
            self.assertEqual(upgraded.latest()[0]["event"], event)
            self.assertEqual(upgraded.observations("inspection-A", "map"), [])
            self.assertFalse(upgraded.add(event, dict(x=0., y=1., yaw=0., frame_id="map"), "inspection-A"))
        finally:
            upgraded.close()


if __name__ == "__main__":
    unittest.main()
