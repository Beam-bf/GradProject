import copy
import json
from pathlib import Path
import tempfile
import threading
import unittest
from urllib.error import HTTPError
from urllib.request import urlopen
from dashboard import GasClassifier, Store, replay, server, thermal_frame


class DashboardTests(unittest.TestCase):
    def test_gas_persistence_and_missing_reading(self):
        gas = GasClassifier()
        for value, decision in [(.12, "SAFE"), (.88, "MOVE_CLOSER"), (.91, "HAZARD"),
                                (.89, None), (float("nan"), "NO_READING"), (.84, "MOVE_CLOSER"),
                                (.10, "SAFE")]:
            e = gas.classify(value)
            self.assertEqual(e["decision"] if e else None, decision)
            if e:
                self.assertIs(e["simulated"], True)
                self.assertIsNone(e["robot_pose"])
                self.assertTrue(e["timestamp"].endswith("+00:00"))

    def test_thermal_shape(self):
        f = thermal_frame(95.0)
        self.assertEqual(len(f), 24 * 32)
        self.assertEqual(max(f), 95.0)
        self.assertEqual(f[11 * 32 + 15], 95.0)

    def test_replay_api_and_persistence(self):
        with tempfile.TemporaryDirectory() as d:
            db = Path(d) / "events.sqlite3"
            store = Store(db)
            replay(store)
            history = store.latest()
            self.assertEqual(len(history), 11)
            self.assertEqual({e["event"]["kind"] for e in history}, {"thermal", "gas"})
            self.assertEqual({e["event"]["decision"] for e in history},
                             {"SAFE", "MOVE_CLOSER", "HAZARD", "NO_READING"})
            self.assertFalse(store.add(history[0]["event"]))
            invalid = copy.deepcopy(history[0]["event"])
            invalid["schema_version"] = "9"
            with self.assertRaises(ValueError):
                store.add(invalid)
            with server(store, 0) as http:
                worker = threading.Thread(target=http.serve_forever)
                worker.start()
                try:
                    base = f"http://127.0.0.1:{http.server_port}"
                    with urlopen(base + "/events.json", timeout=3) as response:
                        self.assertEqual(json.load(response), history)
                    with urlopen(base, timeout=3) as response:
                        self.assertIn(b"not a safety alarm", response.read())
                    with self.assertRaises(HTTPError):
                        urlopen(base + "/unknown", timeout=3)
                finally:
                    http.shutdown()
                    worker.join()
            store.close()
            reopened = Store(db)
            try:
                self.assertEqual(reopened.latest(), history)
            finally:
                reopened.close()


if __name__ == "__main__":
    unittest.main()
