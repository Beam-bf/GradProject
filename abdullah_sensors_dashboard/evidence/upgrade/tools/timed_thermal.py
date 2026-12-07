"""Nonproduction browser-latency wrapper for Kareem's actual virtual thermal node."""
import json
import os
import time
from pathlib import Path

import rclpy
from hazard_ai.thermal_node import ThermalNode


class TimedPublish:
    def __init__(self, delegate, node, trace):
        self.delegate, self.node, self.trace = delegate, node, trace

    def publish(self, message):
        event = json.loads(message.data)
        start = self.node.input_epoch_ms
        if start is None:
            raise RuntimeError("No corresponding thermal input measurement")
        self.node.input_epoch_ms = None
        self.delegate.publish(message)
        self.trace.write(json.dumps({
            "event_id": event["event_id"], "kind": "thermal", "decision": event["decision"],
            "input_epoch_ms": start, "source": "ThermalNode VirtualView.look start"
        }) + "\n")
        self.trace.flush()


def main():
    rclpy.init()
    node = ThermalNode()
    node.input_epoch_ms = None
    origin = node.view.look

    def look(*args, **kwargs):
        node.input_epoch_ms = time.time_ns() / 1_000_000
        return origin(*args, **kwargs)

    node.view.look = look
    try:
        with Path(os.environ["HAZARD_THERMAL_TRACE"]).open("a", encoding="utf-8") as trace:
            node.pub_event = TimedPublish(node.pub_event, node, trace)
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

