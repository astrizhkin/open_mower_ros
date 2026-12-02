#!/usr/bin/env python3
"""TEST INSTRUMENT — stand-in nodes for the readiness gate. Not part of the product.

The product nodes are still catkin packages and are not built on this branch, so the only
graph that can be brought up today is one made of these. They exist to prove the gate
refuses when it should: a node that is present but publishes nothing, and a node that is
absent.

One process hosts every stub node. That is deliberate: 26 separate rclpy processes under
QEMU starved the container badly enough that `ros2 node list` could not finish inside 60 s,
and a gate that cannot read the graph is not a gate. One process with 26 nodes is the same
graph at a fraction of the cost.

    stub_node.py --name /mower_logic --publish /mower_logic/current_state
    stub_node.py --from-manifest EXPECTED_NODES.txt
    stub_node.py --from-manifest EXPECTED_NODES.txt --subscriber-only xbot_monitoring
    stub_node.py --from-manifest EXPECTED_NODES.txt --skip mower_logic
"""
import argparse
import sys

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String


class Stub(Node):
    def __init__(self, name, publish, subscribe):
        super().__init__(name.lstrip("/"))
        for topic in publish:
            pub = self.create_publisher(String, topic, 10)
            self.create_timer(1.0, lambda p=pub: p.publish(String(data="stub")))
        for topic in subscribe:
            self.create_subscription(String, topic, lambda _m: None, 10)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name")
    ap.add_argument("--publish", default="")
    ap.add_argument("--subscribe", default="")
    ap.add_argument("--from-manifest", default="")
    ap.add_argument("--skip", default="", help="comma-separated node names to leave out")
    ap.add_argument("--subscriber-only", default="",
                    help="comma-separated node names that subscribe but never publish")
    a = ap.parse_args()

    rclpy.init()
    skip = {s.strip().lstrip("/") for s in a.skip.split(",") if s.strip()}
    subonly = {s.strip().lstrip("/") for s in a.subscriber_only.split(",") if s.strip()}
    nodes = []

    if a.from_manifest:
        for line in open(a.from_manifest, encoding="utf-8"):
            if line.startswith("#") or not line.strip():
                continue
            parts = line.rstrip("\n").split("\t")
            if len(parts) < 5:
                continue
            name, topic = parts[0], parts[4]
            if name.lstrip("/") in skip:
                continue
            if name.lstrip("/") in subonly:
                nodes.append(Stub(name, [], [topic or "/stub/idle"]))
            else:
                nodes.append(Stub(name, [topic] if topic else ["/stub/idle"], []))
    elif a.name:
        if not a.publish and not a.subscribe:
            print("stub needs --publish or --subscribe", file=sys.stderr)
            return 2
        nodes.append(Stub(a.name, [t for t in a.publish.split(",") if t],
                          [t for t in a.subscribe.split(",") if t]))
    else:
        print("stub needs --name or --from-manifest", file=sys.stderr)
        return 2

    print("stub graph: %d nodes up (TEST INSTRUMENT, not product nodes)" % len(nodes))
    ex = MultiThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
