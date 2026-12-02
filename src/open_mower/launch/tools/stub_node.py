#!/usr/bin/env python3
"""TEST INSTRUMENT — a stand-in node for the readiness gate. Not part of the product.

The product nodes are still catkin packages and are not built on this branch, so the only
graph that can be brought up today is one made of these. They exist to prove the gate
refuses when it should: a node that is present but publishes nothing, and a node that is
absent.

    stub_node.py --name /mower_logic --publish /mower_logic/current_state
    stub_node.py --name /mower_logic --subscribe /mower_logic/current_state   # subscriber-only
"""
import argparse
import sys

import rclpy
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
    ap.add_argument("--name", required=True)
    ap.add_argument("--publish", default="")
    ap.add_argument("--subscribe", default="")
    a = ap.parse_args()
    if not a.publish and not a.subscribe:
        print("stub needs --publish or --subscribe", file=sys.stderr)
        return 2
    rclpy.init()
    node = Stub(a.name, [t for t in a.publish.split(",") if t],
                [t for t in a.subscribe.split(",") if t])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
