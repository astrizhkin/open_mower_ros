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

The manifest names what the stub graph is, so it is also what the gate's verdict describes:
**the stubs and `ready_gate.py` must read the same list**, or the green is measuring a graph
nobody runs. That is why the union file is refused here (task-209): built from
`EXPECTED_NODES.txt`, this instrument starts nodes no variant starts (`xbot_radio`,
`radio_bridge`) and misses nodes one does (`joy`), and the gate then reports a truthful FAIL
against a graph that cannot exist.

    stub_node.py --name /mower_logic --publish /mower_logic/current_state
    stub_node.py --from-manifest EXPECTED_NODES.simulation.txt
    stub_node.py --from-manifest EXPECTED_NODES.hardware.txt
    stub_node.py --from-manifest EXPECTED_NODES.simulation.txt --subscriber-only xbot_monitoring
    stub_node.py --from-manifest EXPECTED_NODES.simulation.txt --skip mower_logic
    stub_node.py --from-manifest EXPECTED_NODES.txt        # refused, exit 2
"""
import argparse
import sys

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from gate_manifest import read_manifest, refusal_lines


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
    # None, not "": an explicitly empty --from-manifest is a caller that meant to choose a
    # manifest and did not, which is a different fault from not passing the flag at all.
    ap.add_argument("--from-manifest", default=None)
    ap.add_argument("--skip", default="", help="comma-separated node names to leave out")
    ap.add_argument("--subscriber-only", default="",
                    help="comma-separated node names that subscribe but never publish")
    a = ap.parse_args()

    # The "stub graph: N nodes up" line is the evidence that the manifest argument took
    # effect. Under a pipe Python block-buffers stdout, so that line stayed invisible while
    # rclpy's stderr warnings streamed — measured in task-209's before-run. Line-buffering
    # makes the count visible at the moment the graph is up.
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass

    rclpy.init()
    skip = {s.strip().lstrip("/") for s in a.skip.split(",") if s.strip()}
    subonly = {s.strip().lstrip("/") for s in a.subscriber_only.split(",") if s.strip()}
    nodes = []

    if a.from_manifest is not None:
        if not a.from_manifest.strip():
            print("STUB ERROR: --from-manifest was given an empty value. Name one pinned variant"
                  " list: EXPECTED_NODES.simulation.txt or EXPECTED_NODES.hardware.txt.",
                  file=sys.stderr)
            return 2
        rows, is_doc, err = read_manifest(a.from_manifest)
        if err:
            print("STUB ERROR: %s" % err, file=sys.stderr)
            return 2
        if is_doc:
            print("STUB ERROR: %s carries the header `NOT A GATE INPUT` — it is the union of the"
                  " two mutually exclusive variants, a review aid." % a.from_manifest,
                  file=sys.stderr)
            for line in refusal_lines():
                print(line, file=sys.stderr)
            print("  A stub graph built from it starts nodes no variant starts and misses nodes"
                  " one does, so the gate would then measure a graph nobody runs. Refused,"
                  " exit 2.", file=sys.stderr)
            return 2
        if not rows:
            print("STUB ERROR: %s has no rows — a stub graph that starts nothing cannot make"
                  " any gate verdict true." % a.from_manifest, file=sys.stderr)
            return 2
        for parts in rows:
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
