#!/usr/bin/env python3
"""The M2.2 readiness gate: N of N expected nodes present, and designated publishers real.

Why a gate and not a `ros2 node list` screenshot: the acceptance line for this milestone is
"the readiness gate reports N of N expected nodes present", and the failure modes that
matter are the quiet ones — a node that is running but publishes nothing, or a node that is
simply not there while the rest of the graph looks healthy.

What it checks, per line of the generated manifest:
  1. the node name is in the graph;
  2. where the manifest names a topic, that topic has **at least one publisher**, and one of
     them is the expected node. A subscriber-only node fails this. That is the whole point:
     `ros2 node list` says a subscriber-only node is present, and presence is not function.

Two honesty rules:
  * `--stubs` must be passed when the graph is made of test instruments. The verdict line
    then says **against stubs** in the same line as the verdict, so a green cannot be quoted
    without its footnote.
  * It never reports a partial graph as a pass: if the graph query itself fails, that is
    exit 1, not an empty list.

A third, added by task-209: **the manifest declares what it is.** A list carrying the header
line `# NOT A GATE INPUT` — the union of the two mutually exclusive variants, which is a
review aid — is refused before the graph is asked anything, with the gate inputs named in the
message. The gate used to catch that file only by its duplicate node names, which is a
symptom: a union list with the duplicates merged away would still describe a graph that
cannot exist. `gate_manifest.py` owns the rule, so the gate, the stub graph and the launcher
all refuse it in the same words.

Exit: 0 all present and all publisher expectations met; 1 otherwise; 2 usage/graph error.
"""
import argparse
import subprocess
import sys
import time

from gate_manifest import read_manifest, refusal_lines


CMD_TIMEOUT = 180.0   # QEMU: `ros2 node list` did not finish inside 60 s with a 26-node graph


def run(cmd):
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=CMD_TIMEOUT)
    except (subprocess.TimeoutExpired, OSError) as exc:
        return None, str(exc)
    if out.returncode != 0:
        return None, out.stderr.strip()
    return out.stdout, ""


def qualify(name, namespace="/"):
    """One canonical form for a node: namespace-qualified, no trailing slash.

    Matching is exact against this form. It used to be a substring test, and the reviewer
    defeated it: `joy_teleop` expecting /joy_vel PASSED when /joy_teleop published nothing
    and a different node /joy_teleop_ext published /joy_vel. Same for `mower_comms` satisfied
    by `/mower_comms_sim`. Presence was already exact; a publisher check that is looser than
    the presence check makes the verdict line mean something other than what it says.
    """
    ns = (namespace or "/").rstrip("/")
    return "%s/%s" % (ns, name.strip().lstrip("/"))


def rclpy_graph():
    """Ask the graph directly. The `ros2` CLI is a separate Python process, and under an
    emulator it is both slow and dependent on UDP multicast discovery, which does not work
    under QEMU (measured 2026-12-02: an in-process rclpy query saw the graph while
    `ros2 node list --no-daemon` saw nothing). Returns (names, {topic: [node names]}, err),
    with every node name namespace-qualified.
    """
    try:
        import rclpy
        from rclpy.node import Node
    except ImportError as exc:
        return None, None, "rclpy unavailable: %s" % exc
    rclpy.init()
    probe = Node("m22_ready_gate_probe")
    names, pubs = set(), {}
    deadline = time.time() + 15.0
    while time.time() < deadline:
        rclpy.spin_once(probe, timeout_sec=0.2)
        pairs = probe.get_node_names_and_namespaces()
        names.update(qualify(n, ns) for n, ns in pairs)
        # `get_endpoint_info_by_topic` does not exist on Jazzy's Node (measured). The
        # precise question — does THIS node publish THIS topic — is answered per node by
        # get_publisher_names_and_types_by_node, which does. A subscriber-only node returns
        # an empty list there, which is exactly the case the gate must refuse.
        for nname, nns in pairs:
            if nname in ("", "/") or nname == "m22_ready_gate_probe":
                continue
            try:
                published = probe.get_publisher_names_and_types_by_node(nname, nns)
            except Exception:
                # The remote node may not answer; fall back to the topic's publisher count
                # so a slow peer cannot make the gate claim a topic has no publisher. The
                # owner is recorded as unknown, which fails the exact-name check below
                # rather than crediting a node that was not asked.
                for topic, _t in probe.get_topic_names_and_types():
                    if probe.count_publishers(topic) > 0:
                        pubs.setdefault(topic, set()).add("<unqueriable>")
                continue
            for topic, _types in published:
                pubs.setdefault(topic, set()).add(qualify(nname, nns))
        if names and all(t in pubs for t in WANT_TOPICS):
            break
    probe.destroy_node()
    rclpy.shutdown()
    return sorted(names), pubs, ""


def node_names():
    # --no-daemon: the ros2 CLI daemon caches the graph. In a fresh container the first
    # call answers from an empty cache, which is exactly the "empty with exit 0" the guard
    # below refuses to interpret. Asking the daemon is not asking the graph.
    out, err = run(["ros2", "node", "list", "--no-daemon"])
    if out is None:
        return None, err
    return [n.strip() for n in out.splitlines() if n.strip()], ""


def publishers_of(topic):
    """Node names publishing `topic`, from `ros2 topic info -v`."""
    out, err = run(["ros2", "topic", "info", topic, "-v", "--no-daemon"])
    if out is None:
        return None, err
    names, in_pub, pending = [], False, None
    for line in out.splitlines():
        s = line.strip()
        if s.startswith("Publisher count"):
            in_pub = True
            continue
        if s.startswith("Subscription count"):
            in_pub = False
            continue
        if in_pub and s.startswith("Node name:"):
            pending = s.split("Node name:", 1)[1].strip()
        elif in_pub and s.startswith("Node namespace:") and pending is not None:
            names.append(qualify(pending, s.split("Node namespace:", 1)[1].strip()))
            pending = None
    return names, ""


def evaluate(rows, names, pubs_map, args, must_be_absent):
    """The verdict, given the graph either as an rclpy publisher map or as a CLI to ask."""
    expected = [p[0] for p in rows]
    present, missing = [], []
    for name in expected:
        want = qualify(name)
        if any(n == want for n in names):
            present.append(name)
        else:
            missing.append(name)

    pub_fail, pub_ok, pub_na = [], 0, 0
    query_fail = []
    for parts in rows:
        name, topic = parts[0], parts[4]
        if not topic:
            pub_na += 1
            continue
        if pubs_map is not None:
            pubs = sorted(pubs_map.get(topic, ()))
            perr = None
        else:
            pubs, perr = publishers_of(topic)
        if pubs is None:
            # A failed graph query is not evidence that the topic has no publisher. It used
            # to land in pub_fail, which produced `VERDICT: FAIL` and exit 1 — a partial
            # discovery failure reading as "the robot is not ready". It is now a gate error:
            # no verdict, exit 2, distinct from both PASS and FAIL.
            query_fail.append((name, topic, perr))
        elif not pubs:
            pub_fail.append((name, topic, "no publisher (subscriber-only or absent)"))
        elif qualify(name) not in pubs:
            pub_fail.append((name, topic, "published, but not by the expected node: %s" % pubs))
        else:
            pub_ok += 1

    if not rows:
        # The fourth checker on this branch that could pass having examined nothing, and the
        # last one still standing: `--manifest empty.tsv` printed `0 of 0`, `VERDICT: PASS`,
        # exit 0. A manifest with no rows asserts nothing, so it cannot be satisfied.
        print("MANIFEST ERROR: the manifest has no rows — nothing was examined, so there is")
        print("  nothing to pass. A green here is the gate reporting on an empty expectation.")
        return 2

    dupes = sorted({n for n in expected
                    if sum(1 for r in rows if qualify(r[0]) == qualify(n)) > 1})
    if dupes:
        # A manifest that names the same node twice is not a stricter check: one live node
        # satisfies both rows, so the count goes up without the graph changing. That is how
        # 24 rows were satisfiable by 22 nodes. It is a manifest error, not a verdict.
        print("MANIFEST ERROR: these node names appear in more than one row: %s"
              % ", ".join(dupes))
        print("  refusing to report a verdict — one live node would satisfy every copy.")
        return 2

    if query_fail:
        print("GATE ERROR: %d publisher queries failed; the graph was not fully observed:"
              % len(query_fail))
        for name, topic, why in query_fail:
            print("   QUERY FAIL  %s -> %s : %s" % (name, topic, why))
        print("  A discovery failure is not a readiness failure. No verdict, exit 2.")
        return 2

    wrongly_present = [n for n in must_be_absent if n in present]
    for n in wrongly_present:
        if n in missing:
            missing.remove(n)
        present.remove(n)

    print("nodes present      : %d of %d" % (len(present), len(expected)))
    for name in missing:
        print("   MISSING  %s" % name)
    for name in wrongly_present:
        print("   PRESENT BUT EXPECTED ABSENT  %s" % name)
    print("publisher checks   : %d met, %d failed, %d nodes with no stated expectation"
          % (pub_ok, len(pub_fail), pub_na))
    for name, topic, why in pub_fail:
        print("   PUBLISH FAIL  %s -> %s : %s" % (name, topic, why))

    verdict_ok = not missing and not pub_fail and not wrongly_present
    context = "AGAINST STUBS — test instruments, not product nodes" if args.stubs \
        else "against whatever is on this graph"
    print("VERDICT: %s — %d of %d nodes present, %d publisher expectations met (%s)"
          % ("PASS" if verdict_ok else "FAIL", len(present), len(expected), pub_ok, context))
    return 0 if verdict_ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--timeout", type=float, default=20.0)
    ap.add_argument("--stubs", action="store_true",
                    help="the graph is test instruments; say so in the verdict line")
    ap.add_argument("--backend", choices=("rclpy", "cli"), default="rclpy")
    ap.add_argument("--expect-absent", default="",
                    help="comma-separated node names that must NOT be present "
                         "(negative-control runs; a declaration, not a pass)")
    args = ap.parse_args()

    rows, is_doc, err = read_manifest(args.manifest)
    if err:
        print("MANIFEST ERROR: %s" % err)
        return 2
    if is_doc:
        # Refused before the graph is asked anything: a manifest that says it cannot be
        # satisfied is not a question about the robot.
        print("MANIFEST ERROR: %s carries the header `NOT A GATE INPUT` — it is the union of"
              " the two mutually exclusive variants, a review aid, not a gate input."
              % args.manifest)
        for line in refusal_lines():
            print(line)
        print("  No verdict, exit 2. The duplicate-name check below would also refuse this"
              " file, but it is a symptom: a union with the duplicates merged away still"
              " describes a graph that cannot exist.")
        return 2

    expected = [(p[0], p[3]) for p in rows]
    must_be_absent = [n for n in args.expect_absent.split(",") if n]

    global WANT_TOPICS
    WANT_TOPICS = [p[4] for p in rows if p[4]]
    if args.backend == "rclpy":
        names, pubs, err = rclpy_graph()
        if names is None:
            print("GATE ERROR: %s" % err)
            return 2
        if not names:
            print("GATE ERROR: the graph query returned no nodes at all — refusing to "
                  "report a verdict.")
            return 2
        return evaluate(rows, names, pubs, args, must_be_absent)

    deadline = time.time() + args.timeout
    names, err = None, ""
    while time.time() < deadline:
        names, err = node_names()
        if names is not None:
            break
        time.sleep(1.0)
    if names is None:
        print("GATE ERROR: could not read the ROS graph: %s" % err)
        return 2
    if not names:
        # An empty node list is not a graph with zero expected nodes in it. `ros2 node list`
        # returns an empty success when discovery has not propagated (or the daemon is
        # absent), which under an emulator is the common case. Reporting "0 of N present"
        # there would look like a working gate refusing, and the next reader would act on
        # it. Refuse to answer instead.
        print("GATE ERROR: the graph query succeeded but returned no nodes at all — that is "
              "indistinguishable from discovery not working, so the gate will not report a "
              "verdict. Check ROS_DOMAIN_ID / ROS_DISCOVERY_SERVER, or run on native arch.")
        return 2

    return evaluate(rows, names, None, args, must_be_absent)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:                      # noqa: BLE001
        # A crash is not a refusal. Exit 1 means "the graph is not ready"; if a bug in the
        # gate produced that, someone would act on it as if it were a real verdict.
        print("GATE ERROR: the gate itself failed: %r — no verdict" % exc)
        sys.exit(2)
