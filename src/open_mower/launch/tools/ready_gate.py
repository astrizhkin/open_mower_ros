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

Exit: 0 all present and all publisher expectations met; 1 otherwise; 2 usage/graph error.
"""
import argparse
import subprocess
import sys
import time


CMD_TIMEOUT = 180.0   # QEMU: `ros2 node list` did not finish inside 60 s with a 26-node graph


def run(cmd):
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=CMD_TIMEOUT)
    except (subprocess.TimeoutExpired, OSError) as exc:
        return None, str(exc)
    if out.returncode != 0:
        return None, out.stderr.strip()
    return out.stdout, ""


def node_names():
    out, err = run(["ros2", "node", "list"])
    if out is None:
        return None, err
    return [n.strip() for n in out.splitlines() if n.strip()], ""


def publishers_of(topic):
    """Node names publishing `topic`, from `ros2 topic info -v`."""
    out, err = run(["ros2", "topic", "info", topic, "-v"])
    if out is None:
        return None, err
    names, in_pub = [], False
    for line in out.splitlines():
        s = line.strip()
        if s.startswith("Publisher count"):
            in_pub = True
            continue
        if s.startswith("Subscription count"):
            in_pub = False
            continue
        if in_pub and s.startswith("Node name:"):
            names.append(s.split("Node name:", 1)[1].strip())
    return names, ""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--timeout", type=float, default=20.0)
    ap.add_argument("--stubs", action="store_true",
                    help="the graph is test instruments; say so in the verdict line")
    ap.add_argument("--expect-absent", default="",
                    help="comma-separated node names that must NOT be present "
                         "(negative-control runs; a declaration, not a pass)")
    args = ap.parse_args()

    rows = []
    for line in open(args.manifest, encoding="utf-8"):
        if line.startswith("#") or not line.strip():
            continue
        parts = line.rstrip("\n").split("\t")
        if len(parts) >= 5:
            rows.append(parts)

    expected = [(p[0], p[3]) for p in rows]
    must_be_absent = [n for n in args.expect_absent.split(",") if n]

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

    present, missing = [], []
    for name, _pkg in expected:
        bare = name.lstrip("/")
        if any(n.rstrip("/") == "/" + bare or n.rstrip("/") == bare for n in names):
            present.append(name)
        else:
            missing.append(name)

    pub_fail, pub_ok, pub_na = [], 0, 0
    for parts in rows:
        name, topic = parts[0], parts[4]
        if not topic:
            pub_na += 1
            continue
        pubs, perr = publishers_of(topic)
        if pubs is None:
            pub_fail.append((name, topic, "graph query failed: %s" % perr))
        elif not pubs:
            pub_fail.append((name, topic, "no publisher (subscriber-only or absent)"))
        elif not any(name.rstrip("/") in p.rstrip("/") or p.rstrip("/").endswith("/" + name)
                     for p in pubs):
            pub_fail.append((name, topic, "published, but not by the expected node: %s" % pubs))
        else:
            pub_ok += 1

    wrongly_present = [n for n in must_be_absent if n in present]
    for n in wrongly_present:
        missing.remove(n) if n in missing else None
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


if __name__ == "__main__":
    sys.exit(main())
