#!/usr/bin/env python3
"""Generate EXPECTED_NODES.txt from the ROS 2 launch tree.

The readiness gate needs a list of nodes to expect. It must be **pinned in the repo, not
remembered** — a list typed from memory is a claim, and the first node renamed or dropped
silently shrinks the gate to whatever happens to be running.

So this file derives it: every `Node(...)` in `launch/ros2/**` with its package, executable
and name. Run it, diff the output, and a change in the graph is a change in the gate.

The `publishes=` column is **not** derived from the launch tree — a launch file does not say
what a node publishes. It is read from the ROS 1 sources and marked as such
(`read from code`), because the gate's whole point is that a subscriber-only node must fail
it, and that can only be checked against a stated expectation.

Usage:
    python3 expected_nodes.py <ros2 launch dir> > EXPECTED_NODES.txt
"""
import os
import re
import sys

NODE_RE = re.compile(
    r"Node\(\s*package=\"([^\"]+)\",\s*executable=\"([^\"]+)\",\s*name=\"([^\"]+)\"")
NS_RE = re.compile(r"namespace=\"([^\"]+)\"")

# Designated publishers, read from the ROS 1 sources on 2026-12-02 (not observed on a live
# graph — the ROS 2 nodes do not exist yet). The gate refuses when one of these topics has
# no publisher, or has one under a different node name.
PUBLISHES = {
    "mower_comms": "/mower/measured_vel",
    "xbot_driver_gps": "/xbot_driver_gps/xb_pose",
    "xbot_positioning": "/xbot_positioning/xb_pose",
    "map_service": "/map_service/map",
    "mower_logic": "/mower_logic/current_state",
    "xbot_monitoring": "/xbot_monitoring/robot_state",
    "xbot_remote": "/joy_vel",
    "move_base_flex": "/nav_vel",
}


INCLUDE_RE = re.compile(r"[\x22\x27]([A-Za-z0-9_/.]+\.launch\.py)[\x22\x27]")


def graph_files(launch_dir, entry):
    """The launch files reachable from one entry point. A manifest that mixes every
    launch file in the tree would demand nodes that this graph never starts, and the gate
    would be wrong in a way that looks like a product failure."""
    seen, queue = set(), [entry]
    while queue:
        rel = queue.pop()
        if rel in seen or not os.path.exists(os.path.join(launch_dir, rel)):
            continue
        seen.add(rel)
        text = open(os.path.join(launch_dir, rel), encoding="utf-8").read()
        for inc in INCLUDE_RE.findall(text):
            # Includes are written as a bare file name (`"_record.launch.py"`) resolved
            # against the include/ directory, or with the directory spelled out.
            for cand in (inc, os.path.join("include", inc)):
                if os.path.exists(os.path.join(launch_dir, cand)):
                    queue.append(cand)
    return sorted(seen)



# ---------------------------------------------------------------------------
# Variant evaluation (added 2026-12-02 after the gate had been measured against
# the union list for a week).
#
# The static scan above cannot tell which branch of a conditional launch ran, so
# its output is a UNION of mutually exclusive graphs: `mower_comms` appears twice
# (hardware vs simulation, switched by OM_HW_SIMULATION) and `joy_teleop` twice
# (teleop_twist_joy vs joy_teleop, switched by OM_GAMEPAD). No real graph can
# satisfy a union of mutually exclusive branches, and a gate measured against one
# is measuring a graph that cannot exist.
#
# `--evaluate` fixes that by asking the launch tree itself: it imports each launch
# file with the variant's environment set, calls generate_launch_description(), and
# reads the Node actions that actually came out, following the Python includes the
# top-level file chose. The result is one pinned list per variant.
# ---------------------------------------------------------------------------

VARIANTS = {
    # The two graphs the product can actually start. Names are the ones the
    # deployment uses; the values are the environment the top-level launch sees.
    "hardware":   {"OM_HW_SIMULATION": "False"},
    "simulation": {"OM_HW_SIMULATION": "True"},
}


def _load_launch(path, extra_path):
    import importlib.util
    for d in extra_path:
        sys.path.insert(0, d)
    spec = importlib.util.spec_from_file_location("launch_under_scan", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _nodes_of(action, out, included, launch_dir):
    """Walk a launch description and collect Node actions, following Python includes."""
    from launch.actions import IncludeLaunchDescription
    from launch_ros.actions import Node as RosNode
    from launch.utilities import normalize_to_list_of_substitutions
    from launch.launch_context import LaunchContext

    def render(sub):
        if sub is None:
            return ""
        try:
            parts = normalize_to_list_of_substitutions(sub)
        except Exception:
            return str(sub)
        ctx = LaunchContext()
        out_txt = []
        for part in parts:
            if isinstance(part, str):
                out_txt.append(part)
            else:
                try:
                    out_txt.append(str(part.visit(ctx)))
                except Exception:
                    out_txt.append("?")
        return "".join(out_txt)

    for entity in getattr(action, "entities", []):
        act = getattr(entity, "action", entity)
        if isinstance(act, RosNode):
            out.append((render(act.package), render(act.executable), render(act.name),
                        render(act.namespace) if getattr(act, "namespace", None) else ""))
        elif isinstance(act, IncludeLaunchDescription):
            target = None
            try:
                src = act.launch_description_source
                target = src.launch_file_path
            except Exception:
                pass
            if target and target.endswith(".launch.py"):
                base = os.path.basename(target)
                found = os.path.join(launch_dir, base)
                if not os.path.exists(found):
                    found = os.path.join(launch_dir, "include", base)
                if os.path.exists(found) and base not in included:
                    included.add(base)
                    mod = _load_launch(found, [launch_dir, os.path.dirname(launch_dir)])
                    _nodes_of(mod.generate_launch_description(), out, included, launch_dir)
    return out


def evaluate_variant(entry, env, launch_dir):
    os.environ.update(env)
    mod = _load_launch(entry, [launch_dir, os.path.dirname(launch_dir)])
    return _nodes_of(mod.generate_launch_description(), [], set(), launch_dir)


def main():
    argv = sys.argv[1:]
    if "--evaluate" in argv:
        launch_dir = argv[argv.index("--evaluate") + 1]
        entry = argv[argv.index("--evaluate") + 2]
        variant = argv[argv.index("--variant") + 1] if "--variant" in argv else "hardware"
        if variant not in VARIANTS:
            print("unknown variant %r (known: %s)" % (variant, ", ".join(sorted(VARIANTS))))
            return 2
        env = dict(VARIANTS[variant])
        env.setdefault("OM_GAMEPAD", "xbox360")
        env.setdefault("OM_TELEOP_ENABLED", "True")
        env.setdefault("OM_BODY", "STRIGA")
        env.setdefault("PARAMS_PATH", os.path.join(os.path.dirname(launch_dir), "params"))
        rows = evaluate_variant(os.path.join(launch_dir, entry), env, launch_dir)
        seen, out = set(), []
        for pkg, exe, name, ns in rows:
            key = (name, ns, pkg, exe)
            if key in seen:
                continue
            seen.add(key)
            out.append((name, pkg, exe, ns))
        print("# Expected nodes for the %s variant of the graph entered at %s." % (variant, entry))
        print("# Generated by tools/expected_nodes.py --evaluate: the launch tree was executed")
        print("# with this variant's environment, so mutually exclusive branches are not merged.")
        print("# name<TAB>package<TAB>executable<TAB>namespace<TAB>publishes(read from code)")
        for name, pkg, exe, ns in out:
            print("%s\t%s\t%s\t%s\t%s" % (name, pkg, exe, ns, PUBLISHES.get(name, "")))
        names = [n for n, _p, _e, _ns in out]
        dupes = sorted({n for n in names if names.count(n) > 1})
        print("# distinct node names: %d ; rows: %d ; duplicated names: %s"
              % (len(set(names)), len(names), dupes or "none"), file=sys.stderr)
        return 0

    launch_dir = argv[0] if argv else "ros2"
    entry = argv[1] if len(argv) > 1 else "open_mower.launch.py"
    rows = []
    for path in graph_files(launch_dir, entry):
        text = open(os.path.join(launch_dir, path), encoding="utf-8").read()
        for m in NODE_RE.finditer(text):
            pkg, exe, name = m.group(1), m.group(2), m.group(3)
            tail = text[m.end():m.end() + 600]
            ns = NS_RE.search(tail.split("Node(")[0]) if "Node(" in tail else None
            rows.append((name, pkg, exe, path, ns.group(1) if ns else ""))

    seen = set()
    print("# Expected nodes for the ROS 2 launch graph entered at %s — generated by "
          "tools/expected_nodes.py." % entry)
    print("# THIS FILE IS A UNION OF MUTUALLY EXCLUSIVE VARIANTS. It is a review aid, not a")
    print("# gate input: mower_comms appears for both the hardware and the simulation branch,")
    print("# joy_teleop for both gamepad branches. No single graph satisfies it. Gate runs use")
    print("# EXPECTED_NODES.<variant>.txt, produced with --evaluate.")
    print("# Files in this graph: %s" % ", ".join(graph_files(launch_dir, entry)))
    print("# name<TAB>package<TAB>executable<TAB>launch file<TAB>publishes(read from code)")
    for name, pkg, exe, path, ns in rows:
        key = (name, pkg, exe)
        if key in seen:
            continue
        seen.add(key)
        topic = PUBLISHES.get(name, "")
        print("%s\t%s\t%s\t%s\t%s" % (name, pkg, exe, path, topic))
    print("# distinct nodes: %d" % len(seen), file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
