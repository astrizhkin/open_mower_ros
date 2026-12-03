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
#
# The two nav2 rows are a different kind of evidence and say so: they were OBSERVED on the
# live ROS 2 graph in task-181's bring-up (`ros2 node info` on the running nodes), not read
# out of a ROS 1 source. `controller_server` publishes /nav_vel because the launch remaps
# cmd_vel to it (the product's name, twist_mux owning /cmd_vel); `planner_server` publishes
# /plan once it is active. `uss_costmap` has no row on purpose: it never reaches active on
# this branch (its layer plugin is not built), so a publisher expectation for it would be a
# claim the graph cannot meet — the honest row is the one that says nothing.
PUBLISHES = {
    "mower_comms": "/mower/measured_vel",
    "xbot_driver_gps": "/xbot_driver_gps/xb_pose",
    "xbot_positioning": "/xbot_positioning/xb_pose",
    "map_service": "/map_service/map",
    "mower_logic": "/mower_logic/current_state",
    "xbot_monitoring": "/xbot_monitoring/robot_state",
    "xbot_remote": "/joy_vel",
    "controller_server": "/nav_vel",
    "planner_server": "/plan",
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


def _nodes_of(action, out, included, launch_dir, unresolved=None):
    if unresolved is None:
        unresolved = []
    """Walk a launch description and collect Node actions, following Python includes."""
    from launch.actions import IncludeLaunchDescription
    from launch_ros.actions import Node as RosNode
    from launch.utilities import normalize_to_list_of_substitutions
    from launch.launch_context import LaunchContext

    def lit(value):
        """Best-effort literal rendering of a launch substitution.

        In this tree every package/executable/name is a plain string, so this mostly returns
        the string. Where a substitution is involved it renders the pieces it can and leaves
        the rest visible rather than inventing a value — a list that silently says `launch.
        some_expression` where a node name belongs is a list that will never match a graph.
        """
        if value is None:
            return ""
        if isinstance(value, str):
            return value
        if isinstance(value, (list, tuple)):
            parts = []
            for part in value:
                parts.append(part if isinstance(part, str) else str(getattr(part, "text", part)))
            return "".join(parts)
        return str(getattr(value, "text", value))

    for entity in getattr(action, "entities", []):
        act = getattr(entity, "action", entity)
        if isinstance(act, RosNode):
            # Jazzy's launch_ros.actions.Node keeps these as node_package / node_executable /
            # node_name; there is no `.package`. Probed, not remembered.
            # Jazzy's public node_package / node_executable / node_name properties raise
            # "cannot access 'node_name' before executing action" — they are only valid after
            # the action runs. The constructor keeps the raw values on the name-mangled
            # attributes, which is what a static evaluation needs. Probed, not remembered.
            out.append((lit(getattr(act, "_Node__package", "")),
                        lit(getattr(act, "_Node__node_executable", "")),
                        lit(getattr(act, "_Node__node_name", "")),
                        lit(getattr(act, "_Node__node_namespace", "")),
                        len(getattr(act, "_Node__parameters", []) or [])))
        elif isinstance(act, IncludeLaunchDescription):
            target = None
            src = act.launch_description_source
            # `launch_file_path` reads as None on Jazzy's PythonLaunchDescriptionSource; the
            # path is kept on the name-mangled attribute. Probed, not guessed: if none of
            # these names hold, the include is reported as unresolved rather than skipped.
            for attr in ("launch_file_path", "_LaunchDescriptionSource__location"):
                value = getattr(src, attr, None)
                if value:
                    target = lit(value)
                    break
            if not target:
                unresolved.append((type(src).__name__, [a for a in dir(src) if "path" in a.lower()]))
            if target and target.endswith(".launch.py"):
                base = os.path.basename(target)
                found = os.path.join(launch_dir, base)
                if not os.path.exists(found):
                    found = os.path.join(launch_dir, "include", base)
                if os.path.exists(found) and base not in included:
                    included.add(base)
                    mod = _load_launch(found, [launch_dir, os.path.dirname(launch_dir)])
                    _nodes_of(mod.generate_launch_description(), out, included, launch_dir, unresolved)
    return out


def satisfy_contract(names_file, env):
    """Fill in every hard-required OM_* name with a type-appropriate default.

    The launch tree aborts on a missing required name — that is the point of `required()`.
    So evaluating it needs the whole contract satisfied, not just the variant switches. The
    names come from the pinned OM_ENV_NAMES.txt, not from a list typed into this file: if the
    contract grows and this list were hand-kept, the generator would silently evaluate a
    smaller graph than the product starts.
    """
    defaults = {
        "OM_BODY": "STRIGA",
        "OM_GAMEPAD": "xbox360",
        "PARAMS_PATH": os.path.join(os.path.dirname(os.path.abspath(names_file)), "..", "params"),
        "OPEN_MOWER_DIR": os.path.dirname(os.path.dirname(os.path.abspath(names_file))),
    }
    out = {}
    if not os.path.exists(names_file):
        return out
    # Which names are numeric is read from the launch tree (om_env.number("NAME")), not
    # guessed from the name: "False" for a numeric name aborts the launch, and a generator
    # that aborts is not evidence about the graph.
    numeric = set()
    launch_root = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(names_file))), "ros2")
    for dirpath, _d, files in os.walk(launch_root):
        for f in files:
            if f.endswith(".py"):
                text = open(os.path.join(dirpath, f), encoding="utf-8").read()
                for m in re.finditer(r'number\(\s*"([A-Z0-9_]+)"', text):
                    numeric.add(m.group(1))
    for line in open(names_file, encoding="utf-8"):
        if line.startswith("#") or not line.strip():
            continue
        parts = line.split()
        if len(parts) < 2:
            continue
        name, kind = parts[0], parts[1]
        if "required" not in kind:
            continue
        # Only names that are hard-required *everywhere* get a synthetic value. A name whose
        # kind includes `optional` is read with a default by design — inventing a value for it
        # changes the graph (OM_EXT_URDF="False" pointed the URDF lookup at a file named
        # False). Same for comment-only and for the OM_EXT_* extension hooks, which are empty
        # unless an owner sets them.
        if "optional" in kind or "comment" in kind or name.startswith("OM_EXT_"):
            continue
        if name in env:
            continue
        if name in defaults:
            out[name] = defaults[name]
        elif name in numeric or "VOLTAGE" in name or "CURRENT" in name:
            out[name] = "0.0"
        else:
            out[name] = "False"
    return out


def evaluate_variant(entry, env, launch_dir):
    os.environ.update(env)
    mod = _load_launch(entry, [launch_dir, os.path.dirname(launch_dir)])
    unresolved = []
    rows = _nodes_of(mod.generate_launch_description(), [], set(), launch_dir, unresolved)
    return rows, unresolved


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
        env.setdefault("OM_TELEOP_ENABLED", "True")
        for pair in (argv[argv.index("--env") + 1:] if "--env" in argv else []):
            if "=" in pair:
                k, v = pair.split("=", 1)
                env[k] = v
        names_file = os.path.join(os.path.dirname(launch_dir), "tools", "OM_ENV_NAMES.txt")
        full = satisfy_contract(names_file, env)
        full.update(env)
        env = full
        rows, unresolved = evaluate_variant(os.path.join(launch_dir, entry), env, launch_dir)
        if unresolved:
            print("UNRESOLVED INCLUDES: %d — the evaluated graph is incomplete, so this list"
                  " must not be used as a gate input." % len(unresolved), file=sys.stderr)
            for kind, attrs in unresolved[:3]:
                print("   %s path-bearing attrs: %s" % (kind, attrs), file=sys.stderr)
            return 2
        seen, out = set(), []
        for pkg, exe, name, ns, nparams in rows:
            key = (name, ns, pkg, exe)
            if key in seen:
                continue
            seen.add(key)
            out.append((name, pkg, exe, ns, nparams))
        print("# Expected nodes for the %s variant of the graph entered at %s." % (variant, entry))
        print("# Generated by tools/expected_nodes.py --evaluate: the launch tree was executed")
        print("# with this variant's environment, so mutually exclusive branches are not merged.")
        print("# name<TAB>package<TAB>executable<TAB>namespace<TAB>publishes(read from code)"
              "<TAB>param-sources")
        for name, pkg, exe, ns, nparams in out:
            print("%s\t%s\t%s\t%s\t%s\t%d"
                  % (name, pkg, exe, ns, PUBLISHES.get(name, ""), nparams))
        names = [n for n, _p, _e, _ns, _np in out]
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
