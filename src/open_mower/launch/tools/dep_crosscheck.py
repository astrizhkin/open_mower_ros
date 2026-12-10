#!/usr/bin/env python3
"""Cross-check the three machine-readable statements of which packages the product graph needs.

Three artifacts state the same fact and, until this file, nothing compared them
(task-140 review finding 1, closed by task-144):

  L — the launch tree:   every `Node(package="…")` under `launch/**` — since task-83 the
                          `*.launch.py` tree lives at `launch/` root (with `include/` and
                          `debug/`), sharing those directories with the four surviving
                          ROS 1 XMLs; the scan reads `*.launch.py` only, so the XML
                          survivors contribute nothing to L by construction.
  E — the manifest:      every `<exec_depend>` in `src/open_mower/package.xml`
  P — the pinned lists:  the package column of `EXPECTED_NODES.hardware.txt` and
                         `EXPECTED_NODES.simulation.txt` — the gate inputs.

  U — the union file `EXPECTED_NODES.txt` is **not** a fourth statement of the package
      graph: it is documentation, and its package column holds `|`-joined alternatives, so
      its packages are never compared. It IS checked two ways (task-209), because a review
      aid that drifts from the gate inputs is a statement about the tree that has stopped
      being true: it must carry the header `NOT A GATE INPUT` — so every instrument can
      refuse it by reading the file rather than remembering its name — and its node-name set
      must equal the union of the two gate inputs' name sets.

A package launched but not declared is an image that builds green and fails at runtime.
A package declared but never launched is dead weight that survives review. Both were
true at once on `ros2_dev` when this checker was written — and it FAILED, which is the
proof that it examines something.

Comparisons (each names its direction, so a fix cannot land on the wrong side):
  pinned-not-declared      P \\ E   — the gate's own package column missing from the manifest
  launched-not-declared    L \\ E   — the graph starts a package the image will not carry
  declared-not-launched    E \\ (L ∪ P) — the manifest carries a package no graph starts
  pinned-not-in-launch-tree P \\ L  — a pinned list expects a package no launch file names
                                        (the list drifted from the tree: regenerate it)

Legitimate asymmetries are allowed ONLY through the explicit, per-package commented
ALLOW lists below. A stale allow entry — one that no longer explains a real difference —
is itself a failure: an allow-list entry that explains nothing is a comment that lies
about the tree, and comments are what this checker replaced.

Standing checker rule (plan §5.1): print the count examined, fail on zero examined,
name the root scanned. Exit split matches the sibling gates (env_parity and ready_gate, which since
task-256 live outside this repository at team/tools/launch/):
0 pass · 1 the answer is no · 2 could not ask (missing input, zero examined).

The Node scan is a balanced-paren walk of each `Node(` call block, not a one-line
regex: a reordered kwarg must not silently shrink the examined set. A `Node(` block
with no literal `package="…"` is reported, never guessed at.

Blind spot, stated rather than hidden: packages reached through `ExecuteProcess`
(`ros2 bag record` in include/_record.launch.py, and the `ros2 bag play` legs of
test_playback / uss_slowdown_sim / debug/positioning / debug/slip since task-86) or
`get_package_share_directory` (`rosbridge_server` in include/_rosbridge.launch.py,
`mower_simulation` in the two sim graphs) are not `Node(package=…)` and so are not in L.

The scan is a text walk, not a parse, so it reads a `Node(` block wherever that spelling
appears in the file — **including inside a docstring**. Measured at task-86: three launch
files quoted the old, wrong form (`Node(package="rosbag2_cli", …)`) while explaining what
they no longer do, and those three quotes put `rosbag2_cli` into L and kept its allow-list
entry alive after the code stopped naming it. The docstrings are now worded so the quote
cannot be read as a node, and the entry was deleted — an entry that explains nothing is a
comment that lies, which is what this instrument is built to catch. Prose in this tree that
shows the old form must avoid the `Node(package="…")` spelling, or the examined set is a
statement about the file's documentation rather than its graph.

Usage:
    python3 src/open_mower/launch/tools/dep_crosscheck.py [repo-root]
"""
import os
import re
import sys

from gate_manifest import read_manifest

DEPEND_RE = re.compile(r"<(exec_depend|depend)>([^<]+)</\1>")
# `LifecycleNode(` must be scanned too, not just `Node(`. task-181 put nav2's
# controller_server / planner_server and the standalone costmap in the graph as
# launch_ros LifecycleNode actions (they are lifecycle nodes: started unconfigured, they do
# nothing until configured and activated). A scan that matched only a bare `Node(` — the
# negative lookbehind below rejects `LifecycleNode(` — would report those three packages as
# "declared but never launched", and the only way to silence that would be an allow-list
# entry claiming the graph does not start them. The graph does start them.
NODE_OPEN_RE = re.compile(r"(?<![A-Za-z0-9_])(?:Lifecycle)?Node\(")
PKG_IN_BLOCK_RE = re.compile(r'package="([^"]+)"')

# ---------------------------------------------------------------------------
# Allow-list: every entry names ONE package, ONE direction, and WHY the asymmetry
# is legitimate. Entries were derived from the tree (grep of launch + params), not
# from memory. If you remove an entry's reason, the entry goes stale and fails.
# ---------------------------------------------------------------------------
ALLOW = {
    "launched-not-declared": {
        # Dev/sim/GUI entry points, never the product graph entered at
        # open_mower.launch.py. The product image does not carry GUI tools.
        "rviz2": "GUI; named by the remote_rviz, sim_mower_logic, sim_navigation and test_playback entry points",
        "rqt_reconfigure": "GUI dev tool; named only by remote_rviz and test_playback",
        "mower_utils": "named only by test_playback (a dev playback entry point)",
        # task-181 surfaced this one by removing costmap_2d from the manifest: the PRODUCT
        # graph no longer names it (nav2's own hosts replaced mbf_costmap_nav and the ROS 1
        # costmap node), so the only remaining reference is a dev replay entry point that
        # cannot start here anyway — `ros-jazzy-costmap-2d` is absent from the index (plan
        # §11.0) and the entry point's other node, mower_comms/uss_slowdown_costmap, is
        # COLCON_IGNORE'd. Naming the asymmetry is honest; declaring the package in the
        # product manifest would not be. The dev-launch redesign owns that file, and this
        # entry going stale is how its replacement gets noticed.
        "costmap_2d": "named only by uss_slowdown_sim (a bag-replay dev entry point, not the product graph); the package is absent from the Jazzy index and the entry point's other node is unported, so that graph cannot start — the product's costmap nodes are nav2_costmap_2d",
        # No `rosbag2_cli` entry here, and its absence is a fact: the four bag graphs used to be
        # Nodes in that package (which does not exist in Jazzy — `ros2 pkg prefix rosbag2_cli` →
        # Package not found) and are now ExecuteProcess legs of the `ros2 bag` CLI, so the package
        # left L and the entry went stale (task-86, LAUNCH-PARITY F6).
        "plotjuggler_ros": "GUI bench tool, named only by uss_slowdown_sim (the XML's plotjuggler node, `pkg=\"plotjuggler\"`, whose name does not exist in Jazzy either — measured: both `plotjuggler` and `plotjuggler_ros` answer `Package not found` in the pinned dev image); the node sits behind `if=\"$(arg plotjuggler)\"` which defaults false, and the entry point is a bag-replay bench, not the product graph. Declaring it would claim a dependency nothing in the branch installs",
        # ESC bring-up for the hoverboard / odrive 4x4 bodies. The claim these entries
        # used to make — that the includes are "reachable from no top-level entry
        # point" — is false, and task-260 is what caught it:
        # include/_comms.launch.py computes the include file name from an environment
        # value (`"_%s.launch.py" % om_env.required("OM_DRIVE_ESC_TYPE")`), so BOTH
        # bodies are reached from open_mower.launch.py — odrive_can4x4 under the
        # shipped `striga.env:92`, hoverboard4x4 under the other value the tree
        # supports. What is actually true is that they are reached by an environment
        # value rather than by an unconditional include, and that STRIGA's own ESC is
        # mower_comms. A reason naming the variable stays true when the value changes;
        # "unreachable" is a comment that lies about the tree the moment a list is
        # pinned from the deployment (plan §13.2, variant-relative reachability).
        # `controller_manager` was in this group and is GONE from it: the re-pinned
        # lists name its `spawner` executable, and it is an external (distro) runtime
        # package the hardware graph genuinely starts, so the honest answer was to
        # declare it in src/open_mower/package.xml — which makes an entry here stale.
        # The apt package behind it still has to reach the image (devops, task-258).
        "hoverboard_driver": "hoverboard 4x4 ESC driver, named only by include/_hoverboard4x4.launch.py, which include/_comms.launch.py selects with OM_DRIVE_ESC_TYPE=hoverboard4x4 — reachable from open_mower.launch.py under that value, not under the shipped odrive_can4x4; body not ported",
        "odrive_ros_control": "odrive 4x4 driver, named only by include/_odrive_can4x4.launch.py, which include/_comms.launch.py selects with OM_DRIVE_ESC_TYPE=odrive_can4x4 — the value striga.env:92 ships, so the shipped environment reaches it from open_mower.launch.py; body not ported",
    },
    "declared-not-launched": {
        # Runtime dependencies the graph USES without launching as a node:
        # message packages and pluginlib plugins named in parameter files.
        "mower_msgs": "transitive message dependency: nodes across the graph exchange its messages; nothing launches it as a node",
        "rtcm_msgs": "message dependency of the NTRIP correction path (remapped `rtcm` topic in include/_gps.launch.py, include/_ntrip_client.launch.py)",
        # Plugin packages: loaded by a host node through pluginlib at runtime, named by a
        # parameter file, never started as a node. Rewritten by task-181 — the previous
        # reasons named `mbf_costmap_nav` as the host and `params/move_base_flex.yaml` as
        # the file, and both stopped existing in the same commit (plan §13.5 F2/F3: the
        # mechanism half was already false, the file half dies here).
        "ftc_local_planner": "pluginlib controller + goal-checker plugin loaded by nav2's controller_server; named by params/nav2_controller_server.yaml (controller_plugins, goal_checker_plugins), not launched as a node",
        "nav2_navfn_planner": "pluginlib global-planner plugin loaded by nav2's planner_server; named by params/nav2_planner_server.yaml (GridBased.plugin), not launched as a node",
        "range_sensor_layer": "costmap_2d layer plugin for the standalone uss_costmap node; named by params/nav2_uss_costmap.yaml (uss_layer.plugin) and loaded by that node through pluginlib — never started as a Node, which is what makes it declared-not-launched on any tree. Build state is tree-dependent: at ros2_dev @ 1c25110 the package is ros1-not-built; from 2b96c25 (task-193, merged into ros2_dev at 9f18765) it is built and installed (PACKAGE_STATE: ros2-code), loaded and initialised on that tree, and its own layer grid marks cells — measured by the developer and reproduced by the reviewer",
        "contact_sensor_layer": "costmap_2d layer plugin of the controller server's local costmap; named by params/nav2_local_costmap.yaml (contact_layer.plugin) and loaded by that costmap through pluginlib — never started as a Node, which is what makes it declared-not-launched on any tree. Build state is tree-dependent: at ros2_dev @ 1c25110 the package is interfaces-only (3 unbuilt source files); from 2b96c25 (task-193, merged into ros2_dev at 9f18765) it is built and installed (PACKAGE_STATE: ros2-code), loaded and initialised on that tree — its presence is proven, its grid content has not been sampled",
        # ros_control controller names for the hoverboard/odrive ESC bring-up.
        # Referenced by params/hardware_specific/STRIGA/drive4x4.yaml, which only the
        # ESC includes selected by OM_DRIVE_ESC_TYPE load (task-260: "the unreachable
        # ESC includes" was false — the include is computed from that variable and the
        # shipped value reaches it). ROS 1 controller names — the params
        # file is itself unported (plan §4b.10); the ESC bring-up port renames or
        # removes them, and this entry going stale is how that gets noticed.
        "joint_state_controller": "ros_control controller named by params/hardware_specific/STRIGA/drive4x4.yaml, loaded only by the ESC includes that OM_DRIVE_ESC_TYPE selects (hoverboard4x4 / odrive_can4x4); ROS 1 name, params unported (plan §4b.10)",
        "diff_drive_controller": "ros_control controller named by params/hardware_specific/STRIGA/drive4x4.yaml, loaded only by the ESC includes that OM_DRIVE_ESC_TYPE selects (hoverboard4x4 / odrive_can4x4); ROS 1 name, params unported (plan §4b.10)",
        # (H6, 2026-12-09: the `e3_lib` entry this file had since task-72 is DELETED here per
        # its own instruction — "this checker fails stale entries by design, so H6 must delete
        # this line when it re-adds the action". The action was re-added with task-79; the
        # designed STALE-ALLOW red before this deletion: acceptance/H6/raw/09.)
    },
    "pinned-not-declared": {
        # The pinned hardware list names a package the manifest does not declare. This
        # one is not a missing declaration: it is a package this branch cannot provide.
        # task-260 re-pinned the lists from the shipped environment, and that
        # environment sets OM_DRIVE_ESC_TYPE=odrive_can4x4 (striga.env:92), which is the
        # value include/_comms.launch.py uses to compute the ESC include — so the
        # hardware graph genuinely starts `odrive_driver` from `odrive_ros_control`.
        # Declaring it would be a false statement about the build: the package lives at
        # src/lib/ros_odrive/odrive_ros_control, carries a COLCON_IGNORE, and is still
        # catkin (no <build_type> export in its package.xml), so it is not built on this
        # branch. The honest record is: the graph wants it, the branch cannot supply it,
        # and the hardware variant therefore cannot be satisfied here. The entry going
        # stale is how the port of that body gets noticed.
        "odrive_ros_control": "started by the hardware graph only because the shipped environment sets OM_DRIVE_ESC_TYPE=odrive_can4x4 (striga.env:92), the value include/_comms.launch.py computes its ESC include from; the package is unported on this branch — src/lib/ros_odrive/odrive_ros_control carries COLCON_IGNORE and is still catkin — so declaring it would claim a build that does not happen, and the hardware variant cannot be satisfied here",
    },
    "pinned-not-in-launch-tree": {},
}


def node_package_names(text):
    """package= names from every Node( call block in one launch file.

    Returns (names, blocks_seen, blocks_without_literal_package).
    """
    names, blocks, missing = [], 0, []
    for m in NODE_OPEN_RE.finditer(text):
        depth, i = 1, m.end()
        while i < len(text) and depth:
            if text[i] == "(":
                depth += 1
            elif text[i] == ")":
                depth -= 1
            i += 1
        blocks += 1
        found = PKG_IN_BLOCK_RE.findall(text[m.end():i])
        if found:
            names.extend(found)
        else:
            missing.append(m.start())
    return names, blocks, missing


def scan_launch_tree(launch_dir):
    """L: package names from Node(package=…) across every *.launch.py under launch_dir."""
    pkgs, files, blocks, missing = set(), 0, 0, []
    for dirpath, dirnames, filenames in os.walk(launch_dir):
        dirnames.sort()
        for f in sorted(filenames):
            if not f.endswith(".launch.py"):
                continue
            files += 1
            text = open(os.path.join(dirpath, f), encoding="utf-8").read()
            names, nblocks, nmissing = node_package_names(text)
            blocks += nblocks
            if nmissing:
                missing.append("%s (%d Node block(s) with no literal package=)"
                               % (os.path.relpath(os.path.join(dirpath, f), launch_dir),
                                  len(nmissing)))
            pkgs.update(names)
    return pkgs, files, blocks, missing


def scan_manifest(manifest_path):
    """E: exec_depend (and format-3 depend) names from the package manifest."""
    text = open(manifest_path, encoding="utf-8").read()
    return {m.group(2).strip() for m in DEPEND_RE.finditer(text)}


def scan_pinned_lists(list_paths):
    """P: the package column (field 2) and node-name column (field 1) of the gate inputs.

    Returns (pkgs, names, rows, per-file); on a malformed row, (None, err, None, None).
    """
    pkgs, names, rows, per_file = set(), set(), 0, []
    for path in list_paths:
        n = 0
        for line in open(path, encoding="utf-8"):
            if line.startswith("#") or not line.strip():
                continue
            fields = line.rstrip("\n").split("\t")
            if len(fields) < 2:
                return None, "malformed row (fewer than 2 tab-separated fields) in %s: %r" % (path, line), None, None
            pkgs.add(fields[1])
            names.add(fields[0])
            n += 1
        per_file.append((os.path.basename(path), n))
        rows += n
    return pkgs, names, rows, per_file


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else \
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.dirname(os.path.abspath(__file__))))))
    launch_dir = os.path.join(root, "src", "open_mower", "launch")
    manifest = os.path.join(root, "src", "open_mower", "package.xml")
    tools_dir = os.path.join(root, "src", "open_mower", "launch", "tools")
    lists = [os.path.join(tools_dir, "EXPECTED_NODES.hardware.txt"),
             os.path.join(tools_dir, "EXPECTED_NODES.simulation.txt")]

    for p in [launch_dir, manifest] + lists:
        if not os.path.exists(p):
            print("CHECKER ERROR: input missing: %s" % p)
            print("root scanned: %s" % root)
            return 2

    L, l_files, l_blocks, l_missing = scan_launch_tree(launch_dir)
    E = scan_manifest(manifest)
    P, p_names, p_rows, p_per_file = scan_pinned_lists(lists)
    if P is None:
        print("CHECKER ERROR: %s" % p_names)  # p_names carries the error string
        print("root scanned: %s" % root)
        return 2

    print("DEP CROSS-CHECK — root scanned: %s" % root)
    print("  L launch tree   %s — %d files, %d Node blocks, %d distinct packages"
          % (launch_dir, l_files, l_blocks, len(L)))
    for note in l_missing:
        print("    NOTE: %s — a Node() whose package is not a literal string is NOT counted" % note)
    print("  E manifest      %s — %d exec_depend" % (manifest, len(E)))
    print("  P pinned lists  %s — %d rows, %d distinct packages"
          % (", ".join("%s (%d)" % (a, b) for a, b in p_per_file), p_rows, len(P)))

    # U — the union file. Not a fourth statement of the package graph (its package column
    # holds `|`-joined alternatives), but it is checked, because a review aid that drifts
    # from the gate inputs is a statement about the tree that has stopped being true, and
    # because its status has to live in the file: every instrument refuses it by reading the
    # `NOT A GATE INPUT` header rather than by remembering its name (task-209).
    union_path = os.path.join(tools_dir, "EXPECTED_NODES.txt")
    u_rows, u_doc, u_err = read_manifest(union_path)
    if u_err:
        print("CHECKER ERROR: %s" % u_err)
        print("root scanned: %s" % root)
        return 2
    u_names = {r[0] for r in u_rows}
    print("  U union file    %s — %d rows, %d distinct names, declares NOT A GATE INPUT: %s"
          % (union_path, len(u_rows), len(u_names), "yes" if u_doc else "NO"))
    if not u_doc:
        print("CHECKER ERROR: %s exists but does not declare itself not-a-gate-input. The readiness"
              " gate (team/tools/launch/ready_gate.py, outside this repository) refuses the union"
              " list by reading that header, so an"
              " unmarked union file is a file it will accept. Regenerate it with"
              " `team/tools/launch/expected_nodes.py --union`, or delete it." % union_path)
        print("root scanned: %s" % root)
        return 2

    # Zero examined is an unrun test wearing a green coat (plan §5.1).
    zero = [n for n, s in (("L", L), ("E", E), ("P", P), ("U", u_names)) if not s]
    if zero:
        print("CHECKER ERROR: examined zero in %s — refusing to report a result"
              % ", ".join(zero))
        return 2

    diffs = {
        "pinned-not-declared": sorted(P - E),
        "launched-not-declared": sorted(L - E),
        "declared-not-launched": sorted(E - (L | P)),
        "pinned-not-in-launch-tree": sorted(P - L),
    }

    unexplained, explained, stale = [], 0, []
    for direction, members in diffs.items():
        allow = ALLOW[direction]
        for pkg in members:
            if pkg in allow:
                explained += 1
                print("  [explained]   %-8s %-26s %s" % (direction, pkg, allow[pkg]))
            else:
                unexplained.append((direction, pkg))
                print("  [UNEXPLAINED] %-8s %-26s (no allow-list entry, not in the other set)"
                      % (direction, pkg))
        for pkg in sorted(allow):
            if pkg not in members:
                stale.append((direction, pkg))
                print("  [STALE]       %-8s %-26s allow-list entry explains nothing anymore — "
                      "the asymmetry is gone, remove the entry" % (direction, pkg))

    # The review aid must describe the same node names the gate inputs do. This is not a
    # package comparison — the union's package column holds `|`-joined alternatives by
    # design — it is the drift check that keeps `EXPECTED_NODES.txt` worth reading.
    union_drift = []
    for name in sorted(u_names - p_names):
        union_drift.append(("union-names-a-node-no-gate-input-starts", name))
    for name in sorted(p_names - u_names):
        union_drift.append(("gate-input-starts-a-node-the-union-omits", name))
    for direction, name in union_drift:
        print("  [UNEXPLAINED] %-8s %-26s the review aid and the gate inputs disagree about a"
              " node name — regenerate the union with `team/tools/launch/expected_nodes.py --union`"
              % (direction, name))

    print("DEP CROSS-CHECK: examined L=%d E=%d P=%d ; differences %d (explained %d, "
          "unexplained %d, stale allow-list %d)"
          % (len(L), len(E), len(P),
             sum(len(v) for v in diffs.values()), explained, len(unexplained), len(stale)))
    print("DEP CROSS-CHECK: union file U=%d names ; drift %d" % (len(u_names), len(union_drift)))
    if unexplained or stale or union_drift:
        print("VERDICT: FAIL — the three statements of the product graph's packages disagree")
        return 1
    print("VERDICT: PASS — every difference between the three statements is explained")
    return 0


if __name__ == "__main__":
    sys.exit(main())
