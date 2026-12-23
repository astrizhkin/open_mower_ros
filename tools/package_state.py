#!/usr/bin/env python3
"""Generate the package-state list for this repository.

Why this exists: `colcon build` reports a package count, and a count cannot tell a reader
that two of those packages build *only their interfaces*. After M2.3, `contact_sensor_layer`
and `xbot_positioning` are green in a build and are not ported packages. Without a generated
list, "N packages built" reads as "N packages ported".

The state is derived from the manifests and CMake files on disk — not from a build log — so
it describes what the tree declares, and it can be regenerated and diffed on any machine.

  python3 tools/package_state.py            # print the table
  python3 tools/package_state.py baseline    # write tools/PACKAGE_STATE.txt
  python3 tools/package_state.py check       # exit 1 if the committed list has drifted

States:
  ros2-code            ament package with at least one compiled/python target
  ros2-msgs            ament package that generates rosidl interfaces, declares no target,
                       and has NO source files in the tree — a message package, complete
  interfaces-only      ament package that generates rosidl interfaces and declares NO
                       target, but the tree still holds unbuilt ROS 1 sources
                       -> NOT a ported package. The unbuilt-source count is in the list.
  ros1-not-built       catkin manifest: present in the tree, excluded from the build

A gitlink path's ROOT manifest is a package of this build since 2026-12-23 (board task-153):
the `src/lib/Slic3r` pin sits on the fork's `ros2` branch and its root declares the
`slic3r_wrapper` package colcon builds, so the walk descends into gitlink paths. The
consequence, stated honestly: an UNPOPULATED submodule makes this list drift (the row is
simply absent, and `check` says so); the fix the drift names is `git submodule update --init
<path>`, and the runner's submodule step refuses an unpopulated gitlink before a build starts.
The gitlink SET is still resolved from the index, never from disk — see tools/gitlinks.py.
"""
import os
import re
import sys

import gitlinks

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, "tools", "PACKAGE_STATE.txt")

# Resolved once, so every mode of this tool answers about the same gitlink set.
GITLINK_PATHS, GITLINK_SOURCE = gitlinks.gitlinks(REPO)

BUILD_TYPE_RE = re.compile(r"<build_type>\s*([^<]+)\s*</build_type>")
NAME_RE = re.compile(r"<name>\s*([^<]+)\s*</name>")
CATKIN_BT_RE = re.compile(r"<buildtool_depend>\s*catkin\s*</buildtool_depend>")
AMENT_BT_RE = re.compile(r"<buildtool_depend>\s*ament_cmake\s*</buildtool_depend>")
ROSIDL_RE = re.compile(r"^\s*rosidl_generate_interfaces\s*\(", re.M)
TARGET_RE = re.compile(r"^\s*(add_executable|add_library|py_install|setup\()\s*\(", re.M)


SOURCE_EXT = (".cpp", ".cc", ".cxx", ".h", ".hpp", ".py")


def unbuilt_sources(pkg_dir):
    """Source files present in the package but not reachable from any declared target.

    `tools/` is excluded. It holds repository tooling that happens to live inside a package
    directory — xbot_msgs/tools/generate_rename_references.py is the M2.1 rename-reference
    generator — and counting it made a complete message package look unfinished. A total
    that counts the generator is a function of the generator.
    """
    n = 0
    for dirpath, dirnames, filenames in os.walk(pkg_dir):
        dirnames[:] = [d for d in dirnames if d not in (".git", "build", "install", "log",
                                                        "__pycache__", "generated", "tools")]
        n += sum(1 for f in filenames if f.endswith(SOURCE_EXT))
    return n


def exclusion_conflicts(rows):
    """Packages the list says are built but which carry a COLCON_IGNORE marker.

    Found by accident on ros2_dev: `mower_simulation` is classified ros2-code and
    `contact_sensor_layer` interfaces-only, and both carry the marker M0.3 generated before
    those packages were ported. colcon's only signal was a warning — "ignoring unknown
    package ... in --packages-select" — and the package simply was not built. The state list
    and the exclusion list disagreed, silently.
    """
    out = []
    for row in rows:
        pkg, rel = row[0], row[3]
        if os.path.exists(os.path.join(rel, "COLCON_IGNORE")):
            if row[2].startswith("ros1-not-built"):
                continue
            out.append((pkg, row[2], rel))
    return out


def unexplained_markers(rows):
    """Every COLCON_IGNORE marker, whether or not the package looks built.

    The reviewer's point: the conflict check only looks at packages the list says are built,
    so a clean run says "no conflicts" — which is not the same as "every marker is justified".
    A marker on a package that is not built may be right today and wrong tomorrow, and nothing
    in the tree records why it exists. This prints the full marker set so the list is at least
    reviewable in one place.
    """
    marked = []
    for row in rows:
        if os.path.exists(os.path.join(row[3], "COLCON_IGNORE")):
            marked.append((row[0], row[2], row[3]))
    # Markers in directories that are not packages at all (no package.xml) still exclude a
    # subtree, so they are listed too. A marker under a gitlink path is not listed: it belongs
    # to the other repository and exists only in a worktree that created it, so listing it
    # would make this output vary with worktree state like the manifest count did.
    for dirpath, dirnames, filenames in os.walk(os.path.join(REPO, "src")):
        dirnames[:] = [d for d in dirnames if d not in (".git", "build", "install", "log")]
        dirnames[:] = gitlinks.prune(dirnames, dirpath, REPO, GITLINK_PATHS)
        if "COLCON_IGNORE" in filenames and "package.xml" not in filenames:
            rel = os.path.relpath(dirpath, ROOT)
            if not any(rel == m[2] for m in marked):
                marked.append((os.path.basename(dirpath), "not-a-package (subtree excluded)", rel))
    return sorted(marked)


def classify(pkg_dir, manifest):
    text = open(manifest, encoding="utf-8", errors="replace").read()
    name_m = NAME_RE.search(text)
    name = name_m.group(1).strip() if name_m else os.path.basename(pkg_dir)
    bt_m = BUILD_TYPE_RE.search(text)
    build_type = bt_m.group(1).strip() if bt_m else ""
    if not build_type:
        if CATKIN_BT_RE.search(text):
            build_type = "catkin"
        elif AMENT_BT_RE.search(text):
            build_type = "ament_cmake"
        else:
            build_type = "unknown"

    if build_type.startswith("catkin"):
        return name, build_type, "ros1-not-built (%d source files)" % unbuilt_sources(pkg_dir)
    if build_type == "ament_python":
        return name, build_type, "ros2-code"

    cmakelists = os.path.join(pkg_dir, "CMakeLists.txt")
    cmake = ""
    if os.path.exists(cmakelists):
        cmake = open(cmakelists, encoding="utf-8", errors="replace").read()
    has_interfaces = bool(ROSIDL_RE.search(cmake))
    has_target = bool(TARGET_RE.search(cmake))
    if has_interfaces and not has_target:
        n = unbuilt_sources(pkg_dir)
        if n:
            return name, build_type, "interfaces-only (%d unbuilt source files)" % n
        return name, build_type, "ros2-msgs"
    if has_target:
        return name, build_type, "ros2-code"
    return name, build_type, "ament-no-targets"


def scan():
    rows = []
    for dirpath, dirnames, filenames in os.walk(REPO):
        dirnames[:] = [d for d in dirnames if d not in (".git", "build", "install", "log",
                                                        "node_modules", "__pycache__")]
        # No gitlink pruning here since task-153 (2026-12-23): the pin this branch records
        # carries its package at the gitlink root, and a list that hid it would understate
        # what colcon builds — see the module docstring for the dated flip and its cost.
        if "package.xml" in filenames:
            name, bt, state = classify(dirpath, os.path.join(dirpath, "package.xml"))
            rows.append((name, bt, state, os.path.relpath(dirpath, REPO)))
        # a package.xml never nests inside another package.xml directory
    return sorted(rows)


def render(rows):
    counts = {}
    for _n, _bt, state, _p in rows:
        counts[state] = counts.get(state, 0) + 1
    lines = [
        "# package-state list — GENERATED by tools/package_state.py, do not edit by hand.",
        "# Regenerate: python3 tools/package_state.py baseline",
        "# A count from colcon says how many packages BUILT. This says what each package IS.",
        "#   ros2-code        ament package with compiled/python targets",
        "#   ros2-msgs        rosidl interfaces, no targets, no sources: a complete msg pkg",
        "#   interfaces-only  rosidl interfaces only, NO target, unbuilt sources present",
        "#                    -> NOT a ported package",
        "#   ros1-not-built   catkin manifest, present in the tree, excluded from the build",
        "# a gitlink — a path whose entry in the git index is mode 160000 — is a submodule commit",
        "#   pointer; since 2026-12-23 (task-153) its ROOT manifest is listed as a package of this",
        "#   build (the Slic3r pin on the fork's ros2 branch carries one), so an unfetched",
        "#   submodule makes this list drift — fetch it: git submodule update --init <path>.",
        "# total packages: %d  %s" % (len(rows), ", ".join("%s=%d" % kv for kv in sorted(counts.items()))),
        "# name\tbuild_type\tstate\tpath",
    ]
    for name, bt, state, rel in rows:
        lines.append("%s\t%s\t%s\t%s" % (name, bt, state, rel))
    return "\n".join(lines) + "\n"


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "print"
    rows = scan()
    # Printed, never written into PACKAGE_STATE.txt: the source that resolved the gitlink set
    # differs between a host run and a container run, and the committed list must not depend
    # on where it was generated.
    print(gitlinks.line(GITLINK_PATHS, GITLINK_SOURCE, role="descended"))
    conflicts = exclusion_conflicts(rows)
    if conflicts:
        print("EXCLUSION CONFLICT: these packages are listed as built but carry COLCON_IGNORE,")
        print("so colcon will not build them and says only 'ignoring unknown package':")
        for pkg, state, rel in conflicts:
            print("  %-24s %-28s %s" % (pkg, state, rel))
    if mode == "markers":
        marked = unexplained_markers(rows)
        print("# COLCON_IGNORE markers in the tree: %d. A marker is product build configuration,"
              % len(marked))
        print("# not scaffolding, and it can be wrong. None of these are self-justifying:")
        for pkg, state, rel in marked:
            print("  %-26s %-40s %s" % (pkg, state, rel))
        return 0
    text = render(rows)
    if mode == "baseline":
        open(OUT, "w", encoding="utf-8").write(text)
        # The file was written; that is not a pass. Printing "wrote ..." and returning 0 on a
        # conflict is how a broken tree gets committed with a green-looking line above it.
        print("wrote %s (%d packages)%s" % (OUT, len(rows),
              " — NOT COMMIT-READY: exclusion conflict, see above" if conflicts else ""))
        return 1 if conflicts else 0
    if mode == "check":
        if conflicts:
            return 1
        if not os.path.exists(OUT):
            print("CHECK FAIL: no committed PACKAGE_STATE.txt")
            return 1
        committed = open(OUT, encoding="utf-8").read()
        if committed.strip() == text.strip():
            print("CHECK PASS: package-state list matches the tree (%d packages)" % len(rows))
            return 0
        print("CHECK FAIL: the package-state list has drifted. Regenerate with:")
        print("  python3 tools/package_state.py baseline")
        a = set(committed.strip().splitlines())
        b = set(text.strip().splitlines())
        for line in sorted(b - a):
            print("  NEW   %s" % line)
        for line in sorted(a - b):
            if not line.startswith("#"):
                print("  GONE  %s" % line)
        return 1
    sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
