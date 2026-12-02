#!/usr/bin/env python3
"""Generate the dynamic_reconfigure parameter census from the tree.

Stdlib only. No pip. This script OBSERVES the packages it censuses; it never writes to them.

METHOD (settled 2026-11-30, and the reason this script exists):
    a parameter is any call matching `\\.add(` whose receiver is not `add_group`.
    A `gen.add` grep is WRONG: parameters also come from group generators
    (`grp_pid.add(...)`, `grp_bot.add(...)`, ...). FTCPlanner.cfg has 35 parameters
    and only 3 `gen.add` calls.

DISCOVERY (settled by this task, 2026-12-02):
    .cfg files are found by reading the `generate_dynamic_reconfigure_options(...)`
    blocks in each package's CMakeLists.txt, NOT by globbing a `cfg/` directory.
    A `cfg/` glob silently drops src/lib/hoverboard-driver/config/Hoverboard.cfg,
    which lives in `config/` - that is one file and 7 parameters missing, and the
    total still looks plausible. The glob is the bug this script exists to avoid.

Usage:
    python3 census.py                 # print the per-file table and the total
    python3 census.py --json OUT.json # write the pinned fixture
    python3 census.py --expect        # diff against the pinned expectation, exit 1 on drift
"""

import argparse
import json
import os
import re
import sys

# The census this fixture pins. If the tree disagrees, the TREE is reported -
# do not edit this table to match output. Changing it is a deliberate act that
# must be justified in a commit message.
EXPECTED_PER_FILE = {
    "src/lib/ftc_local_planner/cfg/FTCPlanner.cfg": 35,
    "src/mower_logic/cfg/MowerLogic.cfg": 61,
    "src/lib/navigation_layers/range_sensor_layer/cfg/RangeSensorLayer.cfg": 14,
    "src/mower_simulation/cfg/MowerSimulation.cfg": 8,
    "src/lib/hoverboard-driver/config/Hoverboard.cfg": 7,
    "src/lib/navigation_layers/social_navigation_layers/cfg/ProxemicLayer.cfg": 6,
    "src/lib/navigation_layers/contact_sensor_layer/cfg/ContactSensorLayer.cfg": 3,
}
EXPECTED_TOTAL = 134

TYPES = ("bool_t", "int_t", "double_t", "str_t")

# Packages that have no .cfg at all and are therefore INVISIBLE to this census.
# Recorded here so the fixture states its own floor rather than implying coverage.
NO_CFG_PACKAGES = [
    "mower_msgs", "xbot_msgs", "xbot_positioning", "mower_map",
    "odrive_base", "odrive_msgs", "odrive_node", "odrive_ros_control",
    "xbot_remote", "mower_utils", "mower_comms", "mower_map_service",
]


def repo_root():
    d = os.path.dirname(os.path.abspath(__file__))
    # tools/config_census -> repo root
    return os.path.dirname(os.path.dirname(d))


def discover_cfg_files(root):
    """Find every .cfg passed to an UNCOMMENTED generate_dynamic_reconfigure_options()."""
    found = []
    for dirpath, dirnames, filenames in os.walk(os.path.join(root, "src")):
        dirnames[:] = [d for d in dirnames if d not in ("build", "devel", ".git")]
        if "CMakeLists.txt" not in filenames:
            continue
        cm = os.path.join(dirpath, "CMakeLists.txt")
        # src/CMakeLists.txt is a symlink to the catkin toplevel module and is a
        # dangling link when noetic is not installed; skip anything unreadable.
        try:
            text = open(cm, errors="replace").read()
        except OSError:
            continue
        # strip CMake comment lines so a commented-out block is not counted
        text = "\n".join(l for l in text.split("\n") if not l.lstrip().startswith("#"))
        for m in re.finditer(r"generate_dynamic_reconfigure_options\s*\(([^)]*)\)", text):
            for token in m.group(1).split():
                token = token.strip().strip('"')
                if not token:
                    continue
                p = os.path.normpath(os.path.join(dirpath, token))
                if os.path.isfile(p):
                    found.append(os.path.relpath(p, root).replace(os.sep, "/"))
                else:
                    print("WARN: %s lists %s which does not exist" % (
                        os.path.relpath(cm, root), token), file=sys.stderr)
    return sorted(set(found))


def logical_calls(text):
    """Yield each `X.add( ... )` call as one string, joining across line breaks."""
    for m in re.finditer(r"([A-Za-z_][A-Za-z_0-9]*)\s*\.\s*add\s*\(", text):
        recv = m.group(1)
        if recv == "add_group":
            continue
        i = m.end()
        depth = 1
        start = i
        while i < len(text) and depth:
            c = text[i]
            if c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
            i += 1
        yield recv, text[start:i - 1]


def split_args(body):
    """Split a call's argument list on top-level commas."""
    out, buf, depth, instr, q = [], [], 0, False, ""
    for c in body:
        if instr:
            buf.append(c)
            if c == q:
                instr = False
            continue
        if c in "\"'":
            instr, q = True, c
            buf.append(c)
            continue
        if c in "([{":
            depth += 1
        elif c in ")]}":
            depth -= 1
        if c == "," and depth == 0:
            out.append("".join(buf).strip())
            buf = []
        else:
            buf.append(c)
    if buf:
        out.append("".join(buf).strip())
    return out


def parse_cfg(path, relpath=None):
    text = open(path, errors="replace").read()
    label = relpath if relpath is not None else path
    params = []
    for recv, body in logical_calls(text):
        a = split_args(body)
        if len(a) < 5:
            # A .add() with too few arguments is not a parameter we can pin, but it is
            # not nothing either: silently dropping it leaves the total looking correct.
            # A 3-argument gen.add once left the total at 134 with exit 0 and printed
            # nothing, which is exactly the silent miss this tool exists to prevent.
            print("WARN: %s: %s.add(%s) has only %d argument(s) - not counted; "
                  "the total below does NOT include it"
                  % (label, recv, ", ".join(a), len(a)), file=sys.stderr)
            continue
        name, ptype, level, desc, default = a[0], a[1], a[2], a[3], a[4]
        if ptype not in TYPES:
            # not a parameter add (e.g. a helper object's .add) - skip, but say so
            print("WARN: %s: %s.add(%s, %s ...) has unknown type %r - skipped"
                  % (label, recv, name, ptype, ptype), file=sys.stderr)
            continue
        name = name.strip("\"'")
        try:
            lvl = int(level)
        except ValueError:
            lvl = None
        p = {
            "name": name,
            "type": ptype,
            "default": default,
            "level": lvl,
            "description": desc.strip("\"'"),
            "generator": recv,
            "cfg": label,
        }
        if len(a) >= 6:
            p["min"] = a[5]
        if len(a) >= 7:
            p["max"] = a[6]
        params.append(p)
    return params


def build(root):
    files = discover_cfg_files(root)
    per_file, params = {}, []
    for f in files:
        ps = parse_cfg(os.path.join(root, f), relpath=f)
        per_file[f] = len(ps)
        params.extend(ps)
    dupes = {}
    for p in params:
        dupes.setdefault((p["cfg"], p["name"]), []).append(p)
    for (cfg, name), group in sorted(dupes.items()):
        if len(group) > 1:
            print("WARN: %s declares %r %d times" % (cfg, name, len(group)), file=sys.stderr)
    return files, per_file, params


def main():
    root = repo_root()
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", metavar="OUT", help="write the pinned fixture")
    ap.add_argument("--expect", action="store_true", help="diff against EXPECTED_PER_FILE")
    args = ap.parse_args()

    files, per_file, params = build(root)

    print("method: `\\.add(` excluding `add_group`; files discovered from "
          "generate_dynamic_reconfigure_options() in CMakeLists.txt")
    print("%-72s %6s  %s" % ("file", "params", "expected"))
    drift = []
    for f in sorted(per_file, key=lambda x: -per_file[x]):
        exp = EXPECTED_PER_FILE.get(f)
        if exp is None:
            drift.append((f, per_file[f], "UNEXPECTED FILE"))
        elif exp != per_file[f]:
            drift.append((f, per_file[f], exp))
        print("%-72s %6d  %s" % (f, per_file[f], exp if exp is not None else "-"))
    for f, exp in sorted(EXPECTED_PER_FILE.items()):
        if f not in per_file:
            drift.append((f, 0, exp))
            print("%-72s %6d  %s   <-- FILE NOT DISCOVERED" % (f, 0, exp))
    total = sum(per_file.values())
    print("%-72s %6d  %d" % ("TOTAL", total, EXPECTED_TOTAL))

    missing = [f for f in files if f not in EXPECTED_PER_FILE]
    if missing:
        print("\n.cfg files present in the tree but not in the pinned expectation: %s" % missing)

    if args.expect:
        if drift or total != EXPECTED_TOTAL:
            print("\nDRIFT:")
            for f, got, exp in drift:
                print("  %-72s got %s expected %s" % (f, got, exp))
            print("  total got %d expected %d" % (total, EXPECTED_TOTAL))
            return 1
        print("\nno drift: per-file counts and the total match the pinned expectation.")
        return 0

    if args.json:
        fixture = {
            "kind": "dynamic_reconfigure parameter census",
            "tier": "contract",
            "method": r"count `\.add(` excluding `add_group`; a `gen.add` grep gives 102 and is wrong",
            "discovery": "generate_dynamic_reconfigure_options() blocks in CMakeLists.txt; "
                         "a `cfg/` directory glob silently drops "
                         "src/lib/hoverboard-driver/config/Hoverboard.cfg (7 parameters)",
            "total_parameters": total,
            "per_file": {f: per_file[f] for f in sorted(per_file)},
            "method_evidence": {
                "gen_add_only": sum(1 for p in params if p["generator"] == "gen"),
                "from_group_generators": sum(1 for p in params if p["generator"] != "gen"),
                "note": "A `gen.add` grep reports the first number and misses the second. "
                        "That is the whole reason the census was wrong at 102.",
                "types": {t: sum(1 for p in params if p["type"] == t) for t in TYPES},
                "cross_file_name_reuse": sorted(
                    n for n in {p["name"] for p in params}
                    if len({p["cfg"] for p in params if p["name"] == n}) > 1),
            },
            "floor_caveat": {
                "statement": "This is a FLOOR, not a count of the configuration surface. "
                             "It pins the dynamic_reconfigure surface only.",
                "undercounted": "packages that mix a reconfigure server with plain nh.param "
                                "reads are undercounted. For the two navigation layers this is "
                                "MEASURED, not asserted: 17 (.cfg) + 10 (plain nh.param reads) "
                                "= 27 per-layer parameter slots, produced by "
                                "`python3 tools/config_census/plain_reads.py --expect`. See "
                                "plain_reads.py for what that pattern would miss.",
                "invisible": "packages with no .cfg at all are not represented here",
                "invisible_packages": NO_CFG_PACKAGES,
                "no_spawner": "no dynamic_reconfigure spawner exists anywhere in the launch "
                              "tree (grep for dynamic_reconfigure across .launch and .py "
                              "returns nothing). THAT PART IS CONFIRMED. The inference that "
                              "every value therefore arrives from yaml at startup is FALSE: "
                              "the grep was scoped to .launch and .py and the programmatic "
                              "writers are .cpp. There are five programmatic clients of "
                              "/mower_logic, two of which WRITE - "
                              "xbot_monitoring.cpp:322 (the app path) and mower_comms.cpp:976 "
                              "(if (dirty) setConfiguration) - and three that only read "
                              "(monitoring.cpp:309, uss_slowdown.cpp:308, "
                              "uss_slowdown_costmap.cpp:434). A drift capture is therefore "
                              "TIME-DEPENDENT: the same build reports different "
                              "set_at_startup counts depending on whether mower_comms has "
                              "pushed. Record the capture time and connection state. "
                              "The only runtime path is the rqt_reconfigure GUI, in three "
                              "places: open_mower/launch/remote_rviz.launch:3 (ungated), "
                              "open_mower/launch/test_playback.launch:38 (arg, default False) "
                              "and open_mower/launch/uss_slowdown_sim.launch:106 (arg, default "
                              "False); a fourth is commented out at "
                              "mower_simulation/launch/_mower_simulation.launch:12.",
            },
            "plain_reads_measured": {
                "navigation_layers_per_layer_slots": 27,
                "cfg_half": 17,
                "plain_read_half": 10,
                "unique_plain_read_names": 6,
                "command": "python3 tools/config_census/plain_reads.py --expect",
                "provenance": "MEASURED, not asserted. Pinned by hand-reading both "
                              "onInitialize() bodies end to end, then machine-checked. "
                              "27 counts PER-LAYER SLOTS, not unique names: ns, topics, "
                              "debug_publisher and transform_tolerance_ are read by both "
                              "layers, so the unique-name figure across the two packages is "
                              "22, not 27. Quoting 27 as a count of distinct parameters "
                              "would be wrong.",
                "added_by": "task-105, 2026-12-02",
            },
            "classification_column": {
                "writer_reader_both": None,
                "note": "LEFT EMPTY ON PURPOSE. This column is filled by task-35 when the "
                        "owner decides config arbitration. Do not fill it in casually: an "
                        "unowned parameter is a finding, not a blank.",
            },
            "parameters": params,
        }
        with open(args.json, "w") as fh:
            json.dump(fixture, fh, indent=2, sort_keys=True)
            fh.write("\n")
        print("\nwrote %s (%d parameters)" % (args.json, total))
    return 0


if __name__ == "__main__":
    sys.exit(main())
