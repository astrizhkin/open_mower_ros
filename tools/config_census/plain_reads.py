#!/usr/bin/env python3
"""Count the parameters the navigation layers read WITHOUT a .cfg - the part of the
surface the dynamic_reconfigure census cannot see.

Stdlib only. This exists because tools/config_census/census.json states that the two
navigation layers have 27 parameters between them, not the 17 a .cfg count implies, and
the census tool could not prove the 10 that make the difference. It can now.

WHAT IS COUNTED
    A parameter read is a call of the form  nh.param("name", var, default)  - the
    ros::NodeHandle::param template with a string-literal name. In both layers every
    such call sits inside onInitialize(), so each is read ONCE at construction and is
    invisible to rqt_reconfigure.

WHAT THIS PATTERN WOULD MISS, and it is reported rather than assumed absent
    ros::param::get / ros::param::has          - free-function reads
    nh.getParam / nh.param<T> / nh.lookupParam - other NodeHandle forms
    nh.param(name, ...) with a non-literal name - a name built from a variable
    A parameter read in a header, or in a package not listed in TARGETS, is not counted.
    The scan prints the count of each missed form it finds. If any is non-zero, the
    totals below are a floor and the output says so.

Usage:
    python3 plain_reads.py            # the table
    python3 plain_reads.py --expect   # exit 1 if the tree moved off the pinned counts
    python3 plain_reads.py --json OUT
"""

import argparse
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))

# Only these two packages. "Belongs to this layer" is a judgement a regex cannot make
# across a whole tree, so the scope is declared instead of discovered. Widening it is a
# deliberate act.
TARGETS = [
    "src/lib/navigation_layers/range_sensor_layer/src/range_sensor_layer.cpp",
    "src/lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp",
]

# Pinned by hand-reading both onInitialize() bodies end to end on 2026-12-02.
# If the tree disagrees, the TREE is reported - do not edit this to match output.
EXPECTED = {
    "src/lib/navigation_layers/range_sensor_layer/src/range_sensor_layer.cpp": 6,
    "src/lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp": 4,
}
EXPECTED_TOTAL = 10

# The .cfg side for the same two packages is taken from census.py at runtime, so the
# combined figure always has both halves measured the same way.

MISSED_FORMS = {
    "ros::param::": r"ros::param::(get|has|set)",
    "getParam": r"\.getParam\s*\(",
    "lookupParam": r"\.lookupParam\s*\(",
    "param<T>": r"\.param\s*<",
    "non-literal name": r"\.param\s*\(\s*[A-Za-z_][A-Za-z_0-9]*\s*,",
}


def repo_root():
    return os.path.dirname(os.path.dirname(HERE))


def scan_file(relpath):
    root = repo_root()
    path = os.path.join(root, relpath)
    text = open(path, errors="replace").read()
    lines = text.split("\n")
    reads = []
    for m in re.finditer(r'\.param\s*\(\s*"([A-Za-z_0-9]+)"', text):
        ln = text[:m.start()].count("\n")
        # the default is the third argument; capture the rest of the line for it
        reads.append({
            "name": m.group(1),
            "line": ln + 1,
            "site": lines[ln].strip(),
        })
    missed = {k: len(re.findall(v, text)) for k, v in MISSED_FORMS.items()}
    return reads, missed


def scan():
    out = {}
    for t in TARGETS:
        reads, missed = scan_file(t)
        out[t] = {"count": len(reads), "reads": reads, "missed_forms": missed}
    return out


def cfg_counts():
    """The .cfg side for the same two packages, from the census generator.

    Scoped by the package directory of each TARGETS entry, NOT by a substring match on
    the path. A `"navigation_layers" in path` filter also matches
    social_navigation_layers, which is a THIRD package (ProxemicLayer, 6 parameters)
    and is not part of this figure - that filter once turned 17 into 23.
    """
    sys.path.insert(0, HERE)
    import census
    pkgs = {t.split("/")[3] for t in TARGETS}   # src/lib/navigation_layers/<pkg>/...
    files, per_file, _ = census.build(repo_root())
    return {f: c for f, c in per_file.items() if f.split("/")[3] in pkgs}


def cfg_name_set(cfg):
    """The .cfg parameter NAMES, using census.py's own parser so both halves of the
    figure are parsed by the same code."""
    sys.path.insert(0, HERE)
    import census
    root = repo_root()
    names = set()
    for f in cfg:
        names |= {p["name"] for p in census.parse_cfg(os.path.join(root, f), relpath=f)}
    return names


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--expect", action="store_true")
    ap.add_argument("--json", metavar="OUT")
    args = ap.parse_args()

    data = scan()
    cfg = cfg_counts()
    print("plain nh.param() reads in the two navigation layers (no .cfg involved):")
    total = 0
    drift = []
    for t in TARGETS:
        d = data[t]
        total += d["count"]
        exp = EXPECTED.get(t)
        if exp != d["count"]:
            drift.append((t, d["count"], exp))
        print("  %s" % t)
        print("    reads=%d expected=%s" % (d["count"], exp))
        for r in d["reads"]:
            print("      :%-4d %s" % (r["line"], r["name"]))
        nz = {k: v for k, v in d["missed_forms"].items() if v}
        print("    forms this pattern would miss: %s"
              % (nz if nz else "none present"))

    cfg_total = sum(cfg.values())
    print("\n.cfg parameters for the same two packages (from census.py): %d" % cfg_total)
    for f, c in sorted(cfg.items()):
        print("  %-70s %d" % (f, c))
    print("\ncombined per-layer parameter slots: %d (.cfg) + %d (plain reads) = %d"
          % (cfg_total, total, cfg_total + total))
    unique = sorted({r["name"] for d in data.values() for r in d["reads"]})
    print("unique NAMES among the plain reads: %d (%s) - the rest are read by both layers"
          % (len(unique), ", ".join(unique)))
    cfg_names = cfg_name_set(cfg)
    print("unique NAMES among the .cfg parameters: %d - `enabled` is declared by both layers"
          % len(cfg_names))
    print("so: %d per-layer SLOTS, but %d distinct NAMES across the two packages"
          % (cfg_total + total, len(cfg_names | set(unique))))
    print("cfg/plain name collisions: %s"
          % (sorted(cfg_names & {r["name"] for d in data.values() for r in d["reads"]}) or "none"))

    if args.expect:
        if drift or total != EXPECTED_TOTAL or cfg_total + total != 27:
            print("\nDRIFT:")
            for t, got, exp in drift:
                print("  %-70s got %s expected %s" % (t, got, exp))
            print("  plain total got %d expected %d; combined got %d expected 27"
                  % (total, EXPECTED_TOTAL, cfg_total + total))
            return 1
        print("\nno drift: 17 (.cfg) + 10 (plain reads) = 27, as pinned.")
        return 0

    if args.json:
        json.dump({"plain_reads": data, "cfg_counts": cfg,
                   "combined_per_layer_slots": cfg_total + total,
                   "unique_plain_read_names": unique},
                  open(args.json, "w"), indent=2, sort_keys=True)
        print("\nwrote %s" % args.json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
