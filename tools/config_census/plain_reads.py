#!/usr/bin/env python3
"""Count the parameters the navigation layers read WITHOUT a .cfg - the part of the
surface the dynamic_reconfigure census cannot see.

Stdlib only. This exists because tools/config_census/census.json states that the two
navigation layers have 27 parameters between them, not the 17 a .cfg count implies, and
the census tool could not prove the 10 that make the difference. It can now.

WHAT IS COUNTED
    A parameter read is a call that names a parameter as a string literal. There are two
    spellings in this tree and the tool counts both:

      ROS 1   nh.param("name", var, default)      - the ros::NodeHandle::param template.
              In both layers every such call sat inside onInitialize(), so each was read
              ONCE at construction and was invisible to rqt_reconfigure.
      ROS 2   declareParameter("name", ...) / declareBounded(node, "name", ...) /
              declarePlain(node, "name", ...)     - the layer declaring its own parameter
              under `<layer>.name` on the node that owns the costmap (plan §4b: the
              dynamic_reconfigure server is gone, the parameters are declared once at
              configure time).
              get_parameter("name", ...)          - a node-level read with a literal
              name, e.g. the costmap's `transform_tolerance`. A read written as
              `get_parameter(name_ + "." + "x", var)` is NOT matched: its name is already
              carried by the declare call above it, and matching both would double-count.

    The number this tool ASSERTS is the NON-.cfg half: the names found by those patterns
    that the package's pinned .cfg does NOT already declare. That is the surface the
    dynamic_reconfigure census cannot see, which is the question the tool exists to
    answer - and it is the same question under either spelling, so a port that moves the
    mechanism moves the pattern and does not turn the instrument into a zero.

WHAT THIS PATTERN WOULD MISS, and it is reported rather than assumed absent
    ros::param::get / ros::param::has          - free-function reads
    nh.getParam / nh.param<T> / nh.lookupParam - other NodeHandle forms
    nh.param(name, ...) with a non-literal name - a name built from a variable
    node->declare_parameter("layer.name", ...) written directly instead of through the
      layer helper - the literal is there, but it is the FULL dotted name, so it would be
      counted as one name that matches no .cfg entry.
    A parameter read in a header, or in a package not listed in TARGETS, is not counted.
    The scan prints the count of each missed form it finds. If any is non-zero, the
    totals below are a floor and the output says so.

WHERE THE .cfg HALF COMES FROM (task-155, plan §11.7)
    From `fixture.py` - the same pinned name sets and per-file migration state that
    `census.py --expect` checks. Before task-155 this tool called `census.build()`, i.e.
    it re-derived the .cfg half from `generate_dynamic_reconfigure_options()` discovery,
    so two fixtures asserted the same fact in two places and one of them was a countdown:
    when the M2.3 port removed contact_sensor_layer's codegen block this figure fell to
    24 with the layer's own README still quoting 27, and neither tool said which pin was
    authoritative. Now the record half is fixture-driven and the names are checked
    against the pin, so ONE planted rename in a .cfg takes BOTH instruments red.

WHAT THIS INSTRUMENT ASSERTS (task-167, closing the asymmetry QA found in task-163 §3)
    It used to PRINT the migration state (`state=migrated record only (no codegen block)`)
    and never assert it. So the realistic port mistake - delete a
    `generate_dynamic_reconfigure_options()` block and forget to flip the fixture state -
    took `census.py --expect` red (exit 1) while THIS tool exited 0, and both navigation
    layer READMEs pointed a human at this tool. That is the pair being weaker in practice
    than "both instruments go red" reads as.
    Now `--expect` runs `census.check()` - the SAME function `census.py --expect` runs -
    and asserts its result: discovered set == the `live-dr` set in both directions, every
    `live-dr`/`migrated` file still on disk and parsing to its pinned name set, and the
    fixture well-formed. One implementation over one fixture, deliberately: two copies of
    "assert the state" drift apart the way two copies of the numbers did.
    Exit split, identical to census.py and the sibling gates: **0 pass · 1 the answer is
    no · 2 could not ask** (a malformed fixture asserts nothing, so it cannot certify).

Usage:
    python3 plain_reads.py            # the table
    python3 plain_reads.py --expect   # exit 0 clean · 1 drift · 2 malformed fixture
    python3 plain_reads.py --json OUT
"""

import argparse
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import census    # noqa: E402  parse_cfg: both halves parsed by the same code
import fixture   # noqa: E402  the single source of truth for the .cfg side

# Only these two packages. "Belongs to this layer" is a judgement a regex cannot make
# across a whole tree, so the scope is declared instead of discovered. Widening it is a
# deliberate act.
TARGETS = [
    "src/lib/navigation_layers/range_sensor_layer/src/range_sensor_layer.cpp",
    "src/lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp",
]

# Pinned by hand-reading both onInitialize() bodies end to end.
# If the tree disagrees, the TREE is reported - do not edit this to match output.
#
# 2026-12-03, task-193 (the costmap layer port): the ROS 1 pin was 6 / 4 = 10. The port
# replaced the `nh.param()` spelling with declared parameters, so the pattern had to grow
# the ROS 2 spelling (see WHAT IS COUNTED) - and the figure moved 10 -> 8 for ONE reason
# in each layer: the `ns` topic-namespace prefix is gone. It was a ROS 1 hack; ROS 2
# composes and remaps names at the node, and no config in this tree ever set it. The
# other names survive the port unchanged (`topics`, `input_sensor_type`,
# `debug_publisher`, `allow_clearing`, and `transform_tolerance_` -> the costmap-level
# `transform_tolerance` nav2's own layers read). Re-pin by hand from the ported sources,
# not from the tool's output.
EXPECTED = {
    "src/lib/navigation_layers/range_sensor_layer/src/range_sensor_layer.cpp": 4,
    "src/lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp": 2,
}
EXPECTED_TOTAL = 6

# The combined per-layer figure this tool asserts: 17 (.cfg, both layers) + 6 (non-.cfg).
# It was 27 before task-193; the 2 that left were the two `ns` reads. It was 25 after
# task-193, and the 1 that left since is `debug_publisher`, dropped by task-226 in BOTH
# layers (one name, two reads). Why it is dropped rather than re-pinned: nav2's host
# publishes every layer's grid unconditionally — measured on the bring-up graph,
# `/local_costmap/contact_layer` is present although that layer's shipped
# `debug_publisher` is false — so the knob had nothing left to switch, and the
# layer-owned copy of the grid was a second way to be wrong (its `static_cast<int8_t>`
# wrapped costs 128-252 negative, which consumers read as unknown). The name still
# appears on the .cfg side of the census: the ROS 1 record is unchanged.
EXPECTED_COMBINED = 23

# The .cfg side for the same two packages is read from fixture.py - the same pin
# census.py checks - and then verified against the tree, so the combined figure always
# has both halves pinned once and parsed by the same code.

MISSED_FORMS = {
    "ros::param::": r"ros::param::(get|has|set)",
    "getParam": r"\.getParam\s*\(",
    "lookupParam": r"\.lookupParam\s*\(",
    "param<T>": r"\.param\s*<",
    "non-literal name": r"\.param\s*\(\s*[A-Za-z_][A-Za-z_0-9]*\s*,",
    "raw declare_parameter(": r"->declare_parameter\s*\(",
}

# The two spellings of the same surface (see WHAT IS COUNTED). Kept separate so the
# output can say which half of the tree a name comes from: after task-193 both layer
# sources are ROS 2, and a ROS 1 hit in them would be a regression worth seeing.
READ_FORMS = {
    "ros1 nh.param": r'\.param\s*\(\s*"([A-Za-z_0-9]+)"',
    "ros2 declare": r'declare(?:Parameter|Bounded|Plain)\s*\([^"]*"([A-Za-z_0-9]+)"',
    "ros2 get_parameter": r'get_parameter\s*\(\s*"([A-Za-z_0-9]+)"',
}


def repo_root():
    return os.path.dirname(os.path.dirname(HERE))


def cfg_names_for(relpath):
    """The pinned .cfg parameter names of the package that `relpath` belongs to."""
    pkg = relpath.split("/")[3]           # src/lib/navigation_layers/<pkg>/...
    names = set()
    for f in fixture.files():
        if f.split("/")[3] == pkg and fixture.state(f) != fixture.ABSENT:
            names |= set(fixture.names(f))
    return names


def scan_file(relpath):
    root = repo_root()
    path = os.path.join(root, relpath)
    text = open(path, errors="replace").read()
    lines = text.split("\n")
    reads = []
    seen = set()
    for form, pattern in READ_FORMS.items():
        for m in re.finditer(pattern, text):
            name = m.group(1)
            ln = text[:m.start()].count("\n")
            key = (form, name)
            if key in seen:
                continue          # one name declared twice is one parameter, not two
            seen.add(key)
            reads.append({
                "name": name,
                "form": form,
                "line": ln + 1,
                "site": lines[ln].strip(),
            })
    missed = {k: len(re.findall(v, text)) for k, v in MISSED_FORMS.items()}
    return reads, missed


def scan():
    out = {}
    for t in TARGETS:
        reads, missed = scan_file(t)
        names = {r["name"] for r in reads}
        pinned = cfg_names_for(t)
        non_cfg = names - pinned
        out[t] = {
            "count": len(non_cfg),                 # the asserted figure: the non-.cfg half
            "matched": len(reads),                 # reported: parameter sites in the source
            "in_cfg": sorted(names & pinned),      # reported: the .cfg half, re-found here
            "non_cfg": sorted(non_cfg),
            "reads": reads,
            "missed_forms": missed,
        }
    return out


def cfg_scope():
    """The fixture's .cfg files for the packages in TARGETS.

    Scoped by the package directory of each TARGETS entry, NOT by a substring match on
    the path. A `"navigation_layers" in path` filter also matched
    social_navigation_layers, which was a THIRD package (ProxemicLayer, 6 parameters)
    and was not part of this figure - that filter once turned 17 into 23. The third
    package was deleted by owner ruling 2026-12-15 (task-137), but the scoping rule
    stays written this way: the trap it records belongs to the path shape, not to the
    package's survival.
    """
    pkgs = {t.split("/")[3] for t in TARGETS}   # src/lib/navigation_layers/<pkg>/...
    return [f for f in fixture.files() if f.split("/")[3] in pkgs]


def cfg_parsed():
    """The .cfg half of the combined figure: the fixture's in-scope files, parsed.

    Scope is `cfg_scope()` - see the substring-trap note there.

    This function no longer collects drift strings (task-167): the state and name-set
    assertions belong to `census.check()`, which `main()` runs over the WHOLE fixture,
    and it reports them with the exact names on each side. Keeping a second, narrower
    copy here produced the same finding twice in two wordings and gave the next reader
    two places to change. What stays here is the parse, because the combined figure
    needs the parameters, not just the verdict.
    """
    root = repo_root()
    parsed = {}
    for rel in cfg_scope():
        if fixture.state(rel) == fixture.ABSENT:
            continue
        path = os.path.join(root, rel)
        if not os.path.isfile(path):
            continue          # the shared check reports the missing file; no figure to add
        parsed[rel] = census.parse_cfg(path, relpath=rel)
    return parsed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--expect", action="store_true")
    ap.add_argument("--json", metavar="OUT")
    args = ap.parse_args()

    root = repo_root()
    # The whole-fixture assertion, run by the SAME function `census.py --expect` runs
    # (task-167). rows = fixture list UNION discovered files, so a discovered file with
    # no pin and a pinned file the tree no longer holds both get examined here too.
    rows, _totals, fixture_drift, fixture_problems, _parsed = census.check(root)
    discovered = {r["file"] for r in rows if r["discovered"]}

    data = scan()
    cfg = cfg_parsed()
    print("parameter reads outside a .cfg in the two navigation layers "
          "(ROS 1 nh.param / ROS 2 declare* + get_parameter):")
    total = 0
    drift = []
    for t in TARGETS:
        d = data[t]
        total += d["count"]
        exp = EXPECTED.get(t)
        if exp != d["count"]:
            drift.append((t, d["count"], exp))
        print("  %s" % t)
        print("    non-.cfg names=%d expected=%s   (parameter sites matched in the source: %d)"
              % (d["count"], exp, d["matched"]))
        print("    the non-.cfg half: %s" % ", ".join(d["non_cfg"]))
        print("    also found, but already pinned in the .cfg: %s"
              % (", ".join(d["in_cfg"]) or "none"))
        for r in d["reads"]:
            print("      :%-4d %-18s %s" % (r["line"], r["form"], r["name"]))
        nz = {k: v for k, v in d["missed_forms"].items() if v}
        print("    forms this pattern would miss: %s"
              % (nz if nz else "none present"))

    cfg_total = sum(len(ps) for ps in cfg.values())
    print("\n.cfg parameters for the same two packages (pinned in fixture.py, parsed "
          "from the tree, name sets checked): %d" % cfg_total)
    for f, ps in sorted(cfg.items()):
        print("  %-70s %d  state=%s  %s"
              % (f, len(ps), fixture.state(f),
                 "discovered" if f in discovered else "record only (no codegen block)"))
    # Printed AND asserted. Before task-167 this line existed only as a print, which is
    # how the tool stayed green on a port that deleted a codegen block and left the pin
    # at live-dr - the mistake the fixture was rebuilt to catch.
    print("fixture state vs discovery: %d files examined (fixture list + discovered), "
          "%d drift, fixture well-formed: %s  - the same check census.py --expect runs"
          % (len(rows), len(fixture_drift),
             "yes" if not fixture_problems else "NO (it asserts nothing)"))
    print("\ncombined per-layer parameter slots: %d (.cfg) + %d (non-.cfg) = %d"
          % (cfg_total, total, cfg_total + total))
    unique = sorted({r["name"] for d in data.values() for r in d["reads"]})
    print("unique NAMES the read patterns find: %d (%s)" % (len(unique), ", ".join(unique)))
    print("  - under the ROS 1 spelling this list WAS the non-.cfg half, because a .cfg "
          "parameter was reached by generated code, not by a call this tool can see. Under "
          "the ROS 2 spelling the same call site declares both halves, so this list is the "
          "whole declared surface of the two layers. The asserted figure stays the "
          "non-.cfg half.")
    cfg_names = {p["name"] for ps in cfg.values() for p in ps}
    print("unique NAMES among the .cfg parameters: %d - `enabled` is declared by both layers"
          % len(cfg_names))
    print("so: %d per-layer SLOTS, but %d distinct NAMES across the two packages"
          % (cfg_total + total, len(cfg_names | set(unique))))
    print("names the read patterns find that the .cfg ALSO declares (the .cfg half, met at "
          "its declaration site): %s"
          % (sorted(cfg_names & {r["name"] for d in data.values() for r in d["reads"]}) or "none"))

    if args.expect:
        if fixture_problems:
            print("\n%s" % census.MALFORMED_HEADER)
            for p in fixture_problems:
                print("  %s" % p)
            print("\nexit 2 = could not ask: a pin that asserts nothing cannot certify "
                  "the tree. Fix the pin before reading any verdict.")
            return 2
        if (drift or fixture_drift or total != EXPECTED_TOTAL
                or cfg_total + total != EXPECTED_COMBINED):
            print("\nDRIFT:")
            for t, got, exp in drift:
                print("  %-70s got %s expected %s" % (t, got, exp))
            for d in fixture_drift:
                print("  %s" % d)
            print("  non-.cfg total got %d expected %d; combined got %d expected %d"
                  % (total, EXPECTED_TOTAL, cfg_total + total, EXPECTED_COMBINED))
            print("\n%s" % census.REMEDY)
            return 1
        print("\nno drift: %d (.cfg, pinned in fixture.py and re-parsed from the tree) + "
              "%d (plain reads) = %d, as pinned; and the whole-fixture state check "
              "(%d files examined) is clean."
              % (cfg_total, total, cfg_total + total, len(rows)))
        return 0

    if args.json:
        json.dump({"plain_reads": data,
                   "cfg_counts": {f: len(ps) for f, ps in cfg.items()},
                   "cfg_states": {f: fixture.state(f) for f in cfg},
                   "combined_per_layer_slots": cfg_total + total,
                   "unique_plain_read_names": unique,
                   "fixture_files_examined": len(rows),
                   "fixture_state_drift": len(fixture_drift),
                   "fixture_well_formed": not fixture_problems},
                  open(args.json, "w"), indent=2, sort_keys=True)
        print("\nwrote %s" % args.json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
