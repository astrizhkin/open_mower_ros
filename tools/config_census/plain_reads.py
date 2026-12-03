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

# Pinned by hand-reading both onInitialize() bodies end to end on 2026-12-02.
# If the tree disagrees, the TREE is reported - do not edit this to match output.
EXPECTED = {
    "src/lib/navigation_layers/range_sensor_layer/src/range_sensor_layer.cpp": 6,
    "src/lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp": 4,
}
EXPECTED_TOTAL = 10

# The .cfg side for the same two packages is read from fixture.py - the same pin
# census.py checks - and then verified against the tree, so the combined figure always
# has both halves pinned once and parsed by the same code.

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


def cfg_scope():
    """The fixture's .cfg files for the packages in TARGETS.

    Scoped by the package directory of each TARGETS entry, NOT by a substring match on
    the path. A `"navigation_layers" in path` filter also matches
    social_navigation_layers, which is a THIRD package (ProxemicLayer, 6 parameters)
    and is not part of this figure - that filter once turned 17 into 23.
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
    print("\ncombined per-layer parameter slots: %d (.cfg) + %d (plain reads) = %d"
          % (cfg_total, total, cfg_total + total))
    unique = sorted({r["name"] for d in data.values() for r in d["reads"]})
    print("unique NAMES among the plain reads: %d (%s) - the rest are read by both layers"
          % (len(unique), ", ".join(unique)))
    cfg_names = {p["name"] for ps in cfg.values() for p in ps}
    print("unique NAMES among the .cfg parameters: %d - `enabled` is declared by both layers"
          % len(cfg_names))
    print("so: %d per-layer SLOTS, but %d distinct NAMES across the two packages"
          % (cfg_total + total, len(cfg_names | set(unique))))
    print("cfg/plain name collisions: %s"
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
                or cfg_total + total != 27):
            print("\nDRIFT:")
            for t, got, exp in drift:
                print("  %-70s got %s expected %s" % (t, got, exp))
            for d in fixture_drift:
                print("  %s" % d)
            print("  plain total got %d expected %d; combined got %d expected 27"
                  % (total, EXPECTED_TOTAL, cfg_total + total))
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
