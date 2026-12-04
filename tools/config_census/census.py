#!/usr/bin/env python3
"""Generate the dynamic_reconfigure parameter census from the tree.

Stdlib only. No pip. This script OBSERVES the packages it censuses; it never writes to them.

METHOD (settled 2026-11-30, and the reason this script exists):
    a parameter is any call matching `\\.add(` whose receiver is not `add_group`.
    A `gen.add` grep is WRONG: parameters also come from group generators
    (`grp_pid.add(...)`, `grp_bot.add(...)`, ...). FTCPlanner.cfg has 35 parameters
    and only 3 `gen.add` calls.

DISCOVERY OF THE LIVE HALF (settled 2026-12-02):
    a file is on the LIVE `dynamic_reconfigure` surface when an UNCOMMENTED
    `generate_dynamic_reconfigure_options(...)` block in some CMakeLists.txt names it.
    NOT by globbing a `cfg/` directory: a `cfg/` glob silently drops
    src/lib/hoverboard-driver/config/Hoverboard.cfg, which lives in `config/` - one file
    and 7 parameters missing, and the total still looks plausible. The glob is the bug
    this script exists to avoid.

THE TWO PINS (ruling: team/epic/epic-1-ros2/plan.md §11.7, architect 2026-12-03):
    the fixture used to pin bare per-file counts and one total. That fixture was wrong
    twice over: a count can only FALL as ports land (every port removes one more codegen
    block, so correct future work re-breaks it), and a rename hides inside a constant
    total (drop one name, add one, the number is unchanged). So:

      * the RECORD is pinned as per-file parameter NAME SETS, in fixture.py;
      * the LIVE SURFACE is pinned as a per-file STATE, not a total:
        `live-dr` / `migrated` (the port that removed the codegen block is named) /
        `absent` (the package is not on this branch);
      * the check asserts: discovered set == the `live-dr` set (both directions), no
        `migrated`/`absent` file is discovered, every `live-dr`/`migrated` file still
        exists and still parses to its pinned name set, and no discovered file is missing
        from the fixture;
      * totals are REPORTED figures, never assertions.

    The record half is driven by fixture.py's own file list, so a migrated `.cfg` stays
    censused with no codegen block. The live half stays CMakeLists-driven.

Usage:
    python3 census.py                 # print the per-file table and both reported totals
    python3 census.py --json OUT.json # write the pinned fixture
    python3 census.py --expect        # the check: exit 0 clean, 1 drift, 2 malformed fixture
"""

import argparse
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import fixture  # noqa: E402  the single source of truth: name sets + per-file state

TYPES = ("bool_t", "int_t", "double_t", "str_t")

# Shared with plain_reads.py so the two consumers of this fixture say the same thing in
# the same words (task-167). Two copies of a remedy string drift the way two copies of
# the numbers did.
MALFORMED_HEADER = "FIXTURE IS MALFORMED (it cannot certify anything while it is):"
REMEDY = ("state + name sets are the assertion. If a port removed a codegen block, flip "
          "that file's state to migrated in fixture.py in the SAME commit and name the "
          "port. If a parameter name really moved, the name set moves with it - and say "
          "why.")

# Packages that have no .cfg at all and are therefore INVISIBLE to this census.
# Recorded here so the fixture states its own floor rather than implying coverage.
NO_CFG_PACKAGES = [
    "mower_msgs", "xbot_msgs", "xbot_positioning", "mower_map",
    "odrive_base", "odrive_msgs", "odrive_node", "odrive_ros_control",
    "xbot_remote", "mower_utils", "mower_comms", "mower_map_service",
]


def repo_root():
    # tools/config_census -> repo root
    return os.path.dirname(os.path.dirname(HERE))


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
                  "the totals below do NOT include it"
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


def parse_record(root, relpaths=None):
    """Parse every .cfg the fixture lists, whether or not it is discovered.

    This is the RECORD half: it is driven by fixture.py's file list, not by discovery, so
    a file whose codegen block a port removed is still censused. Returns
    (parsed: {relpath: [params]}, missing: [relpaths the fixture lists but the tree lacks]).
    """
    parsed, missing = {}, []
    for rel in (relpaths if relpaths is not None else fixture.files()):
        path = os.path.join(root, rel)
        if not os.path.isfile(path):
            missing.append(rel)
            continue
        parsed[rel] = parse_cfg(path, relpath=rel)
    return parsed, missing


def warn_duplicates(parsed):
    """A name declared twice in one file is a finding, not a rounding error."""
    for rel, ps in sorted(parsed.items()):
        seen = {}
        for p in ps:
            seen.setdefault(p["name"], 0)
            seen[p["name"]] += 1
        for name, n in sorted(seen.items()):
            if n > 1:
                print("WARN: %s declares %r %d times" % (rel, name, n), file=sys.stderr)


def check(root):
    """The two-pin comparison.

    Returns (rows, totals, drift, fixture_problems, parsed) where parsed is
    {relpath: [params]} for every fixture file still on disk - the record, parsed once.
    rows: one per file in (fixture list UNION discovered), so a file that appeared in the
    tree with no pin, and a pinned file the tree no longer holds, both get a row.
    """
    problems = fixture.selfcheck()
    discovered = set(discover_cfg_files(root))
    parsed, missing_on_disk = parse_record(root)
    warn_duplicates(parsed)

    rows, drift = [], []
    for rel in sorted(set(fixture.files()) | discovered):
        pinned = rel in fixture.FILES
        st = fixture.state(rel) if pinned else "NOT IN FIXTURE"
        on_disk = rel in parsed
        got = {p["name"] for p in parsed[rel]} if on_disk else set()
        exp = set(fixture.names(rel)) if pinned else set()
        why = []

        if not pinned:
            why.append("discovered from a generate_dynamic_reconfigure_options() block "
                       "but the fixture has no entry for it - add it with a state and "
                       "its name set")
        else:
            if st in (fixture.LIVE_DR, fixture.MIGRATED) and not on_disk:
                why.append("pinned %s but the file is not in the tree" % st)
            if st == fixture.ABSENT and on_disk:
                why.append("pinned absent but the file IS in the tree")
            # Wording rule (task-167, review minor 2): state the OBSERVED condition and
            # both candidate causes. The old clauses guessed one cause each, and the
            # guess was wrong in both directions - a premature state flip is not a
            # re-added block, and running this fixture against a pre-port ref is not a
            # removed block. A message that names the wrong cause sends the next role to
            # fix the wrong file.
            if st == fixture.LIVE_DR and rel not in discovered:
                why.append("pinned live-dr but no generate_dynamic_reconfigure_options() "
                           "block names it - the pin says live, the tree says not "
                           "discovered. Either a port removed the block without flipping "
                           "the state in fixture.py, or this fixture is being run against "
                           "a ref where the block was never there")
            if st != fixture.LIVE_DR and rel in discovered:
                why.append("pinned %s but a generate_dynamic_reconfigure_options() block "
                           "names it - the pin says not live, the tree says discovered. "
                           "Either the block was re-added, or the state was flipped "
                           "ahead of the port that removes it" % st)
            if on_disk and st != fixture.ABSENT and got != exp:
                miss, extra = sorted(exp - got), sorted(got - exp)
                why.append("name set moved: pinned %d, tree %d" % (len(exp), len(got)))
                if miss:
                    why.append("  pinned but not in the tree: %s" % ", ".join(miss))
                if extra:
                    why.append("  in the tree but not pinned: %s" % ", ".join(extra))

        status = "ok" if not why else "DRIFT"
        rows.append({
            "file": rel,
            "state": st,
            "port": fixture.port(rel) if pinned else None,
            "discovered": rel in discovered,
            "on_disk": on_disk,
            "pinned_names": len(exp) if pinned else None,
            "tree_names": len(got) if on_disk else None,
            "status": status,
            "why": why,
        })
        for w in why:
            drift.append("%s: %s" % (rel, w))

    live_files = sorted(discovered)
    live_total = sum(len(parsed[f]) for f in live_files if f in parsed)
    record_files = sorted(parsed)
    record_total = sum(len(parsed[f]) for f in record_files)
    totals = {
        "live_files": len(live_files),
        "live_parameters": live_total,
        "record_files": len(record_files),
        "record_parameters": record_total,
        "pinned_live_dr_files": len(fixture.by_state(fixture.LIVE_DR)),
        "pinned_migrated_files": len(fixture.by_state(fixture.MIGRATED)),
        "pinned_absent_files": len(fixture.by_state(fixture.ABSENT)),
    }
    return rows, totals, drift, problems, parsed


def print_table(rows, totals):
    print("method: `\\.add(` excluding `add_group`")
    print("live half: discovered from generate_dynamic_reconfigure_options() blocks in "
          "CMakeLists.txt (a `cfg/` glob silently drops "
          "src/lib/hoverboard-driver/config/Hoverboard.cfg - 7 parameters)")
    print("record half: the fixture's own file list (tools/config_census/fixture.py), "
          "so a migrated .cfg is still censused with no codegen block")
    print()
    print("%-72s %-14s %-6s %6s %6s  %s"
          % ("file", "state", "live?", "pin", "tree", "status"))
    for r in rows:
        print("%-72s %-14s %-6s %6s %6s  %s"
              % (r["file"], r["state"], "yes" if r["discovered"] else "no",
                 r["pinned_names"] if r["pinned_names"] is not None else "-",
                 r["tree_names"] if r["tree_names"] is not None else "-",
                 r["status"]))
        for w in r["why"]:
            print("    %s" % w)
    print()
    print("live dynamic_reconfigure surface : %d files, %d parameters"
          % (totals["live_files"], totals["live_parameters"]))
    print("record (every .cfg in the tree, discovered or not): %d files, %d parameters"
          % (totals["record_files"], totals["record_parameters"]))
    print("pinned states: %d live-dr, %d migrated, %d absent"
          % (totals["pinned_live_dr_files"], totals["pinned_migrated_files"],
             totals["pinned_absent_files"]))
    print("totals are REPORTED, never asserted - the assertions are the per-file state "
          "and the per-file name set.")


def plain_reads_measured():
    """The navigation-layer plain-read block of the artifact, DERIVED (task-230).

    Before task-230 this block was hand-typed: census.py restated `17 + 10 = 27` and
    `22` as literals, so regeneration reproduced the literals forever and the artifact
    could contradict the instrument that prints the same figures - on
    task/193-costmap-layer-port the instrument prints `17 + 6 = 23` while the artifact
    kept saying 27. A restated number the generator never computes is a fabrication
    the artifact-vs-generator gate cannot see: both sides agree on the wrong literal.
    That gate catches staleness, not fabrication - see the README.

    Now every figure in the block is computed from the single sources of truth:
      * cfg_half                - fixture.py's pinned name sets, summed over the
                                  packages plain_reads.py declares in TARGETS;
      * plain_read_half         - plain_reads.py's EXPECTED_TOTAL pin;
      * slots                   - the sum of the two;
      * unique_plain_read_names - plain_reads.py's own scan of the two onInitialize()
                                  bodies (the pins hold per-file counts, not names).
    The pins are asserted against the tree by `plain_reads.py --expect` (exit 1 when
    the tree disagrees), so this block matches that instrument's printed figures
    exactly when that instrument is green. What NEITHER this generator nor the
    artifact gate can certify is that the pins are true of the tree - that is
    plain_reads.py's job, and it is a step of the runner.

    The import is lazy on purpose: plain_reads imports census at module level, so a
    top-level import here would be circular.
    """
    import plain_reads  # noqa: E402  lazy: plain_reads imports census (circular at import)
    cfg_files = [f for f in plain_reads.cfg_scope()
                 if fixture.state(f) != fixture.ABSENT]
    cfg_half = sum(len(fixture.names(f)) for f in cfg_files)
    plain_half = plain_reads.EXPECTED_TOTAL
    slots = cfg_half + plain_half
    data = plain_reads.scan()
    unique = sorted({r["name"] for d in data.values() for r in d["reads"]})
    both = sorted(set.intersection(
        *[{r["name"] for r in data[t]["reads"]} for t in plain_reads.TARGETS]))
    cfg_names = set()
    for f in cfg_files:
        cfg_names |= set(fixture.names(f))
    distinct_names = len(cfg_names | set(unique))
    return {
        "navigation_layers_per_layer_slots": slots,
        "cfg_half": cfg_half,
        "plain_read_half": plain_half,
        "unique_plain_read_names": len(unique),
        "command": "python3 tools/config_census/plain_reads.py --expect",
        "provenance": (
            "DERIVED at generation time, not hand-typed (task-230): cfg_half is "
            "fixture.py's pinned name sets summed over the two layer packages, "
            "plain_read_half is plain_reads.py's EXPECTED_TOTAL pin, and "
            "unique_plain_read_names plus the both-layers list come from "
            "plain_reads.py's own scan of the two onInitialize() bodies. "
            "%d counts PER-LAYER SLOTS, not unique names: %s are read by both "
            "layers, so the unique-name figure across the two packages is %d, not "
            "%d. Quoting %d as a count of distinct parameters would be wrong. The "
            "pins are asserted against the tree by `plain_reads.py --expect` "
            "(exit 1 when the tree disagrees), so this block matches that "
            "instrument's printed figures exactly when that instrument is green; "
            "neither this generator nor the artifact gate can certify the pins "
            "themselves."
            % (slots, ", ".join(both), distinct_names, slots, slots)),
        "added_by": "task-105, 2026-12-02; re-pointed at fixture.py by task-155; "
                    "derived from the pins by task-230 (was a hand-typed literal "
                    "that regeneration reproduced forever)",
    }


def build_fixture(parsed, totals):
    """The generated artifact's content, built once so `--json` and the staleness
    check in `--expect` cannot drift from each other (task-227).
    """
    params = [p for f in sorted(parsed) for p in parsed[f]]
    pr = plain_reads_measured()
    fixture_out = {
        "kind": "dynamic_reconfigure parameter census (two pins: name sets + state)",
        "tier": "contract",
        "ruling": "team/epic/epic-1-ros2/plan.md §11.7 (architect, 2026-12-03)",
        "method": r"count `\.add(` excluding `add_group`; a `gen.add` grep gives 102 and is wrong",
        "discovery": "the LIVE half is the generate_dynamic_reconfigure_options() "
                     "blocks in CMakeLists.txt; a `cfg/` directory glob silently drops "
                     "src/lib/hoverboard-driver/config/Hoverboard.cfg (7 parameters). "
                     "The RECORD half is fixture.py's own file list, so a migrated "
                     ".cfg stays censused with no codegen block.",
        "totals_are_reported_not_asserted": True,
        "totals_reported": totals,
        "pinned": {
            f: {
                "state": fixture.state(f),
                "port": fixture.port(f),
                "names": sorted(fixture.names(f)),
            }
            for f in fixture.files()
        },
        "total_parameters": totals["record_parameters"],
        "per_file": {f: len(fixture.names(f)) for f in fixture.files()},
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
                         "It pins the dynamic_reconfigure surface only, and it pins "
                         "it as name sets + state, not as a total.",
            "undercounted": ("packages that mix a reconfigure server with plain nh.param "
                             "reads are undercounted. For the two navigation layers this is "
                             "MEASURED, not asserted: %d (.cfg) + %d (plain nh.param reads) "
                             "= %d per-layer parameter slots, produced by "
                             "`python3 tools/config_census/plain_reads.py --expect`. See "
                             "plain_reads.py for what that pattern would miss."
                             % (pr["cfg_half"], pr["plain_read_half"],
                                pr["navigation_layers_per_layer_slots"])),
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
        "plain_reads_measured": pr,
        "classification_column": {
            "writer_reader_both": None,
            "note": "LEFT EMPTY ON PURPOSE. This column is filled by task-35 when the "
                    "owner decides config arbitration. Do not fill it in casually: an "
                    "unowned parameter is a finding, not a blank.",
        },
        "parameters": params,
    }
    return fixture_out


def main():
    root = repo_root()
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", metavar="OUT", help="write the pinned fixture")
    ap.add_argument("--expect", action="store_true",
                    help="run the two-pin check: exit 0 clean, 1 drift, 2 malformed fixture")
    args = ap.parse_args()

    rows, totals, drift, problems, parsed = check(root)
    print_table(rows, totals)

    unpinned_present = [r["file"] for r in rows if r["state"] == "NOT IN FIXTURE"]
    if unpinned_present:
        print("\n.cfg files discovered in the tree but not in the fixture: %s"
              % unpinned_present)
    gone = [f for f in fixture.files()
            if f not in {r["file"] for r in rows if r["on_disk"]}]
    if gone:
        print("\nfixture files no longer present in the tree: %s" % gone)

    if args.expect:
        if problems:
            print("\n%s" % MALFORMED_HEADER)
            for p in problems:
                print("  %s" % p)
            print("\nexit 2 = could not ask: a pin that asserts nothing cannot certify "
                  "the tree. Fix the pin before reading any verdict.")
            return 2
        if drift:
            print("\nDRIFT (%d):" % len(drift))
            for d in drift:
                print("  %s" % d)
            print("\n%s" % REMEDY)
            return 1
        print("\nno drift: every discovered file is pinned live-dr, every migrated file "
              "is undiscovered and still parses to its pinned name set, and no name set "
              "moved. (%d live-dr / %d migrated / %d absent; %d names pinned, %d "
              "discovered live)"
              % (totals["pinned_live_dr_files"], totals["pinned_migrated_files"],
                 totals["pinned_absent_files"], totals["record_parameters"],
                 totals["live_parameters"]))
        # task-227. `census.json` is a GENERATED copy of what this tool just computed, and
        # a generated artifact nobody regenerates is a second, quieter statement of the
        # same facts - the one a reader trusts because it looks machine-made. So the check
        # compares the committed artifact against what this tool would write right now,
        # and exits 1 naming the file. Without this line the fixture and the artifact can
        # disagree forever and no gate sees it: that is exactly how `RangeSensorLayer.cfg`
        # sat at `live-dr` in the artifact after task-193 moved it to `migrated` in
        # fixture.py (commit 2b96c25, branch ros2_dev, changed the fixture and never
        # regenerated the file).
        artifact = os.path.join(HERE, "census.json")
        if not os.path.exists(artifact):
            print("\nSTALE ARTIFACT: %s is missing. Regenerate it:\n"
                  "  python3 tools/config_census/census.py --json "
                  "tools/config_census/census.json" % artifact)
            return 1
        try:
            with open(artifact) as fh:
                committed = json.load(fh)
        except ValueError as exc:
            print("\nSTALE ARTIFACT: %s is not valid JSON (%s)" % (artifact, exc))
            return 2
        generated = build_fixture(parsed, totals)
        if committed != generated:
            moved = sorted(k for k in set(list(committed) + list(generated))
                           if committed.get(k) != generated.get(k))
            print("\nSTALE ARTIFACT: %s does not match what census.py generates now."
                  % artifact)
            for k in moved:
                if isinstance(committed.get(k), dict) and isinstance(generated.get(k), dict):
                    sub = sorted(kk for kk in set(list(committed[k]) + list(generated[k]))
                                 if committed[k].get(kk) != generated[k].get(kk))
                    print("  %s -> differs at: %s" % (k, sub or "the dict itself"))
                else:
                    print("  %s -> differs (present in only one, or not a dict)" % k)
            print("\n  remedy: python3 tools/config_census/census.py --json "
                  "tools/config_census/census.json")
            print("  exit 1: the artifact and the instrument disagree, so the artifact is "
                  "not evidence. Fix the instrument or regenerate - do not edit the JSON.")
            return 1
        print("generated artifact %s matches what this tool generates now (regenerated, "
              "not restated)" % os.path.relpath(artifact, repo_root()))
        return 0

    if args.json:
        fixture_out = build_fixture(parsed, totals)
        with open(args.json, "w") as fh:
            json.dump(fixture_out, fh, indent=2, sort_keys=True)
            fh.write("\n")
        print("\nwrote %s (%d record parameters across %d files; live surface %d across "
              "%d - totals are reported, not asserted)"
              % (args.json, totals["record_parameters"], totals["record_files"],
                 totals["live_parameters"], totals["live_files"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
