#!/usr/bin/env python3
"""Generate RENAME_REFERENCES.md — the list of code that reads the fields this package's
M2.1 port renamed.

Why a generator and not a hand-written table: the coordinator's rule for this task is that
the reference list travels with the rename commit and lands as an acceptance item on each
consumer's port. A hand-typed list is a claim about the tree; this file is derived from it,
so it can be regenerated and diffed. If it ever regenerates to something different, that is
the drift signal, and it is the point.

A port author acts on this line by line, so a row that needs no edit is not neutral — it
teaches the reader that the classifications cannot be trusted, which degrades the rows that
do need editing. Hence the two rules below.

RULE 1 — a reference is a MEMBER ACCESS. Only `.field` and `->field` count. A bare
identifier with the same spelling is not a reference to the renamed field: `dockX` is also
a local variable in mower_simulation.cpp, and those lines compile unchanged. Such occurrences
are not hidden — they go in an appendix with the reason they are not references.

RULE 2 — documentation is scanned too, and split by which side it names. A doc line naming a
**wire key** (`"mapWidth"`, `meta.mapWidth`) must NOT follow the rename; a doc line naming
the **message field** must. The rule was applied correctly in MQTT.md and missed in this
package's own README, which is exactly the mistake this section exists to catch.

Run from the repository root:
    python3 src/lib/xbot_msgs/tools/generate_rename_references.py > src/lib/xbot_msgs/RENAME_REFERENCES.md
"""
import os
import re
import sys

RENAMES = [
    # (package owning the definition, interface file, old field, new field)
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "mapWidth", "map_width"),
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "mapHeight", "map_height"),
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "mapCenterX", "map_center_x"),
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "mapCenterY", "map_center_y"),
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "dockX", "dock_x"),
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "dockY", "dock_y"),
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "dockHeading", "dock_heading"),
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "baseX", "base_x"),
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "baseY", "base_y"),
    ("xbot_msgs", "src/lib/xbot_msgs/msg/Map.msg", "baseZ", "base_z"),
    ("mower_msgs", "src/mower_msgs/srv/PerimeterControlSrv.srv", "listenOn", "listen_on"),
]

# Consequences of the type changes rather than of a rename. One entry per REASON, because an
# incomplete reason is how a later port fixes half a line: `req.duration.isZero()` and
# `ros::Time::now() + req.duration` break for different reasons and need different edits.
TYPE_CHANGE_CALLS = [
    ("duration", r"\.duration\.(isZero|toSec)\s*\(\)",
     "no such method",
     "src/mower_msgs/srv/EmergencyModeSrv.srv: `duration` -> `builtin_interfaces/Duration`. "
     "`builtin_interfaces/msg/Duration` has neither `isZero()` nor `toSec()`."),
    ("duration", r"ros::Time::now\(\)\s*\+\s*\w+\.duration",
     "no such operator",
     "same field, second and independent reason: `ros::Time::now() + <ros2 duration>` has no "
     "`operator+`. A line matching both rows needs BOTH edits; fixing the method call alone "
     "leaves it broken."),
]

CODE_EXT = (".cpp", ".h", ".hpp", ".py")
DOC_EXT = (".md", ".launch", ".yaml", ".yml")
SKIP_SUFFIX = "tools/generate_rename_references.py"
SELF_MD = "src/lib/xbot_msgs/RENAME_REFERENCES.md"

DECL_RE = r"(?m)^\s*(?:double|float|bool|int|unsigned|auto|uint\d+_t|int\d+_t|size_t)\b[^;{}]*\b%s\b"


def walk(root):
    for dirpath, dirs, files in os.walk(root):
        dirs[:] = [d for d in dirs if not d.startswith(".")]
        for fn in sorted(files):
            yield os.path.join(dirpath, fn)


def consumer_pkg(path):
    """The package directory, not the top-level bucket: src/lib/xbot_monitoring/... is
    xbot_monitoring, not 'lib'."""
    parts = path.split(os.sep)
    for i, part in enumerate(parts):
        if part in ("msg", "srv", "src", "include", "tools") and i > 0:
            return parts[i - 1]
    return parts[0]


def member_rx(field):
    # The boundary that matters is the END of the field name: `.mapWidthX` is not
    # `.mapWidth`. There is deliberately no lookbehind before the dot — `xb_map.mapWidth`
    # has an identifier character there, and a lookbehind that guards the dot instead of
    # the name silently drops the real references (measured: 27 -> 7).
    return re.compile(r"[.>]%s(?![A-Za-z0-9_])" % field)


def bare_rx(field):
    return re.compile(r"(?<![A-Za-z0-9_.>])%s(?![A-Za-z0-9_])" % field)


def scan(root, rx, exts):
    hits = []
    for path in walk(root):
        path = os.path.normpath(path)
        if path.endswith(SKIP_SUFFIX) or path == SELF_MD:
            continue
        if not path.endswith(exts):
            continue
        if path.endswith((".msg", ".srv", ".action")):
            continue
        try:
            text = open(path, encoding="utf-8", errors="replace").read()
        except OSError:
            continue
        for n, line in enumerate(text.splitlines(), 1):
            if rx.search(line):
                hits.append((path, n, line.rstrip()))
    return hits


def local_decl_line(path, field):
    """Line number of a local declaration of this identifier in this file, if any."""
    try:
        text = open(path, encoding="utf-8", errors="replace").read()
    except OSError:
        return None
    m = re.search(DECL_RE % field, text)
    if not m:
        return None
    return text[: m.start()].count("\n") + 1


def doc_kind(line, field):
    """Which side of the seam a documentation occurrence names."""
    if re.search(r'["\']%s["\']' % field, line) or re.search(r"\b(meta|docking_pose)\.%s" % field, line):
        return ("wire key — **must NOT follow the rename**", )
    return ("names the message field — must follow the rename", )


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else "src"
    print("# Rename references — generated, do not edit by hand")
    print()
    print("Generated by `src/lib/xbot_msgs/tools/generate_rename_references.py` from the tree at")
    print("`%s`. Regenerate and diff: a difference here is drift, and that is what the file is for."
          % root)
    print()
    print("**A row is a reference only if it is a member access (`.field` / `->field`).** An")
    print("identifier that merely shares the spelling — a local variable, another package's")
    print("field — is listed in the appendix with the reason it is not a reference, because a")
    print("list acted on line by line loses its value the moment it contains rows that need no")
    print("edit.")
    print()
    print("Rule the rows serve: **the left-hand side of a payload assignment is the wire")
    print("contract and never moves; only the right-hand side follows the message field.**")
    print()

    total, shadow_total, wire_total = 0, 0, 0
    appendix, wire = [], []
    for pkg, interface, old, new in RENAMES:
        hits = scan(root, member_rx(old), CODE_EXT)
        docs = scan(root, bare_rx(old), DOC_EXT)
        total += len(hits)
        print("## `%s` -> `%s`  (%s: %s) — %d references" % (old, new, pkg, interface, len(hits)))
        if not hits:
            print()
            print("No member-access references outside the interface definitions.")
            print()
        else:
            print()
            print("| consumer package | file | line | what the line does | the line |")
            print("|---|---|---|---|---|")
            for path, n, line in hits:
                s = line.strip()
                if "j[" in s:
                    note = ("writes the MQTT/JSON payload — the LEFT side is the wire contract "
                            "and must not move")
                elif re.search(r"\b(request|response)\b", s):
                    note = "fills a service request/response field"
                else:
                    note = "reads the field"
                print("| %s | %s | %d | %s | `%s` |"
                      % (consumer_pkg(path), path, n, note, s.replace("|", "\\|")))
            print()
        for path, n, line in docs:
            kind = doc_kind(line, old)[0]
            print("* doc `%s:%d` — %s — `%s`" % (path, n, kind, line.strip().replace("|", "\\|")))
        if docs:
            print()
        # quoted occurrences are the wire key, not the field: they must NOT follow the rename
        # a wire key appears quoted in code, or as a payload path in prose
        quote_rx = re.compile("[\\x22\\x27]%s[\\x22\\x27]|\\b(meta|docking_pose)\\.%s\\b"
                              % (old, old))
        for path, n, line in scan(root, quote_rx, CODE_EXT + DOC_EXT):
            wire_total += 1
            wire.append((old, path, n, line.strip()))
        # same-spelling occurrences that are not member accesses and not already listed above
        listed = {(h[0], h[1]) for h in hits}
        for path, n, line in scan(root, bare_rx(old), CODE_EXT):
            if (path, n) in listed:
                continue
            decl = local_decl_line(path, old)
            why = ("`%s` is a **local declared at %s:%d** in this file, not a field of %s/%s"
                   % (old, path, decl, pkg, interface)
                   if decl else "not a member access — check by hand")
            shadow_total += 1
            appendix.append((old, path, n, why, line.strip()))

    if appendix:
        print("## Appendix — same spelling, NOT a reference to the renamed field")
        print()
        print("These lines compile unchanged. They are listed so the count above can be trusted,")
        print("not so they can be edited.")
        print()
        print("| field | file | line | why it is not a reference | the line |")
        print("|---|---|---|---|---|")
        for old, path, n, why, line in appendix:
            print("| `%s` | %s | %d | %s | `%s` |" % (old, path, n, why, line.replace("|", "\\|")))
        print()

    if wire:
        print("## Wire-key literals that share the spelling — **must NOT be renamed**")
        print()
        print("These are JSON keys the app reads, or documentation of them. They are literals,")
        print("not derived from the field name, and the rename does not touch them.")
        print('A port that "fixes" one of these to match the new field name is a contract change.')
        print()
        print("| field spelling | file | line | the line |")
        print("|---|---|---|---|")
        for old, path, n, line in wire:
            print("| `%s` | %s | %d | `%s` |" % (old, path, n, line.replace("|", "\\|")))
        print()

    print("## Type-change consequences (not renames)")
    print()
    for field, pattern, short, note in TYPE_CHANGE_CALLS:
        hits = scan(root, re.compile(pattern), CODE_EXT)
        print("### %s — %s — %d call sites" % (note.split(":")[0], short, len(hits)))
        print()
        print("%s" % note)
        print()
        print("| consumer package | file | line | the line |")
        print("|---|---|---|---|")
        for path, n, line in hits:
            print("| %s | %s | %d | `%s` |"
                  % (consumer_pkg(path), path, n, line.strip().replace("|", "\\|")))
        print()

    print("_Member-access rename references: **%d**. Wire-key literals that must not change: "
          "**%d**. Same-spelling non-references in the appendix: %d._"
          % (total, wire_total, shadow_total))


if __name__ == "__main__":
    main()
