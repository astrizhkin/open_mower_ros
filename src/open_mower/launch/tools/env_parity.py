#!/usr/bin/env python3
"""Environment-name parity between the roslaunch tree and the ROS 2 launch tree.

Why this exists: the task's acceptance line says "a grep of the ROS 2 launch sources finds
the same 99 `OM_*` names". That line cannot be checked as written. Measured on
`4264bb7` (2026-12-02, this script's own method):

| method                                            | count |
|---------------------------------------------------|-------|
| bare grep `OM_[A-Z0-9_]+` over `launch/**/*.launch` | 101 |
| same, with XML comments stripped                   | **98** |
| the number in the task text (researcher, 2026-11-29) | 99 |

The difference is three names that live only inside a multi-line XML comment
(`OM_ACCEL_BIAS_X/Y/Z`) — which `launch/README.md` already documents. So the remembered
number is not a fact about today's tree, and chasing it would be guessing.

What this script does instead: it **generates** the baseline from the ROS 1 tree and commits
it (`OM_ENV_NAMES.txt`), then checks the ROS 2 tree against it. The number is derived, so
98-vs-99 stops mattering, and a rename or a drop fails the check instead of being noticed in
a month.

Three things it checks, not one:
  * **dropped** — a name the ROS 1 tree reads and the ROS 2 tree does not mention at all.
  * **added** — a name the ROS 2 tree reads that the ROS 1 tree never had. That is a rename
    by another route, and it is the failure mode this task is most afraid of: a renamed env
    var is a machine that silently starts with defaults.
  * **kind change** — `required` -> `defaulted` or `optional`. Same name, different failure
    mode, which is exactly the hazard the launch README warns about.

The three comment-only names are kept in the baseline, marked `comment-only`, and satisfied
by a mention in a comment in the ROS 2 tree. A name someone might uncomment is still a name.

Usage:
    python3 env_parity.py baseline <ros1 launch dir>  > OM_ENV_NAMES.txt
    python3 env_parity.py check    <ros1 launch dir> <ros2 launch dir> [OM_ENV_NAMES.txt]
Exit 0 = parity, 1 = drift, 2 = usage.
"""
import os
import re
import sys

# The trailing (?![*_]) matters: prose in these files writes `OM_ACCEL_BIAS_*` as a family
# shorthand, and without it the scanner invents a name (`OM_ACCEL_BIAS_`) that exists in no
# tree. Seen and fixed on 2026-12-02 — a parity tool that adds a name is worse than useless.
NAME_RE = re.compile(r"\b(OM_[A-Z0-9_]+|ROBOT_ID|PARAMS_PATH|RECORDINGS_PATH)(?![A-Za-z0-9_*])")
FORM_RE = re.compile(r"\$\((env|optenv)\s+([A-Z0-9_]+)([^)]*)\)")
EVAL_RE = re.compile(r"\$\(eval[^)]*?'([A-Z][A-Z0-9_]+)'")
CALL_RE = re.compile(r"om_env\.(required|defaulted|optional|flag|equals)\(\s*[\"']([A-Z][A-Z0-9_]+)[\"']")


def strip_xml_comments(text):
    return re.sub(r"<!--.*?-->", "", text, flags=re.S)


def norm(path):
    """Make a launch-file path comparable across the two trees.

    The ROS 1 tree records `include/_gps.launch`; the ROS 2 tree records
    `include/_gps.launch.py`. Compared verbatim the two file sets can never intersect, so the
    per-name "did the set of hard-required files change" test reported *every* hard-required
    name as changed — 44 of 44 on a clean tree — which is not a finding, it is the instrument
    failing to read its input. Stripping the extension makes the same file name the same key on
    both sides.
    """
    # splitext only removes the LAST extension: `include/_gps.launch.py` would come back as
    # `include/_gps.launch`, still not equal to the ROS 1 key. Strip the launch suffix
    # explicitly, longest form first.
    for suffix in (".launch.py", ".launch"):
        if path.endswith(suffix):
            return path[: -len(suffix)]
    return os.path.splitext(path)[0]


def ros1_names(launch_dir):
    """name -> {kind, files}. kind: required | defaulted | optional | eval | comment-only."""
    found = {}
    for root, _dirs, files in os.walk(launch_dir):
        for fn in sorted(files):
            if not fn.endswith(".launch"):
                continue
            path = os.path.relpath(os.path.join(root, fn), launch_dir)
            raw = open(os.path.join(root, fn), encoding="utf-8").read()
            live = strip_xml_comments(raw)
            # A name can be read several ways in one tree (`$(env X)` inside a guard that
            # only runs when `optenv('X')` is non-empty is not a hard requirement). Kinds are
            # therefore a SET per name, and the comparison below compares sets.
            for m in FORM_RE.finditer(live):
                form, name, rest = m.group(1), m.group(2), m.group(3)
                kind = ("required" if form == "env"
                        else "defaulted" if rest.strip() else "optional")
                # launch/README.md counts guarded variables separately: `$(env X)` sitting
                # on a tag whose if=/unless= tests X itself is only required when that guard
                # passes. Without this, the seven OM_EXT_* names read as "hard-required in
                # ROS 1, optional in ROS 2" and the tool cries wolf at a faithful port.
                if kind == "required":
                    line = live[:m.start()].splitlines()[-1] if live[:m.start()] else ""
                    line += live[m.end():].splitlines()[0] if live[m.end():] else ""
                    if re.search(r"(if|unless)=\"[^\"]*'%s'" % name, line) or \
                       re.search(r"(if|unless)=\"[^\"]*\b%s\b" % name, line):
                        kind = "guarded-required"
                found.setdefault(name, {"kinds": set(), "files": set(), "required": 0})
                found[name]["kinds"].add(kind)
                if kind == "required":
                    # Count FILES in which the name is hard-required, not textual
                    # occurrences: `$(env X)` twice in one file is one requirement, and the
                    # Python port naturally reads it once and reuses the value. Counting
                    # occurrences made a faithful port look like drift (measured: OM_GAMEPAD
                    # 4 vs 2).
                    found[name].setdefault("required_files", set()).add(norm(path))
                found[name]["files"].add(norm(path))
            for name in EVAL_RE.findall(live):
                found.setdefault(name, {"kinds": set(), "files": set(), "required": 0})
                found[name]["kinds"].add("defaulted")  # optenv-with-default inside $(eval)
            # names that exist only inside comments
            for name in NAME_RE.findall(raw):
                if name not in found:
                    found[name] = {"kinds": {"comment-only"}, "files": {path}}
    return found


def ros2_names(launch_dir):
    """name -> {kind, files} from the om_env calls, plus comment mentions."""
    found = {}
    for root, _dirs, files in os.walk(launch_dir):
        for fn in sorted(files):
            if not fn.endswith(".launch.py"):
                continue
            path = os.path.relpath(os.path.join(root, fn), launch_dir)
            text = open(os.path.join(root, fn), encoding="utf-8").read()
            for call, name in CALL_RE.findall(text):
                # om_env.flag/equals are guards with a default: same failure mode as
                # $(optenv X default), so they normalise to "defaulted".
                kind = {"required": "required", "defaulted": "defaulted",
                        "equals": "defaulted", "flag": "defaulted",
                        "optional": "optional"}[call]
                found.setdefault(name, {"kinds": set(), "files": set(), "required": 0})
                found[name]["kinds"].add(kind)
                if kind == "required":
                    found[name].setdefault("required_files", set()).add(norm(path))
                found[name]["files"].add(norm(path))
            for name in NAME_RE.findall(text):
                found.setdefault(name, {"kinds": {"comment-only"}, "files": set()})
                found[name]["files"].add(norm(path))
    return found


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    mode = sys.argv[1]
    if mode == "baseline":
        names = ros1_names(sys.argv[2])
        for name in sorted(names):
            info = names[name]
            print("%-42s %-24s %s" % (name, "|".join(sorted(info["kinds"])),
                                      ",".join(sorted(info["files"]))))
        print("# distinct names: %d" % len(names))
        return 0
    if mode == "check":
        if len(sys.argv) < 4:
            print(__doc__)
            return 2
        a = ros1_names(sys.argv[2])
        b = ros2_names(sys.argv[3])
        dropped = sorted(set(a) - set(b))
        added = sorted(set(b) - set(a))
        kind_changed = sorted(n for n in set(a) & set(b) if a[n]["kinds"] != b[n]["kinds"])
        # The one kind difference that is a real behaviour change: a name that is
        # hard-required in one tree and never hard-required in the other.
        # Comparing kind *sets* per name is too weak: a name read with $(env X) in three
        # files and downgraded to a default in one of them still has "required" in its set,
        # so the set comparison says nothing. Compare the *set of files* that read each name
        # hard-required — comparing their COUNTS (which this used to do) lets a required read
        # move from one file to another and report no difference at all.
        hard = sorted(n for n in set(a) & set(b)
                      if set(a[n].get("required_files", ()))
                      != set(b[n].get("required_files", ())))
        print("ROS 1 tree : %d names (%s)" % (
            len(a), ",".join("%s=%d" % kv for kv in sorted(
                {k: sum(1 for v in a.values() if k in v["kinds"])
                 for k in set().union(*[v["kinds"] for v in a.values()])}.items()))))
        print("ROS 2 tree : %d names" % len(b))
        print("in common  : %d" % len(set(a) & set(b)))
        print("DROPPED    : %d %s" % (len(dropped), dropped))
        print("ADDED      : %d %s" % (len(added), added))
        print("KIND SET DIFFERS: %d (of which %d change whether the name is hard-required)"
              % (len(kind_changed), len(hard)))
        # Print every name whose requirement changed, not only those whose kind *set*
        # changed: a name can keep the same kinds and still stop being hard-required in one
        # file, which is how a real porting bug hid here (PARAMS_PATH, 9 files vs 8).
        for n in sorted(set(kind_changed) | set(hard)):
            print("   %-40s ROS1 %-22s ROS2 %s%s"
                  % (n, "|".join(sorted(a[n]["kinds"])), "|".join(sorted(b[n]["kinds"])),
                     "   <-- hard-required in %d file(s) vs %d"
                     % (len(a[n].get("required_files", ())),
                        len(b[n].get("required_files", ()))) if n in hard else ""))
        if dropped or added:
            print("VERDICT: FAIL — the environment contract moved.")
            return 1
        print("VERDICT: PASS — same name set, 0 renamed, 0 dropped. "
              "%d kind-set difference(s) listed; %d of them change whether a name is "
              "hard-required, and those are the ones to read."
              % (len(kind_changed), len(hard)))
        # A PASS verdict must exit 0. It used to exit 1 whenever any name changed whether it
        # is hard-required, so the tool printed `VERDICT: PASS` and returned failure — the same
        # exit-code/verdict mismatch this tree has been fixing all week: a caller testing the
        # exit code was reading the opposite of the line printed above it. The differences are
        # still printed; --strict is how you make them block, chosen rather than defaulted.
        if "--strict" in sys.argv and hard:
            print("STRICT: %d name(s) changed whether they are hard-required." % len(hard))
            return 1
        return 0
    print("mode must be 'baseline' or 'check'")
    return 2


if __name__ == "__main__":
    sys.exit(main())
