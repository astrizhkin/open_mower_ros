#!/usr/bin/env python3
"""deployed_params_check.py — the freshness gate for `params/deployed/` (task-244).

WHAT IT CHECKS, and why it exists. `src/open_mower/params/deployed/*.yaml` are the ROS 2
parameter form of the machine's deployed files — a value-preserving wrap (`/**:` ->
`ros__parameters:`) of whatever `PARAMS_PATH` holds on this host, generated mechanically by
task-149 with the source file's sha256 recorded in each header. That makes each wrap a
**claim about a file outside the repo**: "the deployed `<name>.yaml` I was generated from
hashes to this". Nothing in the tree re-verified that claim — the same trap the epic has
now hit three times (a generated artifact nobody regenerates or compares: `census.json` at
task-227, the hard-coded census literal at task-230). A wrap with a stale source hash is a
confident statement about a file that no longer exists, and the next person who deploys it
silently reverts an owner edit. This tool compares each recorded `Source sha256:` against
the sha256 of the matching file in the deployed directory.

IT DOES NOT rewrite, regenerate, or re-wrap anything, and it never writes to the deployed
side — the deployed directory is the owner's data (TEAM.md §4.2/§4.3); this tool only reads
it. Re-wrapping ROS 1-shaped files at launch is the forbidden ROS 1 compatibility
(plan §4b.2, TEAM.md §7.1.1); this gate exists so the *checked-in* wrap cannot drift from
its source unnoticed.

EXIT CODES — the sibling gates' split (plan §5.1):
  0  pass — every examined wrap's recorded sha equals the deployed file's
  1  the answer is no — a sha disagrees, or a wrap's claimed source file is absent from a
     non-empty deployed directory (the wrap states a fact about a file that is gone)
  2  could not ask — the deployed directory is missing or holds no files at all (an empty
     mount is indistinguishable from a forgotten one, and a forgotten mount must never
     produce a verdict about the tree), a wrap carries no `Source sha256:` header, the
     wraps directory is missing, or zero wraps were examined.

Standing checker rule (plan §5.1): print the count examined, fail on zero examined. A check
satisfied by examining nothing is not a gate — that is the epic's oldest lesson, restated by
the coordinator when this task was assigned.

Usage:
  python3 -B src/open_mower/launch/tools/deployed_params_check.py \
      --deployed /data/mower_params [--wraps <dir>]   # --wraps defaults to params/deployed
"""
import argparse
import hashlib
import re
import sys
from pathlib import Path

SHA_RE = re.compile(r"Source sha256:\s*([0-9a-f]{64})")

DEFAULT_WRAPS = Path(__file__).resolve().parents[2] / "params" / "deployed"


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="Check each params/deployed/ wrap's recorded Source sha256 against the "
                    "deployed file it claims to wrap. Read-only on both sides.")
    ap.add_argument("--deployed", required=True,
                    help="the deployed parameter directory (PARAMS_PATH on the machine, "
                         "e.g. /data/mower_params). Read-only.")
    ap.add_argument("--wraps", default=str(DEFAULT_WRAPS),
                    help="directory of ROS 2 wraps (default: src/open_mower/params/deployed)")
    args = ap.parse_args(argv)

    wraps_dir = Path(args.wraps)
    deployed_dir = Path(args.deployed)

    if not wraps_dir.is_dir():
        print("CHECKER ERROR: wraps directory %s does not exist — nothing to check, "
              "no verdict, exit 2." % wraps_dir)
        return 2

    wraps = sorted(wraps_dir.glob("*.yaml"))
    if not wraps:
        print("CHECKER ERROR: examined zero wraps in %s — refusing to report a result "
              "(plan §5.1: zero examined is an unrun test wearing a green coat)." % wraps_dir)
        return 2

    if not deployed_dir.is_dir():
        print("CHECKER ERROR: --deployed %s is not a directory — the deployed side is not "
              "mounted (or the path is wrong). Could not ask; no verdict, exit 2. This is a "
              "harness state, not a tree fact: the runner invocation must bind-mount the "
              "deployed directory read-only (root AGENTS.md runner block)." % deployed_dir)
        return 2
    if not any(p.is_file() for p in deployed_dir.iterdir()):
        print("CHECKER ERROR: --deployed %s exists but holds no files — an empty mount is "
              "indistinguishable from a forgotten one, so there is no basis for a verdict. "
              "Could not ask; exit 2." % deployed_dir)
        return 2

    examined = 0
    matched = 0
    mismatched = []
    missing_sources = []
    headerless = []

    for wrap in wraps:
        text = wrap.read_text(encoding="utf-8", errors="replace")
        m = SHA_RE.search(text)
        if not m:
            headerless.append(wrap.name)
            continue
        recorded = m.group(1)
        examined += 1
        source = deployed_dir / wrap.name
        if not source.is_file():
            missing_sources.append((wrap.name, recorded))
            print("  %-24s recorded %s…  source ABSENT in %s  MISMATCH"
                  % (wrap.name, recorded[:12], deployed_dir))
            continue
        actual = sha256_file(source)
        if actual == recorded:
            matched += 1
            print("  %-24s recorded %s…  actual %s…  MATCH"
                  % (wrap.name, recorded[:12], actual[:12]))
        else:
            mismatched.append((wrap.name, recorded, actual))
            print("  %-24s recorded %s…  actual %s…  MISMATCH"
                  % (wrap.name, recorded[:12], actual[:12]))

    print("DEPLOYED PARAMS CHECK: examined %d wraps in %s against %s (%d file(s) there); "
          "match %d, sha-disagree %d, source-absent %d, headerless %d."
          % (examined, wraps_dir, deployed_dir,
             sum(1 for p in deployed_dir.iterdir() if p.is_file()),
             matched, len(mismatched), len(missing_sources), len(headerless)))

    if headerless:
        print("CHECKER ERROR: these wraps carry no `Source sha256:` header, so the claim to "
              "check is absent: %s. Could not ask; no verdict, exit 2."
              % ", ".join(headerless))
        return 2
    if examined == 0:
        print("CHECKER ERROR: examined zero wraps — refusing to report a result (plan §5.1).")
        return 2

    if mismatched or missing_sources:
        for name, recorded, actual in mismatched:
            print("  FAIL %s: the wrap says its source hashed %s, the deployed file hashes %s. "
                  "The deployed file changed after the wrap was generated — the wrap is a "
                  "stale statement. Regenerate it from the current file (mechanically, "
                  "value-preserving) or delete it; do not hand-edit either side."
                  % (name, recorded[:12], actual[:12]))
        for name, recorded in missing_sources:
            print("  FAIL %s: the wrap says its source is %s/%s (recorded %s…), but that file "
                  "is not there. The claimed source is gone — the wrap states a fact about a "
                  "file that no longer exists." % (name, deployed_dir, name, recorded[:12]))
        print("VERDICT: FAIL — a deployed-params wrap and the file it claims to wrap disagree.")
        return 1

    print("VERDICT: PASS — %d wraps examined, every recorded Source sha256 equals the "
          "deployed file's current sha256." % examined)
    return 0


if __name__ == "__main__":
    sys.exit(main())
