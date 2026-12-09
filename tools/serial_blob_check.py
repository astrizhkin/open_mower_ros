#!/usr/bin/env python3
"""Are the vendored-serial blob-set files byte- and mode-identical to what upstream shipped?

**Why this instrument exists (task-66, from reviewer-h0's carry-in C9 of the H2 review).**
The vendored copy of `wjwwood/serial` under `src/lib/serial` is carried UNMODIFIED, and that is
a property, not an accident. The H0 review proved its six library files byte-identical to
upstream `69e0372cf0d3…`; the H2 review re-proved them at the tree **including file modes** —
both `.cc` files are `100755` upstream, so an ids-only check would stay green through a
mode-only change. Both proofs were hand-run `git ls-tree` / `git hash-object` steps recorded
inside acceptance records: the property was verified twice and guarded zero times. C9 named
the gap — a vendored-serial gate pinning blob id AND file mode. This is that gate.

**The pinned set.** Six paths — the vendored library: license, three headers, two sources —
pinned as (path, git blob id, git mode) triples below. Provenance, stated because it is a
fixture and fixtures are where trust is placed: the table is the H0 table, anchored to
upstream `wjwwood/serial @ 69e0372cf0d3796e84ce9a09aff1d74496f68720`; on 2026-12-09 that
table was re-derived from THREE independent routes and all three agree with it, pair by pair
and mode by mode — upstream itself (anonymous bare clone, `git ls-tree -r 69e0372…`, which
also confirmed upstream HEAD *is* that pin), this repository's committed tree (`git ls-tree
-r` at `ros2_dev 4bc5325…`), and the checked-out bytes (`git hash-object` + `stat`). The
upstream transcript is `team/epic/epic-1-ros2/acceptance/T66/raw/05-…`. If a future upstream
and this table ever disagree, that is an epic decision, not something to silently re-pin here.

**What it examines, per pinned path:** the blob id of the file's current bytes — git's own
formula, sha1 over `blob <len>\0` + content — and its mode as git records it: `100755` when
the owner's execute bit is set, `100644` when it is not, because that bit is ALL the mode git
tracks (the group/other bits on disk are filesystem state, not tree content). A mismatch in
EITHER half fails, and the failure line names the file and which half moved: a content edit
and a mode-only change are different defects.

**Why it reads the working tree and never `git ls-tree`.** The runner executes inside the dev
image with the checkout bind-mounted, and a linked worktree's `.git` entry is a pointer to a
host path that does not exist inside the container — `git ls-tree` there dies with `not a git
repository` (the same fault the runner's gitlink step names for its own inputs, and the
reason those steps fall back to committed files). One measurement path — hash the bytes on
disk, stat the mode — answers identically on the host and in the container. On a clean
checkout the working tree IS the committed tree; and a dirty working tree is exactly what
colcon builds, which is what a gate over the built artifact should be answering about.

**Exit convention, shared by everything in this directory: 0 green · 1 the answer is no · 2
could not ask** (a pinned path is missing or unreadable: the check cannot answer about a tree
whose vendored set is absent, and must not call absence green). The examined count prints
before any verdict, like every sibling instrument.

Usage:
    python3 -B tools/serial_blob_check.py
    python3 -B tools/serial_blob_check.py --tree <another checkout>     # same rule, another tree
"""
import hashlib
import os
import sys

# (path, git blob id, git mode) — the H0 table (upstream wjwwood/serial @ 69e0372cf0d3…),
# re-derived at ros2_dev 4bc5325dfe71e0023bb2e278a29be07c7063f744 via ls-tree AND hash-object.
PINNED = (
    ("src/lib/serial/LICENSE",
     "bd087f8d850dc9486f19a50acfd14f50139536ea", "100644"),
    ("src/lib/serial/include/serial/serial.h",
     "a16578522199a154f29ea4d104a6478feb2e0c68", "100644"),
    ("src/lib/serial/include/serial/impl/unix.h",
     "0fb38f2448d853d021b4e4e510dac6adfd41051b", "100644"),
    ("src/lib/serial/include/serial/v8stdint.h",
     "f3be96b1c3efefc2ffdd2a3a2a4b5526c0920ec7", "100644"),
    ("src/lib/serial/src/serial.cc",
     "a9e6f84b25ef60cde13a535b996d5880266c0879", "100755"),
    ("src/lib/serial/src/impl/unix.cc",
     "a40b0fa07ffc8d1ecd635a5019b76ed3916518ec", "100755"),
)


def blob_id(data: bytes) -> str:
    """Git's blob hash: sha1 over the object header and the bytes."""
    h = hashlib.sha1()
    h.update(b"blob %d\0" % len(data))
    h.update(data)
    return h.hexdigest()


def git_mode(path: str) -> str:
    """The mode as git records it — owner execute bit decides 100755 vs 100644."""
    return "100755" if os.stat(path).st_mode & 0o001 else "100644"


def main(argv) -> int:
    if argv[:1] == ["--tree"]:
        if len(argv) != 2:
            print("serial_blob_check: --tree needs exactly one checkout root")
            return 2
        root = argv[1]
    elif argv:
        print("serial_blob_check: unknown argument(s): %s "
              "(usage: serial_blob_check.py [--tree <checkout root>])" % " ".join(argv))
        return 2
    else:
        # Same rule as check_manifests.py: resolve the tree from the script, not from cwd.
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

    examined = 0
    missing = []
    blob_fails = []
    mode_fails = []
    for path, want_blob, want_mode in PINNED:
        full = os.path.join(root, path)
        try:
            with open(full, "rb") as fh:
                data = fh.read()
            got_mode = git_mode(full)
        except OSError as exc:
            missing.append("%s: %s" % (path, exc))
            continue
        examined += 1
        got_blob = blob_id(data)
        if got_blob != want_blob:
            blob_fails.append((path, want_blob, got_blob))
        if got_mode != want_mode:
            mode_fails.append((path, want_mode, got_mode))

    print("== serial vendored blob set: examined %d of %d paths "
          "(blob ids + git modes pinned to upstream wjwwood/serial @ 69e0372cf0d3…)"
          % (examined, len(PINNED)))

    if missing:
        for line in missing:
            print("CANNOT ASK: pinned path unreadable — %s" % line)
        print("Exit 2 = could not ask: the vendored set this check pins is not fully present "
              "in this tree. That is no verdict on the bytes that are.")
        return 2

    for path, want, got in blob_fails:
        print("FAIL BLOB %s: expected %s, the tree's bytes hash to %s — the vendored bytes "
              "are not upstream's" % (path, want, got))
    for path, want, got in mode_fails:
        print("FAIL MODE %s: expected git mode %s, the file's owner-execute bit says %s — "
              "upstream ships these files executable; a chmod changes the vendored set"
              % (path, want, got))
    if blob_fails or mode_fails:
        print("SERIAL BLOB SET CHECK FAILED: %d paths examined, %d blob mismatch(es), "
              "%d mode mismatch(es)."
              % (examined, len(blob_fails), len(mode_fails)))
        return 1

    print("SERIAL BLOB SET CHECK PASSED: %d paths examined, every blob id and git mode "
          "matches the pinned upstream set." % examined)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
