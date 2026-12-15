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

**The pin is the six-path set, not the directory.** `src/lib/serial` holds TEN committed
paths (re-read 2026-12-09 with `git ls-tree -r` at `ros2_dev 98193f0…`: the six pinned
here plus `CMakeLists.txt`, `README.md`, `package.xml` and `test/loopback_test.cpp`) and
upstream @69e0372 has THIRTY-FOUR. The four left unpinned here are ours rather than
upstream blobs — upstream's `CMakeLists.txt` blob is not this tree's and
`test/loopback_test.cpp` has no upstream counterpart at the pin (reviewer-t66's upstream
route,
`team/epic/epic-1-ros2/acceptance/T66/review-raw/r10-vendored-set-boundary-upstream-vs-repo.log`)
— so leaving them out is a decision, not a gap. The boundary is written down because a
green line must not be read as directory coverage: **the six-path set is the pin, not the
directory — an addition under `src/lib/serial` is not flagged.** The list is closed: a
seventh vendored library file is examined only once a human adds its (path, blob, mode)
triple, and this instrument cannot notice that one appeared.

**What it examines, per pinned path:** the blob id of the file's current bytes — git's own
formula, sha1 over `blob <len>\0` + content — and its mode as git records it: `100755` when
the owner's execute bit is set, `100644` when it is not, because that bit is ALL the mode git
tracks (the group/other bits on disk are filesystem state, not tree content). A mismatch in
EITHER half fails, and the failure line names the file and which half moved: a content edit
and a mode-only change are different defects.

**A pinned entry that is not a regular file is a could-not-ask, never a green.** Each
pinned path is `lstat`ed — never `stat`ed through a link — and a symlink there exits
**2**, naming the path and its target. The reasoning, because this is a decision and not
an accident: a symlink is git's *third* kind of entry, mode `120000`, whose blob content
is the **link-target path**, so neither half of the pin (the bytes of a regular file, the
owner-execute bit) describes that object; the only way a symlinked pinned path could go
green is to read and stat **through** the link, which would certify "identical bytes" for
a tree git records as a different object with a different mode (`git ls-tree` prints
`120000` — proved in a scratch repo, transcript
`team/epic/epic-1-ros2/acceptance/T75/raw/06-…`). Hashing `readlink()` and reporting
`120000` would turn this instrument into the git-index reader the next paragraph rules out
for the container, and a symlinked vendored library file is not a tree shape this gate
should certify. So a symlink joins the family the T66 review already measured — *pinned
path replaced by a directory → exit 2*: the entry at the pinned path is not the object the
pin describes, and the instrument says so instead of measuring the wrong thing.

**Why it reads the working tree and never `git ls-tree`.** The runner executes inside the dev
image with the checkout bind-mounted, and a linked worktree's `.git` entry is a pointer to a
host path that does not exist inside the container — `git ls-tree` there dies with `not a git
repository` (the same fault the runner's gitlink step names for its own inputs, and the
reason those steps fall back to committed files). One measurement path — hash the bytes on
disk, stat the mode — answers identically on the host and in the container. On a clean
checkout the working tree IS the committed tree; and a dirty working tree is exactly what
colcon builds, which is what a gate over the built artifact should be answering about.

**The tree it answers about is named, and an unusable root is refused.** The banner prints
`under <root>`, because a green line that never says *which* tree it measured is an
ambiguous subject; the siblings name theirs the same way (`check_manifests.py` prints `…
found under %s`; the retired `docker/gen-colcon-ignore.sh` printed `under /ws`). `--tree` must name an
existing directory: `--tree ""` — the unset-shell-variable shape, `--tree "$WT"` with `WT`
empty, which `os.path.join("", path)` used to turn into the **cwd** — and `--tree <a
regular file>` are refused by name with the usage line, exit **2**. The sibling cited for
the `__file__` rule already refuses that shape, and this now matches it: in
`check_manifests.py` the module-level `root = sys.argv[1] if len(sys.argv) > 1 else …`
yields `""`, and its `if examined == 0:` refusal prints `CHECK ERROR: no package.xml found
under — refusing to report a result`, exit 2. Same answer, one flag earlier, and never a
green about the wrong tree.

**Exit convention, shared by everything in this directory: 0 green · 1 the answer is no ·
2 could not ask** (a pinned path is missing, unreadable, or is not a regular file; or the
named root is empty or not a directory: the check cannot answer about a tree whose
vendored set it cannot measure, and must not call that absence green). The examined count
prints before any verdict, like every sibling instrument.

Usage:
    python3 -B tools/serial_blob_check.py
    python3 -B tools/serial_blob_check.py --tree <another checkout>     # same rule, another tree
"""
import hashlib
import os
import stat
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


def git_mode(st: os.stat_result) -> str:
    """The mode as git records a REGULAR file — owner execute bit decides 100755 vs 100644.

    Takes the `lstat` result rather than a path on purpose: `stat` follows a symlink, so it
    reports the mode of whatever the link happens to point at. A symlink is git mode `120000`
    with a blob of the link-target path, which no pin here describes — `main` refuses that
    shape instead of modelling it.
    """
    return "100755" if st.st_mode & 0o001 else "100644"


def entry_kind(path: str, st: os.stat_result) -> str:
    """Name whatever is actually at a pinned path, for the line that refuses it."""
    if stat.S_ISLNK(st.st_mode):
        return "a symlink to %r" % os.readlink(path)
    if stat.S_ISDIR(st.st_mode):
        return "a directory"
    if stat.S_ISFIFO(st.st_mode):
        return "a fifo"
    if stat.S_ISSOCK(st.st_mode):
        return "a socket"
    if stat.S_ISBLK(st.st_mode):
        return "a block device"
    if stat.S_ISCHR(st.st_mode):
        return "a character device"
    return "a non-regular entry (mode %o)" % stat.S_IFMT(st.st_mode)


def main(argv) -> int:
    if argv[:1] == ["--tree"]:
        if len(argv) != 2:
            print("serial_blob_check: --tree needs exactly one checkout root")
            return 2
        root, root_was_given = argv[1], True
    elif argv:
        print("serial_blob_check: unknown argument(s): %s "
              "(usage: serial_blob_check.py [--tree <checkout root>])" % " ".join(argv))
        return 2
    else:
        # Same rule as check_manifests.py: resolve the tree from the script, not from cwd.
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        root_was_given = False

    # An empty root is the unset-shell-variable shape — `--tree "$WT"` with WT empty — and
    # os.path.join("", path) is relative, so it silently means the cwd. The sibling this file
    # cites for the __file__ rule refuses the same argument: check_manifests.py's module-level
    # `root = sys.argv[1] if len(sys.argv) > 1 else …` yields "", and its `if examined == 0:`
    # block prints "no package.xml found under  — refusing to report a result" and exits 2.
    # Refuse it here, one flag earlier.
    if not root or not os.path.isdir(root):
        print("serial_blob_check: %s %r is not an existing directory — refusing to answer "
              "about a tree it cannot see "
              "(usage: serial_blob_check.py [--tree <checkout root>])"
              % ("--tree argument" if root_was_given else "default root", root))
        return 2

    examined = 0
    missing = []
    not_regular = []
    blob_fails = []
    mode_fails = []
    for path, want_blob, want_mode in PINNED:
        full = os.path.join(root, path)
        try:
            # lstat, never stat: a symlink is measured AS a symlink, not through it.
            st = os.lstat(full)
        except OSError as exc:
            missing.append("%s: %s" % (path, exc))
            continue
        if not stat.S_ISREG(st.st_mode):
            # Present, but not the object the pin describes. A symlink to identical bytes
            # would read green through the link while git records mode 120000 and a blob of
            # the target path; a fifo or socket would have blocked the read forever. Both are
            # could-not-ask, never a green.
            note = ("git would record this path as mode 120000 with a blob of the link target"
                    if stat.S_ISLNK(st.st_mode)
                    else "git records no tree entry for this path at all")
            not_regular.append("%s: %s — %s, so the pinned (bytes, mode) pair cannot be "
                               "measured here" % (path, entry_kind(full, st), note))
            continue
        try:
            with open(full, "rb") as fh:
                data = fh.read()
        except OSError as exc:
            missing.append("%s: %s" % (path, exc))
            continue
        examined += 1
        got_mode = git_mode(st)
        got_blob = blob_id(data)
        if got_blob != want_blob:
            blob_fails.append((path, want_blob, got_blob))
        if got_mode != want_mode:
            mode_fails.append((path, want_mode, got_mode))

    print("== serial vendored blob set: examined %d of %d paths under %s "
          "(blob ids + git modes pinned to upstream wjwwood/serial @ 69e0372cf0d3…)"
          % (examined, len(PINNED), root))

    if missing or not_regular:
        for line in missing:
            print("CANNOT ASK: pinned path unreadable — %s" % line)
        for line in not_regular:
            print("CANNOT ASK: pinned path is not a regular file — %s" % line)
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
