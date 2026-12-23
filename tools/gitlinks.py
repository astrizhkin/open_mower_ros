"""One rule, shared by the tree-walking instruments in this repository.

**A path whose entry in the git index is mode ``160000`` is a gitlink — a submodule commit
pointer — not a package directory of this repository, whether or not it is populated.**

Why the rule is about the index and not about what is on disk: a gitlink's contents belong to
another repository and are present only in a worktree where someone ran
``git submodule update --init``. Keying on existence — "does this directory hold a
``package.xml``", "is it empty", "does it have a ``.git`` file" — makes the examined count a
property of the worktree rather than of the branch, and the same commit then reports two
different package counts. Measured at ``ros2_dev`` (dated, 2026-12-05 era) with the
``src/lib/Slic3r`` gitlink: 30 manifests examined with the submodule empty, 31 with it populated,
and at that time the fork's manifest shared its ``<name>`` with the workspace-side
``src/lib/slic3r_wrapper``, so the populated count also carried a duplicate package name that
this repository did not build.

**Dated flip, 2026-12-23 (board task-153).** The rule above is about resolving the gitlink SET —
the index, never disk — and it has not changed. What changed is what the instruments do once a
path is on the list. The ``src/lib/Slic3r`` pin now sits on the fork's ``ros2`` branch, whose root
``package.xml`` is the ament package ``slic3r_wrapper`` that this branch BUILDS (the duplicate-name
copy this repository carried at ``src/lib/slic3r_wrapper`` was deleted in the same commit that
moved the pin, because the two same-named manifests together made colcon die with
``Duplicate package names not supported``). ``package_state.py`` and ``check_manifests.py``
therefore no longer prune the listed paths — they descend and list what the pin declares, and say
so on their gitlink line (``line()`` below). ``recipe_source_delete_check.py`` still prunes, and
says why: its subject is the recipe's MAIN build, and a built gitlink never reaches that build —
its own recipe stage builds it and the main stage deletes the path. The cost of the old
worktree-symmetry, stated where it is paid: an unfetched gitlink now makes the package-state list
drift — the row is simply absent — the drift names ``git submodule update --init <path>`` as the
fix, and the runner's submodule step refuses an unpopulated gitlink before any build starts.

The index is the authority. When it cannot be read — a linked worktree bind-mounted into a
container has a ``.git`` *pointer file* to a host path that does not exist inside the
container, so ``git ls-files`` dies with ``fatal: not a git repository`` — the fallback is the
committed ``.gitmodules`` path list, which is part of the tree and identical in every worktree
state. The fallback is a declaration of submodule paths, never an existence test, and every
caller prints which source it used so the evidence names the rule that produced its count.
"""
import os
import re
import subprocess

GITLINK_MODE = "160000"

SOURCE_INDEX = "git index (mode 160000)"
SOURCE_GITMODULES = ".gitmodules (the git index is not readable from here)"
SOURCE_NONE = "nothing — no readable git index and no .gitmodules in this tree"


def _from_index(root):
    """Gitlink paths straight from the index, or None if git cannot answer."""
    try:
        proc = subprocess.run(
            ["git", "-C", root, "ls-files", "-s"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            universal_newlines=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        return None
    if proc.returncode != 0:
        return None
    paths = []
    for line in proc.stdout.splitlines():
        meta, _, path = line.partition("\t")
        fields = meta.split()
        if len(fields) >= 3 and fields[0] == GITLINK_MODE and path:
            paths.append(path)
    return sorted(paths)


def _from_gitmodules(root):
    """Submodule paths declared in the committed .gitmodules, or None if there is none."""
    manifest = os.path.join(root, ".gitmodules")
    if not os.path.exists(manifest):
        return None
    paths = []
    with open(manifest, encoding="utf-8", errors="replace") as handle:
        for line in handle:
            found = re.match(r"\s*path\s*=\s*(\S+)\s*$", line)
            if found:
                paths.append(found.group(1))
    return sorted(paths) if paths else None


def gitlinks(root):
    """Return (sorted gitlink paths relative to root, source description)."""
    paths = _from_index(root)
    if paths is not None:
        return paths, SOURCE_INDEX
    paths = _from_gitmodules(root)
    if paths is not None:
        return paths, SOURCE_GITMODULES
    return [], SOURCE_NONE


def line(paths, source, role="skipped"):
    """One printable line naming the rule and what the instrument did with it, for the instrument's own output.

    Every instrument prints it, because an examined count that has been reduced by a rule the
    reader cannot see is the same class of lie as a check that examined nothing. Two roles since
    task-153 (2026-12-23): ``skipped`` — the instrument prunes gitlink paths, because its subject
    cannot live under one — and ``descended`` — the instrument lists what the pin declares from
    the gitlink root down, and an unfetched gitlink then makes the count drift, which is the
    honest answer about a fetch-incomplete tree.
    """
    if role == "descended":
        return "gitlinks descended into (their manifests are packages of this build once the pin carries one; an unfetched gitlink makes the count drift — fix: git submodule update --init <path>; source: %s): %d%s" % (
            source, len(paths), "".join(" " + p for p in paths))
    return "gitlinks skipped (not packages of this repository; source: %s): %d%s" % (
        source, len(paths), "".join(" " + p for p in paths))


def rel_of(dirpath, root):
    """Path of dirpath relative to root, in git's '/' form; '' for root itself."""
    rel = os.path.relpath(dirpath, root)
    return "" if rel == "." else rel.replace(os.sep, "/")


def prune(dirnames, dirpath, root, gitlink_paths):
    """Filter os.walk's dirnames so the walk never descends into a gitlink path."""
    base = rel_of(dirpath, root)
    skip = set(gitlink_paths)
    kept = []
    for name in dirnames:
        rel = name if not base else base + "/" + name
        if rel in skip:
            continue
        kept.append(name)
    return kept
