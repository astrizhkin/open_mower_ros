#!/usr/bin/env python3
"""Does a production recipe delete a source path a package of this repository needs at configure time?

**Why this instrument exists (task-276, 2026-12-05).** The runner's recipe check
(`image_recipe_check.py`, step 4) compares the **dev** recipe against the dev image. The
**production** recipes — `docker/Dockerfile` and `docker/Dockerfile.proxy` — were covered by
nothing, and at `ros2_dev` both were broken in ways no gate could see:

* `docker/Dockerfile.proxy` runs `rm -rf /opt/open_mower_ros/src/lib/Slic3r` in its `assemble`
  stage while the stage that builds that tree is commented out. `src/lib/slic3r_wrapper/CMakeLists.txt`
  answers a missing submodule with `message(FATAL_ERROR ...)`, so the production build stops there.
* `docker/Dockerfile` never deletes the tree and never ignores it, so its main build sees the
  fetched submodule — whose own manifest declares the package name `slic3r_wrapper`, the same name
  this repository declares in `src/lib/slic3r_wrapper` — and colcon dies before building anything
  with `Duplicate package names not supported`.

One defect, two symptoms: **a recipe's treatment of the vendored submodule contradicts what the
tree requires at configure time.** A commented-out stage is not a stage, and a fetched tree that
is neither deleted nor ignored is a package colcon indexes.

**What it examines, per recipe** (the counts are printed before any verdict — a check that
examined nothing exits 2, never 0):

    stages parsed / instructions scanned / RUN commands scanned
    gitlink paths in the tree (tools/gitlinks.py — the index is the authority, .gitmodules the fallback)
    kept packages whose BUILD FILE resolves a gitlink path  (configure-time requirements)
    rm -r* deletions of a path under the recipe's copied workspace
    stages that copy a gitlink path out of another stage and build it into an install prefix
    prefixes the main build stage copies in
    packages the main build excludes (--packages-ignore / --packages-skip-build / touch <pkg>/COLCON_IGNORE)

**The rules.** For every gitlink path G the tree declares:

    R1  the recipe deletes G (or anything under it) but no active stage copies G, builds it and
        installs it to a prefix that the main build stage copies in          -> FAIL
    R2  the recipe deletes G while a kept package that resolves G in its build file is still in
        the main build (not excluded)                                        -> FAIL
    R3  the recipe's main build sees G populated — a fetch stage ran
        `git submodule update`, the main stage copies the whole workspace, nothing deletes G —
        and the recipe creates no build-time `COLCON_IGNORE` for it, and either
          * G's own manifest uses a build system this recipe does not build at all (catkin), so
            colcon configures it and the build dies at `find_package(catkin)`, or
          * G's manifest declares a package name this repository also declares, so colcon dies
            with `Duplicate package names not supported`                     -> FAIL

A build-time marker counts wherever the main build inherits it: created in the main stage itself,
or in the stage the main stage copies its whole workspace from. The production recipes mark in the
`fetch` stage, because that is the stage whose tree every later stage copies — marking there is what
makes the fetched tree buildable rather than making one stage survivable.

**Why R3 was widened (2026-12-05, same task).** As first written R3 fired only on the duplicate-name
case, so it examined `src/lib/ntrip_client` and reported nothing about it: that submodule declares
`ntrip_client`, which no package of this repository declares, so there was no clash to find. The
production build then died exactly there — `1 package failed: ntrip_client`, at `find_package(catkin)`
— after the Slic3r layer had already gone green. **A gate that examined the path and said nothing
about it is the gap this rule now closes: the failure mode is "this recipe cannot build that manifest",
not only "two packages share a name".**

A commented-out instruction never counts: that is the exact defect this file was written for.

**Where R3 cannot answer, it says so instead of passing.** A gitlink's own manifest is only
readable where the submodule was fetched, so in an unfetched worktree R3 prints
`not examined` for that path and counts it in the unexamined line. The runner always runs with the
submodule populated (its own submodule step refuses otherwise), so the runner's green is a green
that looked.

**Exit convention, shared by everything in this directory: 0 green · 1 the answer is no · 2 could
not ask** (no readable recipe, no gitlink rule to examine, zero examined). Every failure line names
the **recipe file and its line number** and the **source path** it deletes — a gate that says
"inconsistent" without naming both is not actionable.

Usage:
    python3 -B tools/recipe_source_delete_check.py
    python3 -B tools/recipe_source_delete_check.py --tree <another checkout> --dockerfile <path>
"""
import argparse
import os
import re
import sys

from gitlinks import gitlinks

DEFAULT_RECIPES = ["docker/Dockerfile", "docker/Dockerfile.omdebug", "docker/Dockerfile.proxy"]
# The desktop twin joined the default set on 2026-12-15 (board task-140): it IS the prod recipe
# through one ARG, so the configure-time-structure question applies to it unchanged — executing
# the old task-109 flag-not-fix proposal that docker/AGENTS.md recorded.

# A configure-time path requirement lives in a build file, not in a manifest: package.xml declares
# package dependencies, CMakeLists resolves directories on disk. Only these are scanned.
BUILD_FILE_NAMES = re.compile(r"(CMakeLists\.txt|[^/]*\.cmake)$")

STAGE_RE = re.compile(r"^FROM\s+(\S+)(?:\s+AS\s+(\S+))?\s*$", re.IGNORECASE)
INSTALL_PREFIX_RE = re.compile(r"(?:--install-base=|--install-base|-DCMAKE_INSTALL_PREFIX=)\s*(\S+)")
COLCON_BUILD_RE = re.compile(r"\bcolcon\s+build\b", re.IGNORECASE)
CATKIN_BUILD_RE = re.compile(r"\bcatkin_make\b|\bcatkin_build\b", re.IGNORECASE)
SUBMODULE_FETCH_RE = re.compile(r"\bgit\b[^\n]*\bsubmodule\b[^\n]*\b(update|init)\b", re.IGNORECASE)
def packages_ignored(text):
    """Every package name a `--packages-ignore` in this stage excludes.

    The flag takes a LIST. Reading only the first name would make the check report a package as
    still-built when the recipe excludes it, i.e. a false red — and a gate that cries wolf is a gate
    people route around. Tokens run to the next flag or the end of the command.
    """
    names = set()
    for command in simple_commands(text):
        tokens = command.split()
        for index, token in enumerate(tokens):
            if token.startswith("--packages-ignore="):
                for name in re.split(r"[,\s]+", token.split("=", 1)[1]):
                    if name:
                        names.add(name)
            elif token == "--packages-ignore":
                for following in tokens[index + 1:]:
                    if following.startswith("-"):
                        break
                    names.add(following.strip('"').strip("'"))
    return names


class Finding:
    def __init__(self, rule, recipe, lineno, message):
        self.rule = rule
        self.recipe = recipe
        self.lineno = lineno
        self.message = message

    def line(self):
        return "FAIL %s %s:%d — %s" % (self.rule, self.recipe, self.lineno, self.message)


class Note:
    def __init__(self, text):
        self.text = text


def logical_instructions(path):
    """Join backslash continuations, drop blanks and comments, keep each instruction's start line.

    A comment line is NOT an instruction. That single distinction is what makes this instrument
    able to see a commented-out build stage: the shipped recipe still contains the whole stage,
    commented, and a scanner that treated it as text would report the layer as present.
    """
    with open(path, encoding="utf-8", errors="replace") as handle:
        raw = handle.read().splitlines()
    out = []
    i = 0
    while i < len(raw):
        stripped = raw[i].strip()
        if not stripped or stripped.startswith("#"):
            i += 1
            continue
        start = i + 1
        text = raw[i]
        while text.rstrip().endswith("\\") and i + 1 < len(raw):
            text = text.rstrip()[:-1] + " " + raw[i + 1].strip()
            i += 1
        out.append((start, text.strip()))
        i += 1
    return out


def parse_stages(instructions):
    """Split a recipe into stages, each carrying its instructions with line numbers."""
    stages = []
    current = None
    for lineno, text in instructions:
        keyword = text.split()[0].upper()
        if keyword == "FROM":
            found = STAGE_RE.match(text)
            base = found.group(1) if found else text.split()[1]
            name = found.group(2) if (found and found.group(2)) else base
            current = {"name": name, "base": base, "lineno": lineno, "instructions": []}
            stages.append(current)
        elif current is not None:
            current["instructions"].append((lineno, keyword, text))
    return stages


def simple_commands(text):
    """Split a RUN body into simple commands on shell operators.

    Splitting inside a quoted `bash -c "..."` is deliberate: the pieces are scanned for `rm`,
    `touch` and `colcon build` separately, and a split that is too eager can only over-report a
    deletion, never hide one.
    """
    body = text
    if body.upper().startswith("RUN"):
        body = body[3:]
    return [piece.strip() for piece in re.split(r"&&|\|\||;|\|", body) if piece.strip()]


def copy_pairs(keyword, text):
    """Yield (src, dst, from_stage) for a COPY instruction, ignoring its flags."""
    if keyword != "COPY":
        return
    tokens = text.split()[1:]
    from_stage = None
    positional = []
    for token in tokens:
        if token.startswith("--from="):
            from_stage = token.split("=", 1)[1]
        elif token.startswith("-"):
            continue
        else:
            positional.append(token.strip('"').strip("'"))
    if len(positional) >= 2:
        dst = positional[-1]
        for src in positional[:-1]:
            yield src, dst, from_stage


def deleted_paths(command):
    """Paths removed by an `rm` that carries a recursive flag."""
    tokens = command.split()
    if not tokens:
        return []
    head = os.path.basename(tokens[0])
    if head != "rm":
        return []
    recursive = False
    paths = []
    for token in tokens[1:]:
        if token.startswith("-") and len(token) > 1:
            if "r" in token[1:] or "R" in token[1:]:
                recursive = True
        else:
            paths.append(token.strip('"').strip("'"))
    return paths if recursive else []


def marker_paths(command):
    """Directories a `touch <dir>/COLCON_IGNORE` creates at build time."""
    tokens = command.split()
    if not tokens or os.path.basename(tokens[0]) != "touch":
        return []
    out = []
    for token in tokens[1:]:
        token = token.strip('"').strip("'")
        if token.endswith("/COLCON_IGNORE"):
            out.append(token[: -len("/COLCON_IGNORE")])
    return out


def relative_to_workspace(path, workspace_root):
    """Map an absolute path inside the container to a repository-relative path, or None."""
    if not workspace_root:
        return None
    root = workspace_root.rstrip("/")
    if path == root:
        return ""
    if path.startswith(root + "/"):
        return path[len(root) + 1:]
    return None


def kept_packages(root, gitlink_paths):
    """Packages colcon will build: a manifest outside a gitlink, not catkin, no committed marker.

    The same classification the retired `docker/gen-colcon-ignore.sh` applied (removed 2026-12-15,
    owner ruling, board task-139), restated in Python because
    this check must run without a shell and must not disagree with the runner's step-8 block about
    what is built. A package whose directory carries a committed COLCON_IGNORE is not built by the main
    build, so it cannot be a victim of a deleted source path.
    """
    skip = set(gitlink_paths)
    out = []
    for dirpath, dirnames, filenames in os.walk(root):
        rel = os.path.relpath(dirpath, root)
        rel = "" if rel == "." else rel.replace(os.sep, "/")
        dirnames[:] = [d for d in dirnames
                       if (d if not rel else rel + "/" + d) not in skip
                       and d not in ("build", "install", "log", ".git")]
        if "package.xml" not in filenames:
            continue
        manifest = os.path.join(dirpath, "package.xml")
        try:
            text = open(manifest, encoding="utf-8", errors="replace").read()
        except OSError:
            continue
        build_type = re.search(r"<build_type>\s*([^<]*?)\s*</build_type>", text)
        kind = build_type.group(1) if build_type else ""
        if kind == "catkin" or (not kind and
                                re.search(r"<buildtool_depend>\s*catkin\s*</buildtool_depend>", text)):
            continue
        if os.path.exists(os.path.join(dirpath, "COLCON_IGNORE")):
            continue
        name = re.search(r"<name>\s*([^<]*?)\s*</name>", text)
        out.append({"dir": rel, "name": name.group(1) if name else os.path.basename(rel)})
    return sorted(out, key=lambda pkg: pkg["dir"])


def configure_time_requirements(root, kept, gitlink_paths):
    """gitlink path -> [(package name, build file, line number, the line)].

    A package requires a gitlink path at configure time when its own build file resolves that path:
    either the full repository-relative path, or a relative hop into it (`../Slic3r`, which is how
    the workspace-side ROS 2 wrapper named the fork until task-153 (2026-12-23) ported that wrapper
    into the fork itself and deleted the copy; no kept package of today's tree names a gitlink path
    by hop). CMake `#` comment lines are skipped —
    a comment that names a path is documentation, not a requirement, and treating one as a
    requirement would make this check cry wolf about packages that never touch the tree.
    """
    needs = {}
    for gitlink in gitlink_paths:
        basename = gitlink.rsplit("/", 1)[-1]
        needles = {gitlink: "the gitlink path", "../" + basename: "a relative hop into it"}
        for pkg in kept:
            pkgdir = os.path.join(root, pkg["dir"])
            for dirpath, dirnames, filenames in os.walk(pkgdir):
                dirnames[:] = [d for d in dirnames if d not in ("build", "install", "log")]
                for filename in filenames:
                    if not BUILD_FILE_NAMES.search(filename):
                        continue
                    path = os.path.join(dirpath, filename)
                    rel_file = os.path.relpath(path, root).replace(os.sep, "/")
                    try:
                        lines = open(path, encoding="utf-8", errors="replace").read().splitlines()
                    except OSError:
                        continue
                    for number, line in enumerate(lines, 1):
                        if line.strip().startswith("#"):
                            continue
                        for needle, why in needles.items():
                            if needle in line:
                                out = needs.setdefault(gitlink, [])
                                entry = (pkg["name"], rel_file, number, line.strip(), why)
                                if entry not in out:
                                    out.append(entry)
    return needs


def submodule_manifest(root, gitlink):
    """(package name, build system) declared by a populated submodule's own manifest.

    Returns (None, None) where the submodule was never fetched, so the caller says `not examined`
    instead of guessing. The build-system classification is the one the runner's step-8 block and
    `kept_packages()` above apply — <build_type>, or no <build_type> with a catkin buildtool_depend,
    as the retired `docker/gen-colcon-ignore.sh` also applied —
    because this check must not disagree with the other instruments about what this branch can build.
    """
    manifest = os.path.join(root, gitlink, "package.xml")
    if not os.path.exists(manifest):
        return None, None
    try:
        text = open(manifest, encoding="utf-8", errors="replace").read()
    except OSError:
        return None, None
    name = re.search(r"<name>\s*([^<]*?)\s*</name>", text)
    build_type = re.search(r"<build_type>\s*([^<]*?)\s*</build_type>", text)
    kind = build_type.group(1) if build_type else ""
    if kind == "catkin" or (not kind and
                            re.search(r"<buildtool_depend>\s*catkin\s*</buildtool_depend>", text)):
        kind = "catkin"
    elif kind:
        kind = "ament:" + kind
    elif re.search(r"<buildtool_depend>\s*ament_cmake\s*</buildtool_depend>", text):
        kind = "ament (buildtool)"
    else:
        kind = "unknown"
    return (name.group(1) if name else None), kind


def analyse(recipe_path, root, gitlink_paths, kept, needs):
    """Return (findings, notes, counts) for one recipe."""
    findings = []
    notes = []
    rel_name = os.path.relpath(recipe_path, root).replace(os.sep, "/")
    instructions = logical_instructions(recipe_path)
    stages = parse_stages(instructions)

    workspace_root = None
    for stage in stages:
        for lineno, keyword, text in stage["instructions"]:
            for src, dst, _ in copy_pairs(keyword, text):
                if src in (".", "./", ".git"):
                    workspace_root = dst.rstrip("/")
        if workspace_root:
            break

    run_count = 0
    deletions = []          # (lineno, repo-relative path)
    markers = {}            # repo-relative dir -> lineno (per stage, collected below)
    fetch_stages = []       # stages that run `git submodule update`
    build_stages = []       # (stage, install prefix or None, lineno)
    whole_workspace_copies = []   # (stage, lineno, from_stage)

    for stage in stages:
        stage_markers = []
        stage_copy_from = []
        for lineno, keyword, text in stage["instructions"]:
            if keyword == "RUN":
                run_count += 1
                for command in simple_commands(text):
                    for path in deleted_paths(command):
                        rel = relative_to_workspace(path, workspace_root)
                        if rel is not None:
                            deletions.append((lineno, path, rel))
                    for path in marker_paths(command):
                        rel = relative_to_workspace(path, workspace_root)
                        if rel is not None:
                            stage_markers.append((lineno, rel))
                    if SUBMODULE_FETCH_RE.search(command):
                        fetch_stages.append((stage, lineno))
                if COLCON_BUILD_RE.search(text) or CATKIN_BUILD_RE.search(text):
                    prefix = INSTALL_PREFIX_RE.search(text)
                    build_stages.append((stage, prefix.group(1).rstrip("/") if prefix else None, lineno))
            elif keyword == "COPY":
                for src, dst, from_stage in copy_pairs(keyword, text):
                    stage_copy_from.append((lineno, src, dst, from_stage))
                    if relative_to_workspace(src, workspace_root) == "" and \
                            relative_to_workspace(dst, workspace_root) == "":
                        whole_workspace_copies.append((stage, lineno, from_stage))
        stage["markers"] = stage_markers
        stage["copies"] = stage_copy_from

    # The main build stage: the one that copies the whole workspace in and builds it.
    main_stage = None
    for stage, lineno, _ in whole_workspace_copies:
        if any(s is stage for s, _, _ in build_stages):
            main_stage = stage
            break
    if main_stage is None and build_stages:
        main_stage = build_stages[-1][0]

    excluded = set()
    if main_stage is not None:
        for lineno, keyword, text in main_stage["instructions"]:
            excluded |= packages_ignored(text)
        for _, rel in main_stage.get("markers", []):
            for pkg in kept:
                if pkg["dir"] == rel:
                    excluded.add(pkg["name"])

    # Layers: a stage that copies a gitlink tree out of another stage and builds it into a prefix.
    layers = []             # (stage, prefix, gitlink, lineno of the COPY)
    for stage in stages:
        if stage is main_stage:
            continue
        built_here = [b for b in build_stages if b[0] is stage]
        if not built_here:
            continue
        prefix = next((p for _, p, _ in built_here if p), None)
        for lineno, src, dst, from_stage in stage.get("copies", []):
            for gitlink in gitlink_paths:
                src_rel = relative_to_workspace(src, workspace_root)
                if src_rel == gitlink or (src_rel or "").startswith(gitlink + "/"):
                    layers.append((stage, prefix, gitlink, lineno))

    layer_prefix_in_main = {}
    if main_stage is not None:
        for stage, prefix, gitlink, _ in layers:
            if prefix is None:
                continue
            for lineno, src, dst, from_stage in main_stage.get("copies", []):
                if from_stage == stage["name"] and src.rstrip("/") == prefix:
                    layer_prefix_in_main[gitlink] = (stage["name"], prefix, lineno)

    counts = {
        "stages": len(stages),
        "instructions": len(instructions),
        "runs": run_count,
        "deletions": len(deletions),
        "layers": len(layers),
        "excluded": len(excluded),
    }
    notes.append("stages %d · instructions %d · RUN %d · workspace root %s" % (
        counts["stages"], counts["instructions"], counts["runs"], workspace_root or "not found"))
    notes.append("rm -r* deletions under the workspace: %d%s" % (
        len(deletions), "".join(" [%s line %d]" % (rel, lineno) for lineno, _, rel in deletions)))
    notes.append("build stages: %d · layers built outside the main build: %d · prefixes the main "
                 "stage copies in: %d · packages the main build excludes: %d%s" % (
                     len(build_stages), len(layers), len(layer_prefix_in_main), len(excluded),
                     "".join(" " + n for n in sorted(excluded))))

    if workspace_root is None:
        findings.append(Finding("R0", rel_name, stages[0]["lineno"] if stages else 0,
                                "no `COPY ./ <workspace>` instruction — the recipe does not copy "
                                "this repository into the image, so its paths cannot be compared "
                                "with the tree"))
        return findings, notes, counts

    for gitlink in gitlink_paths:
        reqs = needs.get(gitlink, [])
        dels = [d for d in deletions if d[2] == gitlink or d[2].startswith(gitlink + "/")]
        if dels:
            lineno, path, rel = dels[0]
            if not reqs:
                notes.append("%s: deleted at line %d (%s); no kept package resolves that path in "
                             "its build file, so the deletion is not examined against a configure-"
                             "time requirement" % (gitlink, lineno, path))
                continue
            if gitlink not in layer_prefix_in_main:
                built = [layer for layer in layers if layer[2] == gitlink]
                detail = ("no stage copies it and builds it into an install prefix the main build "
                          "copies in")
                if built:
                    stage, prefix, _, copy_line = built[0]
                    detail = ("stage '%s' copies it (line %d) but %s" % (
                        stage["name"], copy_line,
                        "its build names no install prefix" if prefix is None else
                        "prefix %s is not copied into the main build stage" % prefix))
                findings.append(Finding(
                    "R1", rel_name, lineno,
                    "deletes the source path '%s' (%s) while %s; the packages that need it at "
                    "configure time are %s" % (
                        rel, path, detail,
                        ", ".join(sorted({name for name, _, _, _, _ in reqs})))))
            # One finding per package, not per matching line: the same package can name the path
            # three times in one file, and three identical remedies read as three defects.
            first_need = {}
            for name, build_file, build_line, _, why in reqs:
                first_need.setdefault(name, (build_file, build_line, why))
            for name, (build_file, build_line, why) in sorted(first_need.items()):
                if name not in excluded:
                    findings.append(Finding(
                        "R2", rel_name, lineno,
                        "deletes the source path '%s' (%s) while the main build still builds "
                        "package '%s', which resolves that path in %s:%d (%s); exclude it from the "
                        "main build (--packages-ignore %s) or stop deleting the path" % (
                            rel, path, name, build_file, build_line, why, name)))
            continue

        # No deletion: does the main build see the submodule populated and unignored?
        fetched = bool(fetch_stages)
        copied_whole = any(s is main_stage for s, _, _ in whole_workspace_copies)
        if not (fetched and copied_whole and main_stage is not None):
            continue
        # A build-time marker counts wherever the main build inherits it: created in the main stage
        # itself, or in the stage whose whole tree the main stage copies in. The production recipes
        # mark in `fetch`, because that is the stage every later stage copies from — marking there is
        # what makes the fetched tree buildable at all. A check that looked only at the main stage
        # would report a false red against a recipe that fixed the defect one stage earlier, and a
        # gate that cries wolf is a gate people route around.
        markers_by_stage = {stage["name"]: stage for stage in stages}
        ignored_at = None                      # (stage name, line) of the marker covering this path
        for lineno, rel in main_stage.get("markers", []):
            if rel == gitlink:
                ignored_at = (main_stage["name"], lineno)
                break
        if ignored_at is None:
            for stage, _, from_stage in whole_workspace_copies:
                if stage is not main_stage or from_stage not in markers_by_stage:
                    continue
                for lineno, rel in markers_by_stage[from_stage].get("markers", []):
                    if rel == gitlink:
                        ignored_at = (from_stage, lineno)
                        break
                if ignored_at is not None:
                    break
        if ignored_at is not None:
            notes.append("%s: populated in the main build and ignored by a build-time marker created "
                         "in stage '%s' at line %d" % (gitlink, ignored_at[0], ignored_at[1]))
            continue
        declared, kind = submodule_manifest(root, gitlink)
        if kind is None:
            notes.append("%s: NOT EXAMINED — populated in the main build and unignored, but the "
                         "submodule was never fetched in the tree this check runs in, so the manifest "
                         "it carries is unreadable here" % gitlink)
            counts["unexamined"] = counts.get("unexamined", 0) + 1
            continue
        reasons = []
        if kind == "catkin":
            reasons.append(
                "its own manifest declares the catkin build system (%s/package.xml), which this "
                "recipe does not build at all, so colcon configures it and the build dies at "
                "find_package(catkin)" % gitlink)
        clash = [pkg["name"] for pkg in kept if declared and pkg["name"] == declared]
        if clash:
            reasons.append(
                "it declares the package name '%s' (%s/package.xml), which this repository also "
                "declares at '%s', so colcon dies with 'Duplicate package names not supported' "
                "before building anything" % (declared, gitlink, clash[0]))
        if reasons:
            copy_line = next((ln for s, ln, _ in whole_workspace_copies if s is main_stage),
                             main_stage["lineno"])
            findings.append(Finding(
                "R3", rel_name, copy_line,
                "the main build sees the submodule '%s' populated and unignored; %s — delete the tree "
                "after the stage that needs it is built, or create %s/COLCON_IGNORE at build time" % (
                    gitlink, "; ".join(reasons), gitlink)))
        else:
            notes.append("%s: populated and unignored in the main build; its manifest declares '%s' "
                         "(build system %s), which neither clashes with a kept package nor uses a "
                         "build system this recipe lacks — so colcon WILL build it. If that is not "
                         "intended, exclude it and say why." % (gitlink, declared, kind))

    return findings, notes, counts


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    default_root = os.path.dirname(here)

    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--tree", default=default_root,
                       help="repository to examine (default: the one holding this script)")
    parser.add_argument("--dockerfile", action="append", default=None,
                       help="recipe to examine; repeatable (default: the two production recipes)")
    args = parser.parse_args()

    root = os.path.abspath(args.tree)
    recipes = []
    for name in (args.dockerfile or DEFAULT_RECIPES):
        path = name if os.path.isabs(name) else os.path.join(root, name)
        if not os.path.isfile(path):
            sys.stderr.write("could not read recipe: %s\n" % path)
            return 2
        recipes.append(path)

    print("== recipe_source_delete_check: tree %s" % root)
    gitlink_paths, source = gitlinks(root)
    print("== %s" % ("gitlinks examined (source of the rule): %d%s" % (
        len(gitlink_paths), "".join(" " + p for p in gitlink_paths))))
    if not gitlink_paths:
        sys.stderr.write("no gitlink rule to examine — this tree declares no submodule, so the "
                         "question has no subject\n")
        return 2

    kept = kept_packages(root, gitlink_paths)
    needs = configure_time_requirements(root, kept, gitlink_paths)
    print("== kept packages examined: %d" % len(kept))
    print("== configure-time requirements found: %d" % sum(len(v) for v in needs.values()))
    for gitlink in gitlink_paths:
        for name, build_file, number, line, why in needs.get(gitlink, []):
            print("   %s <- %s (%s:%d, %s)" % (gitlink, name, build_file, number, why))
            print("     %s" % line)

    findings = []
    unexamined = 0
    for path in recipes:
        print("\n-- recipe: %s" % os.path.relpath(path, root).replace(os.sep, "/"))
        found, notes, counts = analyse(path, root, gitlink_paths, kept, needs)
        for note in notes:
            print("   %s" % note)
        unexamined += counts.get("unexamined", 0)
        findings.extend(found)

    print("\n== examined: %d recipe(s), %d gitlink path(s), %d configure-time requirement(s)" % (
        len(recipes), len(gitlink_paths), sum(len(v) for v in needs.values())))
    if unexamined:
        print("== not examined: %d (submodule not fetched in this tree — see the notes above)" %
              unexamined)

    if findings:
        print("\n%d FAILURE(S):" % len(findings))
        for finding in findings:
            print(finding.line())
        print("\nRECIPE SOURCE DELETIONS CHECK FAILED: %d" % len(findings))
        return 1
    print("\nRECIPE SOURCE DELETIONS CHECK PASSED: every deleted source path is built and "
          "installed in its own stage first, and every package that resolves one is excluded "
          "from the main build.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
