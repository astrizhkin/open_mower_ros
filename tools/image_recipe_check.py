#!/usr/bin/env python3
"""Gate: the image recipe in the tree vs the image the build actually runs in.

WHY THIS FILE EXISTS (task-186, raised by devops while proving the nav2 image)
At `6b31e04` the recipe on the integration branch — `docker/dev/ros2/Dockerfile` — declared
**0 nav2 packages**, while the image every role was building against carried **8**. The image
had been built from `task/153-nav2-dev-image`, a branch that was never merged. Recipe and
environment disagreed by eight packages and **no gate in the tree could see it**: `dep_crosscheck`
cross-checks launch trees against manifests against pinned node lists, and never the image
recipe. It surfaced only when a design (plan §12) needed a package the image lacked. Devops
proved the comparison itself works — `team/epic/epic-1-ros2/artifacts/task-185/raw/recipe-vs-image-185.sh`
counts packages from the Dockerfile and from the image side by side. This file is that script
turned into a standing instrument, because a checker outside `docker/branch-check.sh` will not
be run (TEAM.md §3).

WHAT IT ASSERTS, AND WHAT IT ONLY REPORTS — the judgement, stated because it is the whole design
  ASSERTED: **every package the recipe declares is installed in the image.** This is the
  direction that can be made a hard rule, and it catches a recipe that silently stopped being
  installed — a renamed deb, a package dropped from the index, a container built from an older
  recipe than the tree it is mounting. It can go red; the task's probe shows it going red.
  REPORTED, NOT ASSERTED: **packages the image carries that the recipe does not declare.**
  That is the provenance smell that actually happened here, and it is printed with counts and
  names — but it is not asserted, for three measured reasons, not a preference:
    1. As a whole-set statement it is **always red**: the base image alone carries hundreds of
       packages the dev recipe never names (`ros:jazzy-ros-base` is most of what is installed).
       A gate that is always red is not a gate, it is noise, and noise gets ignored — which is
       how the next real defect hides in it.
    2. Scoped to a family it is **still red for legitimate reasons**: apt's dependency closure
       adds packages the recipe did not name. The tip declares 6 nav2 packages and the image
       carries 10; the 4 extra are apt's closure, not drift (measured by task-185 with
       `apt-get install -s`: those 6 add 0 packages in the new image — the image already *is*
       the closure). Telling closure from drift needs the closure computed against the same
       index the image was built from, which needs `apt-get update` over the network, and today's
       index may resolve newer `1.3.14-1noble.<date>` builds and compare a different set instead
       of confirming this one (task-185 named that risk).
    3. **Task branches build their own images.** During integration an image ahead of the merged
       recipe is the expected state, not a fault; asserting it would go red on correct work.
   So the reverse direction is a loud, countable report, and the assertable direction is the one
   that can end the run. TASK-188 CORRECTION, measured: the earlier claim that this printout is
   what made the 0-vs-8 defect visible to a human was false. What made it visible was a hand-run
   side-by-side count (task-185); this file's list derived families from **declared** names only,
   so in the 0-vs-8 shape (recipe silent about nav2, image carrying it) the list named nothing at
   all (measured by task-187). The silent-family section in the report is what now carries that
   signal: families come from declared ∪ installed, so a family the recipe never mentions is
   still named and counted.

SCOPE — exactly one recipe is compared: `docker/dev/ros2/Dockerfile`, the default and what
`docker/branch-check.sh` passes. The production recipe `docker/Dockerfile.proxy` — the one the
release ships — is compared by nothing in this tree (rule 16: devops owns it, and the release
image is not built on this host). A green run here is not coverage of the shipped image.

EXIT SPLIT (TEAM.md §3 — "couldn't ask" is never a pass)
  0  green: every declared package found, **and both sides examined more than zero**.
  1  the answer is no: at least one declared package is not installed in the image.
  2  could not ask: no image to inspect, the container could not be started, the installed list
     is empty, the recipe yielded **zero** packages, or a recipe placeholder has no value to
     resolve to. A check that examined nothing has not checked anything.
Every side that was measured prints its examined count; a side that was not measured is printed
as `not measured` instead, so a missing count is never silence. (task-188: this sentence used to
claim both counts print on every path — measured false on the early-exit paths: zero-package
recipe, unresolvable --image, unresolved ${ARG}.)

WHICH IMAGE — no image id is hard-coded here or in the runner (TEAM.md §1.3: ids change on every
rebuild, and a stale id in a contract is worse than no id). The image is an argument. Two ways to
get it, and the tool prints which one it used and why:
  * `--image <ref>` where `docker` exists (run it from the host): the ref is resolved to an id
    with `docker image inspect` — **the id it inspected is printed** — and the package list is
    read from a throwaway container (`docker run --rm --entrypoint cat <ref> /var/lib/dpkg/status`,
    labelled and `--rm`; `docker exec` is denied by the guard and `docker history` is denied too,
    so the image's own build `RUN` line stays unreadable — agreement here is recipe-vs-installed,
    never recipe-vs-history). The probe container is started with an explicit `--platform`: by
    default the architecture `docker image inspect` just reported, so the probe never runs an
    architecture other than the one printed (TEAM.md §4.3: a floating tag resolved to arm64 on
    this host); `--platform <value>` overrides, and a platform the image does not have fails the
    run — exit 2, never a silent wrong-arch inspection.)
  * **self mode** — what `docker/branch-check.sh` uses, because the runner executes *inside* the
    image: `/var/lib/dpkg/status` of the environment the check is running in. The image under
    inspection is then the one the build is about to happen in, so the check cannot inspect some
    other image, and packages someone apt-installed by hand into a long-lived dev container show
    up in the report. The image id is not readable from inside a container, so self mode prints a
    **fingerprint** — sha256 over the sorted installed set — which identifies what was actually
    measured and lets a host-mode run and a self-mode run of the same image be compared.

Usage:
  python3 -B tools/image_recipe_check.py --image <ref-or-id>          # from the host
  python3 -B tools/image_recipe_check.py                              # inside the dev image
Stdlib only: it must run in a container with no pip and nothing installed (TEAM.md §4.4).
"""

import argparse
import hashlib
import os
import re
import shutil
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_DOCKERFILE = "docker/dev/ros2/Dockerfile"
DPKG_STATUS = "/var/lib/dpkg/status"
FAMILY_DETAIL_CAP = 6  # names printed per family before "… and N more"


class CannotAsk(Exception):
    """The question could not be asked. Exit 2, never a pass."""


# ------------------------------------------------------------------ recipe side

def _logical_lines(text):
    """Dockerfile lines with continuations joined and whole-line comments dropped."""
    out, buf = [], None
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        buf = line if buf is None else buf + " " + line
        if buf.endswith("\\"):
            buf = buf[:-1].rstrip()
        else:
            out.append(buf)
            buf = None
    if buf is not None:
        out.append(buf)
    return out


def _substitute(token, values, where):
    """Resolve ${VAR} / $VAR in a package name from the Dockerfile's own ARG/ENV defaults."""
    def repl(match):
        name = match.group(1) or match.group(2)
        if name not in values:
            raise CannotAsk(
                "%s: package name %r uses ${%s}, which the Dockerfile gives no value for — "
                "refusing to guess the distro" % (where, token, name))
        return values[name]
    return re.sub(r"\$\{([A-Za-z_][A-Za-z0-9_]*)\}|\$([A-Za-z_][A-Za-z0-9_]*)", repl, token)


def read_recipe(path):
    """The apt packages a Dockerfile installs, with its own ARG/ENV defaults applied."""
    try:
        with open(path, encoding="utf-8") as handle:
            text = handle.read()
    except OSError as exc:
        raise CannotAsk("cannot read the recipe %s: %s" % (path, exc))

    values, declared, from_line = {}, [], ""
    for line in _logical_lines(text):
        parts = line.split()
        directive = parts[0].upper()
        if directive == "ARG" and len(parts) > 1 and "=" in parts[1]:
            key, val = parts[1].split("=", 1)
            values[key] = val.strip('"')
        elif directive == "ENV" and len(parts) > 1 and "=" in parts[1]:
            for kv in parts[1:]:
                if "=" in kv:
                    key, val = kv.split("=", 1)
                    values[key] = val.strip('"')
        elif directive == "FROM" and len(parts) > 1:
            from_line = parts[1]
        elif directive == "RUN":
            for cmd in re.split(r"&&|;", " ".join(parts[1:])):
                toks = cmd.split()
                if len(toks) < 3 or toks[0] not in ("apt", "apt-get"):
                    continue
                if "install" not in toks[:4]:
                    continue
                for token in toks[toks.index("install") + 1:]:
                    if token.startswith("-"):
                        continue
                    declared.append(_substitute(token, values, path))

    seen, ordered = set(), []
    for name in declared:
        if name not in seen:
            seen.add(name)
            ordered.append(name)
    # The FROM line is context, not an assertion: substitute what the Dockerfile itself
    # defines, and leave the placeholder alone if it does not (a missing ARG must not make
    # the *display* fail — the package names are the part that must resolve).
    if from_line:
        from_line = re.sub(r"\$\{([A-Za-z_][A-Za-z0-9_]*)\}|\$([A-Za-z_][A-Za-z0-9_]*)",
                           lambda m: values.get(m.group(1) or m.group(2), m.group(0)), from_line)
    return ordered, from_line


# ---------------------------------------------------------------- installed side

def parse_dpkg_status(text):
    """Names of every package dpkg records as installed, plus an architecture histogram."""
    names, archs = [], {}
    for block in re.split(r"\n[ \t]*\n", text):
        name, status, arch = None, "", ""
        for line in block.splitlines():
            if line.startswith("Package: ") and name is None:
                name = line[len("Package: "):].strip()
            elif line.startswith("Status: "):
                status = line[len("Status: "):].strip()
            elif line.startswith("Architecture: "):
                arch = line[len("Architecture: "):].strip()
        if name and status.endswith("installed"):
            names.append(name)
            archs[arch] = archs.get(arch, 0) + 1
    return names, archs


def _run(argv):
    try:
        proc = subprocess.run(argv, capture_output=True, text=True)
    except OSError as exc:
        raise CannotAsk("could not run %s: %s" % (" ".join(argv[:2]), exc))
    return proc.returncode, proc.stdout, proc.stderr


def installed_from_image(ref, container, labels, platform=""):
    """Read /var/lib/dpkg/status out of a throwaway container started from `ref`.

    The probe container always carries an explicit `--platform` (TEAM.md §4.3): the caller's
    `platform` if given, else the architecture `docker image inspect` just reported, so the run
    can never execute an architecture other than the one the tool prints. A requested platform
    the image does not have makes the run fail — CannotAsk, exit 2, never a silent wrong-arch
    inspection. (task-188, review finding 2: without this, `alpine:latest` resolved to arm64 on
    this host and the "no dpkg database" probe failed for the wrong reason.)
    """
    if shutil.which("docker") is None:
        raise CannotAsk("no docker on PATH and not running inside an image — there is no image to inspect")

    rc, out, err = _run(["docker", "image", "inspect", "--format", "{{.Id}} {{.Architecture}}", ref])
    if rc != 0:
        raise CannotAsk("cannot resolve image %r: %s" % (ref, err.strip() or out.strip() or "docker image inspect failed"))
    fields = out.split()
    if not fields:
        raise CannotAsk("docker image inspect returned nothing for %r" % ref)
    image_id = fields[0]
    arch = fields[1] if len(fields) > 1 else "?"

    requested = platform or ("linux/" + arch if arch not in ("", "?") else "")
    argv = ["docker", "run", "--rm", "--name", container, "--entrypoint", "cat"]
    if requested:
        argv += ["--platform", requested]
    for label in labels:
        argv += ["--label", label]
    argv += [ref, DPKG_STATUS]
    rc, out, err = _run(argv)
    if rc != 0:
        raise CannotAsk("could not read %s from %s (%s): %s"
                        % (DPKG_STATUS, ref, image_id[:19], err.strip() or "container exited %d" % rc))
    return out, image_id, arch, requested or "(none: inspect reported no architecture)"


def installed_from_self():
    """Read the dpkg database of the environment this check is running in."""
    try:
        with open(DPKG_STATUS, encoding="utf-8", errors="replace") as handle:
            return handle.read()
    except OSError as exc:
        raise CannotAsk("cannot read %s: %s — this environment is not a Debian-family image, "
                        "so there is no installed-package list to compare against" % (DPKG_STATUS, exc))


# -------------------------------------------------------------------- reporting

def family_prefixes(names):
    """Prefixes shared by >= 2 of the given package names, on '-' segment boundaries.

    `ros-jazzy-nav2-core` and friends yield `ros-jazzy-nav2`, which is the family whose
    undeclared members are the interesting provenance signal; a name that groups nothing
    (`libboost-regex`) yields nothing. The report calls this twice: on the declared names
    (the per-family detail lines) and on the union of declared and installed (the
    silent-family section below). The second call is task-188: with the first call alone,
    a family the recipe is silent about can never be named — measured false in exactly
    the 0-vs-8 shape that raised this instrument (review task-187, finding 1).
    """
    candidates = []
    for name in names:
        segments = name.split("-")
        for keep in range(len(segments) - 1, 0, -1):
            candidates.append("-".join(segments[:keep]))
    families = set()
    for prefix in candidates:
        members = [n for n in names if n == prefix or n.startswith(prefix + "-")]
        if len(members) >= 2:
            families.add(prefix)

    def members_of(prefix):
        return frozenset(n for n in names if n == prefix or n.startswith(prefix + "-"))

    # Drop a prefix that groups exactly the same names as a longer one: `ros-` would
    # otherwise report the identical 218 undeclared packages a second time after `ros-jazzy-`.
    pruned = set()
    for prefix in families:
        for other in families:
            if other != prefix and other.startswith(prefix + "-") and members_of(other) == members_of(prefix):
                pruned.add(prefix)
                break
    return sorted(families - pruned, key=lambda p: (-len(p), p))


def silent_families(declared, installed_set):
    """Families the installed set carries that no declared name belongs to (task-188).

    Derived from the union of declared and installed names, so a family the recipe is
    silent about — the exact shape that raised this instrument (0 declared nav2 against
    an image carrying nav2) — is still named and counted instead of folding into the
    parent family's "… and N more". Members are counted, not printed: the always-red
    concern in the header (hundreds of undeclared packages) still binds.
    """
    out = []
    for prefix in family_prefixes(sorted(set(declared) | installed_set)):
        if any(n == prefix or n.startswith(prefix + "-") for n in declared):
            continue
        count = sum(1 for n in installed_set if n == prefix or n.startswith(prefix + "-"))
        out.append((prefix, count))
    return sorted(out, key=lambda pc: (-pc[1], pc[0]))


def main():
    parser = argparse.ArgumentParser(description="Compare the image recipe in the tree with the image itself.")
    parser.add_argument("--dockerfile", default=DEFAULT_DOCKERFILE,
                        help="recipe to read, relative to the repo root (default: %s)" % DEFAULT_DOCKERFILE)
    parser.add_argument("--image", default="",
                        help="image ref or id to inspect. Omit it inside the dev image: the check then "
                             "measures the environment it is running in, which is the image the build uses.")
    parser.add_argument("--self", dest="force_self", action="store_true",
                        help="force self mode: inspect this environment instead of an external image")
    parser.add_argument("--name", default="", help="container name for the throwaway probe container")
    parser.add_argument("--label", action="append", default=[],
                        help="extra --label for the probe container, KEY=VALUE (repeatable)")
    parser.add_argument("--platform", default="",
                        help="platform for the throwaway probe container (e.g. linux/amd64). "
                             "Default: the architecture `docker image inspect` reports for the "
                             "named ref, so the probe never runs an architecture other than the "
                             "one printed (TEAM.md §4.3)")
    opts = parser.parse_args()

    dockerfile = opts.dockerfile if os.path.isabs(opts.dockerfile) else os.path.join(REPO, opts.dockerfile)

    print("== image recipe vs image")
    print("   recipe:  %s" % os.path.relpath(dockerfile, REPO))

    try:
        declared, from_line = read_recipe(dockerfile)
    except CannotAsk as exc:
        print("   examined — recipe: not measured (the recipe did not parse: %s)" % exc)
        raise
    print("   recipe FROM: %s" % (from_line or "(no FROM line parsed)"))
    print("   examined — recipe: %d declared apt packages" % len(declared))
    if not declared:
        print("   examined — image: not measured (the recipe yielded zero packages; the image was never inspected)")
        print("CANNOT ASK: the recipe yielded zero packages — nothing to check. "
              "A checker that examined nothing does not report a pass.")
        return 2

    # Which image, and say so out loud.
    if opts.force_self:
        mode, note = "self", "asked for with --self"
    elif opts.image and shutil.which("docker") is not None:
        mode, note = "docker", "the ref named on the command line"
    elif opts.image:
        mode, note = "self", ("no docker in this environment, so the named ref %r cannot be resolved "
                              "from here; the measurement below is of the image this check is running in"
                              % opts.image)
    elif shutil.which("docker") is not None:
        print("   examined — image: not measured (no image was named, so none was inspected)")
        print("CANNOT ASK: this is a host with docker but no image was named. Pass --image <ref-or-id>; "
              "no image id is hard-coded here on purpose (TEAM.md §1.3).")
        return 2
    else:
        mode, note = "self", "no image named and no docker here: the runner executes inside the image under inspection"

    if mode == "docker":
        container = opts.name or "om-recipe-%s-%d" % (re.sub(r"[^a-z0-9]", "", opts.image)[-8:] or "ref", os.getpid())
        try:
            text, image_id, arch, probe_platform = installed_from_image(
                opts.image, container, ["team.tool=image_recipe_check"] + opts.label, opts.platform)
        except CannotAsk:
            print("   examined — image: not measured (the installed set of %s could not be read)" % opts.image)
            raise
        print("   mode:    docker (%s)" % note)
        print("   IMAGE INSPECTED: %s  arch=%s" % (image_id, arch))
        print("   probe container platform: %s%s"
              % (probe_platform, " — as requested by --platform" if opts.platform else " — from the inspected image's architecture"))
    else:
        try:
            text = installed_from_self()
        except CannotAsk:
            print("   examined — image: not measured (this environment has no readable dpkg database)")
            raise
        print("   mode:    self (%s)" % note)
        if opts.image:
            print("   named image: %s — NOT resolved here; the id a container was started from is not"
                  % opts.image)
            print("              readable from inside it, so the fingerprint below identifies what was measured")
        print("   inspected environment: this container, arch=%s" % os.uname().machine)

    installed, archs = parse_dpkg_status(text)
    installed_set = set(installed)
    print("   examined — image: %d installed dpkg packages %s"
          % (len(installed), sorted(archs.items(), key=lambda kv: -kv[1])))
    if not installed:
        print("CANNOT ASK: the image yielded zero installed packages — the package list was empty. "
              "That is a broken measurement, not a clean tree.")
        return 2

    fingerprint = hashlib.sha256("\n".join(sorted(installed_set)).encode()).hexdigest()
    print("   installed-set fingerprint: sha256:%s" % fingerprint)

    # ---- the asserted direction
    missing = [name for name in declared if name not in installed_set]
    print("   ASSERTED  every declared package is installed in the image: %d of %d found, %d missing"
          % (len(declared) - len(missing), len(declared), len(missing)))
    for name in missing:
        print("     MISSING FROM THE IMAGE: %s" % name)

    # ---- the reported direction
    extra = sorted(installed_set - set(declared))
    print("   REPORTED, NOT ASSERTED  installed but not declared: %d of %d" % (len(extra), len(installed)))
    print("     Asserting this would be always-red and is not a gate: the base image carries packages")
    print("     the dev recipe never names, apt's closure adds packages it does not name, and task")
    print("     branches build their own images, so an image ahead of the merged recipe is expected")
    print("     during integration. The family lines below come from the declared names; the")
    print("     silent-family section after them comes from declared + installed (task-188), so")
    print("     a family the recipe never mentions is still named, with its count.")
    for prefix in family_prefixes(declared):
        fam_declared = [n for n in declared if n == prefix or n.startswith(prefix + "-")]
        fam_extra = [n for n in extra if n.startswith(prefix + "-")]
        # Count what is actually installed in the family, not what the recipe claims: a
        # declared-but-missing package is not installed, and adding it here reported the
        # planted run as "installed 11" when the image holds 10.
        fam_installed = len([n for n in fam_declared if n in installed_set]) + len(fam_extra)
        print("     family %s-: declared %d, installed %d, undeclared %d"
              % (prefix, len(fam_declared), fam_installed, len(fam_extra)))
        for name in fam_extra[:FAMILY_DETAIL_CAP]:
            print("         undeclared: %s" % name)
        if len(fam_extra) > FAMILY_DETAIL_CAP:
            print("         … and %d more (apt closure + the base image)" % (len(fam_extra) - FAMILY_DETAIL_CAP))

    # ---- families the recipe is silent about (task-188, review finding 1)
    # The loop above can only name families the recipe itself mentions, so in the shape
    # that raised this instrument — declarations deleted, image unchanged — it named
    # nothing. This section is derived from the union, so such a family is named and
    # counted. It is a report, not an assertion: the base image legitimately carries
    # families the dev recipe never names (the always-red reasons above).
    silent = silent_families(declared, installed_set)
    print("   installed families with no declared member — the recipe is silent about these;")
    print("   a family listed here was never declared or stopped being declared:")
    if not silent:
        print("     none")
    for prefix, count in silent:
        print("     undeclared: %s- (%d installed, 0 declared)" % (prefix, count))

    print("   counts — recipe: %d declared | image: %d installed | missing: %d | undeclared: %d"
          % (len(declared), len(installed), len(missing), len(extra)))

    if missing:
        print("RECIPE VS IMAGE: FAIL — the recipe declares packages this image does not have.")
        return 1
    print("RECIPE VS IMAGE: PASS — every declared package is installed in the image inspected.")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except CannotAsk as exc:
        print("CANNOT ASK: %s" % exc)
        sys.exit(2)
