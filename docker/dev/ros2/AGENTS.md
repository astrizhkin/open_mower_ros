# docker/dev/ros2/ — agent guide

The ROS 2 dev image: its recipe (`Dockerfile`), and the long-lived dev container started by `run.sh`.
What the image is for and why the distro is a build argument: [README.md](README.md).

**Every command on this page is amd64 unless it says otherwise.** Day-to-day work on this host is
native x86_64; **arm64 is verified by a dispatched Gitea Action run by devops, or on hardware — never by
an emulated build here.** The README's build and run examples are arm64-framed and predate that
decision; they describe the Pi, not this host.

## The image build

```bash
# run this one from the REPOSITORY ROOT, not from this directory:
DOCKER_BUILDKIT=0 docker build --platform linux/amd64 --build-arg ROS2_DISTRO=jazzy \
  -t <local-tag> docker/dev/ros2
# the context is this directory, named from the repository root. Standing in this directory the same
# build is `docker build … .` — but the command above is written the way every other command on this
# branch is written, from the root, so the two do not disagree about where you are standing.
# exit 0. proving line, copied from the transcript (measured 2026-12-05, image adfb93c00231…):
# Successfully built adfb93c00231
# transcript: team/epic/epic-1-ros2/artifacts/task-268/raw/image-build-task-268-devops-2026-12-05.log
```

**`DOCKER_BUILDKIT=0` is not a preference:** the guard denies BuildKit's container driver.
**`--platform linux/amd64` is not a preference either:** this host also holds an arm64 image under a
sibling tag, and the base image is multi-arch, so an unqualified build resolves an architecture
nobody chose. **Nothing built here says anything about arm64** — the arm64 apt index has never been
checked for the packages this recipe declares.

**A rebuild confirms the package set the *current* index offers, not the set a previously pinned
image carries.** The candidate strings in the recipe's comments are dated for exactly that reason:
pin an image by id, and re-read the candidates before quoting a version.

**Cost, measured:** every declared name installs in one `RUN` line, so **any edit to the install step
re-creates the whole apt layer**. **A build that fails on disk looks exactly like a build that fails on
the recipe — check free space before believing either.** Per-pin image sizes and the layer arithmetic
are recorded with the pins in `team/epic/epic-1-ros2/artifacts/image-pins.md`. *(Host free space is not
quoted here on purpose: it is not a property of this repository, and a number copied into a page goes
false the same hour it is written.)*

## The dev container — named, and **not verified on this host**

```bash
bash docker/dev/ros2/run.sh jazzy         # starts omdev2 and prints the two discovery settings
```

**No exit code and no proving line, because running it as it stands breaks three rules on this host**
(board `task-205` carries the fix): it starts `--platform linux/arm64`; it bind-mounts the **shared**
checkout read-write into a container running as root, which leaves root-owned artefacts in a tree
someone else is building in; and its last line is a `docker exec`, which the guard denies for a
container you did not start through it. **Do not run it expecting the green the README describes.**
What the script is *for* is still true and still worth copying: it sets `ROS_DOMAIN_ID` and
`ROS_AUTOMATIC_DISCOVERY_RANGE` and **prints them**, because a graph that shares a DDS domain with
someone else's looks exactly like one that does not.

## What this page does cover, read-only

The recipe in this directory and the image it produced are checked against each other by the instrument
owned by [../../../tools/AGENTS.md](../../../tools/AGENTS.md), in the container's own mode — the form the
branch-verification runner uses, which prints an architecture and a fingerprint of the installed set
because a container cannot read its own image id. **One current result, and it is the one that matches
this page's tree.** Measured 2026-12-05 at the SHA in the footer, in image
`sha256:adfb93c00231fb256b8cda39b67053305add89a7615afc544d01cd376e842606`, exit 0, copied from the run:

```
   installed-set fingerprint: sha256:2f94336362615d5bafe89d5227a45a31ab3709268b81855a83cc9ff8e0ed5811
   ASSERTED  every declared package is installed in the image: 27 of 27 found, 0 missing
   counts — recipe: 27 declared | image: 1088 installed | missing: 0 | undeclared: 1061
```

transcript: `team/epic/epic-1-ros2/artifacts/task-270/raw/02-recipe-check-self-mode-270-dev-2026-12-05.log`.
**The block names the tree and the image it was measured against — quote the block whose tree and image
match yours, never a bare count, and re-run the instrument rather than carrying a number to another tree.**
**Superseded measurements of this same check are not kept on this page.** They are in
`team/epic/epic-1-ros2/artifacts/image-pins.md`, which records every pinned image with its recipe hash,
its self-mode fingerprint, and what superseded it.

**What that check cannot see, stated where the check is quoted:** it asserts **declared ⊆ installed**.
A package the launch graph needs that no recipe line declares is invisible to it by construction, and
the reverse direction (the `undeclared:` count printed above — the base image plus apt's closure) is
reported, never asserted. So a green step 5 is not a statement that the image can
start the graph; the graph-side check is `dep_crosscheck`, which reads manifests and launch trees, not
the image.

## What this page does not cover

- **It does not verify any image except the one it names.** The build command above is verified against
  the footer image id at the recipe commit that merged into the integration branch; nothing here proves
  that a tag — including `striga-ros2-dev:jazzy-amd64` — still resolves to that image. **Pin by id.**
- **It does not cover the production image path at all** — `docker/Dockerfile.proxy` is built by Gitea
  Actions on an arm64 runner and is devops's (rule 16).
- **It says nothing about arm64 packaging.** The arm64 apt index has never been checked for the nav2
  planner debs; nobody may claim arm64 until it is.
- **The container form, the entrypoint rule and the cleanup pair are not here** — they are owned by
  [../../AGENTS.md](../../AGENTS.md).

Verified at `dddeb667a508c77c8ef83b962645512b4e4b88ae` on 2026-12-05 · linux/amd64 · image
`sha256:adfb93c00231fb256b8cda39b67053305add89a7615afc544d01cd376e842606` — that SHA is the tree the
recipe-vs-image block above was re-run against; it exited 0 and printed the fingerprint above, and that
run's transcript header prints the same SHA beside the integration tip read over anonymous HTTPS. **What this page still does not verify:** `run.sh` (see the dev-container section — it breaks three
rules as it stands), and the image build: its proving line comes from its author's transcript, **nobody has
rebuilt this recipe and reproduced it**, and the pairing of this recipe with the pinned image rests on the
install step being byte-identical to the one the image was built from — the hashes are recorded with the
pins in `team/epic/epic-1-ros2/artifacts/image-pins.md`, which also holds every dated verification
statement and measurement this page retired.

