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
# exit 0. proving line, copied from the transcript (measured 2026-12-05, image 9d7b0eeb20d8…):
# Successfully built 9d7b0eeb20d8
# transcript: team/epic/epic-1-ros2/artifacts/task-271/raw/image-build-task-271-devops-2026-12-05.log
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

## Building the workspace in this image — the Slic3r stage

The image builds nothing itself: the checkout is bind-mounted and the build runs in the container. Two steps of
that build belong to **this** page rather than to the package, because they are properties of the environment
and of the image, not of the code being compiled:

```bash
git submodule update --init src/lib/Slic3r    # on the HOST, before the container starts — see below
# then, in the container at the repository root:
cd /ws
touch src/lib/Slic3r/COLCON_IGNORE
colcon build --merge-install
# exit 0. proving line, copied from the transcript (measured 2026-12-05, COLD build, image 9d7b0eeb20d8…):
# Summary: 12 packages finished [4min 35s]
# transcript: team/epic/epic-1-ros2/artifacts/task-271/raw/08-cold-build-clean-tree-new-image-271-devops-2026-12-05.log
```

**Why the marker exists, and why it is not in the tree.** The vendored fork carries its own ROS 1 wrapper at
`src/lib/Slic3r/package.xml`, and that package is **also named `slic3r_wrapper`** — the same name as the
ament wrapper in `src/lib/slic3r_wrapper`. With the submodule populated and no marker, `colcon list` reports
that one name twice — once for the fork's catkin package under `src/lib/Slic3r`, once for the ament wrapper
under `src/lib/slic3r_wrapper` — and the build dies with something that reads like a manifest bug rather than
like a build-system choice. The failure, byte-exact from the transcript:

```
[0.298s] ERROR:colcon:colcon build: Duplicate package names not supported:
- slic3r_wrapper:
  - src/lib/Slic3r
  - src/lib/slic3r_wrapper
```

colcon stamps its own elapsed time on the first line — `[0.298s]` in that run, not part of the message; the
three path lines carry no stamp.

A `COLCON_IGNORE` inside a submodule belongs to the fork, so it **cannot be versioned
from this repository**: it is a build-time step. Two consequences people get wrong: a tree-clean proof must be
taken **without** the marker (while it exists, `git status --porcelain` prints ` M src/lib/Slic3r`, which is
the marker, not an edit), and the marker is not created by the runner — `docker/branch-check.sh` runs the
ignore generator in **dry-run** mode, and `--apply` would write inside the submodule.

**The submodule is fetched, not copied.** `git submodule update --init src/lib/Slic3r` runs on the host: a
container bind-mounting a *worktree* cannot run submodule steps (the tree's `.git` entry is a pointer to a host
path), and the fetch needs the forge. The gitlink is `48ab075c4c114e07aa935880bcb8f5732cdb37c6` and the fork's
`master` is that commit, so a fresh anonymous-HTTPS clone reproduces the pin.

**What the image must carry for this stage to work.** The fork's own build file calls
`find_package(Boost REQUIRED COMPONENTS system thread filesystem)` (`src/lib/Slic3r/src/CMakeLists.txt`, the
line after `set(Boost_NO_BOOST_CMAKE ON)`), and `libslic3r` really uses `boost::filesystem`. The declared Boost
set in the recipe above is what satisfies it. Without `libboost-filesystem-dev` the stage dies at this line —
byte-exact from the transcript, two leading spaces and the version clause included:

```
  Could NOT find Boost (missing: filesystem) (found version "1.83.0")
```

**at find/link, not at compile**: the header arrives from `libboost1.83-dev`, which the other Boost lines pull,
which is why the error names a component and not a file. Measured both ways on 2026-12-05 in the same clean
tree, **with two different commands, and the difference is stated rather than smoothed over**: the green run is
the command above — every package, `colcon build --merge-install`; the red run selects the failing package,
`colcon build --merge-install --packages-select slic3r_wrapper`, because the failure is at configure and the
other eleven packages would only delay reaching it. **Both command lines are written out in their own
transcripts** — green `team/epic/epic-1-ros2/artifacts/task-271/raw/08-cold-build-clean-tree-new-image-271-devops-2026-12-05.log`,
red `…/raw/16-negative-control-command-logged-271b-devops-2026-12-05.log`. The first red run
(`…/raw/09-negative-control-cold-stage-in-previous-image-271-devops-2026-12-05.log`) recorded the outcome but
**not** the command, which is why the red line was re-run: **a control whose command is not recorded is not a
control anyone else can reproduce.**

**The fork's own application is excluded, not repaired.** `src/lib/Slic3r/src/slic3r.cpp` does not compile
against g++ 13 (it uses `std::ifstream` without including `<fstream>`); the wrapper adds the subdirectory with
`EXCLUDE_FROM_ALL`, so that target is configured and never compiled. Nothing inside `src/lib/Slic3r` is edited
from this repository, and the fork's catkin wrapper is not used — this branch has one build system.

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
`sha256:9d7b0eeb20d803078356dfb14d4236a1cd78b8905aec776ec35415d75956e06f`, exit 0, copied from the run:

```
   installed-set fingerprint: sha256:9822a7956b99320d43c50c880496abe619e325703add3146bc7741cb984e89a0
   ASSERTED  every declared package is installed in the image: 28 of 28 found, 0 missing
   counts — recipe: 28 declared | image: 1091 installed | missing: 0 | undeclared: 1063
```

transcript: `team/epic/epic-1-ros2/artifacts/task-271/raw/05-recipe-check-self-mode-new-vs-previous-271-devops-2026-12-05.log`.
**The same recipe, run in self mode inside the image the previous recipe commit produced, exits 1.** The line
that makes the green above a gate, byte-exact from section B of that same transcript, five leading spaces
included:

```
     MISSING FROM THE IMAGE: libboost-filesystem-dev
```

A green here is a gate because the check still goes red on the image it should go red on; a negative control
that no longer complains is not a gate.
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
  the image id printed in the footer, at the **recipe content** the footer names; nothing here proves
  that a tag — including `striga-ros2-dev:jazzy-amd64` — still resolves to that image. **Pin by id.**
- **It does not cover the production image path at all** — `docker/Dockerfile.proxy` is built by Gitea
  Actions on an arm64 runner and is devops's (rule 16).
- **It says nothing about arm64 packaging.** The arm64 apt index has never been checked for the nav2
  planner debs; nobody may claim arm64 until it is.
- **The container form, the entrypoint rule and the cleanup pair are not here** — they are owned by
  [../../AGENTS.md](../../AGENTS.md).

Verified at `5864b47a7d3fd77ec1d5f3691be75fafaafa5d0f` on 2026-12-05 · linux/amd64 · image
`sha256:9d7b0eeb20d803078356dfb14d4236a1cd78b8905aec776ec35415d75956e06f`. **That SHA is the commit the
recipe-vs-image block and the cold-build block above were run against — and it is not the commit the image
build ran at.** The build ran in a worktree at `72671dad1c32e13ae92610713094fd93b4c5343a` with the recipe edit
**uncommitted**, so no commit id ever saw the file that was built: its transcript stamps that HEAD, prints
`porcelain lines: 1`, and records the recipe's **content hash**
`75143bb0a9bbf2b81df2f177f7829d85b4b66bdfb39b86e0f69cee7763787e67`, which is byte-identical to blob
`c08310e3cb606486afbf8dba576128ed28f19c56` as later committed at `5864b47`. **Pair a recipe with an image by the
recipe's content hash. A commit id pairs them only when the transcript says the build ran at that commit** — and
the hashes, per pin, are in `team/epic/epic-1-ros2/artifacts/image-pins.md`, which also holds every dated
verification statement and measurement this page retired. **What this page still does not verify:** `run.sh`
(see the dev-container section — it breaks three rules as it stands); and the image build and the cold build
have **no witness other than their author's transcripts**. **Standing rule, not a note to one reviewer:**
whoever quotes a measured block from this page re-runs the instrument in their own tree and names their own tree
and image — a line here is evidence of one run, never permission to carry a number to another tree. **Nothing on
this page says anything about arm64**, including the Boost name the recipe now declares.

