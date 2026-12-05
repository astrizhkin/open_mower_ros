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
# exit 0. proving line, copied from the transcript:
# Successfully built fafec8ff5400
# transcript: team/epic/epic-1-ros2/artifacts/task-258/raw/image-build-task-258-devops-2026-12-04.log
```

**`DOCKER_BUILDKIT=0` is not a preference:** the guard denies BuildKit's container driver.
**`--platform linux/amd64` is not a preference either:** this host also holds an arm64 image under a
sibling tag, and the base image is multi-arch, so an unqualified build resolves an architecture
nobody chose. **Nothing built here says anything about arm64** — the arm64 apt index has never been
checked for the packages this recipe declares.

**A rebuild confirms the package set the *current* index offers, not the set a previously pinned
image carries.** The candidate strings in the recipe's comments are dated for exactly that reason:
pin an image by id, and re-read the candidates before quoting a version.

**Cost, measured, because the host runs near full:** the image built at the SHA in the footer is
**2.33 GB** where the image it replaced was **1.23 GB**, and the apt layer is ~1.2 GB, so **any edit to the
install step re-creates the whole layer**. **A build that fails on disk looks exactly like a build that fails on
the recipe — check free space before believing either.** *(Host free space is not quoted here on purpose: it is
not a property of this repository, and a number copied into a page goes false the same hour it is written.)*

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

The recipe in this directory and the image it produced were checked against each other by the
instrument owned by [../../../tools/AGENTS.md](../../../tools/AGENTS.md) — run in the container's own
mode, which is what the runner uses. At the SHA below it reported, verbatim:

```
   ASSERTED  every declared package is installed in the image: all declared names found, 0 missing
# the count is the check's output, not a fact to copy into this page — run it and read the number
```

transcript: `raw/03-gates-e4ece25-dev-204-2026-12-03.log` — the same line is in the runner's own step
5, `raw/02-branch-check-e4ece25-dev-204-2026-12-03.log`. **That line belongs to the 14-package recipe
and the image built from it**; the recipe grew, and the same instrument at the footer image
(`fafec8ff5400`, measured 2026-12-04 — kept as history, not the current line) reported:

```
   ASSERTED  every declared package is installed in the image: 26 of 26 found, 0 missing
   counts — recipe: 26 declared | image: 1046 installed | missing: 0 | undeclared: 1020
```

transcript: `team/epic/epic-1-ros2/artifacts/task-258/raw/recipe-check-AFTER-self-mode-new-image-devops-2026-12-04.log`
(exit 0), with the same numbers from the host side in
`…/recipe-check-AFTER-host-mode-new-image-devops-2026-12-04.log`.

The recipe grew again — it now declares `ros-jazzy-controller-manager` — and the same instrument, in
its own container's mode, at `ros2_dev @ 5144bc579b27` in image
`sha256:adfb93c00231fb256b8cda39b67053305add89a7615afc544d01cd376e842606` reported (measured
2026-12-05):

```
   ASSERTED  every declared package is installed in the image: 27 of 27 found, 0 missing
   counts — recipe: 27 declared | image: 1088 installed | missing: 0 | undeclared: 1061
```

transcript: `team/epic/epic-1-ros2/artifacts/task-267/raw/01-before-instrument-runs-267-dev-2026-12-05.log`
(exit 0; installed-set fingerprint `sha256:2f94336362615d5bafe89d5227a45a31ab3709268b81855a83cc9ff8e0ed5811`).
**Each block above names the recipe size and the image it was measured against — quote the block whose
tree and image match yours, never a bare count.**

**What that check cannot see, stated where the check is quoted:** it asserts **declared ⊆ installed**.
A package the launch graph needs that no recipe line declares is invisible to it by construction, and
the reverse direction (the `undeclared:` count printed beside each block above — the base image plus
apt's closure) is reported, never asserted. So a green step 5 is not a statement that the image can
start the graph; the graph-side check is `dep_crosscheck`, which reads manifests and launch trees, not
the image.

## What this page does not cover

- **It does not verify any image except the one it names.** The build command above is verified at the
  footer SHA against the footer image id; nothing here proves that a tag — including
  `striga-ros2-dev:jazzy-amd64` — still resolves to that image. **Pin by id.**
- **It does not cover the production image path at all** — `docker/Dockerfile.proxy` is built by Gitea
  Actions on an arm64 runner and is devops's (rule 16).
- **It says nothing about arm64 packaging.** The arm64 apt index has never been checked for the nav2
  planner debs; nobody may claim arm64 until it is.
- **The container form, the entrypoint rule and the cleanup pair are not here** — they are owned by
  [../../AGENTS.md](../../AGENTS.md).

Verified at e84607731405f71ff57a713f0ee109cc851ac06e on 2026-12-03 · linux/amd64 · image
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc` — that SHA is the tree
every command above was run against: branch `task/204-agents-wave1`, cut from
`ros2_dev @ e4ece2516ffbb5a8a7c999f1700256947f0d9b0a`, and the diff between the two is markdown
only, so every instrument above is byte-identical at both. · evidence:
`team/epic/epic-1-ros2/artifacts/task-204/e846077-developer-agents-verify-2026-12-03.md`
Corrected at 1c00501982c0871459d106c60fe6a95d1b8c4b7b on 2026-12-03 (build-context wording); **nothing on this page was re-run there, and nothing on it has an independent witness** — the build stays unverified by the coordinator's ruling and `run.sh` is task-205. The one verified quote above was re-checked by QA (`team/epic/epic-1-ros2/acceptance/task-213/run.md`, at `e3f4ddb`); the commands were not. Evidence: `team/epic/epic-1-ros2/artifacts/task-212/1c00501-cold-reader-reverify-2026-12-03.md`.
Re-verified at the recipe commits on this branch, 2026-12-05 UTC · linux/amd64 · image
`sha256:fafec8ff540080c5c053bc6a887e545e6306d5c7700538c801a926a200a1f691` (2.33 GB, 1046 debs, 241
`ros-jazzy`) — the build block and the recipe-vs-image block above were both run against that image at
that tree, and both exited 0. **Not re-run by anyone but their author**, and `run.sh` is still
unverified. Evidence: `team/epic/epic-1-ros2/artifacts/task-258/`.

