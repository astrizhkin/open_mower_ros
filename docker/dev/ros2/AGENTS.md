# docker/dev/ros2/ — agent guide

The ROS 2 dev image: its recipe (`Dockerfile`), and the dev-container shape. `run.sh` starts a long-lived
container that this host will not drive — the runnable shape and why the old one fails are in
[README.md](README.md), "Run — the container form belongs to `docker/AGENTS.md`".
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
# exit 0. proving line, copied from the transcript (measured 2026-12-06, image a41bcaf095f5…):
# Successfully built a41bcaf095f5
# transcript: team/epic/epic-1-ros2/artifacts/task-284/raw/10-image-build-284-devops-2026-12-06.log
# the tag `striga-ros2-dev:jazzy-amd64` moved onto that id on 2026-12-06; the id it pointed at
# (9d7b0eeb20d8…) is still present, untagged, and is the image several earlier claims were made
# in. Every pin field — id, recipe blob and content hash, size, deb count, fingerprint — is in
# team/epic/epic-1-ros2/artifacts/image-pins.md. **Pin by id.**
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
# exit 0. proving line, copied from the transcript (measured 2026-12-06, COLD build, image a41bcaf095f5…):
# Summary: 17 packages finished [6min 50s]
#   3 packages had stderr output: mower_logic slic3r_wrapper xbot_monitoring
# transcript: team/epic/epic-1-ros2/artifacts/task-284/raw/16-cold-build-green-page-command-new-pin-284-devops-2026-12-06.log
# the same command, cold, in the image this one replaced (9d7b0eeb20d8…) is RED on the same tree — see the
# next section — and the branch-verification runner over a tree on this line passes end to end (one current
# result: 2026-12-09, COLD, dev image sha256:083bd87e1a35…, chain now 12 steps):
# `BRANCH CHECK PASSED: 12 steps, every one exit 0.`
# (team/epic/epic-1-ros2/acceptance/T66/raw/06-branch-check-cold-tip-29e98cdb-t66-dev-2026-12-09.log;
#  the superseded 2026-12-06 11-step run stays at team/epic/epic-1-ros2/artifacts/task-284/raw/13-…)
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
from this repository**: it is a build-time step. Two consequences this page used to state wrongly,
both corrected: a tree-clean proof must **expect** the marker once the runner has run — `git status
--porcelain` prints exactly one dirty line ` M src/lib/Slic3r`, which is the marker, not an edit —
and the marker **is** created by the runner: its gitlink step (step 8) creates it as part of the
population precondition (task-273). The standalone ignore generator this page used to point at is
gone — retired 2026-12-15 by owner ruling (board task-139) — and it never wrote inside a submodule
anyway; the `docker/Dockerfile*` recipes create their own in the stage that fetches.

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

## The dev container — `run.sh`, named, and **not runnable on this host**

```bash
bash docker/dev/ros2/run.sh jazzy         # NOT runnable as it stands — the shape to run is in README.md
```

**No exit code and no proving line, because running it as it stands breaks rules on this host** (board
`task-205` carries the fix). Four of its lines are the reason: a `docker rm -f omdev2` that clears a
container by a **shared** name another session may own; `--platform linux/arm64` on an amd64 host; a
bind-mount of the **shared** checkout read-write into a container running as root, which leaves root-owned
artefacts in a tree someone else is building in; and a final `docker exec`.

**The exec half, measured 2026-12-06, because whoever fixes the script needs the wording right:** a
container this session did **not** start through the guard is refused by name —
`docker-guard: container omdebug was not created through this guard`, exit **1** — while for a long-lived
container this session **had** started through the guard, the first `docker exec` exited **1** with
`read unix @->/run/guard/guard.sock: read: connection reset by peer` and the retry on the same container
answered `x86_64` (`team/epic/epic-1-ros2/artifacts/task-290/raw/02-…`, `03-…`, `05-exec-attempt-1.txt`,
`05-exec-attempt-2.txt`). So "the guard denies `docker exec`" is exact for someone else's container and
only intermittently true for your own. Either way, a script whose last step is an exec ends on a step that
can fail for a reason outside the script; the shape with no such step is in
[README.md](README.md), and that shape — `docker run --rm --platform linux/amd64`, own worktree mounted,
image by id as an argument — is what this session's probes were run with (`…/task-290/raw/06-…`, `07-…`,
`11-…`, all exit 0). **The README no longer prints the long-lived shape at all**, so do not go looking for
a green to compare against; run the probe block and take your own exit code.
What the script is *for* is still true and still worth copying: it sets `ROS_DOMAIN_ID` and
`ROS_AUTOMATIC_DISCOVERY_RANGE` and **prints them**, because a graph that shares a DDS domain with
someone else's looks exactly like one that does not.

## What this page does cover, read-only

The recipe in this directory and the image it produced are checked against each other by the instrument
owned by [../../../tools/AGENTS.md](../../../tools/AGENTS.md), in the container's own mode — the form the
branch-verification runner uses, which prints an architecture and a fingerprint of the installed set
because a container cannot read its own image id. **One current result, and it is the one that matches
this page's tree.** Measured 2026-12-06 at the SHA in the footer, in image
`sha256:a41bcaf095f5ebf4c576500c37d2a44a4c77a59c331db1c4c66a4a4a70cfa5fd`, exit 0, copied from the run:

```
   installed-set fingerprint: sha256:cfeb4d93b13b211d2a23e22a4e3114cafd017731b4924f69d56bd931306524fa
   ASSERTED  every declared package is installed in the image: 30 of 30 found, 0 missing
   counts — recipe: 30 declared | image: 1095 installed | missing: 0 | undeclared: 1065
```

transcript: `team/epic/epic-1-ros2/artifacts/task-284/raw/12-recipe-check-self-mode-new-pin-a41bcaf095f5-284-devops-2026-12-06.log`,
re-run to the same verdict against the comment-corrected tip in
`…/task-284/raw/15-recipe-comment-correction-284-devops-2026-12-06.log`.
**The same recipe, run in self mode inside the image this one replaced (`9d7b0eeb20d8…`), exits 1** — the two
lines that make the green above a gate, byte-exact from
`…/task-284/raw/11-recipe-check-self-mode-old-pin-9d7b0eeb20d8-284-devops-2026-12-06.log`, five leading spaces
included (the instrument's own family line below them reads `family libpaho-: declared 2, installed 0, undeclared 0`):

```
     MISSING FROM THE IMAGE: libpaho-mqtt-dev
     MISSING FROM THE IMAGE: libpaho-mqttpp-dev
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
reported, never asserted. So a green step 6 is not a statement that the image can
start the graph; the graph-side check is `dep_crosscheck`, which reads manifests and launch trees, not
the image.

## CAN bus integration tests — vcan on the host, and what a container can do

The recipe in this directory declares `can-utils` (candump/cansend/cangen) and `socat` (PTY
relays) because the integration-test emitters for the CAN-adjacent nodes need them (researcher
flag F-3). The tools are the image's half; **the link is the host's**. Two facts decide everything
else, and both were measured on this host on 2026-12-08 (transcripts:
`team/epic/epic-1-ros2/artifacts/task-D6-dev-vcan/raw/20-vcan-netadmin-devops-2026-12-08.log`
and `…/21-vcan-nocap-contrast-devops-2026-12-08.log`):

- **The host kernel autoloads `vcan` on demand.** No CAN-family module is loaded at rest —
  `/proc/modules` is the kernel's own view and is not namespaced, and it lists none — yet
  `ip link add dev vcan0 type vcan` inside a container exited **0** (`link/can`, mtu 72): the
  kernel loaded the module itself when the link type was first requested. "No modules loaded" is
  not "no vcan support"; the on-demand test is the measurement that answers.
- **A container needs `--cap-add NET_ADMIN` to create the link, and `ip` (iproute2) to ask.**
  With the cap the add exits 0; without it the same command answers `RTNETLINK answers: Operation
  not permitted` and exits **2**. The recipe does **not** declare iproute2 (measured: no `ip` in
  the image), so a test that creates a link inside the container installs it at test time
  (`apt-get install iproute2`) — or the link is created on the host and shared in. The guard on
  this host allows `--cap-add NET_ADMIN` (measured, not assumed).

The host-side recipe — robot host or CI host, as root. A container cannot do any of it: no
`/lib/modules`, no `CAP_SYS_MODULE`, no kmod tools (all measured):

```bash
modinfo vcan                            # the module must exist on the host; if it does not, that
                                        # is a host-admin fact and no container change fixes it
ip link add dev vcan0 type vcan         # exit 0
ip link set up vcan0                    # exit 0
candump vcan0 &                         # then the pair that proves the link both ways:
cansend vcan0 123#DEADBEEF
```

Persisting the link across reboots is a host-admin decision (module-load + link-creation hooks);
nothing here prescribes it, and no recipe line can do it.

The container shapes:

| shape | flags | what it is for |
|---|---|---|
| container-local vcan | `--cap-add NET_ADMIN`, no `--net=host` | emitter + listener in one container; the link dies with the container and is invisible to the host and to other containers — measured working on this host |
| host vcan shared in | `--net=host` (add `--cap-add NET_ADMIN` only if the container itself creates links) | a link created by the host recipe above, seen by host processes and containers alike |

`--net=host` puts the container on the host's network stack, so a vcan0 the host created is simply
there and `candump`/`cansend` inside the container talk on it. Without it a container has its own
network namespace: the host's vcan0 is invisible, and a vcan0 the container creates stays inside.

What this section does not claim: nothing here was measured on arm64, and nothing here exercises a
CAN controller — vcan is a virtual link with no controller behind it, which is exactly what the
emitters need and exactly what it is not.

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

Verified at `461b447f9319790e0b05438e91c561a331a4c3d6` on 2026-12-06 · linux/amd64 · image
`sha256:a41bcaf095f5ebf4c576500c37d2a44a4c77a59c331db1c4c66a4a4a70cfa5fd`. **That SHA is the commit the
recipe-vs-image and cold-build blocks above were run against — it is not the commit that carries this page, and
a page cannot stamp its own commit. The commit that carries this page changes markdown only: the recipe blob at
it is `70e8cbfe04d61e097caa88a34ffa0520b42a23c1`, byte-identical to the one at the measured SHA.** The image
build ran earlier still, at **`5589678b318823ac54081c96430046002867d33e`**, in a clean worktree
(`porcelain_lines=0`), so on this pin the commit id *does* witness the file that was built: recipe blob
`8761e6d4e934476d08d2b11a3677bc4f2f790487`, content sha256
`49974ee7711b94d68a68dc6340bd0b20e0ebfc0269b8c6ee9e684c587ea89da4`. `461b447` differs from `5589678` in
comment and blank lines only — **the recipe's non-comment, non-blank lines are byte-identical at both, sha256
`76271e38a201e89bf9cdb2b40f227bd555cc0ac50f61792db25f2ef4b23f2de1`, `diff` empty** — which is why the image was
not rebuilt for a comment, and why the check was re-run against the tip instead. **Pair a recipe with an image
by the recipe's content hash; a commit id pairs them only when the transcript says the build ran at that
commit.** Every pin field, the superseded pin (`9d7b0eeb20d8…`, kept and untagged), the developer's
hand-derived image, and every block this page has retired live in
`team/epic/epic-1-ros2/artifacts/image-pins.md`. **What this page still does not verify:** `run.sh` (see the
dev-container section — the four lines named there are why it cannot run here); and the image build, the cold build and the
recipe check above have **no witness other than their author's transcripts** — the recipe check is the one
part a reader can re-run in minutes, and should. **Standing rule, not a note to one reviewer:** whoever quotes
a measured block from this page re-runs the instrument in their own tree and names their own tree and image —
a line here is evidence of one run, never permission to carry a number to another tree. **Nothing on this page
says anything about arm64**, including the two Paho names this recipe now declares.

