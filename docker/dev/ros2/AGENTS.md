# docker/dev/ros2/ — agent guide

The ROS 2 dev image: its recipe (`Dockerfile`), and the long-lived dev container started by `run.sh`.
What the image is for and why the distro is a build argument: [README.md](README.md).

**Every command on this page is amd64 unless it says otherwise.** Day-to-day work on this host is
native x86_64; **arm64 is verified by a dispatched Gitea Action run by devops, or on hardware — never by
an emulated build here.** The README's build and run examples are arm64-framed and predate that
decision; they describe the Pi, not this host.

## The image build — named, and **not verified**

```bash
# run this one from the REPOSITORY ROOT, not from this directory:
DOCKER_BUILDKIT=0 docker build --platform linux/amd64 --build-arg ROS2_DISTRO=jazzy \
  -t <local-tag> docker/dev/ros2
# the context is this directory, named from the repository root. Standing in this directory the same
# build is `docker build … .` — but the command above is written the way every other command on this
# branch is written, from the root, so the two do not disagree about where you are standing.
```

**No exit code and no proving line are given, because this command was not run.** It was not run on
2026-12-03 by `task-204`, for three reasons: an image build needs the coordinator's authorisation; it
costs ~1.2 GB on a host at 97 % with ~3.7 G free; and today's apt index may resolve newer
`1.3.14-1noble.<date>` builds, so a rebuild would confirm a **different package set** than the image
every role is pinned to (`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc`).
**Treat the block above as a pointer to the recipe, not as a command known to work.**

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
   ASSERTED  every declared package is installed in the image: 14 of 14 found, 0 missing
```

transcript: `raw/03-gates-e4ece25-dev-204-2026-12-03.log` — the same line is in the runner's own step
5, `raw/02-branch-check-e4ece25-dev-204-2026-12-03.log`.

That is the only verified statement on this page, and it is a statement about **this** recipe and
**this** image, not about any other image carrying the same tag.

## What this page does not cover

- **It does not verify the image.** Nothing here proves the pinned image still exists, still builds, or
  matches the tag `striga-ros2-dev:jazzy-amd64`; it proves only that the recipe's declared packages are
  installed in the image that was inspected.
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

