# docker/ — agent guide

Image recipes and the container patterns this repository runs under the Docker guard.
`Dockerfile.proxy` is the **production** path and is devops-only; `dev/` is the development harness.
What the directory is, for a human: [README.md](README.md).

## The ignore-marker generator

The set of packages colcon is allowed to see is **derived from the tree**, never hand-typed: a stale
exclusion list makes colcon pick up a catkin manifest and die with something that reads like a package
bug.

```bash
./docker/gen-colcon-ignore.sh                # dry run — writes nothing
# exit 0. proving line, copied byte-for-byte out of the transcript, padding included:
# == kept (ament -> built by colcon):    8

./docker/gen-colcon-ignore.sh --apply        # MUTATES THE TREE: writes COLCON_IGNORE files and
                                             # removes stale ones from ported packages
```

**`--apply` changes files under `src/`.** Run it in a scratch copy of the tree unless you intend to
commit the result; a worktree you then build in is no longer the tree your evidence names.

## The container form

The form, not any particular command run inside it:

```bash
export WS=/home/andy/Projects/dsh/dsh-workspace/striga     # the docker-daemon view, TEAM.md §1.1
docker run --rm --platform linux/amd64 -v "$WS/wt-<id>":/ws <image-ref> \
  bash -lc 'cd /ws && uname -m'
# exit 0. proving line:
# x86_64
```

```bash
docker rm -f omqa-<task> ; docker network rm omqa-<net>    # the cleanup pair
# exit 0 each. proving line (the name is echoed back):
# omqa-204-keep
```

Three rules this page owns:

- **No image id is written into any document in this tree.** The image is an **argument** to the
  command. A floating multi-arch tag has resolved to arm64 on this host, so pass `--platform` on every
  single invocation and say which architecture your evidence describes.
- **The image's entrypoint sources `/opt/ros/jazzy/setup.bash` before it runs your command.** Override
  it — `--entrypoint sleep`, the long-lived-container pattern — and every later step must source the
  environment itself, or colcon is not runnable at all. `docker/branch-check.sh` recognises that case
  itself: when its build step exits **126 or above** it prints that this is an **environment fault,
  not a code fault**, and points at the sourcing rule. Name which kind of fault you are reporting.
- **`--env-file` does not strip quotes.** Re-declare the variable with `-e` after `--env-file`, where
  the last value wins. Never edit the owner's env file to make a run pass.

## What this page does not cover

- **The branch-verification invocation is not here.** It is one line and it is owned by the repository
  root, [../AGENTS.md](../AGENTS.md). This page owns the *form*; the runner is not repeated here.
- **The dev image build is not here.** It lives in
  [dev/ros2/AGENTS.md](dev/ros2/AGENTS.md), and rebuilding needs the coordinator's authorisation.
- **The launch-side instruments are not here.** `dep_crosscheck.py`, `expected_nodes.py`,
  `env_parity.py`, `ready_gate.py` live under `src/open_mower/launch/tools/` and are owned by
  [../src/open_mower/launch/AGENTS.md](../src/open_mower/launch/AGENTS.md).
- **The guard's rules are not here** — what a container may and may not do is `TEAM.md` §1.2. Nothing
  on this page works around it, and `docker exec` into a container you did not start through the guard
  is not available on this host: use `docker run --rm` plus a bind mount.

Verified at e84607731405f71ff57a713f0ee109cc851ac06e on 2026-12-03 · linux/amd64 · image
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc` — that SHA is the tree
every command above was run against: branch `task/204-agents-wave1`, cut from
`ros2_dev @ e4ece2516ffbb5a8a7c999f1700256947f0d9b0a`, and the diff between the two is markdown
only, so every instrument above is byte-identical at both. · evidence:
`team/epic/epic-1-ros2/artifacts/task-204/e846077-developer-agents-verify-2026-12-03.md`
