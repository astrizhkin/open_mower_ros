# docker/ — agent guide

Image recipes and the container patterns this repository runs under the Docker guard.
`Dockerfile.proxy` is the **production** path and is devops-only; `dev/` is the development harness.
What the directory is, for a human: [README.md](README.md).

## Where the commands run

**The repository root is `/ws` inside the container, and the image's shell starts at `/`.** The
generator is invoked by a **relative** path, so without `cd /ws` it exits **127** — and the
instruments on the other pages exit **2**, their own *"could not ask"* code, for the same
non-defect. The runner script is the one file here that cds itself (`docker/branch-check.sh:68`), so
it is cwd-safe from anywhere.

## The ignore-marker generator

The set of packages colcon is allowed to see is **derived from the tree**, never hand-typed: a stale
exclusion list makes colcon pick up a catkin manifest and die with something that reads like a package
bug.

```bash
cd /ws                                     # the image's shell starts at /
./docker/gen-colcon-ignore.sh              # dry run — writes nothing
# exit 0. proving line, copied byte-for-byte out of the transcript, padding included:
# == kept (ament -> built by colcon):    8
# transcript: raw/03-gates-e4ece25-dev-204-2026-12-03.log

./docker/gen-colcon-ignore.sh --apply      # MUTATES THE TREE: writes COLCON_IGNORE files and
                                           # removes stale ones from ported packages
# exit 0. proving line:
# APPLIED: 21 COLCON_IGNORE files written, stale markers removed from 8 ported packages
# transcript: raw/00-gen-colcon-ignore-apply-e4ece25-dev-204-2026-12-03.log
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
# transcript: raw/08-container-form-e4ece25-dev-204-2026-12-03.log
```

```bash
docker rm -f omqa-<task> ; docker network rm omqa-<net>    # the cleanup pair
# exit 0 each. Each command echoes back the name it removed, so the proving line is the FORM —
# your own name on that line and nothing else — not my instance. This run's instance, byte-for-byte:
# omqa-204-keep
# transcript: raw/08-container-form-e4ece25-dev-204-2026-12-03.log
# the check that the pair worked is the empty result of:
#   docker ps -a --filter name=omqa-<task> --format '{{.Names}}'
#   docker network ls --filter name=omqa-<task> --format '{{.Name}}'
```

Four rules this page owns:

- **No image id is hard-coded into a command line.** The image is an **argument** to the command, so a
  page can tell you what to run without freezing a build into it. **The id does appear in this tree —
  in the `Verified at:` provenance footers of these pages and in the READMEs, including this page's
  own footer.** That is where it belongs: a footer names the image a measurement was taken against, and
  it is not something to copy into a command. Do not read a pinned id in a footer as permission to pin
  one in a script. A floating multi-arch tag has resolved to arm64 on this host, so pass `--platform`
  on every single invocation and say which architecture your evidence describes.
- **The image's entrypoint sources `/opt/ros/jazzy/setup.bash` before it runs your command.** Override
  it — `--entrypoint sleep`, the long-lived-container pattern — and every later step must source the
  environment itself. `docker/branch-check.sh` recognises one shape of that failure: when its build
  step exits **126 or above** it prints that this is an **environment fault, not a code fault**, and
  points at the sourcing rule. **But ≥126 is not the only shape, and the code alone will not save
  you.** Measured in this image with `--entrypoint bash` and nothing sourced: in a real tree the build
  dies on `ament_cmake` and prints `Summary: 0 packages finished` with exit **1**; in a tree with no
  packages at all it prints the same `Summary: 0 packages finished` with exit **0**. Same summary,
  three different codes (0, 1, ≥126) depending on how the environment failed. **Read the count, then
  name which kind of fault you are reporting.**
- **`--env-file` does not strip quotes.** Re-declare the variable with `-e` after `--env-file`, where
  the last value wins. Never edit the owner's env file to make a run pass.
- **Owner-owned data mounts are read-only.** The only owner-owned directory any harness in this tree
  bind-mounts is `striga-container/mower_params/`, and it is mounted `:ro`: every consumer of
  `PARAMS_PATH` is a reader (`rosparam command="load"` / `--params-file`), and the deployed-params
  freshness gate (runner step 9) only means something if no harness can write the files it compares.
  `ros_home/` fixtures are copied in with `docker cp`, never mounted; `ROS_HOME` / `RECORDINGS_PATH`
  stay inside the container. `sim-up.sh` carried that mount read-write from the ROS 1 era until
  task-247 made it `:ro` — if you add a mount of any owner-owned path, it is `:ro` unless you can name
  the code that writes there, and then the mount needs a comment naming that writer.

## What this page does not cover

- **The branch-verification invocation is not here.** It is one line and it is owned by the repository
  root, [../AGENTS.md](../AGENTS.md). This page owns the *form*; the runner is not repeated here.
- **The dev image build is not here.** It lives in
  [dev/ros2/AGENTS.md](dev/ros2/AGENTS.md), and rebuilding needs the coordinator's authorisation.
- **The launch-side instruments are not here.** `dep_crosscheck.py` and `deployed_params_check.py` live
  under `src/open_mower/launch/tools/` and are owned by
  [../src/open_mower/launch/AGENTS.md](../src/open_mower/launch/AGENTS.md); the instruments that read
  the live graph (`expected_nodes.py`, `env_parity.py`, `ready_gate.py`) are not in this repository at
  all — they live in the harness area at `team/tools/launch/` (task-256, `TEAM.md` §5 rule 19).
- **The guard's rules are not here** — what a container may and may not do is `TEAM.md` §1.2. Nothing
  on this page works around it, and `docker exec` into a container you did not start through the guard
  is not available on this host: use `docker run --rm` plus a bind mount.

Verified at e84607731405f71ff57a713f0ee109cc851ac06e on 2026-12-03 · linux/amd64 · image
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc` — that SHA is the tree
every command above was run against: branch `task/204-agents-wave1`, cut from
`ros2_dev @ e4ece2516ffbb5a8a7c999f1700256947f0d9b0a`, and the diff between the two is markdown
only, so every instrument above is byte-identical at both. · evidence:
`team/epic/epic-1-ros2/artifacts/task-204/e846077-developer-agents-verify-2026-12-03.md`
Re-verified cold from the page text alone at 1c00501982c0871459d106c60fe6a95d1b8c4b7b on 2026-12-03: the generator block was extracted and run in a fresh container starting at `/`, with no `cd` added by hand — exit 0, proving line matched byte-for-byte. `--apply` was not re-run in **my** pass (it mutates; proven in a scratch copy at the first SHA) — but QA's pass ran it in its own scratch copy and matched the `APPLIED:` line, so that line has an independent witness. **Who ran it: me, this page's author.** The independent pass is QA's — `team/epic/epic-1-ros2/acceptance/task-213/run.md` (session `qa-213`, 2026-12-03) ran the pages' own blocks verbatim at `task/204-agents-wave1 @ e3f4ddb`, in its own scratch copies, and reported 15 non-build command lines all exit 0 and 29 quoted output lines with 0 unmatched. That pass, not mine, is what the non-build claims on these pages rest on: a command verified only by the person who wrote the sentence about it is not verified. Evidence: `team/epic/epic-1-ros2/artifacts/task-212/1c00501-cold-reader-reverify-2026-12-03.md`.

