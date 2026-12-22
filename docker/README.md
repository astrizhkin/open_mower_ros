# docker/

Everything in this directory is about **how the code gets put into a container and how a container is
started** — not about what the mower does.

There are two very different halves here and mixing them up is the usual way to get hurt.
`Dockerfile.proxy` (with `Dockerfile` and `Dockerfile.incremental`) is the **production** path: it is
what the Gitea Action builds into the runtime image that ships on a mower, and it is devops's to change.
`Dockerfile.omdebug` is the **desktop twin** of `Dockerfile` — the same recipe through one `BASE_IMAGE`
swap plus one documented addendum (the regeneration and drift-diff commands live in `Dockerfile`'s
own header — do not hand-edit the twin). The name is the owner's branch-audit ruling of 2026-12-15
(board task-140: "it is an image built on same recipe as production headless but based on full-
desktop"); the image tag `omar-devopsbuild-omdebug` already matched the recipe name before the twin
took it — a happy coincidence worth knowing when reading older round records, whose rows keep the
former file name as history.
`dev/` is the **development** harness: the ROS 2 dev image recipe (`dev/Dockerfile`) and the dev
runbook (`dev/AGENTS.md`). The scripts that bring up a broker and a simulation container on a
workstation — and the dev-container starter `run.sh` — moved to `tools/` at the repository root per
the owner ruling of 2026-12-15 (board task-142); `mosquitto.dev.conf` stayed in `dev/`, and the
runbook for the scripts stayed with the recipe. Nothing under `dev/` is installed on a mower or
appears in any shipped image layer, and neither are those scripts wherever they run from.

Between them sits one shell script that describes the *branch* rather than an image:
`branch-check.sh`, the one entry point that verifies a branch. It is a standing
instrument, not a build step of any image. (Until 2026-12-15 a second stood beside it,
`gen-colcon-ignore.sh`, which derived the set of packages the build was allowed to see from the tree
itself; the owner ruling of that date — branch audit, board task-139 — retired it. The exclusion
duty it carried had shrunk to nil: zero catkin manifests and zero tracked `COLCON_IGNORE` markers
survived in the tree at retirement, and the recipe-side scoping of rosdep now comes from colcon's own
discovery, measured set-equal to the old list.)

| risk note (dated, owner-decision-attributed) | |
|---|---|
| **2026-12-15 — what retiring the generator gave up** (owner ruling, branch audit / board task-139) | The generator carried two standing protections that left with it: an **unknown-build-system tripwire** (a `package.xml` with no recognisable build system was *reported*, never silently passed) and a **stale-marker sweeper** (a `COLCON_IGNORE` left in a ported package was removed every run; `tools/package_state.py check` still hard-fails that conflict, so only half the sweeper is truly gone). With zero catkin manifests and zero tracked markers at retirement both were dead code. **The forward consequence, stated honestly: if ROS 1 (catkin) sources are ever imported into this tree again, nothing guards the build.** A catkin manifest reaching colcon configures and dies at `find_package(catkin)` — an error that reads like a package bug — and a fetched-but-unmarked gitlink is indexed by colcon and can even collide on a package name. The recipe guards and the runner's gitlink-precondition step still cover the gitlink case; nothing covers the plain "someone vendored a catkin package" case. That protection was a decision to give up, made by the owner on 2026-12-15, not an oversight of this change. |

Commands, exit codes and what each one actually covers live in [AGENTS.md](AGENTS.md). The rules about
what a container may and may not do on this host — no host networking, no `--privileged`, no bind
mounts outside the workspace — are in `team/TEAM.md` §1.2 and are not repeated here.
