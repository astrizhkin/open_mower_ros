# docker/

Everything in this directory is about **how the code gets put into a container and how a container is
started** — not about what the mower does.

There are two very different halves here and mixing them up is the usual way to get hurt.
`Dockerfile.proxy` (with `Dockerfile` and `Dockerfile.incremental`) is the **production** path: it is
what the Gitea Action builds into the runtime image that ships on a mower, and it is devops's to change.
`dev/` is the **development** harness: the ROS 2 dev image recipe (`dev/ros2/Dockerfile`), the ROS 1
dev notes, and the scripts that bring up a broker and a simulation container on a workstation. Nothing
under `dev/` is installed on a mower or appears in any shipped image layer.

Between them sit two shell scripts that describe the *branch* rather than an image:
`branch-check.sh`, the one entry point that verifies a branch, and `gen-colcon-ignore.sh`, which
derives the set of packages the build is allowed to see from the tree itself. Both are standing
instruments, not build steps of any image.

Commands, exit codes and what each one actually covers live in [AGENTS.md](AGENTS.md). The rules about
what a container may and may not do on this host — no host networking, no `--privileged`, no bind
mounts outside the workspace — are in `team/TEAM.md` §1.2 and are not repeated here.
