# `params/deployed/` — the ROS 2 form of the deployed parameter files

**What this directory is.** The owner's env file sets `OM_EXT_COMMS_PARAMS=comms_params.yaml`
and `OM_EXT_LOCALIZATION=localization.yaml` (`striga.env:78,83`), and the ROS 2 launch tree
honours them exactly as ROS 1 did: it passes `$PARAMS_PATH/<file>` to the node as
`--params-file`. On a machine, `PARAMS_PATH` is `~/mower_params/` — **data that lives on the
robot, not in this repo.** Those deployed files are ROS 1-shaped (keys at the top level), and
the ROS 2 parameter parser refuses them at node startup:
`Cannot have a value before ros__parameters at line 6` (comms) / `line 8` (localization) —
both ported nodes die with exit code −6 (reproduced 2026-12-03, task-149,
`team/epic/epic-1-ros2/artifacts/task-149/`).

**The decision, stated plainly.** The launch tree is **right**: it honours the `OM_EXT_*`
environment contract, the env-parity checker counts those names, and a launch-time shim that
re-wrapped ROS 1-shaped files on the fly is exactly the ROS 1 compatibility this epic forbids
(plan §4b.2, "There is no shim"). **The deployed parameter files on machines in the field must
change.** That is a change to data on the robots, not a file in a repo — deploying it is the
owner's decision (board task-147), and no edit to this repo fixes a machine. This directory is
the **source for that change**, not the change itself.

**The exact field change (per machine).** For each file an `OM_EXT_*` hook points at under
`~/mower_params/`, wrap its contents under a node selector and `ros__parameters:`, changing no
key, value, or comment — the form used by the two files here and by
`params/hardware_specific/STRIGA/comms_params.yaml` since M2.3:

```yaml
/**:
  ros__parameters:
    <the machine's existing keys, unchanged>
```

The two files here were generated mechanically from this host's deployed copies
(`striga-container/mower_params/`, mounted read-only, never written) with the source sha256
recorded in each file header. They carry **this machine's** values — including per-machine
calibration (`accel_bias_*`) and serial/ESC wiring. Another machine must wrap **its own** file
in place; copying these files onto a different machine would overwrite that machine's
calibration.

**Not a drop-in — measured.** The in-tree `hardware_specific/STRIGA/comms_params.yaml` is
*not* a substitute for a machine's deployed `comms_params.yaml`: the values differ (deployed
`imu_accel_axes: "+y+x-z"` vs in-tree `"-x-z-y"`, and the in-tree file carries extra
`mower_xesc` fields). Deploying the in-tree file in place of a machine's file would change the
machine's behaviour. Only the wrapper may change.

**What is deliberately not here.** The other deployed files (`gps_params.yaml`,
`gps_params_reach.yaml`, `hoverboard.yaml`, `gamepads/xbox_bt.yaml`) and the 24 unwrapped
`.yaml` files under `params/` are **not** converted: each belongs to a node that is not built
on this branch, and a parameter file is only proven by the node that reads it
(the same reasoning `_hoverboard4x4.launch.py` states for its own files). Converting them
blind would ship unproven data to field machines.

**The env file is not part of this fix.** The hooks stay as shipped; only the files they point
at change form.
