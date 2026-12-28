# config/ — the structured data this package ships (M3a, board task-164)

- `bridge.yaml` — the product graph's ONLY ROS↔gz pair table (PLAN-v2 D-3): five one-way
  GZ→ROS cloud rows, names = the vendored pin's DEFAULT gz sensor naming measured in
  `acceptance/T164/raw/09`. Clock/TF/odom are NOT rows and must never become rows without
  an owner decision (the M2 wall-time posture). `sensors.launch.py` renders rows into the
  pin-measured `parameter_bridge` CLI form.
- `nav2_local_costmap_gazebo.yaml` — the sanctioned gazebo-ONLY costmap overlay (D-7);
  load-order semantics and the hardware-unchanged guarantee are in the file's own header
  + `acceptance/T164/FINDINGS.md`.
- `mower_gazebo.rviz` — rviz preset SKELETON (TF + five D-3 clouds); full preset lands M5.

Zone/FOV/rate parameters live as pose_mirror PARAMETERS (`tof_width` … defaults = the §6
amendment 54×42/hfov 55°/near 0.05/far 9.0/10 Hz, ST DS14879 rev 9 as the class reference),
rendered from the `zone` launch arg; the measured at-pin deviations (derived vfov 44.08°,
is_dense correction) are recorded in `acceptance/T164/FINDINGS.md` §4b — not hidden here.
