"""Rotate the previous boot's heatmap outputs aside, before the writer starts (task-117).

WHO WRITES, AND WHERE — read from the source, not assumed. The heatmap recorder is not a launch
`ros2 bag record` leg and there is no `_heatmap` include to put anything in: the writer is the
`heatmap_generator` node itself, `src/lib/xbot_monitoring/src/heatmap_generator.cpp:72-84`, whose
`save()` calls `grid_map::GridMapRosConverter::saveToBag(gridMap, mapName + "_" + sensor_id +
".bag", "gridmap")`. Both launch hosts that can start that node (`open_mower.launch.py`,
`sim_mower_logic.launch.py`) gate it on `OM_HEATMAP_SENSOR_IDS`, so both are also the last place
that can act before it writes. The output name is RELATIVE, so it resolves against the writer's
CWD, and the product profiles set that CWD to the map home:
`striga-container-ros2/docker-compose.yaml:76` and `striga-container-ros2/bench/`
`docker-compose.bench.yaml` both set `working_dir: /data/ros`, which is the `ros_home` bind —
that is why a real machine carries `ros_home/map_om_height.bag`. Measured live, not inferred:
`team/epic/epic-1-ros2/acceptance/T117/raw/12-…` shows the node opening
`map_om_height.bag/map_om_height.bag_0.db3` with no leading path while the same boot writes
`autoload.geojson` into the mounted directory. So the scan below uses the launch process CWD,
which is the CWD the `Node` inherits (no `cwd=` is set on either host) — the same resolution rule
the defect uses, rather than a path this file invents.

WHY THE STALE OUTPUT HAS TO BE CLEARED, NOT LEFT ALONE. Jazzy's rosbag2 refuses an output that
already exists. Measured in the pinned production artifact:

    [heatmap_generator] Grid heatmap save exception for map sensor om_height: Bag directory
    already exists (map_om_height.bag), can't overwrite existing bag

and the string sits in `/opt/ros/jazzy/lib/librosbag2_cpp.so` (ros-jazzy-rosbag2-cpp 0.26.11),
one level below `grid_map_ros` 2.2.2, whose `saveToBag(gridMap, pathToBag, topic)`
(`grid_map_ros/GridMapRosConverter.hpp:293`) takes no overwrite flag — so the call site cannot ask
for era behaviour. The consequence on every boot over an existing `ros_home` is a frozen archive:
the node LOADS the old one (same boot: `Copying 3 layers from loaded heatmap map sensor
om_height`) and then cannot replace it, so the on-disk heatmap stays at whatever the very first
successful save wrote. The era had no such refusal: the same call at
`HW_0.1.X_FLAT:src/lib/xbot_monitoring/src/heatmap_generator.cpp:32` wrote with ROS 1 rosbag1, in
the mode that same file names at :48 (`bag.open(mapName + "_" + sensor_id + ".bag",
rosbag::bagmode::Write)`) — `Write` truncates, so the archive was replaced by every save. The
sibling case in the same port family is the session recorder
(`HW_0.1.X_FLAT:src/open_mower/launch/include/_record.launch:14`, era `rosbag record -o`, now
`include/_record.launch.py`), whose Jazzy refusal is recorded in
`acceptance/T116/raw/00-recorder-refusal.txt` and which `striga-container-ros2/bench/bench_up.sh`
already rotates by hand before starting the stack; this module is the same decision, moved in-tree
so the deployed profile gets it too.

The save is not a rare event, so this is not a once-a-season concern: `last_save` starts at
`kZeroSaveTime`, so the first sensor sample after the map geometry arrives already triggers a save
(`…/heatmap_generator.cpp:201-203`), and the refusures appear within seconds of boot.

WHAT THIS DOES NOT DO, STATED RATHER THAN LEFT IMPLIED. The node reads the same fixed name
(`load()` → `loadFromBag(mapName + "_" + sensor_id + ".bag", …)`), so rotating the previous
archive aside also removes the history the node would have loaded: after this rotation the
first boot's heatmap starts from empty and the log says
`Unable to load heatmap map sensor <id>`. The era kept both, because inside one process it read
first and truncated only at save time — and no launch action can sit between those two moments,
since both happen inside `heatmap_generator` (the read when `xbot_monitoring/map` arrives, the
write on the sensor sample). The era-faithful shape of this fix is therefore a save-side one
(write to a temporary archive, then rename over the fixed name) and it belongs to
`xbot_monitoring`, not to the launch tree. What the plumbing level can fix — and what the reported
defect is — is the freeze: the archive on disk stops being permanently stuck at the first boot.

And the granularity is measured, not assumed (`acceptance/T117/raw/28-…`): with this rotation in
place the FIRST save of a boot succeeds (`Opened database 'map_om_height.bag/…' for READ_WRITE`),
and the next save 600 s later refuses again with the same `Bag directory already exists` — because
the archive that save just created is now sitting at the fixed name. So the plumbing refreshes the
archive once per boot, where before it refreshed it once per machine lifetime, and the era's
per-save refresh inside one session is still the save-side change named above.

WHAT IS NEVER TOUCHED. Only entries whose name ends in `_<sensor>.bag` for a sensor id this launch
actually configured, in the launch CWD, and only when they are shaped like what the writer targets:
a directory (a rosbag2 archive, or a half-written/empty one — the storage layer refuses a
directory at that name either way, measured in `acceptance/T117/raw/27-writer-probe-dir-shape.txt`:
`Bag directory already exists (map_om_rssi.bag), can't overwrite existing bag`), or a single file
(the era rosbag1 shape an upgraded machine still carries — measured in
`acceptance/T117/raw/26-writer-probe-file-shape.txt`:
`Grid heatmap save exception for map sensor om_rssi: filesystem error: cannot create directories:
Not a directory [map_om_rssi.bag]`, so an upgraded machine never got a heatmap archive at all).
The CLI is not the probe for that last one: `ros2 bag record` accepts a file target where the
storage layer underneath `saveToBag` refuses one (`acceptance/T117/raw/18-output-name-shape-probe.txt`),
which is worth knowing before anyone re-derives this behaviour from the command line. Nothing else
in the map home is eligible: `map.geojson`, `autoload.geojson` and `checkpoint/` are never matched,
and nothing is deleted — every match is renamed to `<name>_prev_<UTC>` and left on disk for the
operator, the way `bench_up.sh` leaves `record_prev_<UTC>`. Re-running is safe: a rotated name
contains `_prev_`, so it can never match the `<anything>_<sensor>.bag` pattern again, and a run with
nothing stale says so in one line instead of being silent, because silence about what the recorder
did is the defect being fixed.
"""

import os
import sys
from datetime import datetime, timezone

# The infix a rotated archive carries. A name containing it is never a candidate, which is what
# makes a second (or tenth) run a no-op.
ROTATED_INFIX = "_prev_"


def parse_sensor_ids(sensor_ids_value):
    """The sensor ids the writer will use, parsed the way the writer parses them.

    `heatmap_generator.cpp` main() strips every space, splits on ',' and cuts each entry at the
    `=` of the optional `id=resolution` suffix; the archive name uses the part before the `=`.
    Parsing it differently here would scan for names nothing writes.
    """
    ids = []
    for entry in (sensor_ids_value or "").replace(" ", "").split(","):
        sensor_id = entry.split("=")[0]
        if sensor_id and sensor_id not in ids:
            ids.append(sensor_id)
    return ids


def _log(message):
    """One line on the launch process's own stream, with the prefix the launch tree already uses
    (`om_env.dump_audit`), so the rotation lands in the launch log next to the node's lines."""
    sys.stdout.write("[open_mower launch] heatmap archive: %s\n" % message)
    sys.stdout.flush()


def rotate_stale_heatmap_outputs(sensor_ids_value, directory=None):
    """Rename every stale heatmap output in `directory`. Returns [(old_name, new_name), …].

    `directory` defaults to the launch process CWD — the CWD the `Node` inherits and therefore the
    directory the node's relative output name resolves against. Pass it explicitly only to
    measure; the product call sites do not.
    """
    sensor_ids = parse_sensor_ids(sensor_ids_value)
    directory = os.getcwd() if directory is None else directory
    if not sensor_ids:
        _log("%s: no sensor ids configured, nothing to rotate" % directory)
        return []
    suffixes = ["_" + sensor_id + ".bag" for sensor_id in sensor_ids]
    rotated = []
    try:
        names = sorted(os.listdir(directory))
    except OSError as error:
        # Not fatal: the node can still run, and its own save failure is already its own log line.
        _log("%s: cannot scan (%s) — leaving the heatmap outputs alone" % (directory, error))
        return []
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    for name in names:
        if ROTATED_INFIX in name:
            continue
        matched = [s for s in suffixes if name.endswith(s) and len(name) > len(s)]
        if not matched:
            continue
        path = os.path.join(directory, name)
        if os.path.isdir(path):
            # Any directory at that name blocks the writer — an empty or half-written one as much
            # as a complete archive (measured: raw/27, an empty directory gives the same
            # "Bag directory already exists" refusal). The two kinds are logged apart so a reader
            # can tell a rotated archive from a rotated leftover.
            kind = ("rosbag2 archive" if os.path.exists(os.path.join(path, "metadata.yaml"))
                    else "directory with no rosbag2 metadata (empty or half-written)")
        elif os.path.isfile(path):
            kind = "single-file bag (era rosbag1 shape)"
        else:
            continue
        target = path + ROTATED_INFIX + stamp
        counter = 1
        while os.path.exists(target):
            target = path + ROTATED_INFIX + stamp + ".%d" % counter
            counter += 1
        try:
            os.rename(path, target)
        except OSError as error:
            _log("FAILED to rotate %s: %s" % (name, error))
            continue
        new_name = os.path.basename(target)
        rotated.append((name, new_name))
        _log("rotated stale %s: %s -> %s (kept on disk, not deleted)" % (kind, name, new_name))
    if not rotated:
        _log("%s: no stale heatmap output for sensors %s — nothing to rotate"
             % (directory, ", ".join(sensor_ids)))
    return rotated


def rotation_action(sensor_ids_value, directory=None):
    """The launch action the two hosts add immediately before the `heatmap_generator` Node.

    `OpaqueFunction` rather than `ExecuteProcess`, for two reasons that are the same reason: the
    rotation has to be finished before the writer starts, and an `ExecuteProcess` is spawned
    asynchronously, so it would race the node it is supposed to precede. The launch runtime
    visits the entities of a description in order and calls this function while visiting, so an
    action placed before the Node runs to completion first. It is also not a node and not a
    process, so `team/tools/launch/expected_nodes.py` — which reads the description statically and
    counts `Node` actions and `ExecuteProcess` actions — sees no change: the pinned node lists for
    this tree stay byte-identical through this fix.
    """
    from launch.actions import OpaqueFunction

    def _rotate(context):
        rotate_stale_heatmap_outputs(sensor_ids_value, directory)
        return []

    return OpaqueFunction(function=_rotate)
