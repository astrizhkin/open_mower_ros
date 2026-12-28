"""`mower_gazebo`'s gazebo-ON entry (M1 placeholder board task-158; M2 fills it, board
task-160 / PLAN-v2 §1 M2).

WHAT THIS FILE IS IN M2: the include target the product graph's `gazebo` posture resolves
(the include sits inside an OpaqueFunction in `open_mower.launch.py` and is only ever
reached with `gazebo:=true` AND `OM_HW_SIMULATION` true — the hardware-profile refusal
`gazebo-on-hardware-profile` fires in the parent before this file runs). M2 starts, in
order:

  1. the gz SERVER (`gz sim -s -r`, headless-rendering doctrine per docker/AGENTS.md;
     the gui arg attaches a client instead, still non-default), on the packaged world;
  2. the pose_mirror node — which also OWNS the model spawn (plan §2 step 3 makes the
     node wait for a valid pose and apply T_world_model = T_world_map × T_map_base_link
     AT SPAWN; a separate `ros_gz_sim create` node cannot do that, so the UserCommands
     create request lives inside pose_mirror — deviation recorded in FINDINGS §6; the
     M1 spawn root-cause lesson — a gz model needs an <inertial> — is carried by
     models/mower.sdf.in).

What M2 does NOT start, deliberately (plan §2 step 5 "Keep Gazebo from publishing robot
TF, odometry or /clock into ROS" + PLAN-v2 §1 M2 "ROS wall time kept"): NO bridge of any
kind — no clock bridge, no TF, no odom, no sensor topics. The clock posture is a
MEASURED decision recorded in acceptance/T158 §7 (U-6: gz publishes a gz-transport
/clock; nothing joins the two sides; the tree runs wall time at RTF≈0.75).

M3a (board task-164) adds, all gazebo-ON-only: per-sensor gz depth-camera blocks
injected by pose_mirror at the tof_0..4 mounts (`sensors` + `zone` args below), the
one-way GZ->ROS cloud bridge (table `config/bridge.yaml`, D-3 — clock/odom/TF still
never bridged), and the `tof_cloud_adapter` (D-4: frame rewrite to `tof_<i>`, topic
rename to `/mower/tof_<i>/points`, §2.6 re-stamping). The `rviz` toggle stays an
operator convenience (preset skeleton `config/mower_gazebo.rviz`; full preset M5).

task-168 FILLS the `gui` slot (owner order 2026-12-28 verbatim: 'in gazebo:=true start also
a gazebo sim with args: gz sim -v4 --render-engine-gui ogre'): `gui:=true` starts the GUI
client with the owner's args EXACT — the pre-168 `gz sim -g` form dies (see the block at
`gui_client`). The `-v` LEVEL rides the `OM_GZ_GUI_V` knob (default 4 = the owner's
posture); the render engine is NOT a knob — ogre-v1 is the only window engine proven to
render on this GPU-less host (GUI-VIEWING Kit D, owner-confirmed; ogre2 stays black). The
client needs DISPLAY+X11: headless it dies with one launch ERROR line and the graph is
untouched (X-dependency law, measured acceptance/T168).

Standalone use (plan §1: "ros2 launch mower_gazebo sensors.launch.py in the same sourced
container") keeps the M1 posture: the hardware-profile guard lives in the product launch
(`open_mower.launch.py`), the single-comparison-point decision from task-158; running
this file alone against a HARDWARE profile is operator error the plan documents, not a
second guard to duplicate here.
"""

import os
import sys

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def _bridge_map_args(bridge_yaml_path, world_name, model_name, mounts):
    """Render config/bridge.yaml rows into the measured-at-pin parameter_bridge CLI
    form `gz_topic@ros_type[gz_type` (one-way GZ->ROS; the bracket-only spelling IS the
    GZ_TO_ROS direction — T155 raw/41, five-sensor form acceptance/T164 raw/09). Names
    stay gz-derived on the ROS side: renaming is the adapter's contract (D-4)."""
    with open(bridge_yaml_path, "r", encoding="utf-8") as handle:
        table = yaml.safe_load(handle)
    args = []
    for row in table["gz_to_ros"]:
        for i in mounts:
            gz_topic = row["gz_topic"].format(world=world_name, model=model_name, i=i)
            args.append("%s@%s[%s" % (gz_topic, row["ros_type"], row["gz_type"]))
    return args


def _gui_v_level():
    """task-168 verbosity knob. The owner named `-v4` verbatim and it is the DEFAULT;
    `OM_GZ_GUI_V` lets an operator quiet the client's console without touching the launch
    tree. A bad spelling WARNs and stays on 4 — console-noise verbosity is not product
    configuration, so this is deliberately NOT om_env's refuse-harder typed-parameter
    contract (that guards deployment parameters, read in `open_mower/launch/`; the name
    lives here and in the package README only, off that tree's env-parity surface).
    Read when the launch description is built = at launch RUN, like everything else here."""
    raw = os.environ.get('OM_GZ_GUI_V', '4')
    try:
        level = int(raw)
    except ValueError:
        level = -1
    if not 0 <= level <= 4:
        sys.stderr.write(
            "[mower_gazebo launch] WARNING: OM_GZ_GUI_V=%r is not an int in 0..4 — using 4 "
            "(the owner's posture).\n" % (raw,))
        sys.stderr.flush()
        level = 4
    return str(level)


def generate_launch_description():
    ld = LaunchDescription()

    default_world = os.path.join(
        get_package_share_directory('mower_gazebo'), 'worlds', 'obstacles.sdf')

    # world path — M2: the server actually starts on it now (M1 starter asset
    # worlds/obstacles.sdf; the geojson-built world is M6, owner O-2 semantics).
    ld.add_action(DeclareLaunchArgument(
        'world', default_value=default_world,
        description='Path to the gz world file; default = package worlds/obstacles.sdf.'))

    # gz world NAME — the topic/service namespace (`/world/<name>/...`) pose_mirror
    # talks to. It must match the <world name=...> INSIDE the chosen world file; it is
    # a separate arg because it is a wire name, not a file name.
    ld.add_action(DeclareLaunchArgument(
        'world_name', default_value='obstacles',
        description='gz world name = the pose_mirror service/topic namespace; must match '
                    'the <world name> inside the chosen world file.'))

    # GUI toggle — `gz sim -s -r --headless-rendering` stays the doctrine
    # (docker/AGENTS.md Headless QA); true only attaches the operator client.
    # task-168 filled the slot: true starts the owner's client args EXACT (block below).
    ld.add_action(DeclareLaunchArgument(
        'gui', default_value='false',
        description='Attach the gz GUI client (owner args: gz sim -v4 --render-engine-gui '
                    'ogre; needs DISPLAY+X11 — headless it dies harmlessly, one launch '
                    'ERROR line, graph untouched). false = headless-rendering, the QA posture.'))

    # RViz toggle — the operator view (D-10/O-5: rviz side of the gazebo-ON posture).
    # M2: starts plain rviz2 when true (no preset yet); the preset lands with M5.
    ld.add_action(DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Start rviz2 with the mower display (preset in M5).'))

    # active sensor ids — which of the five mounts exist. M2 semantics: this set is
    # handed to pose_mirror as the REQUESTED mounts — the loader fails clearly if a
    # requested mount is absent from the active robot_description (plan §3 landmark);
    # the sensor BLOCKS themselves are M3.
    ld.add_action(DeclareLaunchArgument(
        'sensors', default_value='0,1,2,3,4',
        description='Mount indices of the five ToF positions this graph publishes '
                    '(M2: validated at spawn; M3: injected as sensor blocks).'))

    # zone grid — the VL53L9CX-class full-resolution default, 54x42 zones = 2,268
    # (ST datasheet DS14879 rev 9 — PLAN-v2 §6 O-1 amendment; range <5 cm–9 m, FoV
    # 55x42 deg, up to 100 Hz with a 30 Hz full-res profile). Declared since M1; M3
    # presets the binning ladder.
    ld.add_action(DeclareLaunchArgument(
        'zone', default_value='54x42',
        description='ToF zone grid (WxH); 54x42 = the VL53L9CX full-res cap '
                    '(DS14879 rev 9); M3 presets the binning ladder.'))

    world = LaunchConfiguration('world')
    world_name = LaunchConfiguration('world_name')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    sensors = LaunchConfiguration('sensors')

    # 1. the gz server. `-s` server-only, `-r` run-on-start, `--headless-rendering`
    #    the doctrine flag (T155 raw/22: flag present at the vendored 8.11 pin).
    server = ExecuteProcess(
        cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', world],
        name='gz_sim_server',
        output='screen',
    )

    # 2. the pose mirror node — built inside gated() (M3a): its parameters now carry the
    #    rendered zone grid + sensor set, which need the launch context to resolve; the
    #    node also OWNS the model spawn (see module docstring).

    # Operator GUI (non-default) — task-168, OWNER ORDER 2026-12-28 verbatim:
    #   'in gazebo:=true start also a gazebo sim with args: gz sim -v4 --render-engine-gui ogre'
    # The args are the owner's, EXACT (board task-168 pins the tuple); the pre-168 `-g`
    # client-attach form dies with this order. `--render-engine-gui ogre` is the fixed half:
    # ogre-v1 is the ONLY window engine that renders on this GPU-less bench host — the
    # owner-confirmed Kit D of team/epic/epic-3-gazebo/GUI-VIEWING.md (ogre2 panels stay
    # black upstream #920/#1492; server-side headless rendering stays ogre2, untouched).
    # The -v level is `OM_GZ_GUI_V` (default 4 = the owner's posture, see _gui_v_level).
    # X-dependency law (task-168, measured L1): this process needs DISPLAY+X11. Headless it
    # dies (QT/EGL class fatal) and that death is ONE launch ERROR line — ExecuteProcess
    # death does not fail the launch and never cascades: server, pose_mirror, bridge and
    # adapter run on. On the owner's bench the window DOES appear: docker-compose.bench.yaml
    # carries DISPLAY + ~/.Xauthority; the team cannot verify a window headless and says so.
    # Not-nodes class (R164 F-7): ExecuteProcess is a process, not a node — it joins the
    # pinned lists' header process section, never a row; a `gui:=true` posture adds exactly
    # one such header line (default false, so the M3b gazebo-ON flip prediction is unchanged).
    gui_client = ExecuteProcess(
        cmd=['gz', 'sim', '-v' + _gui_v_level(), '--render-engine-gui', 'ogre'],
        name='gz_gui_client',
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_gazebo_posture',
        output='screen',
        # M3a preset SKELETON (plan M3 row: full preset M5): TF + the five D-3 clouds.
        arguments=['-d', os.path.join(
            get_package_share_directory('mower_gazebo'), 'config', 'mower_gazebo.rviz')],
    )

    # Condition the operator conveniences on their args without extra python: plain
    # OpaqueFunction-free form — declare-and-branch via UnlessCondition on Execute-
    # Process is not available for arg-truthy, so gate in python:
    bridge_config = os.path.join(
        get_package_share_directory('mower_gazebo'), 'config', 'bridge.yaml')

    def gated(context):
        wn = context.perform_substitution(world_name)
        sensors_val = context.perform_substitution(sensors)
        mounts = []
        for tok in sensors_val.split(','):
            tok = tok.strip()
            if tok:
                mounts.append(int(tok))
        # zone grid WxH -> the pose_mirror sensor-block parameters (the §6 amendment
        # default 54x42; a bad spelling names itself — launch-time, before any node).
        zone_val = context.perform_substitution(LaunchConfiguration('zone'))
        try:
            zw, zh = (int(x) for x in zone_val.lower().split('x'))
        except ValueError:
            raise SystemExit("zone arg %r is not WxH (e.g. 54x42)" % zone_val)

        mirror_params = {
            'world_name': wn,
            'model_name': 'mower',
            'odom_topic': '/xbot_positioning/odom_3d_out',
            'rate_hz': 30.0,
            'sensors': sensors_val,
            # T_world_map identity default (plan §2 step 3); a distant map origin sets
            # these AND the same constant in the world-baking tool (M6 rule). NOT passed
            # here since raw/51: an explicit 0.0 here SHADOWED the node default — and the
            # z default is exactly where the operator's datum statement
            # (OM_GZ_T_WORLD_MAP_Z env, pose_mirror) must be able to land. The node
            # defaults are the identity; only override per site when it is NOT.
            'tof_width': zw,
            'tof_height': zh,
        }
        acts = [server, Node(
            package='mower_gazebo', executable='pose_mirror', name='pose_mirror',
            output='screen', parameters=[mirror_params])]

        # M3a: the one-way GZ->ROS cloud bridge (D-3; table = config/bridge.yaml, rows
        # rendered to the pin-measured CLI form) and the D-4 adapter (frame rewrite +
        # /mower/tof_<i>/points rename + §2.6 re-stamping). One bridge PROCESS for all
        # mappings — measured form in acceptance/T164 raw/09 (budget: R1 leg counts it).
        if mounts:
            acts.append(ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge']
                    + _bridge_map_args(bridge_config, wn, 'mower', mounts),
                name='mower_gz_bridge', output='screen'))
            acts.append(Node(
                package='mower_gazebo', executable='tof_cloud_adapter',
                name='tof_cloud_adapter', output='screen',
                parameters=[{'world_name': wn, 'model_name': 'mower',
                             'sensors': sensors_val}]))
        if context.perform_substitution(gui).lower() == 'true':
            acts.append(gui_client)
        if context.perform_substitution(rviz).lower() == 'true':
            acts.append(rviz_node)
        return acts

    from launch.actions import OpaqueFunction
    ld.add_action(OpaqueFunction(function=lambda context: gated(context)))
    return ld
