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

M3 adds to this file: the per-sensor gz sensor blocks on the model (the `sensors` arg
consumed there), the one-way GZ->ROS bridge table (`config/bridge.yaml`, D-3 names) and
the cloud adapter. The `rviz` toggle stays an operator convenience (preset lands M5).

Standalone use (plan §1: "ros2 launch mower_gazebo sensors.launch.py in the same sourced
container") keeps the M1 posture: the hardware-profile guard lives in the product launch
(`open_mower.launch.py`), the single-comparison-point decision from task-158; running
this file alone against a HARDWARE profile is operator error the plan documents, not a
second guard to duplicate here.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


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
    ld.add_action(DeclareLaunchArgument(
        'gui', default_value='false',
        description='Attach the gz GUI client (false = headless-rendering, the QA posture).'))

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
        command=['gz', 'sim', '-s', '-r', '--headless-rendering', world],
        name='gz_sim_server',
        output='screen',
    )

    # 2. the pose mirror node (also owns spawn; see module docstring).
    mirror = Node(
        package='mower_gazebo',
        executable='pose_mirror',
        name='pose_mirror',
        output='screen',
        parameters=[{
            'world_name': world_name,
            'model_name': 'mower',
            'odom_topic': '/xbot_positioning/odom_3d_out',
            'rate_hz': 30.0,
            'sensors': sensors,
            # T_world_map identity default (plan §2 step 3); a distant map origin sets
            # these AND the same constant in the world-baking tool (M6 rule).
            't_world_map_x': 0.0,
            't_world_map_y': 0.0,
            't_world_map_z': 0.0,
            't_world_map_yaw': 0.0,
        }],
    )

    # Operator client GUI (non-default): attach a client to the running server.
    gui_client = ExecuteProcess(
        command=['gz', 'sim', '-g'],
        name='gz_gui_client',
        output='screen',
        condition=None,
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_gazebo_posture',
        output='screen',
    )

    # Condition the operator conveniences on their args without extra python: plain
    # OpaqueFunction-free form — declare-and-branch via UnlessCondition on Execute-
    # Process is not available for arg-truthy, so gate in python:
    def gated(context):
        acts = [server, mirror]
        if context.perform_substitution(gui).lower() == 'true':
            acts.append(gui_client)
        if context.perform_substitution(rviz).lower() == 'true':
            acts.append(rviz_node)
        return acts

    from launch.actions import OpaqueFunction
    ld.add_action(OpaqueFunction(function=lambda context: gated(context)))
    return ld
