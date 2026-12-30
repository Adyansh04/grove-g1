"""Starts unitree_mujoco and control.launch.py, plus the relay and odometry with sensors:=true.

Refuses to start outside the container's DDS environment; see README.md.
"""

import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

BRINGUP_SHARE = get_package_share_directory("g1_bringup")
STATE_SHARE = get_package_share_directory("g1_state_estimation")
RELAY_SHARE = get_package_share_directory("g1_sensor_relay")
# Each Inspire hand's serial port in simulation; the simulator answers on the same paths.
INSPIRE_PARAMS = os.path.join(
    get_package_share_directory("g1_description"), "config", "inspire_params.yaml"
)
# Where each camera mounts; the simulator renders from it and the URDF builds frames from it.
CAMERA_MOUNTS = os.path.join(
    get_package_share_directory("g1_description"), "config", "cameras.yaml"
)

UNITREE_MUJOCO_BIN = "/opt/unitree_robotics/unitree_mujoco/simulate/build/unitree_mujoco"
# MuJoCo resolves <include> relative to the scene file, so scenes are staged next to the vendored
# model rather than read from the share.
G1_MODEL_DIR = os.path.normpath(
    os.path.join(os.path.dirname(UNITREE_MUJOCO_BIN), "..", "..", "unitree_robots", "g1")
)
STAGED_SCENE_NAME = "g1_grove_scene.staged.xml"
STAGED_WALK_BASE = "g1_walk_base.staged.xml"
STAGED_ACTORS = "g1_actors.staged.xml"

# Scenes built from fetched assets (the apartment) name their files under this placeholder,
# replaced at staging. The default is the host's workspace/assets as the container mounts it.
ASSETS_PLACEHOLDER = "@GROVE_ASSETS@"
ASSETS_DIR = os.environ.get("GROVE_ASSETS_DIR", "/root/workspace/assets")

# Prepended to LD_LIBRARY_PATH, so the simulator loads unitree_sdk2's CycloneDDS and no other.
UNITREE_ROBOTICS_LIB = "/opt/unitree_robotics/lib"

# Managed as a launch action: xvfb-run orphans its children, leaving the sim running after
# launch exits.
XVFB_DISPLAY = ":133"

# Delays only the simulator, so controller_manager is DDS-ready before the first physics tick.
# Too short also crashes headless GLFW startup; do not set to 0.
SIM_START_DELAY_S = 2.0

# FAST-LIO takes gravity from its first IMU samples; started while the robot is still settling
# after spawn, it bakes in a wrong gravity and diverges.
FASTLIO_EXTRA_DELAY_S = 10.0

# The furnished worlds, each built from worlds/<world>.yaml by tools/build_world.py.
BUILT_WORLDS = tuple(
    sorted(
        file.removesuffix(".truth.yaml")
        for file in os.listdir(os.path.join(BRINGUP_SHARE, "worlds"))
        if file.endswith(".truth.yaml")
    )
)
WORLDS = (
    "navigation",
    "perception",
    "manipulation",
    "tabletop",
    "grasp_eval",
    "grasp_single",
    "lio",
    *BUILT_WORLDS,
)
# What may walk through a world, built from worlds/actors/<name>.yaml by tools/build_world.py.
ACTORS_DIR = os.path.join(BRINGUP_SHARE, "mjcf", "actors")
# The world's staged copy of its sensor config, when `props` leaves some objects out or `actors` adds
# some.
STAGED_SENSOR_CONFIG = "g1_sensors.staged.yaml"
HAND_MODELS = ("dex3", "inspire")
# Scenes are written for the Dex3 model. Staging swaps in another hand's model, and the palm the
# grasp welds hang from, which the grasp weld finds the digits under.
HAND_SUBSTITUTIONS = {
    "dex3": (),
    "inspire": (
        ('<include file="g1_29dof.xml"/>', '<include file="g1_29dof_inspire.xml"/>'),
        ('body1="left_hand_palm_link"', 'body1="L_hand_base_link"'),
        ('body1="right_hand_palm_link"', 'body1="R_hand_base_link"'),
    ),
}
ODOMETRY_SOURCES = ("ground_truth", "fast_lio")

EXPECTED_DOMAIN_ID = "1"


def _read_text(path):
    try:
        with open(path, encoding="utf-8") as handle:
            return handle.read()
    except OSError:
        return ""


def _cyclonedds_problems(uri):
    """Reads the config itself: CycloneDDS accepts a file:// URI, a bare path or inline XML, and a
    check on the name alone would pass a profile for another interface and put rt/lowcmd on the
    LAN."""
    if not uri:
        return [
            "CYCLONEDDS_URI is unset -- expected the container-baked cyclonedds.xml pinning "
            "the 'lo' interface (see .devcontainer/Dockerfile)."
        ]

    if uri.lstrip().startswith("<"):
        config = uri
    else:
        path = uri[len("file://") :] if uri.startswith("file://") else uri
        if not os.path.isfile(path):
            # An unreadable URI is only a warning to CycloneDDS, which then falls back to
            # defaults and, with network_mode: host, binds the real NIC.
            return [
                f"CYCLONEDDS_URI points at {path!r}, which does not exist -- CycloneDDS would "
                "silently fall back to defaults and bind the host NIC instead of 'lo'."
            ]
        config = _read_text(path)

    if config and 'NetworkInterface name="lo"' not in config:
        return [
            f"the CycloneDDS config in use ({uri!r}) does not pin the 'lo' interface. The "
            "simulator must never publish rt/lowcmd anywhere a real robot can hear it."
        ]
    return []


def _check_environment(context, *args, **kwargs):
    """Fails the launch before anything starts: a CycloneDDS RMW corrupts the heap, and a domain
    mismatch otherwise shows up only as an empty graph."""
    problems = []

    # ROS must not load a second CycloneDDS: the hardware component reaches the wire through
    # unitree_sdk2's own, and the two ship libddsc.so.0 with different ABIs.
    rmw = os.environ.get("RMW_IMPLEMENTATION")
    if rmw == "rmw_cyclonedds_cpp":
        problems.append(
            f"RMW_IMPLEMENTATION={rmw!r}: ROS must not load a second CycloneDDS beside the SDK's."
        )

    problems += _cyclonedds_problems(os.environ.get("CYCLONEDDS_URI"))

    domain_id = os.environ.get("ROS_DOMAIN_ID")
    if domain_id != EXPECTED_DOMAIN_ID:
        problems.append(
            f"ROS_DOMAIN_ID={domain_id!r}, expected {EXPECTED_DOMAIN_ID!r}, the simulator's "
            "dedicated domain (see README.md)."
        )

    if problems:
        raise RuntimeError(
            "g1_bringup/sim.launch.py: refusing to start, environment precondition(s) "
            "failed:\n"
            + "\n".join(f"  - {p}" for p in problems)
            + "\nThese are set container-wide by .devcontainer/Dockerfile; a fresh "
            "'manage.sh recreate' is the usual fix."
        )
    return []


def _scene_files(world, sensors, pin_pelvis):
    """The overlay to stage and the bases it <include>s. Unpinned always wraps the world in the
    walk overlay, whose startup weld holds the robot up until the control stack drives it."""
    if not pin_pelvis:
        base = f"g1_{world}_scene.xml" if sensors else "g1_flat_scene.xml"
        return "g1_walk_scene.xml", [(base, STAGED_WALK_BASE)]
    if sensors:
        # The pinned sensor overlay includes the plain scene of the same world.
        return f"g1_{world}_pinned_scene.xml", [
            (f"g1_{world}_scene.xml", f"g1_{world}_scene.staged.xml")
        ]
    return "g1_pinned_scene.xml", []


def _free_bodies(scene):
    return re.findall(r'\n    <body name="([^"]+)"[^>]*>\s*\n\s*<freejoint', scene)


def _keep_props(scene, keep):
    """The scene without the free bodies @p keep does not name, nor their grasp welds."""
    for name in _free_bodies(scene):
        if name not in keep:
            name = re.escape(name)
            scene = re.sub(
                rf'\n    <body name="{name}"[^>]*>.*?\n    </body>', "", scene, count=1, flags=re.S
            )
            scene = re.sub(rf'\n\s*<weld name="grasp_[a-z]+_{name}"[^>]*/>', "", scene)
    return scene


def _move_bodies(scene, moves):
    """The scene with each body @p moves names shifted by its (dx, dy, dz) in metres."""
    for name, by in moves.items():
        pattern = rf'(<body name="{re.escape(name)}"[^>]*\bpos=")([^"]+)(")'

        def shifted(match, by=by):
            stood = (float(value) for value in match.group(2).split())
            stands = " ".join(f"{at + off:g}" for at, off in zip(stood, by, strict=True))
            return f"{match.group(1)}{stands}{match.group(3)}"

        scene = re.sub(pattern, shifted, scene, count=1)
    return scene


def _parse_moves(text):
    """move_bodies:='name:dx,dy[,dz];...' as {name: (dx, dy, dz)}, in metres."""
    moves = {}
    for entry in filter(None, (part.strip() for part in text.split(";"))):
        name, _, offset = entry.partition(":")
        try:
            by = tuple(float(value) for value in offset.split(","))
            if len(by) not in (2, 3):
                raise ValueError(offset)
        except ValueError as error:
            raise RuntimeError(
                f"move_bodies:= has {entry!r}; each entry is name:dx,dy or name:dx,dy,dz in metres"
            ) from error
        moves[name.strip()] = (*by, 0.0)[:3]
    return moves


def _actors_file(name: str) -> str:
    path = os.path.join(ACTORS_DIR, f"{name}.xml")
    if not os.path.isfile(path):
        known = sorted(file.removesuffix(".xml") for file in os.listdir(ACTORS_DIR))
        raise RuntimeError(f"actors:={name!r} is none of {', '.join(known)}")
    return path


def _actor_bodies(name: str) -> list[str]:
    """The bodies that actors:=@p name adds to a world."""
    return re.findall(r'<body mocap="true" name="([^"]+)"', _read_text(_actors_file(name)))


def _stage_file(source, target, hand_model, keep=(), moves=None, include=""):
    """Copies one scene into place, with the chosen hands, the fetched assets, the props, the moved
    bodies and one more file it includes."""
    with open(source, encoding="utf-8") as handle:
        scene = handle.read()
    if include:
        scene = scene.replace("</mujoco>", f'  <include file="{include}"/>\n</mujoco>')
    if keep:
        scene = _keep_props(scene, keep)
    if moves:
        scene = _move_bodies(scene, moves)
    for dex3, other in HAND_SUBSTITUTIONS[hand_model]:
        scene = scene.replace(dex3, other)
    if ASSETS_PLACEHOLDER in scene:
        if not os.path.isdir(ASSETS_DIR):
            raise RuntimeError(
                f"{os.path.basename(source)} needs the world assets in {ASSETS_DIR!r} "
                "(GROVE_ASSETS_DIR), which are fetched, not committed: run "
                "scripts/setup-world-assets.sh on the host."
            )
        scene = scene.replace(ASSETS_PLACEHOLDER, ASSETS_DIR)
        files = re.findall(rf'file="({re.escape(ASSETS_DIR)}/[^"]+)"', scene)
        if missing := next((file for file in files if not os.path.isfile(file)), None):
            raise RuntimeError(
                f"{os.path.basename(source)} needs {missing}: run scripts/setup-world-assets.sh "
                "on the host, with --houses for a house_* world."
            )
    with open(target, "w", encoding="utf-8") as handle:
        handle.write(scene)


def _stage_scene(world, sensors, pin_pelvis, hand_model, keep=(), moves=None, actors=""):
    """Copies the scene and its bases into the model directory; returns the paths for cleanup."""
    mjcf_dir = os.path.join(BRINGUP_SHARE, "mjcf")
    overlay, bases = _scene_files(world, sensors, pin_pelvis)
    if moves:
        named = set()
        for source in [overlay, *(source for source, _ in bases)]:
            with open(os.path.join(mjcf_dir, source), encoding="utf-8") as handle:
                named.update(re.findall(r'<body name="([^"]+)"[^>]*\bpos="', handle.read()))
        if unknown := sorted(set(moves) - named):
            raise RuntimeError(
                f"move_bodies:= names {', '.join(unknown)}, which world:={world} has no body for"
            )
    if keep:
        found = set()
        for source in [overlay, *(source for source, _ in bases)]:
            with open(os.path.join(mjcf_dir, source), encoding="utf-8") as handle:
                found.update(_free_bodies(handle.read()))
        # A misspelt name would otherwise leave every object out.
        if unknown := sorted(set(keep) - found):
            raise RuntimeError(
                f"props:= names {', '.join(unknown)}, which world:={world} has no free body "
                f"for. Its free bodies: {', '.join(sorted(found))}."
            )

    staged = os.path.join(G1_MODEL_DIR, STAGED_SCENE_NAME)
    include = STAGED_ACTORS if actors else ""
    _stage_file(os.path.join(mjcf_dir, overlay), staged, hand_model, keep, moves, include)

    staged_paths = [staged]
    if actors:
        target = os.path.join(G1_MODEL_DIR, STAGED_ACTORS)
        _stage_file(_actors_file(actors), target, hand_model)
        staged_paths.append(target)
    for source, staged_name in bases:
        target = os.path.join(G1_MODEL_DIR, staged_name)
        _stage_file(os.path.join(mjcf_dir, source), target, hand_model, keep, moves)
        staged_paths.append(target)
    return staged_paths


def _cleanup_on_shutdown(staged_paths, links=()):
    """Removes the staged files, and the links only while they are links: a port path in the
    YAML that names a real file is left alone."""

    def _remove(context, *a, **k):
        for path in [*staged_paths, *(link for link in links if os.path.islink(link))]:
            try:
                os.remove(path)
            except OSError:
                pass
        return []

    return RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=_remove)]))


def _sensor_nodes(sim_env, want_rviz, world, cameras, keep=(), actors=()):
    """Start order does not matter: the relay listens once up, and the simulator retries its
    connection every cycle."""
    # The patched simulator starts its sensor thread only when this names a config. A world with
    # props of its own lists them in its own copy.
    sensor_config = os.path.join(BRINGUP_SHARE, "config", f"sim_sensors_{world}.yaml")
    if not os.path.isfile(sensor_config):
        sensor_config = os.path.join(BRINGUP_SHARE, "config", "sim_sensors.yaml")
    if keep or actors:
        with open(sensor_config, encoding="utf-8") as handle:
            config = handle.read()
        listed = re.search(r"\nobject_bodies:\n((?:  - .*\n?)+)", config)
        if listed:
            # The left-out objects would be looked for and not found.
            tracked = "".join(f"  - {name}\n" for name in keep) if keep else listed.group(1)
            walking = "".join(f"  - {name}\n" for name in actors)
            config = config.replace(listed.group(1), f"{tracked.rstrip()}\n{walking}".lstrip("\n"))
        sensor_config = os.path.join(G1_MODEL_DIR, STAGED_SENSOR_CONFIG)
        with open(sensor_config, "w", encoding="utf-8") as handle:
            handle.write(config)
    sim_env["GROVE_G1_SENSOR_CONFIG"] = sensor_config
    sim_env["GROVE_G1_CAMERA_MOUNTS"] = CAMERA_MOUNTS
    # Unset, the sensor config's `enabled` flags decide which cameras render.
    if cameras:
        sim_env["GROVE_G1_CAMERAS"] = cameras
    with open(sensor_config) as handle:
        socket_path = yaml.safe_load(handle)["socket_path"]

    actions = [
        Node(
            package="g1_sensor_relay",
            executable="g1_sensor_relay",
            name="g1_sensor_relay",
            output="both",
            parameters=[
                os.path.join(RELAY_SHARE, "config", "g1_sensor_relay.yaml"),
                # The simulator reads the socket path from the same file.
                {"socket_path": socket_path},
            ],
        )
    ]

    if want_rviz:
        # Only with sensors: every display in the shipped config is a sensor topic.
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                arguments=["-d", os.path.join(BRINGUP_SHARE, "config", "g1_sensors.rviz")],
            )
        )
    return actions


def _odometry_actions(odometry, sim_start_delay_s):
    """Exactly one branch runs: two writers on odom -> base_footprint is what `odometry` exists
    to prevent."""
    if odometry == "fast_lio":
        return [
            TimerAction(
                period=sim_start_delay_s + FASTLIO_EXTRA_DELAY_S,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(STATE_SHARE, "launch", "fastlio_odometry.launch.py")
                        ),
                        launch_arguments={"sim": "true"}.items(),
                    )
                ],
            )
        ]

    node = LifecycleNode(
        package="g1_state_estimation",
        executable="g1_odometry_publisher",
        name="g1_odometry_publisher",
        namespace="",
        output="both",
        parameters=[os.path.join(STATE_SHARE, "config", "g1_odometry_publisher_converged.yaml")],
        remappings=[("~/base_state", "/g1_sensor_relay/base_state")],
    )
    return [node]


def _simulator(sim_env, headless, sim_start_delay_s):
    actions = []
    if headless:
        actions.append(
            ExecuteProcess(
                cmd=["Xvfb", XVFB_DISPLAY, "-screen", "0", "1280x1024x24", "-nolisten", "tcp"],
                name="xvfb",
                output="screen",
            )
        )
        sim_env["DISPLAY"] = XVFB_DISPLAY

    sim_process = ExecuteProcess(
        cmd=[UNITREE_MUJOCO_BIN, "-r", "g1", "-s", STAGED_SCENE_NAME],
        name="unitree_mujoco",
        output="screen",
        env=sim_env,
    )
    actions.append(TimerAction(period=sim_start_delay_s, actions=[sim_process]))
    # Tear down the whole launch if the sim dies.
    actions.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=sim_process,
                on_exit=[EmitEvent(event=Shutdown(reason="unitree_mujoco exited"))],
            )
        )
    )
    return actions


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() == "true"


def _launch_setup(context, *args, **kwargs):
    headless = _flag(context, "headless")
    pin_pelvis = _flag(context, "pin_pelvis")
    sensors = _flag(context, "sensors")
    world = LaunchConfiguration("world").perform(context)
    keep = [
        name.strip()
        for name in LaunchConfiguration("props").perform(context).split(",")
        if name.strip()
    ]
    moves = _parse_moves(LaunchConfiguration("move_bodies").perform(context))
    actors = LaunchConfiguration("actors").perform(context)
    hand_model = LaunchConfiguration("hand_model").perform(context)
    odometry = LaunchConfiguration("odometry").perform(context)
    sim_start_delay_s = float(LaunchConfiguration("sim_start_delay_s").perform(context))

    if world not in WORLDS:
        raise RuntimeError(
            f"world:={world!r} is not a scene. Use 'navigation' (the multi-room facility), "
            "'perception' (the small room the geometry test measures against), "
            "'manipulation' (one object on a pedestal at arm's length, for the skill tests), "
            "'tabletop' (several objects on a table, for perception), 'grasp_eval' (eight "
            "shapes on a table, four in reach of each hand, for measuring grasps), 'lio' (the walled, "
            "asymmetric room for scoring LiDAR-inertial odometry), or a furnished world for the "
            f"semantic map and exploration: {', '.join(BUILT_WORLDS)}."
        )
    pinned = os.path.join(BRINGUP_SHARE, "mjcf", f"g1_{world}_pinned_scene.xml")
    if pin_pelvis and sensors and not os.path.isfile(pinned):
        raise RuntimeError(f"world:={world} has no pinned scene; drop pin_pelvis:=true.")
    # Checked even with sensors off, so a typo fails here rather than selecting the other source.
    if odometry not in ODOMETRY_SOURCES:
        raise RuntimeError(
            f"odometry:={odometry!r} is not an odometry source. Use 'ground_truth' (exact "
            "MuJoCo state, simulation only) or 'fast_lio' (LiDAR-inertial, what the robot runs)."
        )

    sim_env = dict(os.environ)
    sim_env["LD_LIBRARY_PATH"] = UNITREE_ROBOTICS_LIB + ":" + sim_env.get("LD_LIBRARY_PATH", "")
    contact_log = LaunchConfiguration("contact_log").perform(context)
    if contact_log:
        sim_env["GROVE_G1_CONTACT_LOG"] = contact_log
    port_links = []
    if hand_model == "inspire":
        with open(INSPIRE_PARAMS, encoding="utf-8") as handle:
            ports = yaml.safe_load(handle)["system"]
        port_links = [ports["serial_port_left"], ports["serial_port_right"]]
        sim_env["GROVE_G1_INSPIRE_PORTS"] = f"left={port_links[0]},right={port_links[1]}"
        # A killed simulator leaves its links behind, pointing at pseudo-terminals the system may
        # since have handed to a shell. Gone before anything can open them, and again at shutdown.
        for link in port_links:
            if os.path.islink(link):
                os.remove(link)

    actions = []
    if sensors:
        actions += _sensor_nodes(
            sim_env,
            _flag(context, "rviz"),
            world,
            LaunchConfiguration("cameras").perform(context),
            keep,
            _actor_bodies(actors) if actors else (),
        )
        actions += _odometry_actions(odometry, sim_start_delay_s)

    actions.append(
        _cleanup_on_shutdown(
            _stage_scene(world, sensors, pin_pelvis, hand_model, keep, moves, actors)
            + ([os.path.join(G1_MODEL_DIR, STAGED_SENSOR_CONFIG)] if keep or actors else []),
            port_links,
        )
    )
    actions += _simulator(sim_env, headless, sim_start_delay_s)
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(BRINGUP_SHARE, "launch", "control.launch.py")
            ),
            launch_arguments={
                "pin_pelvis": "true" if pin_pelvis else "false",
                "hand_model": hand_model,
                "controllers_overrides": LaunchConfiguration("controllers_overrides").perform(
                    context
                ),
            }.items(),
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless",
                default_value="true",
                description="Run unitree_mujoco against our own managed Xvfb (no GUI window).",
            ),
            DeclareLaunchArgument(
                "move_bodies",
                default_value="",
                description="Bodies of the world to shift before it starts, as 'name:dx,dy' in "
                "metres, ';' between them, such as 'coffee_table_1:2.4,0', to rearrange a room "
                "between two runs; 'name:dx,dy,dz' for one that goes onto something of another "
                "height. Empty moves nothing.",
            ),
            DeclareLaunchArgument(
                "actors",
                default_value="",
                description="What walks through the world while it runs, a file of "
                "worlds/actors/ by its name, such as 'apartment_cart' in the apartment. Empty is "
                "nobody.",
            ),
            DeclareLaunchArgument(
                "props",
                default_value="",
                description="Comma-separated free bodies of the world to keep, such as "
                "'red_cube,red_cube_left' in grasp_single; the others are left out of the scene. "
                "Empty keeps them all.",
            ),
            DeclareLaunchArgument(
                "world",
                default_value="navigation",
                description="Which room to stage, when sensors are on. 'navigation' is the "
                "multi-room facility; 'perception' is the bare room test_lidar_geometry measures "
                "against; 'manipulation' is one object at arm's length; 'tabletop' is several "
                "objects on a pedestal, for perception; 'grasp_eval' is eight shapes on a table, four "
                "in reach of each hand, for measuring grasps; 'grasp_single' is fifteen objects, "
                "the shapes and the apartment's props, each in front of either hand, to stage one "
                "at a time with props; 'lio' is the walled room for scoring odometry; "
                f"{', '.join(BUILT_WORLDS)} are furnished worlds (worlds/README.md), built from "
                "fetched assets (scripts/setup-world-assets.sh).",
            ),
            DeclareLaunchArgument(
                "hand_model",
                default_value=EnvironmentVariable("G1_HAND_MODEL", default_value="inspire"),
                choices=list(HAND_MODELS),
                description="The hands on the simulated G1: 'dex3', Unitree's Dex3-1, or "
                "'inspire', Inspire's RH56DFQ, which the simulator serves on the serial ports "
                "g1_description's inspire_params.yaml names. Passed on to control.launch.py. Defaults to G1_HAND_MODEL, else inspire.",
            ),
            DeclareLaunchArgument(
                "contact_log",
                default_value="",
                description="A file the simulator appends every hand contact episode and grasp "
                "to, one JSON line each: what the hand touched, the peak force, and how centred "
                "a grasp sits. Empty logs nothing; hard contacts (over 5 N) are printed either way.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Open config/g1_sensors.rviz. Needs sensors:=true.",
            ),
            DeclareLaunchArgument(
                "sensors",
                default_value="false",
                description="Stage the world's sensor scene, run the LiDAR, IMU and camera inside "
                "the simulator, and start g1_sensor_relay and the odometry source.",
            ),
            DeclareLaunchArgument(
                "cameras",
                default_value="",
                description="Comma-separated cameras the simulator renders, from the sensor "
                "config's list: 'head', 'chest', 'head,chest'. Empty keeps the config's own choice. "
                "Each costs ~5 ms of render per frame, and a detector per camera downstream.",
            ),
            DeclareLaunchArgument(
                "odometry",
                default_value="fast_lio",
                description="Which source publishes odom -> base_footprint. 'fast_lio' is the "
                "pipeline the robot runs; 'ground_truth' is exact MuJoCo state and exists to "
                "isolate a fault to 'not the odometry'. Either needs sensors:=true.",
            ),
            DeclareLaunchArgument(
                "pin_pelvis",
                default_value="false",
                description="SIM-ONLY: weld the robot in place and freeze the legs instead of "
                "running the policy, to exercise the arms alone.",
            ),
            DeclareLaunchArgument(
                "controllers_overrides",
                default_value="",
                description="Passed to control.launch.py: a params file layered over the "
                "controller config, for tests such as test_emergency_freeze.",
            ),
            DeclareLaunchArgument(
                "sim_start_delay_s",
                default_value=str(SIM_START_DELAY_S),
                description="Seconds to delay unitree_mujoco relative to the rest of the launch, "
                "so controller_manager is DDS-ready before the first physics tick. Raise it if the "
                "robot topples on startup; do not set to 0.",
            ),
            OpaqueFunction(function=_check_environment),
            OpaqueFunction(function=_launch_setup),
        ]
    )
