"""The operator entry point: bare sim, mapping, localization, Nav2, MoveIt, or a combination.

    ros2 launch g1_bringup bringup.launch.py                                  # bare sim
    ros2 launch g1_bringup bringup.launch.py mode:=mapping rviz:=true         # + SLAM
    ros2 launch g1_bringup bringup.launch.py mode:=localization nav:=true rviz:=true
    ros2 launch g1_bringup bringup.launch.py moveit:=true pin_pelvis:=true rviz:=true
    ros2 launch g1_bringup bringup.launch.py mode:=localization nav:=true moveit:=true

sim.launch.py and control.launch.py still work standalone; this file composes them with the
optional packages. Those are found by path lookup, not declared as dependencies, because each
already depends on g1_bringup. Every argument is forwarded explicitly: a child's default never
fires for a name this file also declares.
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, EqualsSubstitution, LaunchConfiguration

BRINGUP_SHARE = get_package_share_directory("g1_bringup")

# 'none' keeps g1_navigation entirely out of the picture; the other two bring it in.
MODES = ("none", "mapping", "localization")

# Start delays for a bare simulator and for one with a stack beside it. The argument defaults to
# empty so that neither overrides the other branch.
SIM_START_DELAY_S = {"bare": "2.0", "loaded": "4.0"}

# Which argument pulls each optional package in, for the not-installed message.
_ENABLED_BY = {
    "g1_navigation": "mode:=mapping and mode:=localization",
    "g1_moveit_config": "moveit:=true",
    "g1_manipulation": "manipulation:=true",
    "g1_perception": "perception:=true",
    "g1_vla": "vla:=true",
}


def _share(package):
    """Share directory, or a message an operator can act on: nothing builds these for us."""
    try:
        return get_package_share_directory(package)
    except PackageNotFoundError as exc:
        raise RuntimeError(
            f"bringup.launch.py: {_ENABLED_BY[package]} needs the {package} package, which is "
            "not on the ament prefix path.\n"
            f"  - Build it:  colcon build --packages-select {package}\n"
            "  - Then source install/setup.bash again in this shell.\n"
            f"g1_bringup deliberately does not depend on {package} (the two would form a "
            "colcon cycle), so nothing builds it for you."
        ) from exc


def _include(path, **launch_args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=launch_args.items()
    )


def _validate(
    mode, want_nav, want_moveit, want_manipulation, want_perception, want_vla, pin_pelvis
):
    if mode not in MODES:
        raise RuntimeError(
            f"mode:={mode!r} is not a mode. 'none' is the simulator on its own; 'mapping' "
            f"builds a map with slam_toolbox; 'localization' runs map_server + AMCL against "
            f"the committed one. nav:=true needs one of the two."
        )
    if want_nav and mode == "none":
        raise RuntimeError(
            "nav:=true needs a map: mode:=mapping builds one as the robot explores, "
            "mode:=localization uses the committed one."
        )
    if want_manipulation and not want_moveit:
        raise RuntimeError(
            "manipulation:=true needs moveit:=true. The skills plan and execute through "
            "move_group, so without it every goal fails on a planning pipeline that is not "
            "there."
        )
    if want_perception and not want_manipulation:
        raise RuntimeError(
            "perception:=true needs manipulation:=true. What perception measures reaches the "
            "skills through the object-pose source, and that comes with manipulation."
        )
    if want_vla and not want_manipulation:
        raise RuntimeError(
            "vla:=true needs manipulation:=true. The grasp skill validates against "
            "move_group's planning scene and measures its result off /objects, and the "
            "object-pose source comes with manipulation."
        )
    if pin_pelvis and mode != "none":
        raise RuntimeError(
            "pin_pelvis:=true welds the pelvis and freezes the legs, so the robot cannot "
            "drive anywhere. It is a bare-sim debugging aid; use it with mode:=none."
        )


def _simulator(sim_args):
    """The one simulator this file stages, and the only place it is named: two would be two
    writers on rt/lowcmd. The branches only decide what goes in sim_args."""
    return _include(os.path.join(BRINGUP_SHARE, "launch", "sim.launch.py"), **sim_args)


def _sim_args(context, navigating, want_manipulation, want_perception, want_moveit, pin_pelvis):
    delay = LaunchConfiguration("sim_start_delay_s").perform(context)
    if not delay:
        delay = SIM_START_DELAY_S["loaded" if navigating or want_moveit else "bare"]

    return {
        # Navigation, manipulation and perception all need the relay, the odom chain or the camera.
        "sensors": (
            "true"
            if navigating or want_manipulation or want_perception
            else LaunchConfiguration("sensors")
        ),
        "world": LaunchConfiguration("world"),
        "props": LaunchConfiguration("props"),
        "move_bodies": LaunchConfiguration("move_bodies"),
        "actors": LaunchConfiguration("actors"),
        "hand_model": LaunchConfiguration("hand_model"),
        "contact_log": LaunchConfiguration("contact_log"),
        "cameras": LaunchConfiguration("cameras"),
        "odometry": LaunchConfiguration("odometry"),
        "headless": LaunchConfiguration("headless"),
        "pin_pelvis": "true" if pin_pelvis else "false",
        "sim_start_delay_s": delay,
        # We own RViz below; without this the simulator opens its own on the wrong config.
        "rviz": "false",
    }


# The world whose committed map bears another name, as g1_navigation's localization.launch.py has it.
MAP_NAMES = {"navigation": "facility"}


def _route_graph(mode, world, map_file):
    """The lanes of the map Nav2 localizes on: canopy's beside a saved world's map, those laid with the
    build for a committed one. None on a map that still grows, whose lanes canopy hands over."""
    if mode != "localization":
        return ""
    graph = (
        os.path.join(os.path.dirname(map_file), "route_graph.geojson")
        if map_file
        else os.path.join(_share("g1_navigation"), "maps", f"{MAP_NAMES.get(world, world)}.geojson")
    )
    return graph if os.path.isfile(graph) else ""


def _navigation(mode, want_nav, want_moveit, route_graph):
    """nav_stack.launch.py stages no simulator of its own, which is what makes including it
    beside _simulator() safe. use_composition and container_name are not declared here and not
    forwarded, so nav_stack's own defaults apply. With MoveIt up, the collision monitor's high
    band reads its self-filtered cloud, so what a hand carries is not an obstacle."""
    return _include(
        os.path.join(_share("g1_navigation"), "launch", "nav_stack.launch.py"),
        mode=mode,
        nav="true" if want_nav else "false",
        collision_high_cloud="/filtered_cloud" if want_moveit else "/livox/lidar",
        route_graph=route_graph,
    )


def _moveit():
    """Sim-free by design, and it activates nothing: executing a plan still needs the ordered
    acquire in scripts/activate_arm."""
    return _include(
        os.path.join(_share("g1_moveit_config"), "launch", "move_group.launch.py"),
        servo=EqualsSubstitution(LaunchConfiguration("vla_execution_mode"), "servo"),
        hand_model=LaunchConfiguration("hand_model"),
    )


def _min_grip_height_m(world, hand_model):
    """How low a grip may go above the surface, for the hand: the Dex3's thumb hangs 63 mm below
    its grasp frame and the Inspire's opposed thumb 47 mm, its pad included."""
    if hand_model == "inspire":
        return "0.060"
    # The navigation desk's ball sits by the edge, where the thumb hangs past the desk; the
    # apartment's mug is 81 mm tall, so the fingers take it 26 mm below its rim.
    return "0.035" if world in ("navigation", "apartment") else "0.080"


def _manipulation(want_perception, visualization, world, hand_model):
    return _include(
        os.path.join(_share("g1_manipulation"), "launch", "manipulation.launch.py"),
        object_source="perception" if want_perception else LaunchConfiguration("object_source"),
        # Perception's poses arrive seconds late when the detector shares the GPU with the
        # simulator. The scenes are static, so an old pose is still a true one.
        object_timeout_ms="8000.0" if want_perception else "1000.0",
        min_grip_height_m=_min_grip_height_m(world, hand_model),
        grasp_source=LaunchConfiguration("grasp_source"),
        grasp_offset=LaunchConfiguration("grasp_offset"),
        visualization=visualization,
        hand_model=hand_model,
    )


def _perception(visualization):
    return _include(
        os.path.join(_share("g1_perception"), "launch", "perception.launch.py"),
        visualization=visualization,
        detector=LaunchConfiguration("detector"),
        grasp_engine=LaunchConfiguration("grasp_engine"),
        only_from_below=LaunchConfiguration("only_from_below"),
        grounding=LaunchConfiguration("grounding"),
        phrases=LaunchConfiguration("phrases"),
        mock_latency_s=LaunchConfiguration("mock_latency_s"),
        mock_rate_hz=LaunchConfiguration("mock_rate_hz"),
        mock_margin_m=LaunchConfiguration("mock_margin_m"),
    )


def _vla():
    return _include(
        os.path.join(_share("g1_vla"), "launch", "vla.launch.py"),
        engine=LaunchConfiguration("vla_engine"),
        execution_mode=LaunchConfiguration("vla_execution_mode"),
        hand_model=LaunchConfiguration("hand_model"),
    )


def _activate_arm(delay_s, *args):
    """Delayed rather than sequenced on an event: nothing here can wait on the controllers. The
    script itself waits until the whole body is held and the balance policy has settled."""
    return TimerAction(
        period=delay_s,
        actions=[
            ExecuteProcess(
                cmd=["ros2", "run", "g1_bringup", "activate_arm", *args],
                name="activate_arm",
                output="screen",
            )
        ],
    )


def _rviz(navigating, want_nav, want_moveit):
    """The windows that match what is running. Two, never one: merging the two configs
    segfaults rviz2 on load once the navigation stack is up."""
    windows = []

    if want_moveit:
        # MoveIt's own launcher: the MotionPlanning panel needs the semantic and kinematics
        # descriptions as node parameters.
        windows.append(
            _include(os.path.join(_share("g1_moveit_config"), "launch", "moveit_rviz.launch.py"))
        )

    # Keyed off nav, not mode: the nav config carries a nav2_rviz_plugins display.
    if want_moveit:
        config = (
            os.path.join(_share("g1_navigation"), "config", "g1_navigation.rviz")
            if want_nav
            else None
        )
    elif navigating:
        config = os.path.join(_share("g1_navigation"), "config", "g1_navigation.rviz")
    else:
        config = os.path.join(BRINGUP_SHARE, "config", "g1_sensors.rviz")

    if config is not None:
        args = {"rviz_config": config}
        if want_moveit:
            # MoveIt's launcher already runs a node called rviz2.
            args["node_name"] = "rviz2_navigation"
        windows.append(_include(os.path.join(BRINGUP_SHARE, "launch", "rviz.launch.py"), **args))

    return windows


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() == "true"


def _visualization(context, want_rviz):
    """Resolved here and forwarded as a literal: the children read it as a bool, and launch
    configurations are shared, so the empty default would reach them unresolved."""
    value = LaunchConfiguration("visualization").perform(context)
    shown = value.lower() == "true" if value else want_rviz
    return "true" if shown else "false"


def _setup(context, *args, **kwargs):
    mode = LaunchConfiguration("mode").perform(context)
    want_nav = _flag(context, "nav")
    want_rviz = _flag(context, "rviz")
    want_moveit = _flag(context, "moveit")
    want_manipulation = _flag(context, "manipulation")
    want_perception = _flag(context, "perception")
    want_vla = _flag(context, "vla")
    pin_pelvis = _flag(context, "pin_pelvis")
    visualization = _visualization(context, want_rviz)
    navigating = mode != "none"

    _validate(mode, want_nav, want_moveit, want_manipulation, want_perception, want_vla, pin_pelvis)

    actions = [
        _simulator(
            _sim_args(
                context, navigating, want_manipulation, want_perception, want_moveit, pin_pelvis
            )
        )
    ]
    if navigating:
        world = LaunchConfiguration("world").perform(context)
        # localization.launch.py's own argument, set only where the caller names a map.
        map_file = LaunchConfiguration("map", default="").perform(context)
        route_graph = _route_graph(mode, world, map_file)
        actions.append(_navigation(mode, want_nav, want_moveit, route_graph))
    if want_moveit:
        actions.append(_moveit())
    if want_perception:
        actions.append(_perception(visualization))
    if want_manipulation:
        actions.append(
            _manipulation(
                want_perception,
                visualization,
                LaunchConfiguration("world").perform(context),
                LaunchConfiguration("hand_model").perform(context),
            )
        )
    if want_vla:
        actions.append(_vla())
    arm_delay_s = float(LaunchConfiguration("activate_arm_delay_s").perform(context))
    if want_moveit and _flag(context, "activate_arm"):
        actions.append(_activate_arm(arm_delay_s))
    elif _flag(context, "arms_at_sides"):
        actions.append(_activate_arm(arm_delay_s, "--posture", "sides", "--no-hands"))
    if want_rviz:
        actions.extend(_rviz(navigating, want_nav, want_moveit))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="none",
                description="'none' runs the simulator alone and never touches g1_navigation. "
                "'mapping' adds the scan pipeline and slam_toolbox. 'localization' adds the scan "
                "pipeline, map_server and AMCL against the world's committed map.",
            ),
            DeclareLaunchArgument(
                "nav",
                default_value="false",
                description="Start the Nav2 servers and the base approach. Needs a map: "
                "mode:=mapping explores while building one, mode:=localization uses the committed one.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Open RViz. mode:=none uses g1_bringup's sensor config (fixed frame "
                "odom); the navigation modes use g1_navigation's, which adds the Nav2 display "
                "group and is fixed on map.",
            ),
            DeclareLaunchArgument(
                "visualization",
                default_value="",
                description="Everything drawn only for RViz: the annotated camera image, ground "
                "truth, /object_markers and the grasp plan. false starts none of it. Empty follows "
                "rviz, so an RViz opened by hand later needs visualization:=true.",
            ),
            DeclareLaunchArgument(
                "moveit",
                default_value="false",
                description="Start move_group for arm planning. Works with any mode. Planning is "
                "available immediately; executing a plan still needs activate_arm.launch.py.",
            ),
            DeclareLaunchArgument(
                "manipulation",
                default_value="false",
                description="Start the pick and place skills and the object-pose source. Needs "
                "moveit:=true, since the skills plan through move_group.",
            ),
            DeclareLaunchArgument(
                "vla",
                default_value="false",
                description="Start the learned-grasp skill and its policy engine. Needs "
                "manipulation:=true.",
            ),
            DeclareLaunchArgument(
                "vla_engine",
                default_value="mock",
                description="Which policy engine answers with vla:=true. 'mock' needs no model; "
                "'groot' talks to a policy server running outside the container.",
            ),
            DeclareLaunchArgument(
                "vla_execution_mode",
                default_value="trajectory",
                choices=["trajectory", "servo"],
                description="How the grasp skill executes a validated chunk. 'servo' streams it "
                "through MoveIt Servo, which adds proximity slowdown while the arm is moving, and "
                "starts a servo_node alongside move_group.",
            ),
            DeclareLaunchArgument(
                "object_source",
                default_value="sim_ground_truth",
                description="Where object poses come from with manipulation:=true, when perception "
                "is off. 'sim_ground_truth' reads MuJoCo bodies; 'hardware' refuses to configure, "
                "because the robot has no detector of its own. perception:=true overrides this.",
            ),
            DeclareLaunchArgument(
                "perception",
                default_value="false",
                description="Detect objects from the camera instead of reading them out of the "
                "simulator. Requires manipulation:=true and forces sensors:=true.",
            ),
            DeclareLaunchArgument(
                "detector",
                default_value="mock",
                choices=["mock", "vision", "server"],
                description="Which detector perception runs: 'mock' cuts masks from simulator "
                "ground truth and needs no GPU, 'vision' segments with SAM 3.1 in TensorRT "
                "(sam3_inference), 'server' asks a host model server on port 5561, such as "
                "Grounded SAM 2 (./scripts/serve.sh vision --port 5561).",
            ),
            DeclareLaunchArgument(
                "grasp_source",
                default_value="fixed_top_down",
                choices=["fixed_top_down", "generated"],
                description="Where a pick's grasp comes from. 'generated' needs grasp_engine set to "
                "something that answers.",
            ),
            DeclareLaunchArgument(
                "grounding",
                default_value="false",
                description="Runs the instruction grounder beside the detector. Needs the host "
                "vision server started with --vlm.",
            ),
            DeclareLaunchArgument(
                "only_from_below",
                default_value="false",
                description="Makes the stand-in grasp generator offer nothing but a grasp reaching "
                "up through the table, for testing that the filter refuses it.",
            ),
            DeclareLaunchArgument(
                "grasp_offset",
                default_value="",
                description="The grasp generator's gripper frame to this robot's grasp frame, xyz "
                "then rpy. Empty keeps the hand's own (see g1_manipulation's launch).",
            ),
            DeclareLaunchArgument(
                "grasp_engine",
                default_value="none",
                choices=["none", "mock", "graspgen"],
                description="Who answers for six-degree-of-freedom grasps: nobody, a stand-in that "
                "needs no GPU, or GraspGenX in TensorRT (graspgenx_inference).",
            ),
            DeclareLaunchArgument(
                "phrases",
                default_value="red block,blue block,green cylinder,blue sphere,yellow box,white cup,brown box",
                description="Comma separated objects the detector looks for.",
            ),
            DeclareLaunchArgument(
                "mock_latency_s",
                default_value="0.0",
                description="How far behind the camera the mock detector's masks are; the real one "
                "runs a second or more behind.",
            ),
            DeclareLaunchArgument(
                "mock_rate_hz",
                default_value="10.0",
                description="How often the mock detector answers; the real one manages about 1 Hz.",
            ),
            DeclareLaunchArgument(
                "mock_margin_m",
                default_value="0.005",
                description="How far past an object's box the mock's mask may spill; positive "
                "simulates a sloppy segmenter.",
            ),
            DeclareLaunchArgument(
                "activate_arm",
                default_value="false",
                description="SIM CONVENIENCE: run scripts/activate_arm automatically once the "
                "stack is up. Needs moveit:=true. Off by default: acquiring the arm is "
                "deliberate, and on hardware it is the moment MoveIt starts driving real joints.",
            ),
            DeclareLaunchArgument(
                "arms_at_sides",
                default_value="false",
                description="Hang the arms beside the thighs once the stack is up, through "
                "scripts/activate_arm. For exploration: at zero the forearms point forward, into both "
                "cameras' views, and a real detector maps the hands. Ignored when activate_arm runs.",
            ),
            DeclareLaunchArgument(
                "activate_arm_delay_s",
                default_value="25.0",
                description="Seconds to wait before the automatic activation. It then waits up to "
                "60 s for the body's controllers and lets the balance policy settle first.",
            ),
            DeclareLaunchArgument(
                "sensors",
                default_value="false",
                description="LiDAR sweep, the relay and the odom -> base_footprint -> pelvis "
                "chain. Only meaningful with mode:=none; the navigation modes turn it on "
                "themselves.",
            ),
            DeclareLaunchArgument(
                "odometry",
                default_value="fast_lio",
                description="Which source publishes odom -> base_footprint. 'fast_lio' is the "
                "pipeline the real robot runs, over the simulated Mid360. 'ground_truth' is exact "
                "MuJoCo state, for isolating a fault to 'not the odometry'.",
            ),
            DeclareLaunchArgument(
                "contact_log",
                default_value="",
                description="A file the simulator appends each hand contact and grasp to, as JSON "
                "lines (see sim.launch.py). Empty logs nothing.",
            ),
            DeclareLaunchArgument(
                "hand_model",
                default_value=EnvironmentVariable("G1_HAND_MODEL", default_value="inspire"),
                choices=["dex3", "inspire"],
                description="The hands the G1 wears: 'dex3', Unitree's Dex3-1, or 'inspire', "
                "Inspire's RH56DFQ. Picks the description, the simulator's model and the hand "
                "controllers. Defaults to G1_HAND_MODEL, else inspire.",
            ),
            DeclareLaunchArgument(
                "props",
                default_value="",
                description="Comma-separated free bodies of the world to keep (sim.launch.py's "
                "props), for testing one object at a time. Empty keeps them all.",
            ),
            DeclareLaunchArgument(
                "move_bodies",
                default_value="",
                description="Bodies to shift before the simulator starts, 'name:dx,dy' in metres "
                "joined by ';' (sim.launch.py's move_bodies). Empty moves nothing.",
            ),
            DeclareLaunchArgument(
                "actors",
                default_value="",
                description="What walks through the simulated world, by its name in g1_bringup's "
                "worlds/actors/ (sim.launch.py's actors). Empty is nobody.",
            ),
            DeclareLaunchArgument(
                "world",
                default_value="navigation",
                description="Which scene to stage. 'navigation' is the facility, 'apartment' "
                "five furnished rooms, 'home' an irregular flat, 'studio' a small one for quick "
                "runs, 'warehouse' a hall of racks, and the rest are in worlds/README.md; "
                "each has a committed map, which localization picks by world, and against any "
                "other world it will not converge. 'manipulation' is one "
                "object at arm's length, for a pick without navigating to the workbench first; "
                "'tabletop' is five of different shapes, for perception.",
            ),
            DeclareLaunchArgument(
                "cameras",
                default_value="",
                description="Comma-separated cameras the simulator renders: 'head' (manipulation's), "
                "'chest' (mapping's), both, or empty for the world's sensor config.",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="true",
                description="false shows the MuJoCo viewer. Its Reload button is fatal with "
                "sensors on; see the README.",
            ),
            DeclareLaunchArgument(
                "pin_pelvis",
                default_value="false",
                description="SIM-ONLY debugging aid: weld the pelvis and disable the walking "
                "policy, to exercise the arm bridge with nothing driving the legs. mode:=none only.",
            ),
            DeclareLaunchArgument(
                "sim_start_delay_s",
                default_value="",
                description="Seconds to delay the simulator's start. Empty means 2.0 for a bare "
                "simulator and 4.0 when navigation or MoveIt starts beside it.",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
