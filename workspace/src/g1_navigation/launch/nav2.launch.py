"""The Nav2 servers, plus g1_base_approach for the last half metre Nav2's tolerance leaves.

Runs uncomposed: composed, the nested costmap parameters never arrive and controller_server
hangs in Activating.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile

SHARE = get_package_share_directory("g1_navigation")
LOCO_SHARE = get_package_share_directory("g1_locomotion")
HARDWARE_PARAMS = os.path.join(SHARE, "config", "nav2_params_hardware.yaml")

TF_REMAPPINGS = [("/tf", "tf"), ("/tf_static", "tf_static")]


def _reject_composition(context, *args, **kwargs):
    """Fails fast on use_composition:=true, which otherwise hangs the bring-up."""
    if LaunchConfiguration("use_composition").perform(context).lower() == "true":
        raise RuntimeError(
            "use_composition:=true does not work for the Nav2 servers: the nested costmap "
            "sections never reach /local_costmap/local_costmap, so it comes up on "
            "Costmap2DROS defaults (base_link, map) and controller_server hangs forever in "
            "Activating. Run uncomposed."
        )
    return []


def _arguments():
    return [
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Passed to g1_base_approach only; the servers read params_file. Keep "
            "false: there is no /clock on this track.",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(SHARE, "config", "nav2_params.yaml"),
            description="Parameters for every server launched here.",
        ),
        DeclareLaunchArgument(
            "hardware",
            default_value="false",
            choices=["true", "false"],
            description="true layers nav2_params_hardware.yaml, the real robot's costmap tuning, "
            "over params_file. false (default) is the simulator.",
        ),
        DeclareLaunchArgument("autostart", default_value="true"),
        DeclareLaunchArgument(
            "keepout",
            default_value="false",
            description="Read NervROS's zones: keep paths out of its keep-out zones "
            "(/keepout_filter_mask) and slow down in its slow zones (/speed_filter_mask). Off by "
            "default: enabled with no mask, the filters warn every 2 s.",
        ),
        DeclareLaunchArgument(
            "use_composition",
            default_value="false",
            description="Rejected if true: composed, the nested costmap parameters never arrive.",
        ),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument(
            "route_graph",
            default_value="",
            description="The route graph route_server walks by, a GeoJSON file; empty runs none.",
        ),
        DeclareLaunchArgument(
            "marking_cloud",
            default_value="/livox/lidar",
            description="The cloud both costmaps mark obstacles from; nav_stack.launch.py passes "
            "the tether-filtered one with tether_filter:=true. Clearing reads /livox/lidar.",
        ),
        DeclareLaunchArgument(
            "collision_high_cloud",
            default_value="/livox/lidar",
            description="The cloud collision_monitor's high band reads. With MoveIt up, "
            "/filtered_cloud, its LiDAR cloud less the robot and what it holds: a hand carrying "
            "something off a desk rises into the band and reads as an obstacle ahead.",
        ),
    ]


def _servers(context, *args, **kwargs):
    params = [ParameterFile(LaunchConfiguration("params_file"), allow_substs=True)]
    if LaunchConfiguration("hardware").perform(context).lower() == "true":
        params.append(ParameterFile(HARDWARE_PARAMS, allow_substs=True))
    log_args = ["--ros-args", "--log-level", LaunchConfiguration("log_level")]
    # The params file cannot name its own share. Both trees: bt_navigator loads every
    # navigator's tree on activate regardless of `navigators`.
    bt_xml = {
        "default_nav_to_pose_bt_xml": os.path.join(SHARE, "config", "navigate_to_pose.xml"),
        "default_nav_through_poses_bt_xml": os.path.join(
            SHARE, "config", "navigate_through_poses.xml"
        ),
    }

    def server(package, executable, name, parameters, remappings):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            parameters=parameters,
            arguments=log_args,
            remappings=remappings,
        )

    return [
        GroupAction(
            actions=[
                # controller_server subscribes to relative `odom`; unremapped it hears nothing and
                # treats the robot as stationary.
                # The controller and the behaviors go through collision_monitor on their way to the
                # gait's /cmd_vel.
                server(
                    "nav2_controller",
                    "controller_server",
                    "controller_server",
                    [*params],
                    TF_REMAPPINGS
                    + [("cmd_vel", "/cmd_vel_raw"), ("odom", "/g1_odometry_publisher/odom")],
                ),
                server(
                    "nav2_planner", "planner_server", "planner_server", [*params], TF_REMAPPINGS
                ),
                server(
                    "nav2_behaviors",
                    "behavior_server",
                    "behavior_server",
                    [*params],
                    TF_REMAPPINGS + [("cmd_vel", "/cmd_vel_raw")],
                ),
                server(
                    "nav2_collision_monitor",
                    "collision_monitor",
                    "collision_monitor",
                    [
                        *params,
                        {
                            "high_cloud.topic": LaunchConfiguration("collision_high_cloud"),
                            # MoveIt's cloud lags enough to need its points moved; the switch
                            # is node-wide, so every command then waits for odometry again.
                            "base_shift_correction": EqualsSubstitution(
                                LaunchConfiguration("collision_high_cloud"), "/filtered_cloud"
                            ),
                        },
                    ],
                    TF_REMAPPINGS,
                ),
                server(
                    "nav2_bt_navigator",
                    "bt_navigator",
                    "bt_navigator",
                    [*params, bt_xml],
                    TF_REMAPPINGS,
                ),
                server(
                    "nav2_lifecycle_manager",
                    "lifecycle_manager",
                    "lifecycle_manager_navigation",
                    [*params, {"autostart": LaunchConfiguration("autostart")}],
                    [],
                ),
                # Only where the world has a graph, under a manager of its own: a graph that will not
                # load leaves Nav2 up without its lanes.
                GroupAction(
                    condition=LaunchConfigurationNotEquals("route_graph", ""),
                    actions=[
                        server(
                            "nav2_route",
                            "route_server",
                            "route_server",
                            [*params, {"graph_filepath": LaunchConfiguration("route_graph")}],
                            TF_REMAPPINGS,
                        ),
                        server(
                            "nav2_lifecycle_manager",
                            "lifecycle_manager",
                            "lifecycle_manager_route",
                            [*params, {"autostart": LaunchConfiguration("autostart")}],
                            [],
                        ),
                    ],
                ),
                # Only with keepout: the filter reads the mask once this server names it, so who
                # reads the mask says whether the zones reach Nav2.
                GroupAction(
                    condition=IfCondition(LaunchConfiguration("keepout")),
                    actions=[
                        server(
                            "nav2_map_server",
                            "costmap_filter_info_server",
                            "costmap_filter_info_server",
                            [*params],
                            [],
                        ),
                        server(
                            "nav2_lifecycle_manager",
                            "lifecycle_manager",
                            "lifecycle_manager_filters",
                            [*params, {"autostart": LaunchConfiguration("autostart")}],
                            [],
                        ),
                    ],
                ),
            ]
        )
    ]


def _base_approach():
    """Launched unconditionally; without /objects its goals just fail.

    A manipulation flag here would couple this package to one it knows nothing about. It writes
    /cmd_vel like Nav2, so the mission tree runs the two strictly in sequence.
    """
    return Node(
        package="g1_locomotion",
        executable="g1_base_approach",
        name="g1_base_approach",
        output="both",
        parameters=[
            os.path.join(LOCO_SHARE, "config", "g1_base_approach.yaml"),
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
        remappings=[("objects", "/objects")],
    )


def generate_launch_description():
    return LaunchDescription(
        [SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1")]
        + _arguments()
        # After the declarations, or use_composition does not exist yet on a plain launch.
        + [
            OpaqueFunction(function=_reject_composition),
            OpaqueFunction(function=_servers),
            _base_approach(),
        ]
    )
