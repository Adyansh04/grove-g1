"""Start the GraspGenX grasp service with its parameter file and the robot's gripper.

ros2 launch graspgenx_inference graspgenx.launch.py gripper:=/path/to/gripper.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _node(context) -> list[Node]:
    gripper = LaunchConfiguration("gripper").perform(context)
    return [
        Node(
            package="graspgenx_inference",
            executable="graspgenx_node",
            name="graspgenx",
            namespace=LaunchConfiguration("namespace"),
            parameters=[
                LaunchConfiguration("config"),
                *([gripper] if gripper else []),
                {"use_sim_time": LaunchConfiguration("use_sim_time")},
            ],
            respawn=True,
            respawn_delay=5.0,
            output="screen",
        )
    ]


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments and the grasp node."""
    default_config = PathJoinSubstitution(
        [FindPackageShare("graspgenx_inference"), "config", "graspgenx.yaml"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="ROS namespace of the node and its service. Empty: the root namespace.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                choices=["true", "false"],
                description="true: take the time from /clock, as in the simulator; false: the wall "
                "clock, as on the robot.",
            ),
            DeclareLaunchArgument(
                "config",
                default_value=default_config,
                description="Path of the parameter YAML. Default: this package's "
                "config/graspgenx.yaml.",
            ),
            DeclareLaunchArgument(
                "gripper",
                default_value="",
                description="Path of a parameter YAML laid over it, with the robot's own gripper. "
                "Empty: the gripper of the parameter YAML.",
            ),
            OpaqueFunction(function=_node),
        ]
    )
