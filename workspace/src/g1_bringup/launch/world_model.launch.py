"""canopy's world model on the G1: its cameras, odometry and LiDAR topics.

    ros2 launch g1_bringup world_model.launch.py world_dir:=/root/data/worlds/apartment rviz:=true
    ros2 launch g1_bringup world_model.launch.py cameras:=head,chest detector:=true describe:=true
    ros2 launch g1_bringup world_model.launch.py cameras:=head,chest detector:=mock
    ros2 launch g1_bringup world_model.launch.py cameras:=head,chest segmenter:=true

cameras takes bringup's names: head is the RealSense driver's /camera, any other name
/<name>_camera, as the relay publishes them. detector:=true asks canopy's semantic server on the
host; detector:=mock cuts the masks from the simulator's ground truth instead, for every label in
worlds/<world>.truth.yaml. segmenter:=true adds canopy's segmenter, a service that segments one
camera's newest frame by a text prompt against the same server. camera_transport:=compressed
has canopy read each camera's JPEG color and lossless PNG depth instead of the raw images and
decode them here, for a link too slow for raw images, such as WiFi to the robot.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory("g1_bringup")


def namespace_of(camera):
    return "/camera" if camera == "head" else f"/{camera}_camera"


def mock_detectors(cameras, world):
    """A mock per camera, named as canopy names that camera's detector so canopy reads its masks."""
    with open(os.path.join(SHARE, "worlds", f"{world}.truth.yaml")) as handle:
        truth = yaml.safe_load(handle)
    # The labels are the bodies' class names, which is what the mock matches them against.
    phrases = sorted({item["label"] for item in truth["objects"]})
    return [
        Node(
            package="canopy_perception",
            executable="mock_detector",
            name=f"detector_{camera}",
            output="log",
            parameters=[
                os.path.join(
                    get_package_share_directory("canopy_perception"), "config", "mock_detector.yaml"
                ),
                os.path.join(SHARE, "config", "mock_detector.yaml"),
                {"phrases": phrases},
            ],
            remappings=[
                (
                    "object_poses",
                    "/g1_sensor_relay/object_poses"
                    if camera == "head"
                    else f"/g1_sensor_relay/{camera}/object_poses",
                ),
                ("depth/image_raw", f"{namespace_of(camera)}/aligned_depth_to_color/image_raw"),
                ("camera_info", f"{namespace_of(camera)}/color/camera_info"),
            ],
        )
        for camera in cameras
    ]


def canopy(context):
    cameras = [
        name.strip()
        for name in LaunchConfiguration("cameras").perform(context).split(",")
        if name.strip()
    ]
    # Read before the include: its arguments leak into this file's configurations, and it hands
    # canopy rviz:=false, and detector:=false for the mock.
    rviz = LaunchConfiguration("rviz").perform(context).lower() in ("true", "1")
    detector = LaunchConfiguration("detector").perform(context)
    mock = detector.lower() == "mock"
    transport = LaunchConfiguration("camera_transport").perform(context)
    # canopy decodes compressed images under /decoded<namespace>; this file's nodes read them there.
    images = "/decoded" if transport == "compressed" else ""
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("canopy"), "launch", "world_model.launch.py"
                )
            ),
            launch_arguments={
                "cameras": ",".join(f"{name}={namespace_of(name)}" for name in cameras),
                "odom_topic": "/g1_odometry_publisher/odom",
                "cloud_topic": "/livox/lidar",
                # Always the G1's own: an including launch's params_file, Nav2's say, would
                # otherwise reach canopy under the same name.
                "params_file": os.path.join(SHARE, "config", "world_model.yaml"),
                "world_dir": LaunchConfiguration("world_dir"),
                # canopy's detector is the real one; this package starts the mock.
                "detector": "false" if mock else detector,
                "detector_params": LaunchConfiguration("detector_params"),
                "describe": LaunchConfiguration("describe"),
                "strategy": LaunchConfiguration("strategy"),
                # canopy's own view has no panel for the chest camera; this package opens one
                # that does.
                "rviz": "false",
                "camera_transport": transport,
            }.items(),
        )
    ]
    if mock:
        actions += mock_detectors(cameras, LaunchConfiguration("world").perform(context))
    segmenter = LaunchConfiguration("segmenter").perform(context).lower() in ("true", "1")
    # One SAM 3.1 node serves the detectors and the segmenter; sam3:=false leaves it to another
    # launch, such as bringup's perception with detector:=vision.
    sam3 = LaunchConfiguration("sam3").perform(context).lower() in ("true", "1")
    if sam3 and (detector.lower() in ("true", "1") or segmenter):
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory("sam3_inference"),
                        "launch",
                        "sam3_segmentation.launch.py",
                    )
                )
            )
        )
    if segmenter:
        actions.append(
            Node(
                package="canopy_perception",
                executable="segmenter",
                name="segmenter",
                output="log",
                parameters=[
                    os.path.join(SHARE, "config", "segmenter.yaml"),
                    {
                        "cameras": [
                            f"{name}={images}{namespace_of(name)}/color/image_raw"
                            for name in cameras
                        ]
                    },
                ],
            )
        )
    if rviz:
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="world_model_rviz",
                arguments=["-d", os.path.join(SHARE, "config", "world_model.rviz")],
                remappings=[("/camera/color/image_raw", f"{images}/camera/color/image_raw")]
                if images
                else [],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("world_dir", default_value=""),
            DeclareLaunchArgument(
                "cameras",
                default_value="head",
                description="Comma-separated cameras to read: head, chest.",
            ),
            DeclareLaunchArgument(
                "detector",
                default_value="false",
                description="true: canopy's detector, segmenting with SAM 3.1 in TensorRT and "
                "embedding through the host semantic server; mock: masks from the simulator's "
                "ground truth.",
            ),
            DeclareLaunchArgument(
                "world",
                default_value="apartment",
                description="The world whose worlds/<world>.truth.yaml names what the mock finds.",
            ),
            DeclareLaunchArgument(
                "detector_params",
                default_value=os.path.join(SHARE, "config", "detector_sam3.yaml"),
                description="A YAML over canopy's detector.yaml for the real detector. The "
                "default segments with SAM 3.1 in TensorRT; canopy's config/detector_yoloe.yaml "
                "asks the semantic server's YOLOE-26 instead.",
            ),
            DeclareLaunchArgument("describe", default_value="false"),
            DeclareLaunchArgument(
                "strategy",
                default_value="",
                description="canopy's exploration strategy when a tree names none: room_by_room, "
                "two_pass, frontier or coverage. Empty keeps canopy's default, room_by_room.",
            ),
            DeclareLaunchArgument(
                "segmenter",
                default_value="false",
                description="true: canopy's segmenter, text-prompted masks on request.",
            ),
            DeclareLaunchArgument(
                "sam3",
                default_value="true",
                choices=["true", "false"],
                description="Start sam3_inference's node for detector:=true or segmenter:=true; "
                "false when another launch already runs it.",
            ),
            DeclareLaunchArgument(
                "camera_transport",
                default_value="raw",
                choices=["raw", "compressed"],
                description="How the cameras' images reach this machine. compressed: JPEG color "
                "and lossless PNG depth, decoded here under /decoded, for a link too slow for raw "
                "images, such as WiFi to the robot.",
            ),
            DeclareLaunchArgument("rviz", default_value="false"),
            OpaqueFunction(function=canopy),
        ]
    )
