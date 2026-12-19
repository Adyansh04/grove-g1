"""canopy's world model on the G1: its cameras, odometry and LiDAR topics.

    ros2 launch g1_bringup world_model.launch.py world_dir:=/root/data/worlds/apartment rviz:=true
    ros2 launch g1_bringup world_model.launch.py cameras:=head,chest detector:=true describe:=true
    ros2 launch g1_bringup world_model.launch.py cameras:=head,chest detector:=mock
    ros2 launch g1_bringup world_model.launch.py cameras:=head,chest segmenter:=true

cameras takes bringup's names: head is the RealSense driver's /camera, any other name
/<name>_camera, as the relay publishes them. detector:=true asks canopy's semantic server on the
host; detector:=mock cuts the masks from the simulator's ground truth instead, for every label in
worlds/<world>.truth.yaml, on the cameras' streams or, with mock_still_frames:=true, on the
keyframes canopy asks about, as the real one does. segmenter:=true adds canopy's segmenter, a
service that segments one camera's newest frame by a text prompt against the same server.
camera_transport:=compressed has canopy read each camera's JPEG color and lossless PNG depth instead
of the raw images and decode them here, for a link too slow for raw images, such as WiFi to the
robot.

lidar_mock_labels:=dining table,bed,chair adds a LiDAR-like ground-truth stand-in for those
classes, as canopy's lidar_objects source: it reports a labelled box only while enough of the
MID-360's returns lie in it (config/lidar_mock.yaml), so the cameras' detector still has to find
everything else. canopy_params loads a YAML over the G1's canopy values, for one run's settings.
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


def mock_detectors(cameras, world, still_frames):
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
                {"phrases": phrases, "still_frames": still_frames},
            ],
            remappings=[
                ("still_request", f"/canopy/{camera}/still_request"),
                (
                    "object_poses",
                    "/g1_sensor_relay/object_poses"
                    if camera == "head"
                    else f"/g1_sensor_relay/{camera}/object_poses",
                ),
                ("depth/image_raw", f"{namespace_of(camera)}/aligned_depth_to_color/image_raw"),
                ("camera_info", f"{namespace_of(camera)}/color/camera_info"),
                ("color/image_raw", f"{namespace_of(camera)}/color/image_raw"),
            ],
        )
        for camera in cameras
    ]


def lidar_mock(labels):
    """canopy_perception's 3D stand-in for @p labels, on the MID-360's returns."""
    return Node(
        package="canopy_perception",
        executable="mock_observation_source",
        name="lidar_objects",
        output="log",
        parameters=[
            os.path.join(
                get_package_share_directory("canopy_perception"),
                "config",
                "mock_observation_source.yaml",
            ),
            os.path.join(SHARE, "config", "lidar_mock.yaml"),
            {"labels": labels},
        ],
        remappings=[
            ("truth", "/g1_sensor_relay/object_poses"),
            ("cloud", "/livox/lidar"),
            ("observations_3d", "/lidar_objects/observations_3d"),
        ],
    )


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
    lidar_labels = [
        label.strip()
        for label in LaunchConfiguration("lidar_mock_labels").perform(context).split(",")
        if label.strip()
    ]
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
                "pace": LaunchConfiguration("pace"),
                "overrides_file": LaunchConfiguration("canopy_params"),
                "observation_sources": "lidar_objects=/lidar_objects/observations_3d"
                if lidar_labels
                else "",
                # canopy's own view has no panel for the chest camera; this package opens one
                # that does.
                "rviz": "false",
                "camera_transport": transport,
            }.items(),
        )
    ]
    if mock:
        actions += mock_detectors(
            cameras,
            LaunchConfiguration("world").perform(context),
            LaunchConfiguration("mock_still_frames").perform(context).lower() in ("true", "1"),
        )
    if lidar_labels:
        actions.append(lidar_mock(lidar_labels))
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
                "pace",
                default_value="",
                description="How often canopy looks: auto, closely while the robot explores and now "
                "and then while it works; explore or routine for one throughout. Empty keeps "
                "canopy's default, auto.",
            ),
            DeclareLaunchArgument(
                "mock_still_frames",
                default_value="false",
                description="true: the mock answers canopy's keyframes, as the real detector does; "
                "false: it masks the cameras' streams twice a second.",
            ),
            DeclareLaunchArgument(
                "lidar_mock_labels",
                default_value="",
                description="Classes a LiDAR-like ground-truth stand-in reports to canopy, "
                "comma-separated, each only while the MID-360's returns hit it. Empty runs none. "
                "Simulation only.",
            ),
            DeclareLaunchArgument(
                "canopy_params",
                default_value="",
                description="A YAML over the G1's canopy values, for one run's settings; empty "
                "loads none.",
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
