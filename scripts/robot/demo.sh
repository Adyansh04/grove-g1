#!/usr/bin/env bash
# The real G1's demos: docs/guides/real-robot.md. The robot's side runs on its Orin through
# scripts/robot/robot.sh; the panes here run the operator's side in the dev container.
#
#   ./scripts/robot/demo.sh <variant> [name:=value...] [--print]
#
#   mapping    SLAM on FAST-LIO odometry, driven from the keyboard in the teleop pane, and a pane
#              that saves the map into data/maps on Enter
#   navigate   AMCL and Nav2 on a saved map (map:=/root/data/maps/<name>.yaml), MoveIt, both RViz
#              windows, and a pane that hands the arms to MoveIt on Enter
#   explore    canopy on the head camera with SAM 3.1 and Nav2 with the tether filter, RViz
#              (rviz:=false spares the laptop), then on Enter a bag here, a full-quality bag on
#              the Orin (over WiFi) and the exploration; a guard stops it when the link degrades
#   stop       end the panes here; then ./scripts/robot/robot.sh release, robot in its stand
#
# Every variant first runs robot.sh check, then opens the robot's side (its container, control,
# the sensors and control's log; a stack already running is left as it is) and a pane that
# stands it up on Enter, robot hanging in its stand with its feet on the ground. Over the Orin's
# WiFi give its address, G1_ROBOT=unitree@10.42.0.1: the head camera then crosses compressed and
# the bag here leaves out the raw images. After an Orin reboot, if a pane waits on the robot's
# topics for long: ./scripts/robot/robot.sh router. name:=value arguments go to the variant's
# launch; --print lists the commands instead of opening them.
source "$(dirname "$0")/../lib/panes.sh"
parse_args "$@"

ROBOT="./scripts/robot/robot.sh"
NAV_RVIZ="rviz2 -d /root/workspace/install/g1_navigation/share/g1_navigation/config/g1_navigation.rviz"
# On the robot the collision monitor's high band reads MoveIt's filtered cloud: the raw one holds
# the robot's own head.
ROBOT_NAV="ros2 launch g1_navigation nav_stack.launch.py mode:=localization nav:=true collision_high_cloud:=/filtered_cloud hardware:=true"
ON_ROBOT="timeout -s INT -k 5 10 ros2 topic echo --once --no-daemon"

case "$VARIANT" in
    mapping | explore) ;;
    navigate)
        if [[ "$LAUNCH_ARGS" != *map:=* ]]; then
            echo "navigate needs the saved map: map:=/root/data/maps/<name>.yaml" >&2
            exit 1
        fi
        ;;
    *) usage ;;
esac
$PRINT || "$ROOT/$ROBOT" check || exit 1
host robot "$ROBOT up && { $ROBOT start control; $ROBOT start sensors; $ROBOT log control; }"
host_staged stand "" "$ROBOT stand"

case "$VARIANT" in
    mapping)
        robot mapping "ros2 launch g1_navigation nav_stack.launch.py mode:=mapping hardware:=true$LAUNCH_ARGS"
        robot rviz "$NAV_RVIZ"
        robot teleop "wait_for_controller agile_controller && ros2 run teleop_twist_keyboard teleop_twist_keyboard"
        robot_staged "save map" "" "ros2 run nav2_map_server map_saver_cli -f /root/data/maps/map_\$(date +%Y-%m-%d_%H%M)"
        ;;
    navigate)
        robot moveit "ros2 launch g1_moveit_config move_group.launch.py"
        robot nav2 "$ROBOT_NAV$LAUNCH_ARGS"
        robot rviz "$NAV_RVIZ"
        robot "moveit rviz" "ros2 launch g1_moveit_config moveit_rviz.launch.py"
        host_staged arm "" "$ROBOT arm acquire"
        ;;
    explore)
        WORLD=" world_dir:=/root/data/worlds/lab_$(date +%Y-%m-%d_%H%M)"
        [[ "$UNSET_ARGS" != *" world_dir "* ]] || WORLD=""
        TRANSPORT="" RVIZ_ARGS=""
        # The image transports stay out: a subscriber to each made the camera encode them all.
        BAG_EXCLUDE='/controller_manager/(statistics|introspection_data)/.*|.*/(compressed|compressedDepth|theora|zstd)(/.*)?'
        if [[ $("$ROOT/$ROBOT" link) == wifi ]]; then
            # The raw camera alone would fill the WiFi twice over: JPEG color and lossless PNG depth
            # cross instead, and nothing here may subscribe to the raw images.
            TRANSPORT=" camera_transport:=compressed"
            RVIZ_ARGS=" --ros-args -r /camera/color/image_raw:=/decoded/camera/color/image_raw"
            # FAST-LIO's clouds and the Livox copy of the scan replay from /livox/lidar and its IMU.
            BAG_EXCLUDE='/controller_manager/(statistics|introspection_data)/.*|/decoded/.*|/livox/custom_msg|/cloud_(registered|registered_body|effected)_1|/Laser_map_1|/camera/(?!color/image_raw/compressed$|aligned_depth_to_color/image_raw/compressedDepth$).*(image_raw|image_rect_raw)(/.*)?'
        fi
                host server "./scripts/serve.sh canopy"
        robot canopy "wait_for 'the head camera' '$ON_ROBOT /camera/color/camera_info --field header.stamp.sec' && wait_for_port 'the semantic server' 5561 && ros2 launch g1_bringup world_model.launch.py$WORLD cameras:=head detector:=true$TRANSPORT$LAUNCH_ARGS"
        robot nav2 "wait_for 'the LiDAR' '$ON_ROBOT /livox/lidar --field header.stamp.sec' && ros2 launch g1_navigation nav_stack.launch.py mode:=mapping nav:=true tether_filter:=true hardware:=true"
        [[ "$LAUNCH_ARGS" == *"rviz:=false"* ]] || robot rviz "rviz2 -d /root/workspace/install/g1_bringup/share/g1_bringup/config/world_model.rviz$RVIZ_ARGS"
        robot_staged bag "wait_for_nav2" "ros2 bag record -a --exclude-regex '$BAG_EXCLUDE' --storage mcap --storage-preset-profile zstd_fast -o /root/data/bags/g1_\$(date +%Y-%m-%d_%H%M)_explore"
        [[ -z $TRANSPORT ]] || host_staged "robot bag" "" "$ROBOT bag explore"
        robot_staged explore "wait_for_nav2 && wait_for_controller agile_controller && wait_for_service /canopy/next_viewpoint" "ros2 run g1_orchestration g1_bt_executor --ros-args -p tree_file:=/root/workspace/install/g1_orchestration/share/g1_orchestration/trees/explore.xml"
        host guard "$ROBOT guard"
        ;;
esac
open_panes "The real G1: $VARIANT"
