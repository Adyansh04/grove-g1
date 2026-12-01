#!/usr/bin/env bash
# Exploring a building and asking what is where: docs/guides/world-model.md.
#
#   ./scripts/demos/world-model.sh <variant> [name:=value...] [--print]
#
#   mock     explore the apartment with masks cut from the simulator's truth; no GPU
#   real     the same with the real models, served on the host (canopy's servers/setup.sh first)
#   editor   check the saved world by hand in canopy's map editor
#   stop     end whichever demo is running
#
# Both explorations read the head and chest cameras, as the acceptance test does.
# name:=value arguments go to both launches, such as rviz:=false; world_dir:= saves nothing.
# --print lists the commands instead of opening them. The real G1's exploration:
# scripts/robot/demo.sh explore. Fetch the apartment's assets once first:
# ./scripts/setup-world-assets.sh
source "$(dirname "$0")/../lib/panes.sh"
parse_args "$@"

WORLD=" world_dir:=/root/data/worlds/apartment"
[[ "$UNSET_ARGS" != *" world_dir "* ]] || WORLD=""
CAMERAS="cameras:=head,chest"
BRINGUP="ros2 launch g1_bringup bringup.launch.py mode:=mapping nav:=true world:=apartment headless:=true arms_at_sides:=true $CAMERAS$LAUNCH_ARGS"
EXPLORE="wait_for_nav2 && wait_for_service /canopy/next_viewpoint && ros2 run g1_orchestration g1_bt_executor --ros-args -p tree_file:=\$(ros2 pkg prefix g1_orchestration)/share/g1_orchestration/trees/explore.xml"
ASK="ros2 service call /canopy/find_objects canopy_msgs/srv/FindObjects '{query: dustbin, room: office}'"

case "$VARIANT" in
    mock)
        container bringup "$BRINGUP"
        container canopy "ros2 launch g1_bringup world_model.launch.py$WORLD rviz:=true detector:=mock $CAMERAS$LAUNCH_ARGS"
        container explore "$EXPLORE"
        staged ask "wait_for_service /canopy/find_objects" "$ASK"
        ;;
    real)
        container bringup "$BRINGUP"
        # SAM 3.1 (in TensorRT, started by the launch) leaves no room for the offline describer on a
        # 12 GB GPU; the server only embeds and describes.
        host server "./scripts/serve.sh canopy --describer gemini"
        container canopy "wait_for_port 'the semantic server' 5561 && ros2 launch g1_bringup world_model.launch.py$WORLD rviz:=true detector:=true describe:=true $CAMERAS$LAUNCH_ARGS"
        container explore "$EXPLORE"
        staged ask "wait_for_service /canopy/find_objects" "$ASK"
        ;;
    editor)
        host editor "python3 workspace/src/canopy/editor/canopy_editor.py data/worlds/apartment"
        ;;
    *) usage ;;
esac
open_panes "World model: $VARIANT"
