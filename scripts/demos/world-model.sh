#!/usr/bin/env bash
# Exploring a building and asking what is where: docs/guides/world-model.md.
#
#   ./scripts/demos/world-model.sh <variant> [name:=value...] [--print]
#
#   mock     explore with masks cut from the simulator's truth; no GPU
#   real     the same with the real models, served on the host (canopy's servers/setup.sh first)
#   search   look for one thing with canopy's target_search and the mock masks: target:=forklift
#   patrol   move furniture, then patrol the world mock saved with canopy's reverify strategy:
#            what moved keeps its id. move_bodies:=name:dx,dy;... picks what moves (in the
#            apartment, the coffee table and an armchair when none is given)
#   editor   check the saved world by hand in canopy's map editor
#   stop     end whichever demo is running
#
# world:= picks the building: apartment (the default), studio (small, for a quick look), home,
# warehouse, or another of g1_bringup/worlds. Each keeps its world in data/worlds/<world>, which the
# next run resumes; world_dir:= saves and resumes nothing. Both explorations read the head and
# chest cameras, as the acceptance test does. Other name:=value arguments go to both launches, such
# as rviz:=false or strategy:=two_pass. --print lists the commands instead of opening them. The
# real G1's exploration: scripts/robot/demo.sh explore.
# Fetch the worlds' assets once first: ./scripts/setup-world-assets.sh
source "$(dirname "$0")/../lib/panes.sh"
parse_args "$@"
take_arg world apartment
SIM_WORLD=$TAKEN
take_arg target ""
TARGET=$TAKEN
take_arg move_bodies ""
MOVES=$TAKEN
WORLDS=$ROOT/workspace/src/g1_bringup/worlds
if [[ ! "$SIM_WORLD" =~ ^[a-z0-9_]+$ || ! -f "$WORLDS/$SIM_WORLD.truth.yaml" ]]; then
    echo "world:= is one of: $(cd "$WORLDS" && printf '%s\n' *.truth.yaml | sed 's/\.truth\.yaml$//' | paste -sd ' ')" >&2
    exit 1
fi

WORLD_DIR=/root/data/worlds/$SIM_WORLD
HOST_WORLD=$ROOT/data/worlds/$SIM_WORLD
WORLD=" world_dir:=$WORLD_DIR"
[[ "$UNSET_ARGS" != *" world_dir "* ]] || WORLD=""
[[ -z "$WORLD" ]] || check_world "$HOST_WORLD"
CAMERAS="cameras:=head,chest"
SIM="nav:=true world:=$SIM_WORLD headless:=true arms_at_sides:=true $CAMERAS"
BRINGUP="ros2 launch g1_bringup bringup.launch.py mode:=mapping $SIM$LAUNCH_ARGS"
# world:= names the truth file the mock detector cuts its masks from.
CANOPY="ros2 launch g1_bringup world_model.launch.py$WORLD world:=$SIM_WORLD rviz:=true $CAMERAS"
TREES="\$(ros2 pkg prefix g1_orchestration)/share/g1_orchestration/trees"
READY="wait_for_nav2 && wait_for_service /canopy/next_viewpoint"
EXPLORE="$READY && ros2 run g1_orchestration g1_bt_executor --ros-args -p tree_file:=$TREES/explore.xml"
case "$SIM_WORLD" in
    apartment) QUERY="{query: dustbin, room: office}" ;;
    home) QUERY="{query: toilet}" ;;
    warehouse) QUERY="{query: forklift}" ;;
    studio) QUERY="{query: mug}" ;;
    *) QUERY="{query: chair}" ;;
esac
[[ -z "$TARGET" ]] || QUERY="{query: $TARGET}"
ASK="ros2 service call /canopy/find_objects canopy_msgs/srv/FindObjects '$QUERY'"

case "$VARIANT" in
    mock)
        container bringup "$BRINGUP"
        container canopy "$CANOPY detector:=mock$LAUNCH_ARGS"
        container explore "$EXPLORE"
        staged ask "wait_for_service /canopy/find_objects" "$ASK"
        ;;
    real)
        container bringup "$BRINGUP"
        # SAM 3.1 (in TensorRT, started by the launch) leaves no room for the offline describer on a
        # 12 GB GPU; the server only embeds and describes.
        host server "./scripts/serve.sh canopy --describer gemini"
        container canopy "wait_for_port 'the semantic server' 5561 && $CANOPY detector:=true describe:=true$LAUNCH_ARGS"
        container explore "$EXPLORE"
        staged ask "wait_for_service /canopy/find_objects" "$ASK"
        ;;
    search)
        if [[ ! "$TARGET" =~ ^[A-Za-z0-9_-][A-Za-z0-9\ _-]*$ ]]; then
            echo "search needs target:=, letters, digits, spaces, - and _, such as target:=forklift" >&2
            exit 1
        fi
        # The executor takes a tree file, so the search's target goes into one of its own.
        TREE="<root BTCPP_format='4' main_tree_to_execute='Search'><include path='%s/library/SearchFor.xml'/><BehaviorTree ID='Search'><SubTree ID='SearchFor' target='%s'/></BehaviorTree></root>"
        SEARCH="$READY && printf \"$TREE\" $TREES $(printf '%q' "$TARGET") >/tmp/search-tree.xml && ros2 run g1_orchestration g1_bt_executor --ros-args -p tree_file:=/tmp/search-tree.xml"
        container bringup "$BRINGUP"
        container canopy "$CANOPY detector:=mock$LAUNCH_ARGS"
        container search "$SEARCH"
        staged ask "wait_for_service /canopy/find_objects" "$ASK"
        ;;
    patrol)
        if [[ -z "$WORLD" || ! -f "$HOST_WORLD/map.yaml" ]]; then
            echo "patrol resumes the world mock saves; run: $0 mock world:=$SIM_WORLD" >&2
            exit 1
        fi
        if [[ -z "$MOVES" ]]; then
            if [[ "$SIM_WORLD" != apartment ]]; then
                echo "patrol in the $SIM_WORLD needs move_bodies:=name:dx,dy;... (bodies of its scene)" >&2
                exit 1
            fi
            # The coffee table 3.5 m across the living room, with what stands on it, and an armchair.
            MOVES="coffee_table_1:2.5,2.45;mug_2:2.5,2.45;bowl_2:2.5,2.45;armchair_1:0,2.0"
        fi
        # On the saved map: the robot localizes where the world was mapped, so the old places line up.
        container bringup "ros2 launch g1_bringup bringup.launch.py mode:=localization map:=$WORLD_DIR/map.yaml $SIM move_bodies:=$(printf '%q' "$MOVES")$LAUNCH_ARGS"
        container canopy "$CANOPY detector:=mock strategy:=reverify canopy_params:=\$(ros2 pkg prefix g1_bringup)/share/g1_bringup/config/world_model_patrol.yaml$LAUNCH_ARGS"
        container patrol "$EXPLORE"
        container moves "wait_for_service /canopy/next_viewpoint && ros2 topic echo /canopy/object_events"
        ;;
    editor)
        if [[ ! -f "$HOST_WORLD/world.yaml" ]]; then
            echo "no saved world in data/worlds/$SIM_WORLD; run: $0 mock world:=$SIM_WORLD" >&2
            exit 1
        fi
        host editor "python3 workspace/src/canopy/editor/canopy_editor.py data/worlds/$SIM_WORLD"
        ;;
    *) usage ;;
esac
open_panes "World model: $VARIANT"
