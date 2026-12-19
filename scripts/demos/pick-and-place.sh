#!/usr/bin/env bash
# Pick and place: docs/guides/pick-and-place.md.
#
#   ./scripts/demos/pick-and-place.sh <variant> [name:=value...] [--print]
#
#   in-place   pick the block at arm's length, hold it at carry, set it down beside where it was
#   mission    drive to the ball in the facility, pick it, carry it across, drop it in the box
#   sort       pick the red block from beside the blue one on the tabletop, into the box
#   apartment  carry the red mug from the dining table to the tray on the office desk, while the
#              world model follows it: held, put down, and the same object in another room
#   stop       end whichever demo is running
#
# The tree starts once the arm is acquired. name:=value arguments go to the bringup launch, such
# as detector:=vision for the mission. --print lists the commands instead of opening them.
source "$(dirname "$0")/../lib/panes.sh"
parse_args "$@"

# The demos pick with the Dex3 hands.
BRINGUP="ros2 launch g1_bringup bringup.launch.py hand_model:=dex3"
AT_ARMS_LENGTH="moveit:=true manipulation:=true pin_pelvis:=true odometry:=ground_truth activate_arm:=true activate_arm_delay_s:=40.0"
TREE="ros2 launch g1_orchestration mission.launch.py tree:="

case "$VARIANT" in
    in-place)
        container bringup "$BRINGUP world:=manipulation $AT_ARMS_LENGTH$LAUNCH_ARGS"
        container tree "wait_for_arm && ${TREE}pick_and_place_in_place.xml"
        ;;
    mission)
        container bringup "$BRINGUP mode:=localization nav:=true moveit:=true manipulation:=true perception:=true world:=navigation rviz:=true activate_arm:=true activate_arm_delay_s:=40.0 headless:=false$LAUNCH_ARGS"
        container tree "wait_for_nav2 && wait_for_arm && ${TREE}pick_and_place.xml"
        ;;
    sort)
        container bringup "$BRINGUP world:=tabletop perception:=true $AT_ARMS_LENGTH$LAUNCH_ARGS"
        container tree "wait_for_arm && ${TREE}sort_into_box.xml"
        ;;
    apartment)
        # canopy's own map of it would be in another frame than the mission's stations, so its world
        # starts empty on the committed map, and later runs carry on with it.
        container bringup "$BRINGUP mode:=localization nav:=true moveit:=true manipulation:=true perception:=true detector:=mock phrases:='mug_4=red mug,tray_1=wooden tray' world:=apartment cameras:=head,chest rviz:=false headless:=false activate_arm:=true activate_arm_delay_s:=8.0$LAUNCH_ARGS"
        container canopy "ros2 launch g1_bringup world_model.launch.py world:=apartment world_dir:=/root/data/worlds/pick-and-place cameras:=head,chest detector:=mock mock_still_frames:=true pace:=routine rviz:=true"
        container events "wait_for_service /canopy/look_now && ros2 topic echo /canopy/object_events"
        container executor "wait_for_nav2 && wait_for_arm && ros2 launch g1_orchestration nervros_executor.launch.py hands_empty_on_attach:=true"
        container mission "wait_for_service /nervros_executor/validate_mission && wait_for_service /canopy/look_now && ros2 run g1_orchestration send_mission.sh /root/workspace/src/g1_orchestration/trees/missions/pick_and_place_apartment.xml"
        ;;
    *) usage ;;
esac
open_panes "Pick and place: $VARIANT"
