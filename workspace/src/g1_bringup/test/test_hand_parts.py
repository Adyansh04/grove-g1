"""hand_parts.pair_hands: each hand controller with the component that owns its joints."""

import os
import sys

from controller_manager_msgs.msg import ControllerState, HardwareComponentState, HardwareInterface
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
from hand_parts import pair_hands  # noqa: E402


def controller(name, interfaces):
    return ControllerState(name=name, required_command_interfaces=interfaces)


def component(name, interfaces):
    return HardwareComponentState(
        name=name, command_interfaces=[HardwareInterface(name=i) for i in interfaces]
    )


def lists(controllers, components):
    return (
        ListControllers.Response(controller=controllers),
        ListHardwareComponents.Response(component=components),
    )


def test_pair_hands_matches_each_hand_to_the_component_of_its_joints():
    replies = lists(
        [
            controller("left_hand_controller", ["L_index/position", "L_thumb/position"]),
            controller("right_hand_controller", ["R_index/position"]),
            controller("arm_trajectory_controller", ["left_shoulder/position"]),
        ],
        [
            component("G1LowCmdSystem", ["left_shoulder/position"]),
            component("left_inspire", ["L_index/position", "L_thumb/position", "L_ring/position"]),
            component("right_inspire", ["R_index/position", "R_ring/position"]),
        ],
    )
    assert pair_hands(*replies) == [
        ("left_inspire", "left_hand_controller"),
        ("right_inspire", "right_hand_controller"),
    ]


def test_pair_hands_leaves_out_a_hand_no_component_owns_whole():
    replies = lists(
        [controller("right_hand_controller", ["R_index/position", "R_thumb/position"])],
        [component("right_inspire", ["R_index/position"])],
    )
    assert pair_hands(*replies) == []


def test_pair_hands_leaves_out_a_hand_controller_without_interfaces():
    replies = lists(
        [controller("left_hand_controller", [])],
        [component("left_inspire", ["L_index/position"])],
    )
    assert pair_hands(*replies) == []


def test_pair_hands_of_empty_lists_is_empty():
    assert pair_hands(*lists([], [])) == []
