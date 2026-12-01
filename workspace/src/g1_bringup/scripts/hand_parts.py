"""The hand controllers and the hardware components that own their joints, for activate_arm and
deactivate_arm.

Each hand's component is found from the joints its controller drives, so the Dex3 and the Inspire
hands are acquired and released alike. g1_orchestration's arm authority pairs them the same way
(pairHands; test_authority_drift holds the controller names equal).
"""

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents

HAND_CONTROLLERS = ("left_hand_controller", "right_hand_controller")


def pair_hands(
    controllers: ListControllers.Response, hardware: ListHardwareComponents.Response
) -> list[tuple[str, str]]:
    """Return (component, controller) for each hand controller and the components it commands.

    A hand controller with no command interfaces, or one whose interfaces no component has, is
    left out.
    """
    pairs = []
    for controller in controllers.controller:
        wanted = set(controller.required_command_interfaces)
        if controller.name not in HAND_CONTROLLERS or not wanted:
            continue
        pairs += [
            (component.name, controller.name)
            for component in hardware.component
            if wanted <= {interface.name for interface in component.command_interfaces}
        ]
    return pairs


def hand_components(node, list_client, hardware_client, timeout_s: float) -> list[tuple[str, str]]:
    """Return the running stack's hand pairs, as pair_hands gives them.

    Args:
        node: The node that spins for the replies.
        list_client: A client of the controller manager's list_controllers.
        hardware_client: A client of its list_hardware_components.
        timeout_s: How long each service may take to appear and to answer, in seconds.

    Returns:
        The pairs, or an empty list when the controller manager does not answer.
    """
    replies = []
    for client, request in (
        (list_client, ListControllers.Request()),
        (hardware_client, ListHardwareComponents.Request()),
    ):
        if not client.wait_for_service(timeout_sec=timeout_s):
            return []
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
        if not future.done() or future.result() is None:
            return []
        replies.append(future.result())
    return pair_hands(*replies)
