"""Numbers that must agree across packages, where neither package's own tests can see the pair.

No simulator, no ROS graph.
"""

import os

import yaml


def _parameters(package, name, node):
    directory = os.path.join(os.environ["G1_SOURCE_DIR"], package, "config")
    with open(os.path.join(directory, name)) as handle:
        return yaml.safe_load(handle)[node]["ros__parameters"]


def test_one_width_splits_tables_from_objects():
    # Perception publishes anything wider as a surface; the approach closes on such a box's edge
    # and the place sets things down on it rather than into it. One disagreeing package
    # mistakes a tray for a table, or a table for something to walk up to and grasp.
    widths = {
        "g1_perception max_extent_m": _parameters(
            "g1_perception", "g1_object_geometry.yaml", "g1_object_geometry"
        )["max_extent_m"],
        "g1_locomotion surface_min_extent_m": _parameters(
            "g1_locomotion", "g1_base_approach.yaml", "g1_base_approach"
        )["surface_min_extent_m"],
        "g1_manipulation place_container_max_m": _parameters(
            "g1_manipulation", "g1_manipulation_server.yaml", "g1_manipulation_server"
        )["place_container_max_m"],
    }
    assert len(set(widths.values())) == 1, widths


def _merged(package, base, overlay, node):
    parameters = dict(_parameters(package, base, node))
    if overlay:
        parameters.update(_parameters(package, overlay, node))
    return parameters


def test_every_hand_given_generated_grasps_is_one_the_grasp_source_answers():
    # The server asks the source for each arm in generated_grasp_arms; the source answers its own
    # hand, and the other only when it mirrors. A disagreement fails every pick on that side.
    for overlay in ("", "_inspire"):
        server = _merged(
            "g1_manipulation",
            "g1_manipulation_server.yaml",
            overlay and f"g1_manipulation_server{overlay}.yaml",
            "g1_manipulation_server",
        )
        source = _merged(
            "g1_perception",
            "g1_grasp_source.yaml",
            overlay and f"g1_grasp_source{overlay}.yaml",
            "g1_grasp_source",
        )
        answered = {source["hand"]} | (
            {"left", "right"} if source.get("mirror_other_hand", False) else set()
        )
        assert set(server["generated_grasp_arms"]) <= answered, (overlay, server, source)


def test_a_hand_move_and_its_plan_fit_the_executors_move_hand_time():
    # The executor reports MoveHand's longest run to the agent, which sizes a taught skill's time
    # by it: a hand move slower than that is cut off by the skill's timeout mid-motion.
    server = _parameters("g1_manipulation", "g1_manipulation_server.yaml", "g1_manipulation_server")
    entries = _parameters("g1_orchestration", "nervros_executor.yaml", "nervros_executor")[
        "learnable_leaf_times_s"
    ]
    times = dict(entry.rsplit(":", 1) for entry in entries)
    assert server["planning_time_s"] + server["move_hand_max_s"] <= float(times["MoveHand"])


def test_the_stand_in_offers_the_servers_top_grasp():
    # The server refuses a generated grasp whose grip lands more than max_grip_offset_m from the
    # object's centre, and the arm cannot reach one turned round: the stand-in's grips land near the
    # centre, with the palm as in the server's own top grasp.
    server = _parameters("g1_manipulation", "g1_manipulation_server.yaml", "g1_manipulation_server")
    stand_in = _parameters("g1_perception", "g1_mock_grasp_source.yaml", "g1_mock_grasp_source")
    _, _, grip_depth_m, _, _, yaw_rad = server["graspgen_to_grasp_frame_xyz_rpy"]
    grip_above_centre_m = stand_in["gripper_above_centre_m"] - grip_depth_m
    assert 0.0 <= grip_above_centre_m < server["max_grip_offset_m"]
    assert stand_in["top_grasp_yaw_rad"] == yaw_rad
