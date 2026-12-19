"""Headless sim suite: what the robot carries to another room stays one object in the world model.

The apartment with Nav2, the arm stack, the mission executor and canopy, all on mock detectors. The
mission of trees/missions/pick_and_place_apartment.xml takes the red mug from the dining table to
the tray on the office desk. canopy starts with an empty world, so it meets the mug at the table, is
told by the skills that a hand took it and where the hand let go, and looks at the desk before the
last step ends: the mug has kept its id, in the topics and on disk.

g1_bringup brings the stack up and is found at run time: it test-depends on this package, so it
cannot be declared here.

Run with `./scripts/manage.sh test --sim g1_orchestration`.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import tempfile
import time
import unittest

import launch_testing
import launch_testing.actions
import rclpy
from ament_index_python.packages import get_package_share_directory
from canopy_msgs.msg import ObjectEvent, WorldObject
from canopy_msgs.srv import FindObjects
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from nervros_interfaces.action import ExecuteMission
from nervros_interfaces.msg import RobotState
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future

WORLD_DIR = tempfile.mkdtemp(prefix="canopy_carried_object_")
# Nav2 is up and the arm taken by then; the executor starts after it, as the demos do.
STACK_SETTLE_S = 60.0
# launch_testing waits 15 s for ReadyToTest by default, less than this stack takes to settle.
READY_TIMEOUT_S = STACK_SETTLE_S + 30.0
MISSION_TIMEOUT_S = 900.0
# The tray on the desk, in the simulator's frame, which the committed map shares.
TRAY = (5.85, -5.07)


@launch_testing.ready_to_test_action_timeout(READY_TIMEOUT_S)
def generate_test_description() -> LaunchDescription:
    bringup = os.path.join(get_package_share_directory("g1_bringup"), "launch")
    orchestration = get_package_share_directory("g1_orchestration")
    stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, "bringup.launch.py")),
        launch_arguments={
            "hand_model": "dex3",
            "mode": "localization",
            "nav": "true",
            "moveit": "true",
            "manipulation": "true",
            "perception": "true",
            "detector": "mock",
            "phrases": "mug_4=red mug,tray_1=wooden tray",
            "world": "apartment",
            "cameras": "head,chest",
            "activate_arm": "true",
            "activate_arm_delay_s": "8.0",
            "headless": "true",
            "rviz": "false",
        }.items(),
    )
    world_model = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, "world_model.launch.py")),
        launch_arguments={
            "world": "apartment",
            "world_dir": WORLD_DIR,
            "cameras": "head,chest",
            "detector": "mock",
            "mock_still_frames": "true",
            "pace": "routine",
            "rviz": "false",
        }.items(),
    )
    executor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(orchestration, "launch", "nervros_executor.launch.py")
        ),
        launch_arguments={"hands_empty_on_attach": "true"}.items(),
    )
    return LaunchDescription(
        [
            stack,
            world_model,
            TimerAction(
                period=STACK_SETTLE_S,
                actions=[executor, launch_testing.actions.ReadyToTest()],
            ),
        ]
    )


class TestCarriedObject(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = Node("test_carried_object")
        cls.events: list[ObjectEvent] = []
        cls.node.create_subscription(ObjectEvent, "/canopy/object_events", cls.events.append, 200)
        cls.robot: RobotState | None = None
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.node.create_subscription(
            RobotState,
            "/nervros_executor/robot_state",
            lambda state: setattr(cls, "robot", state),
            latched,
        )
        cls.find = cls.node.create_client(FindObjects, "/canopy/find_objects")
        cls.execute = ActionClient(cls.node, ExecuteMission, "/nervros_executor/execute_mission")

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()
        rclpy.shutdown()

    def _wait(self, future: Future, timeout_s: float) -> object:
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_s)
        self.assertTrue(future.done(), f"no answer within {timeout_s} s")
        return future.result()

    def _run(self, name: str) -> ExecuteMission.Result:
        """Runs the mission file `name` of this package to its end."""
        share = get_package_share_directory("g1_orchestration")
        with open(os.path.join(share, "trees", "missions", name)) as file:
            xml = file.read()
        self.assertTrue(self.execute.wait_for_server(timeout_sec=90.0), "no execute_mission")
        # It refuses a mission until it has heard from the controllers.
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline and not (self.robot and self.robot.can_move):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertTrue(self.robot and self.robot.can_move, self.robot)
        goal = ExecuteMission.Goal(
            mission_id="sim-suite",
            tree_xml=xml,
            tree_sha256=hashlib.sha256(xml.encode()).hexdigest(),
            mode=ExecuteMission.Goal.MODE_EXECUTE,
        )
        handle = self._wait(self.execute.send_goal_async(goal), 30.0)
        self.assertTrue(handle.accepted, "the mission was not accepted")
        return self._wait(handle.get_result_async(), MISSION_TIMEOUT_S).result

    def _mugs_at(self, x: float, y: float) -> list[WorldObject]:
        """The mugs the world model has within 0.3 m of a point."""
        answer = self._wait(
            self.find.call_async(FindObjects.Request(query="mug", max_results=20)), 30.0
        )
        return [
            thing
            for thing in answer.objects
            if thing.label == "mug"
            and thing.state == WorldObject.STATE_ACTIVE
            and math.hypot(thing.pose.position.x - x, thing.pose.position.y - y) < 0.3
        ]

    def test_a_mug_carried_to_the_office_is_the_same_mug_there(self) -> None:
        self.assertTrue(self.find.wait_for_service(timeout_sec=60.0), "canopy is not up")
        result = self._run("pick_and_place_apartment.xml")
        self.assertEqual(
            result.outcome, ExecuteMission.Result.OUTCOME_SUCCESS, result.failure_reason
        )
        picked = [event.id for event in self.events if event.kind == "picked"]
        placed = [event.id for event in self.events if event.kind == "placed"]
        self.assertEqual(len(picked), 1, picked)
        self.assertEqual(placed, picked)

        mugs = self._mugs_at(*TRAY)
        self.assertEqual([mug.id for mug in mugs], picked)
        self.assertEqual(mugs[0].held_by, "")
        # A camera has seen it there since the hand let go, where belief would be 0.6.
        self.assertGreater(mugs[0].existence, 0.9)
        # Nothing looked for it on the dining table, or took it for a second mug on the way.
        self.assertEqual(
            [event.kind for event in self.events if event.id == picked[0]],
            ["appeared", "picked", "placed"],
        )

        with open(os.path.join(WORLD_DIR, "scene_graph.json")) as file:
            graph = {thing["id"]: thing for thing in json.load(file)["objects"]}
        self.assertIn(picked[0], graph)
        under = [graph[r["object"]]["label"] for r in graph[picked[0]]["relations"]]
        self.assertTrue({"desk", "tray"} & set(under), under)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info: launch_testing.ProcInfoHandler) -> None:
        # The simulator is killed rather than stopped cleanly; canopy must save and end on its own.
        for info in proc_info:
            if "world_model" in info.process_name:
                self.assertIn(info.returncode, (0, -2, -15), info.process_name)
