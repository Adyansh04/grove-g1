"""canopy keeps a moved table's id across two runs of the apartment, as the world it saved says.

Two simulator runs, each the apartment with Nav2 on the committed map, the mock detector and
canopy saving into one world directory. The first looks at the coffee table from two places and
saves. Between the runs the table, with the mug and bowl on it, moves 3.5 m into the open middle
of the room (bringup.launch.py's move_bodies). The second resumes the saved world, looks at the table's new
place first and its old place after: the old place is seen empty, so the table found at the new
place keeps the first run's id, its history has a `moved` event, and no second coffee table stays.
"""

from __future__ import annotations

import math
import os
import signal
import subprocess
import tempfile
import time
import unittest

import launch_testing
import pytest
import rclpy
from action_msgs.msg import GoalStatus
from canopy_msgs.msg import WorldObject
from canopy_msgs.srv import FindObjects, ObjectHistory
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.client import Client
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

WORLD_DIR = tempfile.mkdtemp(prefix="canopy_world_changes_")
BRINGUP_TIMEOUT_S = 300.0
NAVIGATE_TIMEOUT_S = 180.0
# Long enough at each stop for the stillness gate, keyframes and the detector's round trip.
DWELL_S = 8.0
# After the gait controller activates, for the robot to stand on it before the first goal.
SETTLE_S = 5.0
MOVE = "coffee_table_1:2.5,2.45;mug_2:2.5,2.45;bowl_2:2.5,2.45"
OLD_PLACE = (-1.0, -3.95)
NEW_PLACE = (1.5, -1.5)
# Each place from two standing poses in open floor, none of which sees the other place within
# 3.5 m (canopy's miss_range).
OLD_VIEWS = ((1.5, -4.0), (1.2, -5.0))
NEW_VIEWS = ((1.5, 0.5), (-0.3, -0.6))


@pytest.mark.launch_test
def generate_test_description() -> LaunchDescription:
    # The runs are the test's own processes: this only holds the launch open while they go.
    hold = ExecuteProcess(cmd=["sleep", "infinity"])
    return LaunchDescription([hold, launch_testing.actions.ReadyToTest()])


def start_run(move_bodies: str) -> subprocess.Popen:
    """The apartment stack and canopy in a process group of their own, for stop() to end."""
    common = "world:=apartment cameras:=head,chest headless:=true rviz:=false"
    # ros2 launch refuses an argument with an empty value.
    moves = f" move_bodies:='{move_bodies}'" if move_bodies else ""
    command = (
        f"ros2 launch g1_bringup bringup.launch.py mode:=localization nav:=true {common} "
        f"arms_at_sides:=true{moves} & "
        f"ros2 launch g1_bringup world_model.launch.py world_dir:={WORLD_DIR} "
        "cameras:=head,chest detector:=mock describe:=false rviz:=false & wait"
    )
    return subprocess.Popen(["bash", "-c", command], start_new_session=True)


def stop(process: subprocess.Popen) -> None:
    """SIGINT to the process group, then SIGKILL past 30 s, so the next run starts alone."""
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def heading(view: tuple[float, float], place: tuple[float, float]) -> float:
    return math.atan2(place[1] - view[1], place[0] - view[0])


class WorldChangesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = Node("world_changes_test")
        cls.buffer = Buffer()
        cls.listener = TransformListener(cls.buffer, cls.node)
        cls.navigate = ActionClient(cls.node, NavigateToPose, "navigate_to_pose")
        cls.find = cls.node.create_client(FindObjects, "/canopy/find_objects")
        cls.history = cls.node.create_client(ObjectHistory, "/canopy/object_history")
        cls.save = cls.node.create_client(Trigger, "/canopy/save")
        cls.active = cls.node.create_client(Trigger, "/lifecycle_manager_navigation/is_active")
        cls.controllers = cls.node.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()
        rclpy.shutdown()

    def call(self, client: Client, request: object, timeout_s: float = 10.0) -> object:
        self.assertTrue(client.wait_for_service(timeout_sec=60.0), client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_s)
        self.assertTrue(future.done(), f"{client.srv_name} did not answer")
        return future.result()

    def wait_ready(self) -> None:
        deadline = time.time() + BRINGUP_TIMEOUT_S
        ready = False
        while not ready and time.time() < deadline:
            if self.active.wait_for_service(timeout_sec=1.0):
                answer = self.active.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(self.node, answer, timeout_sec=2.0)
                ready = answer.done() and answer.result().success
            if not ready:
                rclpy.spin_once(self.node, timeout_sec=0.5)
        self.assertTrue(ready, "Nav2 never became active")
        # Nav2 is up before the gait is: a goal sent then times out on a robot that cannot walk.
        walking = False
        while not walking and time.time() < deadline:
            if self.controllers.wait_for_service(timeout_sec=1.0):
                answer = self.controllers.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(self.node, answer, timeout_sec=2.0)
                walking = answer.done() and any(
                    c.name == "agile_controller" and c.state == "active"
                    for c in answer.result().controller
                )
            if not walking:
                rclpy.spin_once(self.node, timeout_sec=0.5)
        self.assertTrue(walking, "agile_controller never became active")
        end = time.time() + SETTLE_S
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.2)
        while time.time() < deadline:
            try:
                self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
                return
            except Exception:  # noqa: BLE001 - localization still settling
                rclpy.spin_once(self.node, timeout_sec=0.1)
        self.fail("map -> base_footprint never appeared")

    def look_from(self, view: tuple[float, float], place: tuple[float, float]) -> None:
        """Walks to @p view facing @p place, then stands for the camera."""
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60.0))
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = view[0]
        goal.pose.pose.position.y = view[1]
        yaw = heading(view, place)
        goal.pose.pose.orientation.z = math.sin(0.5 * yaw)
        goal.pose.pose.orientation.w = math.cos(0.5 * yaw)
        sent = self.navigate.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=10.0)
        handle = sent.result()
        self.assertTrue(handle is not None and handle.accepted, f"goal to {view} refused")
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=NAVIGATE_TIMEOUT_S)
        self.assertTrue(result.done(), f"no answer walking to {view}")
        self.assertEqual(
            result.result().status, GoalStatus.STATUS_SUCCEEDED, f"did not reach {view}"
        )
        end = time.time() + DWELL_S
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.2)

    def coffee_tables(self) -> list[WorldObject]:
        reply = self.call(self.find, FindObjects.Request(query="coffee table", max_results=10))
        return [o for o in reply.objects if o.label == "coffee table"]

    def test_a_moved_table_keeps_its_id_across_runs(self) -> None:
        first = start_run("")
        try:
            self.wait_ready()
            for view in OLD_VIEWS:
                self.look_from(view, OLD_PLACE)
            tables = self.coffee_tables()
            self.assertEqual(len(tables), 1, [t.id for t in tables])
            table_id = tables[0].id
            self.assertAlmostEqual(tables[0].pose.position.x, OLD_PLACE[0], delta=0.4)
            self.assertAlmostEqual(tables[0].pose.position.y, OLD_PLACE[1], delta=0.4)
            self.assertTrue(self.call(self.save, Trigger.Request()).success)
        finally:
            stop(first)
        # The DDS and zenoh state of the first run drains before the second starts.
        time.sleep(10.0)

        second = start_run(MOVE)
        try:
            self.wait_ready()
            for view in NEW_VIEWS:
                self.look_from(view, NEW_PLACE)
            for view in OLD_VIEWS:
                self.look_from(view, OLD_PLACE)
            tables = self.coffee_tables()
            self.assertEqual(len(tables), 1, [(t.id, t.pose.position.x) for t in tables])
            self.assertEqual(tables[0].id, table_id)
            self.assertAlmostEqual(tables[0].pose.position.x, NEW_PLACE[0], delta=0.4)
            self.assertAlmostEqual(tables[0].pose.position.y, NEW_PLACE[1], delta=0.4)
            story = self.call(self.history, ObjectHistory.Request(query=table_id, max_events=50))
            self.assertIn("moved", [event.kind for event in story.events], story.message)
        finally:
            stop(second)
