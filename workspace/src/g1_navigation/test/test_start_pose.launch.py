"""g1_start_pose against a stand-in AMCL: no simulator.

Covers: AMCL's own start pose comes back with a spread, once AMCL is active; scans are weighed on
the spot, one at a time and as many as asked, with AMCL's transform held back; the node then exits
cleanly.
"""

import os
import threading
import unittest

import launch_testing.actions
import launch_testing.asserts
import launch_testing.util
import pytest
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from launch import LaunchDescription
from launch_ros.actions import Node
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import SetInitialPose
from rclpy.node import Node as RclpyNode
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Empty

PARAMS_FILE = os.path.join(os.environ["G1_NAVIGATION_CONFIG_DIR"], "localization.yaml")
with open(PARAMS_FILE) as _params:
    AMCL_PARAMS = yaml.safe_load(_params)["amcl"]["ros__parameters"]
SCANS = 4
START = {
    "global_frame_id": "map",
    "initial_pose.x": 1.0,
    "initial_pose.y": -2.0,
    "initial_pose.yaw": 0.5,
    # As the stack starts it: held back, or its first scan would send the given start.
    "tf_broadcast": AMCL_PARAMS["tf_broadcast"],
}


@pytest.mark.launch_test
def generate_test_description():
    start_pose = Node(
        package="g1_navigation",
        executable="g1_start_pose",
        name="g1_start_pose",
        parameters=[PARAMS_FILE, {"scans": SCANS}],
    )
    return (
        LaunchDescription(
            [
                start_pose,
                # launch_testing fails a test during which the last process ends.
                launch_testing.util.KeepAliveProc(),
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {"start_pose": start_pose},
    )


class StandInAmcl(RclpyNode):
    """AMCL's services, inactive at first; the first scan comes later than the first request."""

    def __init__(self):
        super().__init__("amcl")
        for name, value in START.items():
            self.declare_parameter(name, value)
        self.asked, self.given, self.updates = 0, [], []
        self.poses = self.create_publisher(
            PoseWithCovarianceStamped,
            "amcl_pose",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_service(GetState, "amcl/get_state", self.state)
        self.create_service(SetInitialPose, "set_initial_pose", self.set_pose)
        self.create_service(Empty, "request_nomotion_update", self.update)

    def state(self, _, response):
        self.asked += 1
        active = self.asked > 3
        response.current_state.id = (
            State.PRIMARY_STATE_ACTIVE if active else State.PRIMARY_STATE_INACTIVE
        )
        return response

    def set_pose(self, request, response):
        self.given.append((self.asked, request.pose))
        return response

    def update(self, _, response):
        self.updates.append(self.get_parameter("tf_broadcast").value)
        if len(self.updates) > 1:
            self.poses.publish(PoseWithCovarianceStamped())
        return response


class StartPoseTest(unittest.TestCase):
    def test_amcl_is_given_its_start_with_a_spread_and_weighs_scans(self, proc_info, start_pose):
        rclpy.init()
        amcl = StandInAmcl()
        spinning = threading.Thread(target=rclpy.spin, args=(amcl,), daemon=True)
        spinning.start()
        try:
            proc_info.assertWaitForShutdown(process=start_pose, timeout=30)
            sent_at_the_end = amcl.get_parameter("tf_broadcast").value
        finally:
            rclpy.shutdown()
            spinning.join()
        self.assertEqual(len(amcl.given), 1)
        asked, pose = amcl.given[0]
        self.assertGreater(asked, 3, "the pose came before AMCL was active")
        self.assertEqual(pose.header.frame_id, "map")
        self.assertEqual((pose.pose.pose.position.x, pose.pose.pose.position.y), (1.0, -2.0))
        self.assertAlmostEqual(pose.pose.pose.orientation.z, 0.2474, places=3)
        self.assertGreater(min(pose.pose.covariance[i] for i in (0, 7, 35)), 0.0)
        # The first request met no scan, so it does not count.
        self.assertEqual(amcl.updates, [False] * (SCANS + 1))
        self.assertTrue(sent_at_the_end)


@launch_testing.post_shutdown_test()
class StartPoseExitTest(unittest.TestCase):
    def test_it_exits_cleanly(self, proc_info, start_pose):
        launch_testing.asserts.assertExitCodes(proc_info, process=start_pose)
