#!/usr/bin/env python3
"""Runs the grasp source against a stand-in for graspgenx_inference; no simulator, GPU or model.

Catches a wrong frame, a wrong object or a wrong mirror, which would otherwise look like a model
producing bad grasps.
"""

import unittest

import launch_testing
import numpy as np
import pytest
import rclpy
from canopy_msgs.msg import InstanceMask, InstanceMaskArray
from geometry_msgs.msg import TransformStamped
from graspgenx_inference_msgs.msg import Grasp
from graspgenx_inference_msgs.srv import ProposeGrasps
from launch import LaunchDescription
from launch_ros.actions import Node
from rclpy.duration import Duration
from rclpy.node import Node as RclpyNode
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from sensor_msgs_py import point_cloud2
from tf2_ros import StaticTransformBroadcaster

from g1_msgs.srv import GenerateGrasps

DEPTH_TOPIC = "/camera/aligned_depth_to_color/image_raw"
INFO_TOPIC = "/camera/aligned_depth_to_color/camera_info"
MASK_TOPIC = "/g1_object_geometry/tracked_masks"
CAMERA = "camera_depth_optical_frame"
WIDTH, HEIGHT = 64, 48
FOCAL = 432.98
DEPTH_M = 0.5
CAMERA_HEIGHT_M = 1.2
OBJECT_ID = "red_block_0"
#: One source as configured for one hand, one that mirrors, one whose model is not there and one
#: whose model takes a request and never answers.
SOURCES = {
    "plain": {},
    "mirroring": {"mirror_other_hand": True},
    "alone": {},
    "waiting": {"model_timeout_s": 1.0},
}
MODELS = {"alone": "/nobody", "waiting": "/silent"}
#: The stand-in's grasps, best first: an offset from the points' centre and a turn about z, degrees.
GRASPS = (((0.0, 0.0, 0.0), 0.0, 0.91), ((0.01, -0.02, 0.03), 30.0, 0.64))


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription(
        [
            Node(
                package="g1_perception",
                executable="g1_grasp_source",
                name=f"grasp_source_{name}",
                output="screen",
                remappings=[
                    ("tracked_masks", MASK_TOPIC),
                    ("depth/image_raw", DEPTH_TOPIC),
                    ("depth/camera_info", INFO_TOPIC),
                    ("propose_grasps", MODELS.get(name, "/propose_grasps")),
                ],
                parameters=[parameters],
            )
            for name, parameters in SOURCES.items()
        ]
        + [launch_testing.actions.ReadyToTest()]
    )


def _rotation(q):
    """A geometry_msgs Quaternion as a 3x3 rotation matrix."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class TestGraspSource(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = RclpyNode("grasp_source_probe")
        cls.sent = None
        cls.refusal = ""
        cls.model = cls.node.create_service(ProposeGrasps, "/propose_grasps", cls._propose)
        cls.depth = cls.node.create_publisher(Image, DEPTH_TOPIC, qos_profile_sensor_data)
        cls.info = cls.node.create_publisher(CameraInfo, INFO_TOPIC, qos_profile_sensor_data)
        cls.masks = cls.node.create_publisher(InstanceMaskArray, MASK_TOPIC, 2)
        # The camera looks along odom's x, level, 1.2 m up.
        cls.tf = StaticTransformBroadcaster(cls.node)
        at = TransformStamped()
        at.header.frame_id, at.child_frame_id = "odom", CAMERA
        at.transform.translation.z = CAMERA_HEIGHT_M
        q = at.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        cls.tf.sendTransform(at)
        cls.clients = {
            name: cls.node.create_client(GenerateGrasps, f"/grasp_source_{name}/generate_grasps")
            for name in SOURCES
        }
        for client in cls.clients.values():
            if not client.wait_for_service(timeout_sec=60.0):
                raise AssertionError("a grasp source never came up")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _propose(cls, request, response):
        cls.sent = request
        if cls.refusal:
            response.message = cls.refusal
            return response
        points = point_cloud2.read_points_numpy(request.object_cloud, ("x", "y", "z"))
        centre = points.mean(axis=0)
        for offset, turn, score in GRASPS:
            grasp = Grasp(score=score)
            p = grasp.pose.position
            p.x, p.y, p.z = (float(v) for v in centre + offset)
            grasp.pose.orientation.z = float(np.sin(np.radians(turn) / 2))
            grasp.pose.orientation.w = float(np.cos(np.radians(turn) / 2))
            response.grasps.append(grasp)
        response.header = request.object_cloud.header
        response.success = True
        return response

    def _publish(self, label=OBJECT_ID, ahead_s=0.0, masks=True, rounds=5):
        """Publishes depth, intrinsics and one mask on one stamp, several times over.

        A freshly matched best-effort subscription can drop the first message.
        """
        deadline = self.node.get_clock().now() + Duration(seconds=30.0)
        while any(p.get_subscription_count() < 3 for p in (self.depth, self.info, self.masks)):
            self.assertLess(self.node.get_clock().now(), deadline, "a source never subscribed")
            rclpy.spin_once(self.node, timeout_sec=0.1)
        for _ in range(rounds):
            depth = self._publish_once(label, ahead_s, masks)
        return depth

    def _publish_once(self, label, ahead_s, masks):
        depth = Image(height=HEIGHT, width=WIDTH, encoding="32FC1", step=WIDTH * 4)
        depth.header.stamp = (self.node.get_clock().now() + Duration(seconds=ahead_s)).to_msg()
        depth.header.frame_id = CAMERA
        depth.data = np.full(HEIGHT * WIDTH, DEPTH_M, np.float32).tobytes()
        self.depth.publish(depth)
        info = CameraInfo(header=depth.header, height=HEIGHT, width=WIDTH)
        info.k = [FOCAL, 0.0, 32.0, 0.0, FOCAL, 24.0, 0.0, 0.0, 1.0]
        self.info.publish(info)
        if masks:
            instance = InstanceMask(label=label, score=0.9, data=[255] * (12 * 10))
            instance.roi.x_offset, instance.roi.y_offset = 20, 16
            instance.roi.width, instance.roi.height = 12, 10
            cut = InstanceMaskArray(header=depth.header, image_width=WIDTH, image_height=HEIGHT)
            cut.instances.append(instance)
            self.masks.publish(cut)
        for _ in range(10):
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return depth

    def _call(self, object_id=OBJECT_ID, hand="right", source="plain"):
        request = GenerateGrasps.Request(object_id=object_id, hand=hand)
        future = self.clients[source].call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=30.0)
        self.assertIsNotNone(future.result(), "the source never answered")
        return future.result()

    def test_01_the_model_gets_the_objects_points_with_z_up(self):
        depth = self._publish()

        result = self._call()

        self.assertTrue(result.ok, result.message)
        self.assertEqual(type(self).sent.object_cloud.header.frame_id, "odom")
        points = point_cloud2.read_points_numpy(type(self).sent.object_cloud, ("x", "y", "z"))
        # The mask's 12 x 10 pixels less the one eroded all round, seen level from 1.2 m up.
        self.assertEqual(len(points), 10 * 8)
        across = (25.5 - 32.0) * DEPTH_M / FOCAL
        down = (20.5 - 24.0) * DEPTH_M / FOCAL
        np.testing.assert_allclose(
            points.mean(axis=0), [DEPTH_M, -across, CAMERA_HEIGHT_M - down], atol=1e-4
        )
        self.assertEqual(result.header.frame_id, "odom")
        self.assertEqual(result.header.stamp, depth.header.stamp)

    def test_02_the_grasps_come_back_as_the_model_gave_them_best_first(self):
        self._publish()

        result = self._call()

        self.assertTrue(result.ok, result.message)
        np.testing.assert_allclose(result.scores, [g[2] for g in GRASPS], atol=1e-6)
        first, second = (
            np.array([g.position.x, g.position.y, g.position.z]) for g in result.grasps
        )
        np.testing.assert_allclose(second - first, GRASPS[1][0], atol=1e-5)
        self.assertAlmostEqual(result.grasps[1].orientation.z, np.sin(np.radians(15.0)), places=5)

    def test_03_an_unknown_object_is_refused_and_says_what_is_there(self):
        self._publish()

        result = self._call(object_id="green_cylinder_0")

        self.assertFalse(result.ok)
        self.assertIn("green_cylinder_0", result.message)
        self.assertIn(OBJECT_ID, result.message)

    def test_04_the_other_hand_is_refused_unless_mirroring_is_on(self):
        self._publish()

        result = self._call(hand="left")

        self.assertFalse(result.ok)
        self.assertIn("right", result.message)
        self.assertIn("mirror_other_hand", result.message)

    def test_05_the_bare_name_on_objects_is_the_track_it_names(self):
        self._publish()

        # LookFor hands on red_block, which /objects lists beside the track red_block_0.
        result = self._call(object_id="red_block")

        self.assertTrue(result.ok, result.message)

    def test_06_the_other_hand_gets_the_mirror_image_of_its_grasps(self):
        self._publish()

        right = self._call(hand="right", source="mirroring")
        left = self._call(hand="left", source="mirroring")

        self.assertTrue(right.ok, right.message)
        self.assertTrue(left.ok, left.message)
        self.assertIn("mirrored", left.message)
        # The stand-in grasps the centre of the points it is sent: the mirrored scene's, reflected
        # back, is the object's own.
        at, expected = left.grasps[0].position, right.grasps[0].position
        np.testing.assert_allclose(
            [at.x, at.y, at.z], [expected.x, expected.y, expected.z], atol=1e-5
        )
        # The second grasp's offset along y comes back reversed.
        self.assertAlmostEqual(
            left.grasps[1].position.y, right.grasps[1].position.y + 0.04, places=5
        )
        # A hand's own x axis is reversed as well as the scene's y, so its frame stays right-handed.
        right_axes = _rotation(right.grasps[1].orientation)
        left_axes = _rotation(left.grasps[1].orientation)
        np.testing.assert_allclose(
            left_axes, np.diag([1, -1, 1]) @ right_axes @ np.diag([-1, 1, 1]), atol=1e-5
        )
        self.assertAlmostEqual(float(np.linalg.det(left_axes)), 1.0, places=5)

    def test_07_a_refusal_of_the_model_reaches_the_caller(self):
        self._publish()
        type(self).refusal = "12 points on the object, the model needs 100"

        result = self._call()
        type(self).refusal = ""

        self.assertFalse(result.ok)
        self.assertIn("the model needs 100", result.message)

    def test_08_without_a_model_the_request_is_refused_at_once(self):
        self._publish()

        result = self._call(source="alone")

        self.assertFalse(result.ok)
        self.assertIn("/nobody", result.message)

    def test_09_a_model_that_never_answers_is_not_waited_for_for_ever(self):
        # Nobody spins its node: it is there and takes the request, as a process that hangs.
        hung = RclpyNode("hung_model")
        hung.create_service(ProposeGrasps, "/silent", lambda _, response: response)
        client = self.node.create_client(ProposeGrasps, "/silent")
        self.assertTrue(client.wait_for_service(timeout_sec=10.0))
        self._publish()

        result = self._call(source="waiting")
        hung.destroy_node()

        self.assertFalse(result.ok)
        self.assertIn("did not answer within 1 s", result.message)

    def test_10_masks_long_behind_the_camera_are_refused(self):
        # Last: the camera's clock runs ahead from here on.
        self._publish()
        self._publish(ahead_s=10.0, masks=False)

        result = self._call()

        self.assertFalse(result.ok)
        self.assertIn("behind the camera", result.message)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_processes_exit_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
