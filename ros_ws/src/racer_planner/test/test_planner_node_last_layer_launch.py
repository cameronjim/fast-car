"""L3: the planner node with dynamics_adaptation last_layer (PLAN_PNP2 P7) on a bundle with a 4-8-8-2
residual starts and drives, publishes its last-layer status on /pnp/dynamics/last_layer at the first
solve (the bundle's own last layer) and once per /pnp/lap/event, and after an unclean lap the
override is the bundle's again. It never publishes the speed adaptation's topic. The bundle file
is not changed (its checksum still matches after the run)."""

from __future__ import annotations

import os

os.environ.setdefault("ROS_DOMAIN_ID", "158")

import hashlib
import signal
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import pytest

# Skips cleanly under a bare `uv run pytest` (no ROS); runs for real under colcon test.
pytest.importorskip("rclpy")

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import planner_launch_common as common
import rclpy
from launch_ros.actions import Node as LaunchNode
from racer_pnp_msgs.msg import LapEvent, PlannerStatus
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray

_ROOT = Path(tempfile.mkdtemp(prefix="racer_planner_l3_ll_"))
_BUNDLE = _ROOT / "residual8"
common.make_fixture.make_bundle(
    _BUNDLE,
    common.VEHICLE,
    residual_on=True,
    nominal=common.make_fixture.NOMINAL,
    v_max=common.V_MAX_VALIDITY,
    hidden=8,
    model_id="dyn-l3-ll-v0-2026-12-05",
)
_SHA = hashlib.sha256((_BUNDLE / "residual_mlp.f32").read_bytes()).hexdigest()
H = 8
HEAD = 14


def _bundle_last_layer() -> list[float]:
    """W3 [2, 8] and b3 [2] of the f32 payload in the planner's row layout [W3[i], b3[i]]."""
    raw = (_BUNDLE / "residual_mlp.f32").read_bytes()
    w = list(struct.unpack(f"<{len(raw) // 4}f", raw))
    w3 = H * 4 + H + H * H + H
    b3 = w3 + 2 * H
    return [*w[w3 : w3 + H], w[b3], *w[w3 + H : w3 + 2 * H], w[b3 + 1]]


# The node latches /pnp/dynamics/last_layer: the first-solve status can go out before this
# client is discovered.
_LATCHED_50 = QoSProfile(
    depth=50, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


@pytest.mark.launch_test
def generate_test_description():
    node = LaunchNode(
        package="racer_planner",
        executable="mppi_planner_node",
        name="mppi_planner_node",
        output="screen",
        parameters=[
            {
                "dynamics_bundle": str(_BUNDLE),
                "v_max_mps": 0.4,
                "samples": 128,
                "laser_yaw_from_vehicle_params": False,
                "laser_yaw_offset_rad": 0.0,
                "require_gated_for_start": False,
                "dynamics_adaptation": "last_layer",
            }
        ],
    )
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()])


class TestLastLayerOn(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_planner_last_layer_client")
        cls.status: list[PlannerStatus] = []
        cls.ll: list[Float64MultiArray] = []
        cls.speed: list[Float64MultiArray] = []
        cls.node.create_subscription(
            PlannerStatus, "/pnp/planner/status", cls.status.append, common.reliable(50)
        )
        cls.node.create_subscription(
            Float64MultiArray, "/pnp/dynamics/last_layer", cls.ll.append, _LATCHED_50
        )
        cls.node.create_subscription(
            Float64MultiArray, "/pnp/dynamics/adaptation", cls.speed.append, common.reliable(10)
        )
        cls.lap_pub = cls.node.create_publisher(LapEvent, "/pnp/lap/event", common.reliable(50))
        cls.feeder = common.Feeder(cls.node, speed_mps=0.3)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _lap(self, index: int, clean: bool) -> list[float]:
        n = len(self.ll)
        msg = LapEvent()
        msg.lap_index = index
        msg.clean = clean
        self.lap_pub.publish(msg)
        self.feeder.pump(1.0)
        self.assertEqual(len(self.ll), n + 1, "one status per lap boundary")
        return list(self.ll[-1].data)

    def test_status_per_lap_and_back_to_the_bundle_after_an_unclean_lap(self):
        self.feeder.pump(4.0)
        self.assertGreater(len(self.status), 20, "the node did not start")
        self.assertEqual(self.status[-1].state, PlannerStatus.STATE_DRIVING)
        self.assertEqual(len(self.speed), 0, "the speed adaptation is off in last_layer mode")
        self.assertEqual(len(self.ll), 1, "one status at the first solve")
        bundle = _bundle_last_layer()
        first = list(self.ll[0].data)
        self.assertEqual(len(first), HEAD + 2 * (H + 1))
        self.assertEqual(first[0], 2.0)
        self.assertEqual(first[11], 0.0)  # no lap yet
        self.assertEqual(first[13], H + 1.0)
        for got, want in zip(first[HEAD:], bundle):
            self.assertAlmostEqual(got, want, places=6)

        clean = self._lap(1, True)
        self.assertEqual(clean[1:4], [1.0, 1.0, 1.0])  # lap 1, clean, estimate applied
        self.assertEqual(clean[11], 1.0)
        self.assertLessEqual(clean[8], 1.0)  # drift inside the box
        for got, want in zip(clean[HEAD + H + 1 :], bundle[H + 1 :]):
            self.assertAlmostEqual(got, want, places=6)  # row 1 is the bundle's

        unclean = self._lap(2, False)
        self.assertEqual(unclean[1:4], [2.0, 0.0, 0.0])  # unclean: back to the bundle
        self.assertEqual(unclean[12], 1.0)  # one reset
        self.assertEqual(unclean[8], 0.0)
        self.assertEqual(unclean[9], 0.0)
        for got, want in zip(unclean[HEAD:], bundle):
            self.assertAlmostEqual(got, want, places=6)
        self.assertEqual(self.status[-1].state, PlannerStatus.STATE_DRIVING)


@launch_testing.post_shutdown_test()
class TestLastLayerShutdown(unittest.TestCase):
    def test_clean_exit_and_the_bundle_unchanged(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -signal.SIGINT])
        self.assertEqual(
            hashlib.sha256((_BUNDLE / "residual_mlp.f32").read_bytes()).hexdigest(), _SHA
        )
        common.remove_tree(_ROOT)
