"""L3 node test for racer_tools' pnp_monitor_node (PLAN_PNP P1, claude-docs/12-testing.md).

Same pytest.importorskip-guarded shape as test_twist_teleop_adapter_node_launch.py: skipped
under the bare `uv run pytest` L1 run, runs for real under `colcon test` in the ros-dev image.

  - silence: with no input /pnp/monitor is still published, at about 5 Hz, the fast inputs
    listed as stale;
  - nominal: planner status (published reliable, as the planner does), a lap node status, a
    camera counter status and a safety event show up in the JSON;
  - QoS: the planner status is read although the monitor's reader is best effort;
  - clean shutdown.
"""

from __future__ import annotations

import json
import signal
import time
import unittest

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("launch_testing")

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from launch_ros.actions import Node as LaunchNode
from racer_msgs.msg import SafetyEvent
from racer_pnp_msgs.msg import PlannerStatus
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def _reliable(depth: int = 10) -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=depth
    )


@pytest.mark.launch_test
def generate_test_description():
    node = LaunchNode(
        package="racer_tools",
        executable="pnp_monitor_node",
        name="pnp_monitor_node",
        parameters=[{"publish_rate_hz": 5.0, "log_period_s": 1.0}],
    )
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()])


class TestPnpMonitorNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("pnp_monitor_test_client")
        self.received: list[dict] = []
        self.node.create_subscription(
            String, "/pnp/monitor", lambda m: self.received.append(json.loads(m.data)), _reliable()
        )

    def tearDown(self):
        self.node.destroy_node()

    def _spin_until(self, predicate, timeout_s: float, each=None) -> bool:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if each is not None:
                each()
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if predicate():
                return True
        return predicate()

    def test_silence_still_publishes_at_about_five_hz_with_everything_stale(self):
        self.assertTrue(self._spin_until(lambda: len(self.received) > 0, 10.0))
        self.received.clear()
        start = time.time()
        self._spin_until(lambda: False, 2.0)
        rate = len(self.received) / (time.time() - start)
        self.assertGreater(rate, 3.0)
        self.assertLess(rate, 7.0)
        last = self.received[-1]
        self.assertEqual(last["schema"], "pnp-monitor/1")
        # the 50 Hz and 10 Hz inputs; a 1 Hz status from the other test may still be fresh
        for key in ("planner", "timing", "guidance"):
            self.assertIn(key, last["stale"])

    def test_inputs_show_up_in_the_json(self):
        status_pub = self.node.create_publisher(PlannerStatus, "/pnp/planner/status", _reliable(50))
        laps_pub = self.node.create_publisher(String, "/pnp/lap/status", _reliable())
        counter_pub = self.node.create_publisher(String, "/lap/status", _reliable())
        safety_pub = self.node.create_publisher(SafetyEvent, "/safety/events", _reliable(50))
        cycle = [0]

        def publish():
            cycle[0] += 1
            st = PlannerStatus()
            st.state = PlannerStatus.STATE_BLOCKED
            st.block_reason = PlannerStatus.BLOCK_BELOW_SPEED_FLOOR
            st.cycle = cycle[0]
            st.v_cap_mps = 1.3
            st.est_speed_mps = 0.8
            st.samples = 512
            status_pub.publish(st)
            laps_pub.publish(String(data=json.dumps({"lap_mode": "v0", "lap_in_progress": 3})))
            counter_pub.publish(String(data=json.dumps({"laps": 2, "similarity": 0.4})))
            ev = SafetyEvent()
            ev.source = "ttc"
            ev.severity = SafetyEvent.SEVERITY_BRAKE
            ev.phase = SafetyEvent.PHASE_ENGAGE
            safety_pub.publish(ev)

        def seen():
            if not self.received:
                return False
            s = self.received[-1]
            return (
                s["planner"].get("state") == "BLOCKED"
                and s["laps"].get("lap") == 3
                and s["counter"].get("laps") == 2
                and s["safety"]["engages"].get("ttc", 0) > 0
            )

        self.assertTrue(self._spin_until(seen, 10.0, each=publish), self.received[-1:])
        s = self.received[-1]
        self.assertEqual(s["planner"]["block_reason"], "below_speed_floor")
        self.assertEqual(s["planner"]["cap_mps"], 1.3)
        self.assertGreater(s["planner"]["blocked_ticks_1s"], 0)
        self.assertEqual(s["laps"]["mode"], "v0")
        self.assertEqual(s["safety"]["last"]["severity"], "brake")
        self.assertNotIn("planner", s["stale"])


@launch_testing.post_shutdown_test()
class TestPnpMonitorNodeShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -signal.SIGINT])
