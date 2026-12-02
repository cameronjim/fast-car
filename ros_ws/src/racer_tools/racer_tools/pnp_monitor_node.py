"""pnp_monitor_node: one live view of every layer of the Plug-and-Play driver (PLAN_PNP P1).

Subscribes (read only):
  /pnp/planner/status     racer_pnp_msgs/PlannerStatus  best_effort, keep last 10
  /pnp/planner/timing     racer_pnp_msgs/PlannerTiming  best_effort, keep last 10
  /pnp/perception/status  std_msgs/String (JSON)        reliable, keep last 10
  /pnp/lap/status         std_msgs/String (JSON)        reliable, keep last 10
  /pnp/lap/guidance       racer_pnp_msgs/LapGuidance    best_effort, keep last 5
  /lap/status             std_msgs/String (JSON)        reliable, keep last 10
  /safety/events          racer_msgs/SafetyEvent        reliable, keep last 50

The 50 Hz planner topics and the guidance are read best effort (a reliable publisher serves a
best-effort reader; nothing the monitor does can hold the planner back). Publishes
/pnp/monitor (std_msgs/String, JSON, `publish_rate_hz`, default 5) and logs one line every
`log_period_s` (default 1 s). It publishes nothing else and never touches /drive_raw or /drive
(CLAUDE.md invariant 1). pnp.launch.py starts it with `monitor:=true` (the default) and does not
shut down when it exits: if it dies, the driver keeps driving. The logic is
racer_tools/pnp_monitor.py.
"""

from __future__ import annotations

import sys

import rclpy
from racer_msgs.msg import SafetyEvent
from racer_pnp_msgs.msg import LapGuidance, PlannerStatus, PlannerTiming
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from racer_tools.pnp_monitor import Monitor

TOPIC_OUT = "/pnp/monitor"


def _qos(reliable: bool, depth: int) -> QoSProfile:
    return QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
    )


class PnpMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__("pnp_monitor_node")
        rate = float(self.declare_parameter("publish_rate_hz", 5.0).value)
        log_period = float(self.declare_parameter("log_period_s", 1.0).value)
        if not rate > 0.0 or not log_period > 0.0:
            raise ValueError("publish_rate_hz and log_period_s must be positive")
        self._monitor = Monitor()
        self._pub = self.create_publisher(String, TOPIC_OUT, _qos(True, 10))
        m = self._monitor
        sub = self.create_subscription
        sub(
            PlannerStatus,
            "/pnp/planner/status",
            lambda x: m.on_planner(x, self._now()),
            _qos(False, 10),
        )
        sub(
            PlannerTiming,
            "/pnp/planner/timing",
            lambda x: m.on_timing(x, self._now()),
            _qos(False, 10),
        )
        sub(
            String,
            "/pnp/perception/status",
            lambda x: m.on_perception_status(x.data, self._now()),
            _qos(True, 10),
        )
        sub(
            String,
            "/pnp/lap/status",
            lambda x: m.on_lap_status(x.data, self._now()),
            _qos(True, 10),
        )
        sub(
            LapGuidance,
            "/pnp/lap/guidance",
            lambda x: m.on_guidance(x, self._now()),
            _qos(False, 5),
        )
        sub(
            String,
            "/lap/status",
            lambda x: m.on_counter_status(x.data, self._now()),
            _qos(True, 10),
        )
        sub(
            SafetyEvent,
            "/safety/events",
            lambda x: m.on_safety_event(x, self._now()),
            _qos(True, 50),
        )
        self.create_timer(1.0 / rate, self._publish)
        self.create_timer(log_period, self._log)
        self.get_logger().info(
            f"publishing {TOPIC_OUT} at {rate:.1f} Hz, a log line every {log_period:.1f} s"
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self) -> None:
        snap = self._monitor.snapshot(self._now())
        self._pub.publish(String(data=Monitor.to_json(snap)))

    def _log(self) -> None:
        snap = self._monitor.snapshot(self._now())
        self.get_logger().info(Monitor.line(snap))


def main(args: list[str] | None = None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = PnpMonitorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
