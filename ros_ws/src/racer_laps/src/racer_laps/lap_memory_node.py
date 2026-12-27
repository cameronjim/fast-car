"""lap_memory_node: the rclpy plumbing around `racer_laps.engine.LapMemory`.

Default lap source `start_scan` (no map after lap 1): reads `/scan`, the wheel odometry
(`/odom/wheel`), the gated steering (`/drive`), the planner status, the safety events and
`/drive_raw`. The planner's first DRIVING report makes the next scan the start scan; every scan
while the gate is armed is matched against it (see racer_laps.gate). With TF `map -> base_link`
(the stack running `mapping:=true`) the pose detector also runs on lap 1 as a cross-check, and at
the first closure the node asks `/slam_toolbox/save_map` once for the lap-1 map (`save_lap1_map`;
failure is logged, never fatal). Lap source `map_pose` is the earlier behaviour, kept for sim
comparisons.

Publishes `/pnp/lap/event` once per closed lap (`header.frame_id` is `start_scan`, or `map` for
`map_pose`), `/pnp/lap/guidance` at `guidance_rate_hz` (10 Hz) and `/pnp/lap/status` (JSON, 1 Hz,
says why no lap has closed). Writes the session's laps to `<output_dir>/station_set_<start>.npz`
(`safe_set_<start>.npz` for `map_pose`) after every lap. Lap mode `v0` is the cap schedule with
empty guidance arrays; `v1` adds the station set (see racer_laps.station_set).

It never publishes `/drive_raw` or `/drive`: it only advises a speed cap and, in `v1`, a speed
bound per station, and the planner (parameter `use_lap_guidance`) takes the minimum of that and
its own limits. All callbacks run on one thread (default single-threaded executor), so the engine
needs no lock.
"""

from __future__ import annotations

import json
import logging
import math
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np
import rclpy
import tf2_ros
from ackermann_msgs.msg import AckermannDriveStamped
from builtin_interfaces.msg import Time as TimeMsg
from nav_msgs.msg import Odometry
from racer_msgs.msg import SafetyEvent
from racer_pnp_msgs.msg import LapEvent, LapGuidance, PlannerStatus
from racer_tools.spin_guard import spin_until_shutdown
from rcl_interfaces.msg import FloatingPointRange, IntegerRange, ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from racer_laps.engine import LAP_MODES, LAP_SOURCES, LapConfig, LapMemory, LapResult
from racer_laps.external_gate import (
    EXTERNAL_SOURCES,
    ExternalConfig,
    parse_event_anchor,
    parse_event_json,
    parse_status_camera,
    parse_status_json,
)
from racer_laps.gate import GateConfig
from racer_laps.scan_match import Body, Mount, scan_to_points
from racer_laps.vehicle import LapVehicle, VehicleParamsNull, from_generated

_DEFAULTS = LapConfig()
_GATE = GateConfig(wheelbase_m=1.0)


def _qos(reliable: bool, depth: int) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
    )


def _time_msg(t_s: float) -> TimeMsg:
    sec = math.floor(t_s)
    return TimeMsg(sec=int(sec), nanosec=round((t_s - sec) * 1e9) % 1_000_000_000)


def _yaw(q: Any) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _stamp_s(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _json_safe(value: Any) -> Any:
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


class LapMemoryNode(Node):
    def __init__(self) -> None:
        super().__init__("lap_memory_node")

        def declare(name: str, default: Any, description: str, lo: float, hi: float) -> Any:
            rng = FloatingPointRange(from_value=lo, to_value=hi, step=0.0)
            self.declare_parameter(
                name,
                default,
                ParameterDescriptor(description=description, floating_point_range=[rng]),
            )
            return self.get_parameter(name).value

        def declare_int(name: str, default: int, description: str, lo: int, hi: int) -> int:
            rng = IntegerRange(from_value=lo, to_value=hi, step=1)
            self.declare_parameter(
                name, default, ParameterDescriptor(description=description, integer_range=[rng])
            )
            return int(self.get_parameter(name).value)

        def declare_str(name: str, default: str, description: str) -> str:
            self.declare_parameter(name, default, ParameterDescriptor(description=description))
            return str(self.get_parameter(name).value)

        lap_source = declare_str(
            "lap_source", "start_scan", f"One of {list(LAP_SOURCES)}: how a lap closes."
        )
        lap_mode = declare_str(
            "lap_mode",
            "v0",
            f"One of {list(LAP_MODES)}: D v0, D v1, or observe (events and status, no guidance).",
        )
        lap_event_topic = declare_str(
            "lap_event_topic",
            "/lap/event",
            "camera and truth sources: the JSON String topic of the source's lap events.",
        )
        lap_source_status_topic = declare_str(
            "lap_source_status_topic",
            "/lap/status",
            "camera and truth sources: the JSON String topic of the source's own status.",
        )
        output_prefix = declare_str(
            "output_prefix",
            "/pnp/lap",
            "Prefix of the event, guidance and status topics (<prefix>/event, /guidance, "
            "/status). The shadow lap node of pnp.launch.py uses /pnp/lap_shadow.",
        ).rstrip("/")
        zone_merge = bool(
            self.declare_parameter(
                "zone_merge",
                True,
                ParameterDescriptor(
                    description="D v1: merge a flickering state into one caution zone (false "
                    "keeps every zone, the variant of pre-registration v0.2)."
                ),
            ).value
        )
        v_start = declare(
            "v_cap_start_mps", _DEFAULTS.v_cap_start_mps, "Speed cap of lap 1.", 0.05, 5.0
        )
        v_step = declare(
            "v_cap_step_mps", _DEFAULTS.v_cap_step_mps, "Cap change per lap (D v0).", 0.01, 1.0
        )
        v_ceiling = declare(
            "v_cap_ceiling_mps",
            _DEFAULTS.v_cap_ceiling_mps,
            "Highest cap (the launch passes the dynamics bundle's validity.v_max_mps).",
            0.05,
            10.0,
        )
        explore = declare(
            "explore_dv_mps",
            _DEFAULTS.explore_dv_mps,
            "D v1: speed added to the best speed already driven at a station.",
            0.0,
            1.0,
        )
        caution_before = declare(
            "caution_before_m",
            _DEFAULTS.caution_before_m,
            "D v1: length of a caution zone, metres of station before the event.",
            0.1,
            5.0,
        )
        caution_laps = declare_int(
            "caution_laps", _DEFAULTS.caution_laps, "D v1: laps a caution zone stays active.", 0, 20
        )
        bound_floor = declare(
            "v_bound_floor_mps",
            _DEFAULTS.v_bound_floor_mps,
            "D v1: no speed bound below this (above the planner's speed dead zone).",
            0.0,
            1.0,
        )
        min_filter = declare(
            "min_filter_half_m",
            _DEFAULTS.min_filter_half_m,
            "D v1: half width of the MIN filter over the stored speed profile.",
            0.0,
            2.0,
        )
        clearance = declare(
            "min_clearance_clean_m",
            _DEFAULTS.min_clearance_clean_m,
            "A lap is clean only if the plan clearance stayed at least this.",
            0.0,
            1.0,
        )
        min_len = declare(
            "min_lap_length_m",
            _DEFAULTS.min_lap_length_m,
            "Path length needed since the last crossing before a crossing counts (lap 1 for the "
            "start-scan gate).",
            0.5,
            200.0,
        )
        start_unanswered_s = declare(
            "start_unanswered_s",
            _DEFAULTS.start_unanswered_s,
            "After the start, gated /drive speed commands of 0.1 m/s or more for this long with no "
            "wheel motion mark the run start_unanswered (status and a WARN) and every lap of it "
            "doubtful (camera and truth sources).",
            0.5,
            120.0,
        )
        length_ratio_min = declare(
            "length_ratio_min",
            0.0,
            "camera source: a lap counts if its length is at least this times the reference "
            "(owner decision 21). 0 with length_ratio_max 0: the registered band.",
            0.0,
            1.0,
        )
        length_ratio_max = declare(
            "length_ratio_max",
            0.0,
            "camera source: a lap counts if its length is at most this times the reference "
            "(owner decision 21; below 2, so a double lap stays doubtful). 0: the registered band.",
            0.0,
            2.0,
        )
        max_event_latency = declare(
            "max_event_latency_s",
            ExternalConfig().max_event_latency_s,
            "camera and truth sources: a lap event later than this after its crossing is rejected. "
            "The default is the registered rule; pnp.launch.py raises it for the counter's window "
            "rule, which reports a crossing a quarter lap after the line. Under the 30 s of "
            "odometry the gate keeps to place the crossing.",
            0.1,
            25.0,
        )
        heading_slack_per_m = declare(
            "heading_slack_per_m",
            ExternalConfig().heading_slack_per_m,
            "camera and truth sources: a lap's heading may miss one turn by this times its length "
            "(rad per metre) when that is more than the registered 1.2 rad, at most 2.5 rad. "
            "0 = the registered rule. pnp.launch.py sets it for driving_reference runs.",
            0.0,
            0.5,
        )
        line_len = declare(
            "start_line_length_m",
            _DEFAULTS.start_line_length_m,
            "map_pose only: length of the start line, centred on the car.",
            0.2,
            10.0,
        )
        heading_tol = declare(
            "start_heading_tolerance_rad",
            _DEFAULTS.start_heading_tolerance_rad,
            "map_pose only: largest heading difference for a crossing to count.",
            0.1,
            1.5,
        )
        horizon = declare(
            "guidance_horizon_m",
            6.0,
            "How far ahead of the car the guidance arrays reach (the planner accepts 2 to 128 "
            "stations of 0.10 m).",
            0.2,
            12.0,
        )
        # Brief 53 switches (brief 44 section 1), every default the behaviour before them.
        value_profile_mode = declare_str(
            "value_profile_mode",
            _DEFAULTS.value_profile_mode,
            "D v1: update (registered) or freeze_after_first_clean_lap (the cost to go of the "
            "first stored lap only).",
        )
        # PLAN_PNP2 P6 (K8): the value from the newest laps, and the end speed it covers.
        value_laps = declare_int(
            "value_laps",
            _DEFAULTS.value_laps,
            "value_profile_mode update: Q from the newest this many stored laps (0: every stored "
            "lap, as registered; PLAN_PNP2 P6).",
            0,
            50,
        )
        value_end_speed = bool(
            self.declare_parameter("value_end_speed", _DEFAULTS.value_end_speed).value
        )
        memory_proposals = bool(
            self.declare_parameter("memory_proposals", _DEFAULTS.memory_proposals).value
        )
        # PLAN_PNP2 P4 (K7): the margin-driven bound and its tuning.
        bound_mode = declare_str(
            "bound_mode",
            _DEFAULTS.bound_mode,
            "D v1 bound: achieved (the best speed driven + explore_dv_mps) or margin (K7: a "
            "per-station bound moved by each lap's margin score; PLAN_PNP2 P4).",
        )
        margin_up = declare(
            "margin_step_up_mps",
            _DEFAULTS.margin_step_up_mps,
            "bound_mode margin: step up per lap where the margins are healthy, m/s.",
            0.01,
            0.5,
        )
        margin_down = declare(
            "margin_step_down_mps",
            _DEFAULTS.margin_step_down_mps,
            "bound_mode margin: step down where they are not or a caution zone was made, m/s.",
            0.01,
            1.0,
        )
        margin_coast = declare(
            "margin_a_coast_mps2",
            _DEFAULTS.margin_a_coast_mps2,
            "bound_mode margin: deceleration a step down may ask of the planner, m/s^2.",
            0.1,
            10.0,
        )
        margin_clear = declare(
            "margin_clearance_ref_m",
            _DEFAULTS.margin_clearance_ref_m,
            "bound_mode margin: plan clearance at which the clearance usage is 1, metres.",
            0.01,
            1.0,
        )
        margin_alat = declare(
            "margin_a_lat_mps2",
            _DEFAULTS.margin_a_lat_mps2,
            "bound_mode margin: lateral acceleration at which the lateral usage is 1, m/s^2.",
            0.1,
            20.0,
        )
        # 2026-12-07: the reference after a doubtful lap 1, and the limit stations.
        late_reference = bool(
            self.declare_parameter(
                "late_reference",
                _DEFAULTS.late_reference,
                ParameterDescriptor(
                    description="D v1: when lap 1 is doubtful, the first lap that closes cleanly "
                    "sets the station set's reference (false: no lap is stored for the run)."
                ),
            ).value
        )
        limit_clear = declare(
            "limit_clearance_m",
            _DEFAULTS.limit_clearance_m,
            "D v1: plan clearance under this marks a limit station (no exploration there; 0: "
            "off), metres.",
            0.0,
            1.0,
        )
        limit_steer = declare(
            "limit_steering_fraction",
            _DEFAULTS.limit_steering_fraction,
            "D v1: |steering| at or past this share of vehicle_params steering.max_angle_rad "
            "marks a limit station (0: off).",
            0.0,
            1.0,
        )
        limit_lead = declare(
            "limit_lead_m",
            _DEFAULTS.limit_lead_m,
            "D v1: stations this far before a limit sample are limit stations too, metres.",
            0.0,
            3.0,
        )
        station_uncertainty = bool(
            self.declare_parameter(
                "station_uncertainty",
                _DEFAULTS.station_uncertainty,
                ParameterDescriptor(
                    description="D v1: publish the lowest bound over station +- min(rate * "
                    "wheel distance since the last accepted crossing, cap)."
                ),
            ).value
        )
        unc_rate = declare(
            "station_uncertainty_rate",
            _DEFAULTS.station_uncertainty_rate,
            "station_uncertainty: half width growth per metre of wheel distance.",
            0.0,
            1.0,
        )
        unc_cap = declare(
            "station_uncertainty_cap_m",
            _DEFAULTS.station_uncertainty_cap_m,
            "station_uncertainty: largest half width, metres.",
            0.0,
            5.0,
        )
        reset_on_change = bool(
            self.declare_parameter(
                "reset_on_change",
                _DEFAULTS.reset_on_change,
                ParameterDescriptor(
                    description="Drop the stored laps and return to the lap-1 cap when the lap "
                    "length leaves its band twice running, a crossing is missed or doubtful "
                    "twice running, (with reset_on_brake) an obstacle brake hits where the bound "
                    "was above the lap-1 cap, or on the ~/reset_memory service (std_srvs/Trigger)."
                ),
            ).value
        )
        reset_on_brake = bool(
            self.declare_parameter(
                "reset_on_brake",
                _DEFAULTS.reset_on_brake,
                ParameterDescriptor(
                    description="reset_on_change: also reset on an obstacle brake where the bound "
                    "was above the lap-1 cap. Default false (PLAN_PNP P4)."
                ),
            ).value
        )
        reset_share = declare(
            "reset_length_share",
            _DEFAULTS.reset_length_share,
            "reset_on_change: a lap this share off the reference length is out of its band.",
            0.01,
            0.99,
        )
        zone_floor_mode = declare_str(
            "zone_floor_mode",
            _DEFAULTS.zone_floor_mode,
            "D v1: floor_wins (registered) or cap_wins (owner decision 5: a caution zone bound is "
            "never lifted to the floor; below it is published as 0).",
        )
        bound_hold = bool(
            self.declare_parameter(
                "bound_hold_after_doubtful",
                _DEFAULTS.bound_hold_after_doubtful,
                ParameterDescriptor(
                    description="D v1 (K3s, development): after a doubtful lap, no station bound "
                    "of the next lap above what the doubtful lap published in the same 0.10 m "
                    "station bin."
                ),
            ).value
        )
        ttc_zone_laps = int(
            self.declare_parameter(
                "ttc_warning_zone_laps",
                _DEFAULTS.ttc_warning_zone_laps,
                ParameterDescriptor(
                    description="D v1 (K3s, development): a TTC warning of the safety gate makes "
                    "a caution zone held this many laps. 0: off."
                ),
            ).value
        )
        gate = GateConfig(
            wheelbase_m=1.0,  # replaced below once vehicle_params is loaded
            min_lap_length_m=float(min_len),
            arm_fraction=declare(
                "arm_fraction",
                _GATE.arm_fraction,
                "Share of the reference lap length driven before the gate arms (laps 2 and on).",
                0.1,
                1.0,
            ),
            heading_slack_rad=declare(
                "heading_slack_rad",
                _GATE.heading_slack_rad,
                "The gate arms once the integrated heading has turned 2 pi minus this.",
                0.0,
                3.0,
            ),
            rms_max_m=declare(
                "match_rms_max_m",
                _GATE.rms_max_m,
                "Largest ICP RMS of an accepted match.",
                0.005,
                0.2,
            ),
            inlier_min_share=declare(
                "match_inlier_min_share",
                _GATE.inlier_min_share,
                "Smallest inlier share of an accepted match.",
                0.1,
                1.0,
            ),
            inlier_dist_m=declare(
                "match_inlier_dist_m", _GATE.inlier_dist_m, "Inlier distance of a match.", 0.01, 0.3
            ),
            lateral_max_m=declare(
                "match_lateral_max_m",
                _GATE.lateral_max_m,
                "Largest lateral offset from the start pose of an accepted match.",
                0.1,
                3.0,
            ),
            yaw_max_rad=declare(
                "match_yaw_max_rad",
                _GATE.yaw_max_rad,
                "Largest relative yaw to the start pose of an accepted match.",
                0.1,
                1.5,
            ),
            missed_factor=declare(
                "missed_factor",
                _GATE.missed_factor,
                "More reference laps than this of wheel distance without a crossing: station "
                "uncertain.",
                1.05,
                5.0,
            ),
            strong_max_violation=declare(
                "strong_max_violation",
                _GATE.strong_max_violation,
                "Largest free-space violation share of a STRONG match.",
                0.0,
                1.0,
            ),
            consensus_window_m=declare(
                "consensus_window_m",
                _GATE.consensus_window_m,
                "A STRONG match this near the line is a crossing candidate.",
                0.1,
                3.0,
            ),
            consensus_past_m=declare(
                "consensus_past_m",
                _GATE.consensus_past_m,
                "Close when the car is this far past the median line estimate.",
                0.0,
                2.0,
            ),
            consensus_wait_s=declare(
                "consensus_wait_s",
                _GATE.consensus_wait_s,
                "Close this long after the last candidate once one was at the line.",
                0.0,
                5.0,
            ),
            consensus_spread_m=declare(
                "consensus_spread_m",
                _GATE.consensus_spread_m,
                "Two line estimates agree within this.",
                0.01,
                1.0,
            ),
            min_along_support=declare_int(
                "min_along_support",
                _GATE.min_along_support,
                "Inlier matches that must pin the along-lane offset for a crossing (0 = off).",
                0,
                200,
            ),
        )
        self._pose_period_s = 1.0 / float(
            declare("pose_rate_hz", 20.0, "TF sampling rate (lap-1 cross-check).", 1.0, 200.0)
        )
        self._pose_timeout_s = float(
            declare("pose_timeout_s", 0.5, "A transform older than this is stale.", 0.05, 10.0)
        )
        guidance_period_s = 1.0 / float(
            declare("guidance_rate_hz", 10.0, "Guidance publish rate.", 0.1, 50.0)
        )
        status_period_s = float(declare("status_period_s", 1.0, "Status period.", 0.1, 60.0))
        yaw_gain_override = float(
            declare(
                "yaw_gain_override",
                0.0,
                "Yaw-rate gain of the gate's heading integral: 0 uses vehicle_params' "
                "steering.yaw_rate_gain_table (the car). The sim's plant needs its own number "
                "(about 0.90, see tests/l5_reactive_bench/track_family_runner.py SIM_YAW_GAIN_LEFT and _RIGHT).",
                0.0,
                3.0,
            )
        )
        yaw_gain_override_right = float(
            declare(
                "yaw_gain_override_right",
                0.0,
                "With yaw_gain_override: the gain for right turns (0 = the same as "
                "yaw_gain_override). The sim's plant turns differently each way; the car's table "
                "is symmetric.",
                0.0,
                3.0,
            )
        )
        ring_enabled = bool(
            self.declare_parameter(
                "ring_enabled",
                True,
                ParameterDescriptor(
                    description="Lap gate v3: the uniqueness test, the keyframe ring and the "
                    "winding closure. false is gate v2.1 exactly (no ring block in the status)."
                ),
            ).value
        )
        self.declare_parameter(
            "save_lap1_map",
            True,
            ParameterDescriptor(
                description="At the first closure call /slam_toolbox/save_map once, if it exists."
            ),
        )
        self.declare_parameter(
            "output_dir",
            "/workspace/data/pnp/laps",
            ParameterDescriptor(description="Where station_set_<start time>.npz is written."),
        )
        self.declare_parameter(
            "debug_dump_path",
            "",
            ParameterDescriptor(
                description="Debugging: if set, the node's inputs (scans, wheel odometry, "
                "steering) are written to this npz every 15 s and at exit, so a run can be "
                "replayed offline through the same code. Off (empty) on the car."
            ),
        )
        self.declare_parameter(
            "map_frame", "map", ParameterDescriptor(description="Pose parent frame.")
        )
        self.declare_parameter(
            "base_frame", "base_link", ParameterDescriptor(description="Pose child frame.")
        )
        self.declare_parameter(
            "laser_yaw_from_vehicle_params",
            True,
            ParameterDescriptor(
                description="true (the car): LiDAR mount from vehicle_params. false: simulator "
                "and synthetic scans only, laser_yaw_offset_rad is used as the mount yaw"
            ),
        )
        self.declare_parameter(
            "laser_yaw_offset_rad",
            0.0,
            ParameterDescriptor(description="Mount yaw when not taken from vehicle_params."),
        )
        self._dump_path = str(self.get_parameter("debug_dump_path").value)
        self._dump: dict[str, list[Any]] = {"scan": [], "odom": [], "drive": []}
        self._output_dir = Path(str(self.get_parameter("output_dir").value))
        self._map_frame = str(self.get_parameter("map_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._save_lap1_map = bool(self.get_parameter("save_lap1_map").value)
        if lap_source not in LAP_SOURCES or lap_mode not in LAP_MODES:
            raise ValueError(
                f"lap_source {lap_source!r} / lap_mode {lap_mode!r} not in {LAP_SOURCES} / {LAP_MODES}"
            )
        if lap_source == "truth" and not bool(self.get_parameter("use_sim_time").value):
            raise ValueError(
                "lap_source truth is the simulator's truth oracle and needs use_sim_time:=true; "
                "the car has no truth"
            )
        external = lap_source in EXTERNAL_SOURCES

        self._vehicle = self._load_vehicle()
        mount = self._vehicle.mount
        if not bool(self.get_parameter("laser_yaw_from_vehicle_params").value):
            mount = Mount(
                mount.x_m, mount.y_m, float(self.get_parameter("laser_yaw_offset_rad").value)
            )
            self.get_logger().warn(
                f"laser_yaw_from_vehicle_params is false: LiDAR mount yaw {mount.yaw_rad} rad "
                "(simulator and synthetic scans only)"
            )
        self._mount: Mount = mount
        self._body: Body = self._vehicle.body
        table = self._vehicle.yaw_gain_table
        if yaw_gain_override > 0.0:
            table = ((0.0, yaw_gain_override),)
        gate = GateConfig(
            wheelbase_m=self._vehicle.wheelbase_m,
            min_lap_length_m=gate.min_lap_length_m,
            arm_fraction=gate.arm_fraction,
            heading_slack_rad=gate.heading_slack_rad,
            rms_max_m=gate.rms_max_m,
            inlier_min_share=gate.inlier_min_share,
            inlier_dist_m=gate.inlier_dist_m,
            lateral_max_m=gate.lateral_max_m,
            yaw_max_rad=gate.yaw_max_rad,
            missed_factor=gate.missed_factor,
            yaw_gain_table=table,
            min_along_support=gate.min_along_support,
            strong_max_violation=gate.strong_max_violation,
            consensus_window_m=gate.consensus_window_m,
            consensus_past_m=gate.consensus_past_m,
            consensus_wait_s=gate.consensus_wait_s,
            consensus_spread_m=gate.consensus_spread_m,
            ring_enabled=ring_enabled,
            unique_shift_m=gate.unique_shift_m if ring_enabled else 0.0,
            lidar_x_m=self._vehicle.mount.x_m,
            lidar_y_m=self._vehicle.mount.y_m,
            yaw_gain_right_scale=(
                yaw_gain_override_right / yaw_gain_override
                if yaw_gain_override > 0.0 and yaw_gain_override_right > 0.0
                else 1.0
            ),
        )
        cfg = LapConfig(
            v_cap_start_mps=float(v_start),
            v_cap_step_mps=float(v_step),
            v_cap_ceiling_mps=float(v_ceiling),
            min_clearance_clean_m=float(clearance),
            min_lap_length_m=float(min_len),
            start_line_length_m=float(line_len),
            start_heading_tolerance_rad=float(heading_tol),
            guidance_horizon_m=float(horizon),
            lap_source=lap_source,
            lap_mode=lap_mode,
            explore_dv_mps=float(explore),
            caution_before_m=float(caution_before),
            caution_laps=int(caution_laps),
            v_bound_floor_mps=float(bound_floor),
            min_filter_half_m=float(min_filter),
            zone_merge=zone_merge,
            start_unanswered_s=float(start_unanswered_s),
            value_profile_mode=value_profile_mode,
            station_uncertainty=station_uncertainty,
            station_uncertainty_rate=float(unc_rate),
            station_uncertainty_cap_m=float(unc_cap),
            reset_on_change=reset_on_change,
            reset_on_brake=reset_on_brake,
            reset_length_share=float(reset_share),
            zone_floor_mode=zone_floor_mode,
            bound_hold_after_doubtful=bound_hold,
            ttc_warning_zone_laps=ttc_zone_laps,
            bound_mode=bound_mode,
            margin_step_up_mps=float(margin_up),
            margin_step_down_mps=float(margin_down),
            margin_a_coast_mps2=float(margin_coast),
            margin_clearance_ref_m=float(margin_clear),
            margin_a_lat_mps2=float(margin_alat),
            value_laps=int(value_laps),
            value_end_speed=value_end_speed,
            memory_proposals=memory_proposals,
            late_reference=late_reference,
            limit_clearance_m=float(limit_clear),
            limit_steering_fraction=float(limit_steer),
            limit_lead_m=float(limit_lead),
            max_steering_rad=self._vehicle.max_steering_rad,
            gate=gate if lap_source == "start_scan" or external else None,
            external=(
                ExternalConfig(
                    max_event_latency_s=float(max_event_latency),
                    heading_slack_per_m=float(heading_slack_per_m),
                    min_lap_length_m=float(min_len),
                    length_ratio_min=float(length_ratio_min),
                    length_ratio_max=float(length_ratio_max),
                )
                if external
                else None
            ),
        )
        # A bad cap schedule (ceiling below start, ...) raises here and the node exits non-zero.
        self._mem = LapMemory(cfg)
        self._cfg = cfg
        if reset_on_change:
            # only with the switch on: the default graph has no service and needs no std_srvs
            from std_srvs.srv import Trigger

            self.create_service(Trigger, "~/reset_memory", self._on_reset_request)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        kind = "safe_set" if lap_source == "map_pose" else "station_set"
        self._save_path = self._output_dir / f"{kind}_{stamp}.npz"
        self._results: list[LapResult] = []
        self._tf_ok = False
        self._tf_age_s = math.nan
        self._tf_error = ""
        self._save_error = ""
        self._map_save = "not_requested"
        self._map_client: Any = None

        self._external = external
        self._ready_logged: bool | None = None
        self._unanswered_logged = False
        self._suspect_logged = False
        self._save_lap1_map = self._save_lap1_map and not external
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._event_pub = self.create_publisher(LapEvent, f"{output_prefix}/event", _qos(True, 50))
        # observe mode publishes events and status only: no guidance topic at all
        self._guidance_pub = (
            None
            if lap_mode == "observe"
            else self.create_publisher(LapGuidance, f"{output_prefix}/guidance", _qos(True, 5))
        )
        self._status_pub = self.create_publisher(String, f"{output_prefix}/status", _qos(True, 10))
        self.create_subscription(
            PlannerStatus, "/pnp/planner/status", self._on_planner, _qos(True, 50)
        )
        self.create_subscription(SafetyEvent, "/safety/events", self._on_safety, _qos(True, 50))
        self.create_subscription(Odometry, "/odom/wheel", self._on_odom, _qos(False, 50))
        self.create_subscription(
            AckermannDriveStamped, "/drive_raw", self._on_drive_raw, _qos(False, 10)
        )
        self.create_subscription(AckermannDriveStamped, "/drive", self._on_drive, _qos(False, 10))
        if external:
            # the source's own topics, reliable depth 10: a best-effort publisher is not matched
            # (the status then says no source)
            self.create_subscription(String, lap_event_topic, self._on_source_event, _qos(True, 10))
            self.create_subscription(
                String, lap_source_status_topic, self._on_source_status, _qos(True, 10)
            )
        else:
            self.create_subscription(LaserScan, "/scan", self._on_scan, _qos(False, 5))
            self.create_timer(self._pose_period_s, self._on_pose_timer)
        if self._guidance_pub is not None:
            self.create_timer(guidance_period_s, self._publish_guidance)
        self.create_timer(status_period_s, self._publish_status)
        if self._dump_path:
            self.create_timer(15.0, self.dump_inputs)
        self.get_logger().info(
            f"lap memory up: source {lap_source}, mode {lap_mode}, lap 1 cap "
            f"{cfg.v_cap_start_mps} m/s, ceiling {cfg.v_cap_ceiling_mps} m/s, "
            f"laps -> {self._save_path}"
        )

    def _load_vehicle(self) -> LapVehicle:
        from racer_tools.vehicle_params_loader import load_vehicle_params

        try:
            return from_generated(load_vehicle_params())
        except VehicleParamsNull as exc:
            raise ValueError(str(exc)) from exc

    # -- inputs ----------------------------------------------------------------------------

    def _on_planner(self, msg: PlannerStatus) -> None:
        self._mem.on_planner_status(int(msg.state), float(msg.plan_min_clearance_m))

    def _on_safety(self, msg: SafetyEvent) -> None:
        self._mem.on_safety_event(int(msg.phase), int(msg.severity), str(msg.source))

    def _on_odom(self, msg: Odometry) -> None:
        stamp = _stamp_s(msg.header.stamp)
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9
        self._mem.on_wheel_odom(stamp, float(msg.twist.twist.linear.x))
        if self._dump_path:
            self._dump["odom"].append((stamp, float(msg.twist.twist.linear.x)))

    def _on_drive(self, msg: AckermannDriveStamped) -> None:
        self._mem.on_drive(float(msg.drive.steering_angle), float(msg.drive.speed), self._now_s())
        self._log_unanswered()
        if self._dump_path:
            self._dump["drive"].append(
                (self.get_clock().now().nanoseconds * 1e-9, float(msg.drive.steering_angle))
            )

    def _on_drive_raw(self, msg: AckermannDriveStamped) -> None:
        self._mem.on_drive_raw(float(msg.drive.speed), float(msg.drive.steering_angle))

    def _on_scan(self, msg: LaserScan) -> None:
        if self._cfg.lap_source != "start_scan":
            return
        stamp = _stamp_s(msg.header.stamp)
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9
        sweep = float(msg.scan_time)
        if not (math.isfinite(sweep) and sweep > 0.0):
            sweep = float(msg.time_increment) * max(len(msg.ranges) - 1, 0)
        if self._dump_path:
            self._dump["scan"].append(
                (stamp + 0.5 * sweep, np.asarray(msg.ranges, dtype=np.float32))
            )
        pts = scan_to_points(
            msg.ranges,
            float(msg.angle_min),
            float(msg.angle_increment),
            float(msg.range_min),
            float(msg.range_max),
            self._mount,
            self._body,
        )
        result = self._mem.on_scan(stamp + 0.5 * sweep, pts)
        if result is not None:
            self._on_lap(result)

    # -- an external lap source (camera, truth) --------------------------------------------

    def _now_s(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _on_source_event(self, msg: String) -> None:
        parsed = parse_event_json(msg.data)
        if parsed is None:
            self._mem.on_lap_source_malformed()
            self.get_logger().warn("a lap source event did not parse or lacks a field: dropped")
            return
        lap_no, t_cross = parsed
        result = self._mem.on_lap_source_event(
            self._now_s(), lap_no, t_cross, parse_event_anchor(msg.data)
        )
        if result is not None:
            self._on_lap(result)

    def _on_source_status(self, msg: String) -> None:
        parsed = parse_status_json(msg.data)
        if parsed is None:
            self._mem.on_lap_source_malformed()
            self.get_logger().warn("a lap source status did not parse or lacks a field: dropped")
            return
        state, laps, similarity = parsed
        self._mem.on_lap_source_status(
            self._now_s(), state, laps, similarity, parse_status_camera(msg.data)
        )
        self._log_ready_change()

    def _tick(self) -> None:
        """The node's clock into the engine (a silent source is noticed without any message)."""
        if self._external:
            self._mem.on_clock(self._now_s())
            self._log_ready_change()
            self._log_unanswered()

    def _log_unanswered(self) -> None:
        """One WARN when the car has not answered the commands after the start (S6)."""
        if self._unanswered_logged or not self._mem.start_unanswered:
            return
        self._unanswered_logged = True
        self.get_logger().warn(
            f"start_unanswered: speed commands sent for over {self._cfg.start_unanswered_s:.1f} s "
            "after the start and the wheels have not moved (RC mux in manual? motor off?). Every "
            "lap of this run is doubtful."
        )

    def _log_ready_change(self) -> None:
        """One line whenever `source_ready_now` changes, so the person at the car can wait for it
        (D9-P0). Only before the start: after it the answer is fixed."""
        status = self._mem.status()
        if status.get("phase") == "running":
            return
        ready = bool(status.get("source_ready_now"))
        if ready == self._ready_logged:
            return
        self._ready_logged = ready
        if ready:
            self.get_logger().info(
                f"{self._cfg.lap_source} source READY (D9-P0): running, 0 laps, similarity at "
                "least 0.90, car standing"
            )
        else:
            self.get_logger().info(
                f"{self._cfg.lap_source} source NOT ready: {status.get('source_not_ready_reason')}"
            )

    def _on_pose_timer(self) -> None:
        now_s = self.get_clock().now().nanoseconds * 1e-9
        try:
            tf = self._tf_buffer.lookup_transform(self._map_frame, self._base_frame, Time())
        except tf2_ros.TransformException as error:
            self._tf_ok = False
            self._tf_age_s = math.nan
            self._tf_error = f"{type(error).__name__}"
            self._mem.on_pose_missing()
            return
        stamp_s = _stamp_s(tf.header.stamp)
        self._tf_age_s = now_s - stamp_s
        if self._tf_age_s > self._pose_timeout_s:
            self._tf_ok = False
            self._tf_error = "stale"
            self._mem.on_pose_missing()
            return
        self._tf_ok = True
        self._tf_error = ""
        t = tf.transform.translation
        result = self._mem.on_pose(stamp_s, t.x, t.y, _yaw(tf.transform.rotation))
        if result is not None:
            self._on_lap(result)

    # -- outputs ---------------------------------------------------------------------------

    def _on_lap(self, r: LapResult) -> None:
        self._results.append(r)
        msg = LapEvent()
        msg.header.stamp = _time_msg(r.t_cross_s)
        msg.header.frame_id = r.source if r.source != "map_pose" else self._map_frame
        msg.lap_index = r.lap_index
        msg.lap_time_s = float(r.lap_time_s)
        msg.lap_length_m = float(r.length_m)
        msg.v_cap_mps = float(r.cap_mps)
        msg.safety_brakes = min(int(r.safety_brakes), 65535)
        msg.min_clearance_m = float(r.min_clearance_m)
        msg.clean = bool(r.clean)
        self._event_pub.publish(msg)
        gate = self._mem.gate
        if (
            self._external
            and getattr(gate, "reference_suspect", False)
            and not self._suspect_logged
        ):
            self._suspect_logged = True
            self.get_logger().warn(
                f"reference_suspect: the reference length is {gate.l_ref_m:.2f} m (one lap) and lap "
                f"{gate.reference_suspect_lap} is {gate.suspect_lap_length_m:.2f} m, otherwise fine: "
                "lap 1 was probably not a whole lap: stop and relaunch from the mark"
            )
        if (
            self._cfg.reset_on_change
            and self._mem.resets
            and self._mem.resets[-1][0] == r.lap_index
        ):
            self.get_logger().warn(
                f"lap memory reset after lap {r.lap_index}: {self._mem.resets[-1][1]}"
            )
        if r.clean and not r.stored and r.store_reason:
            self.get_logger().warn(
                f"lap {r.lap_index} is clean but NOT stored in the lap memory: {r.store_reason}"
                + (f" (coverage {r.coverage:.2f})" if math.isfinite(r.coverage) else "")
            )
        if self._external and r.missed_gate:
            doubtful = self._mem.status().get("doubtful_laps") or []
            why = doubtful[-1]["reasons"] if doubtful else []  # type: ignore[index]
            self.get_logger().warn(f"lap {r.lap_index} is DOUBTFUL ({', '.join(why)}): not a lap")
        self.get_logger().info(
            f"lap {r.lap_index}: {r.lap_time_s:.2f} s, {r.length_m:.2f} m, cap {r.cap_mps:.2f}, "
            f"{'clean' if r.clean else 'UNCLEAN'}{' (missed gate, not a lap)' if r.missed_gate else ''}"
            f"{f', launch dwell {r.launch_dwell_s:.2f} s' if r.lap_index == 1 else ''}"
            f", {r.n_candidates} candidates spread {r.spread_m:.2f} m"
            f", brakes {r.safety_brakes} (obstacle {r.obstacle_brakes}, timing {r.timing_brakes}), "
            f"next cap {r.next_cap_mps:.2f}"
        )
        if r.lap_index == 1 and not r.missed_gate and self._save_lap1_map:
            self._request_map_save()
        try:
            if r.source != "map_pose":
                self._mem.station_set.save(self._save_path)
            else:
                self._mem.safe_set.save(self._save_path)
            self._save_error = ""
        except OSError as error:
            self._save_error = f"{type(error).__name__}: {error}"
            self.get_logger().error(f"could not write {self._save_path}: {error}")

    def dump_inputs(self) -> None:
        """Write the recorded inputs (debugging only, see `debug_dump_path`)."""
        if not self._dump_path or not self._dump["scan"]:
            return
        try:
            np.savez_compressed(
                self._dump_path,
                scan_t=np.array([t for t, _ in self._dump["scan"]]),
                scan_r=np.stack([r for _, r in self._dump["scan"]]),
                odom=np.array(self._dump["odom"]),
                drive=np.array(self._dump["drive"]),
                laps=np.array([[e.lap_index, e.t_cross_s] for e in self._mem_laps()]),
            )
        except (OSError, ValueError) as error:
            self.get_logger().warn(f"input dump failed: {error}")

    def _mem_laps(self) -> list[LapResult]:
        return [
            LapResult(
                r.lap_index, r.t_cross_s, r.lap_time_s, r.length_m, 0.0, 0, 0.0, False, False, 0.0
            )
            for r in self._results
        ]

    def _request_map_save(self) -> None:
        """Ask slam_toolbox for the lap-1 map, once. Never fatal."""
        try:
            from slam_toolbox.srv import SaveMap
            from std_msgs.msg import String as StringMsg

            if self._map_client is None:
                self._map_client = self.create_client(SaveMap, "/slam_toolbox/save_map")
            if not self._map_client.service_is_ready():
                self._map_save = "service_absent"
                self.get_logger().info("no /slam_toolbox/save_map: lap-1 map not saved")
                return
            self._output_dir.mkdir(parents=True, exist_ok=True)
            name = self._output_dir / self._save_path.stem.replace("station_set", "lap1_map")
            request = SaveMap.Request()
            request.name = StringMsg(data=str(name))
            future = self._map_client.call_async(request)
            self._map_save = "requested"

            def done(fut: Any) -> None:
                try:
                    ok = fut.result() is not None
                except Exception as error:  # noqa: BLE001 - a failed save is logged, not fatal
                    ok = False
                    self.get_logger().warn(f"lap-1 map save failed: {error}")
                self._map_save = "saved" if ok else "failed"
                if ok:
                    self.get_logger().info(f"lap-1 map saved as {name}")

            future.add_done_callback(done)
        except Exception as error:  # noqa: BLE001 - never fatal: the map is a by-product
            self._map_save = "failed"
            self.get_logger().warn(f"lap-1 map save not possible: {error}")

    def _publish_guidance(self) -> None:
        self._tick()
        g = self._mem.guidance()
        msg = LapGuidance()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.lap_index = int(g.lap_index)
        msg.v_cap_mps = float(g.v_cap_mps)
        msg.s_m = [float(v) for v in g.s_m]
        msg.v_ref_mps = [float(v) for v in g.v_ref_mps]
        msg.cost_to_go_s = [float(v) for v in g.cost_to_go_s]
        msg.v_lap_mps = [float(v) for v in g.v_lap_mps]
        msg.u_speed_mps = [float(v) for v in g.u_speed_mps]
        msg.u_steering_rad = [float(v) for v in g.u_steering_rad]
        assert self._guidance_pub is not None
        self._guidance_pub.publish(msg)

    def _on_reset_request(self, _request: Any, response: Any) -> Any:
        """reset_on_change: the operator's reset (std_srvs/Trigger)."""
        self._mem.reset("operator")
        self.get_logger().warn("lap memory reset: operator request")
        response.success = True
        response.message = "stored laps dropped, lap-1 cap"
        return response

    def _publish_status(self) -> None:
        self._tick()
        status: dict[str, Any] = {k: _json_safe(v) for k, v in self._mem.status().items()}
        status["tf_ok"] = self._tf_ok
        status["tf_age_s"] = _json_safe(self._tf_age_s)
        status["tf_error"] = self._tf_error
        status["save_error"] = self._save_error
        status["lap1_map_save"] = self._map_save
        status["safe_set_path"] = str(self._save_path)
        status["wall_time_s"] = time.time()
        msg = String()
        msg.data = json.dumps(status, separators=(",", ":"))
        self._status_pub.publish(msg)


def main(argv: list[str] | None = None) -> int:
    rclpy.init(args=argv)
    try:
        node = LapMemoryNode()
    except ValueError as error:  # a refusal (bad parameters) is a non-zero exit, not a warning
        logging.getLogger("lap_memory_node").error("refused to start: %s", error)
        rclpy.try_shutdown()
        return 2
    try:
        spin_until_shutdown(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.dump_inputs()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
