"""The lap memory decision logic with no ROS in it: the node feeds it messages, scans and (for
the map-pose source) TF poses and publishes what it returns. Numpy only.

Two lap sources, one bookkeeping:

* `start_scan` (the default on the car): the planner first reports DRIVING -> the next scan is
  stored as the start scan (`gate.py`) -> wheel odometry and every scan go to the gate -> a
  crossing closes the lap. Station is wheel distance since the last closure. No map is needed
  after lap 1; with `mapping:=true` the pose detector also runs on lap 1 as a cross-check
  (`agree` or `disagree` in the status, the start-scan result always wins).
* `map_pose`: the pre-2026-11-13 behaviour, kept for sim comparisons: the start line is a
  segment through the first map pose, the detector (`lap_detector.py`) closes laps from poses.

A closed lap is built into a record, judged clean or not, clean laps go into the safe set
(`map_pose`) or the station set (`start_scan`), the cap schedule moves (only here, so never mid
lap) and the next lap starts.

What a clean lap is (all sources): no obstacle-gate brake (`/safety/events` ENGAGE at BRAKE
severity from the sources `ttc` or `ttc_reverse`), the planner stayed in DRIVING, the minimum plan
clearance was at least `min_clearance_clean_m`, and the gate was not missed. `watchdog` and
`rate_limit` engagements are TIMING events: they count in the lap's `safety_brakes` (every
BRAKE-severity engagement) and in the status, but do not by themselves make a lap unclean.

D v0 is the cap schedule with empty guidance arrays. D v1 (`lap_mode: v1`, any station source)
adds the station set: the guidance carries a per-station speed bound and cost to go learned from
the car's own clean laps, plus caution zones before every brake, BLOCKED or RECOVERING state and
low-clearance event. Nothing here talks to the car.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from racer_laps.cap_schedule import CapSchedule
from racer_laps.external_gate import (
    CAMERA_ONLY_REASONS,
    EXTERNAL_SOURCES,
    ExternalConfig,
    ExternalLapGate,
)
from racer_laps.gate import STANDSTILL_MPS, GateConfig, GateCrossing, StartScanGate
from racer_laps.lap_detector import LapDetector
from racer_laps.lap_record import STATE_DRIVING, LapRecord, LapRecorder
from racer_laps.safe_set import SafeSet
from racer_laps.station_set import (
    BOUND_MODES,
    VALUE_PROFILE_MODES,
    ZONE_FLOOR_MODES,
    StationSet,
)

#: racer_msgs/SafetyEvent constants.
SEVERITY_BRAKE = 2
PHASE_ENGAGE = 0
#: SafetyEvent.source strings of the obstacle gates (racer_safety gate_logic_formatting.cpp).
OBSTACLE_SOURCES = frozenset({"ttc", "ttc_reverse"})
#: PlannerStatus states that put a caution zone before them.
STATE_BLOCKED = 5
STATE_RECOVERING = 7
CAUTION_STATES = frozenset({STATE_BLOCKED, STATE_RECOVERING})

LAP_SOURCES = ("start_scan", "map_pose", "camera", "truth")
LAP_MODES = ("v0", "v1", "observe")
GUIDANCE_SPACING_M = 0.10
#: A sample of the lap is kept at most this often (the odometry runs at 50 Hz).
SAMPLE_PERIOD_S = 0.04
#: S6: a gated speed command at or above this (either direction) is a command to move.
CMD_MOVING_MPS = 0.1
RECENT_SAMPLES = 400
PLANNER_MAX_ARRAY = 128


@dataclass(frozen=True)
class LapConfig:
    v_cap_start_mps: float = 0.5
    v_cap_step_mps: float = 0.1
    v_cap_ceiling_mps: float = 1.0
    min_clearance_clean_m: float = 0.08
    min_lap_length_m: float = 3.0
    start_line_length_m: float = 1.5
    start_heading_tolerance_rad: float = math.radians(60.0)
    guidance_horizon_m: float = 3.0
    lap_source: str = "map_pose"
    lap_mode: str = "v0"
    explore_dv_mps: float = 0.2
    caution_before_m: float = 1.0
    caution_laps: int = 2
    v_bound_floor_mps: float = 0.4
    min_filter_half_m: float = 0.4
    #: D v1 variant switch: False keeps every caution zone separate (see StationSet).
    zone_merge: bool = True
    #: A stored lap scale is rebuilt when the trusted lap length moves by more than this share.
    rescale_share: float = 0.02
    #: Gate settings of the start-scan source (required for it).
    gate: GateConfig | None = None
    #: Lap-1 cross-check: both sources closing within this many seconds is `agree`.
    crosscheck_window_s: float = 0.5
    #: Lap source rule of the `camera` and `truth` sources (brief 51); None is the registered
    #: constants with `min_lap_length_m` from this config. `gate` is then only the odometry model
    #: (wheelbase and yaw gain) of the external gate.
    external: ExternalConfig | None = None
    #: S6: after the start, commands of at least `CMD_MOVING_MPS` sent for this long with no wheel
    #: motion mark the run `start_unanswered` (mux in manual, motor off, ...). Status and log only.
    start_unanswered_s: float = 3.0
    #: Brief 53 switches (brief 44 section 1); every default is the behaviour before them.
    #: `freeze_after_first_clean_lap`: Q comes from the first stored lap only (D v1).
    value_profile_mode: str = "update"
    #: The bound is the lowest over station +- min(rate * station, cap) (D v1).
    station_uncertainty: bool = False
    station_uncertainty_rate: float = 0.02
    station_uncertainty_cap_m: float = 0.5
    #: Drop the stored laps and go back to the lap-1 cap on a changed configuration.
    reset_on_change: bool = False
    #: reset_on_change: also reset on an obstacle brake where the bound was above the lap-1 cap
    #: (PLAN_PNP P4: off by default, one brake no longer throws the stored laps away). The two
    #: closure resets (length out of band twice, crossing not matched twice) do not depend on it.
    reset_on_brake: bool = False
    #: reset_on_change: a lap length this share off the reference counts as out of its band.
    reset_length_share: float = 0.08
    #: `cap_wins` (owner decision 5): no caution zone bound is lifted to the floor (D v1).
    zone_floor_mode: str = "floor_wins"
    #: K3s (development, owner decision 29): after a doubtful lap, no station of the next lap's
    #: published bound is above what the doubtful lap published in the same 0.10 m station bin
    #: (D v1). False is the behaviour before it.
    bound_hold_after_doubtful: bool = False
    #: K3s (development): a TTC warning of the safety gate (advisory, no command change) makes a
    #: caution zone held for this many laps (0: off, the behaviour before it). It stops the
    #: bound rising where the car already reached the gate's warning band (D v1).
    ttc_warning_zone_laps: int = 0
    #: PLAN_PNP2 P4 (K7): `achieved` (the bound is the best speed driven + explore_dv_mps) or
    #: `margin` (a per-station bound moved by each lap's margin score; see station_set.py).
    bound_mode: str = "achieved"
    #: K7 step up per lap where the margins are healthy, and step down where they are not or a
    #: caution zone was made (estimated, PLAN_PNP2 P4).
    margin_step_up_mps: float = 0.10
    margin_step_down_mps: float = 0.15
    #: K7 backward pass: the deceleration a step down may ask of the planner (estimated; replace it
    #: with the coast-down measured from /odom/wheel before a car session).
    margin_a_coast_mps2: float = 1.0
    #: K7 margin references: the planner's soft clearance (d_soft_base_m) and lateral acceleration
    #: (a_lat_max_mps2) defaults.
    margin_clearance_ref_m: float = 0.15
    margin_a_lat_mps2: float = 2.0
    #: PLAN_PNP2 P6 (K8): with `value_profile_mode: update`, Q from the newest `value_laps`
    #: stored laps (0: every stored lap, as registered). `value_end_speed` publishes
    #: `v_lap_mps`, the fastest those laps drove per station, so the planner can charge a
    #: rollout that ends faster than any lap behind Q (the planner's `w_lap_end_speed`).
    value_laps: int = 0
    value_end_speed: bool = False
    #: PLAN_PNP2 P6 memory proposals (owner decision 4): publish the fastest value lap's commands
    #: per station (`u_speed_mps`, `u_steering_rad`) so the planner can seed samples from them.
    memory_proposals: bool = False
    #: 2026-12-07: when lap 1 is doubtful and set no station set reference, the first lap that
    #: closes cleanly takes the gate's reference (D v1 and observe; D v0 unchanged). False is the
    #: behaviour before it: no lap was ever stored for the rest of the run.
    late_reference: bool = True
    #: 2026-12-07 limit stations (see station_set.py): plan clearance under this, metres, or
    #: |steering| at or past `limit_steering_fraction` of `max_steering_rad` marks a station at
    #: the car's limit, and `limit_lead_m` before it; no exploration there. 0 (or a NaN
    #: `max_steering_rad`) turns a check off. `max_steering_rad` comes from vehicle_params
    #: steering.max_angle_rad (the node fills it from the generated binding).
    limit_clearance_m: float = 0.15
    #: Off by default (2026-12-08): on layout 1 the car steers at or past 0.9 of full lock 85
    #: percent of the lap (car drives 1 and 4, 2026-12-07), so 0.9 marked every station and the
    #: cap never rose. Saturated steering alone does not say the car is at its limit there.
    limit_steering_fraction: float = 0.0
    max_steering_rad: float = math.nan
    limit_lead_m: float = 0.5

    def __post_init__(self) -> None:
        if self.lap_source not in LAP_SOURCES:
            raise ValueError(f"lap_source must be one of {LAP_SOURCES}, got {self.lap_source!r}")
        if not (math.isfinite(self.start_unanswered_s) and self.start_unanswered_s > 0.0):
            raise ValueError("start_unanswered_s must be finite and positive")
        if self.lap_mode not in LAP_MODES:
            raise ValueError(f"lap_mode must be one of {LAP_MODES}, got {self.lap_mode!r}")
        if self.lap_source == "start_scan" and self.gate is None:
            raise ValueError(
                "lap_source start_scan needs a GateConfig (wheelbase from vehicle_params)"
            )
        if self.lap_source in EXTERNAL_SOURCES and self.gate is None:
            raise ValueError(
                f"lap_source {self.lap_source} needs a GateConfig (wheelbase and yaw gain of "
                "the odometry model, from vehicle_params)"
            )
        if self.value_profile_mode not in VALUE_PROFILE_MODES:
            raise ValueError(f"value_profile_mode must be one of {VALUE_PROFILE_MODES}")
        if self.zone_floor_mode not in ZONE_FLOOR_MODES:
            raise ValueError(f"zone_floor_mode must be one of {ZONE_FLOOR_MODES}")
        if self.bound_mode not in BOUND_MODES:
            raise ValueError(f"bound_mode must be one of {BOUND_MODES}")
        for name in (
            "margin_step_up_mps",
            "margin_step_down_mps",
            "margin_a_coast_mps2",
            "margin_clearance_ref_m",
            "margin_a_lat_mps2",
        ):
            x = getattr(self, name)
            if not (math.isfinite(x) and x > 0.0):
                raise ValueError(f"{name} must be finite and positive, got {x}")
        if self.ttc_warning_zone_laps < 0:
            raise ValueError("ttc_warning_zone_laps must not be negative")
        if not (self.limit_clearance_m >= 0.0 and self.limit_lead_m >= 0.0):
            raise ValueError("limit_clearance_m and limit_lead_m must not be negative")
        if not (0.0 <= self.limit_steering_fraction <= 1.0):
            raise ValueError("limit_steering_fraction must be in [0, 1]")
        if not (math.isnan(self.max_steering_rad) or self.max_steering_rad > 0.0):
            raise ValueError("max_steering_rad must be positive (or NaN: no steering check)")
        if self.value_laps < 0:
            raise ValueError("value_laps must not be negative")
        if not (
            self.station_uncertainty_rate >= 0.0
            and self.station_uncertainty_cap_m >= 0.0
            and 0.0 < self.reset_length_share < 1.0
        ):
            raise ValueError("station uncertainty rate and cap >= 0, reset_length_share in (0, 1)")
        if self.lap_mode == "v1":
            # indexed by station: the start-scan source, or an external source (the camera on
            # the car, the truth oracle in sim), whose station is the wheel distance since the
            # last accepted event (brief 53; owner decision 29: runnable on the car behind the
            # switch, an unregistered development run). While the external station is uncertain
            # (overdue, silent, doubtful) the guidance is empty and the cap holds: no higher
            # than the cap of the lap in progress (PLAN_PNP P4).
            if self.lap_source == "map_pose":
                raise ValueError("lap_mode v1 needs a station source: start_scan, camera or truth")
            n = round(self.guidance_horizon_m / GUIDANCE_SPACING_M) + 1
            if not 2 <= n <= PLANNER_MAX_ARRAY:
                raise ValueError(
                    f"guidance_horizon_m {self.guidance_horizon_m} gives {n} stations; "
                    f"the planner accepts 2 to {PLANNER_MAX_ARRAY}"
                )


@dataclass(frozen=True)
class LapResult:
    """What the node publishes as a LapEvent, plus whether the lap entered the safe set."""

    lap_index: int
    t_cross_s: float
    lap_time_s: float
    length_m: float
    cap_mps: float  # the cap this lap was driven under
    safety_brakes: int  # every BRAKE-severity engagement
    min_clearance_m: float
    clean: bool
    stored: bool
    next_cap_mps: float
    source: str = "map_pose"
    missed_gate: bool = False
    obstacle_brakes: int = -1
    timing_brakes: int = 0
    heading_rad: float = math.nan  # start-scan source: heading integrated over the lap
    n_candidates: int = 0  # start-scan source: STRONG matches the crossing came from
    spread_m: float = 0.0  # ... and their spread
    #: Lap 1 only (else 0.0): from the start scan to the first wheel odometry sample at or above
    #: `STANDSTILL_MPS`. Lap 1 is the launch lap, its time contains this (design 13 section 19.2).
    launch_dwell_s: float = 0.0
    #: Start-scan source: what placed the crossing (gate v3): `start_scan`, `anchor` (the
    #: keyframe ring's estimate of the line) or `winding` (odometry heading reached 2 pi, no
    #: place told apart from its neighbours).
    line_source: str = "start_scan"
    #: PLAN_PNP2 P1: why the lap was or was not stored (`stored`, `unclean`, `doubtful`, a
    #: station set `REASON_*`, `length_reconcile`, `reset`); "" on the map-pose path.
    store_reason: str = ""
    #: Share of the reference length the stored lap's samples spanned (NaN if not computed).
    coverage: float = math.nan


@dataclass(frozen=True)
class Guidance:
    lap_index: int  # the lap being driven (1 for the first), 0 before the start line exists
    v_cap_mps: float
    s_m: NDArray[np.float64] = field(default_factory=lambda: np.zeros(0))
    v_ref_mps: NDArray[np.float64] = field(default_factory=lambda: np.zeros(0))
    cost_to_go_s: NDArray[np.float64] = field(default_factory=lambda: np.zeros(0))
    #: PLAN_PNP2 P6: empty unless `value_end_speed` (then one per station of `s_m`).
    v_lap_mps: NDArray[np.float64] = field(default_factory=lambda: np.zeros(0))
    #: PLAN_PNP2 P6 memory proposals: empty unless `memory_proposals` and a value lap was stored
    #: with its commands (then one per station of `s_m`).
    u_speed_mps: NDArray[np.float64] = field(default_factory=lambda: np.zeros(0))
    u_steering_rad: NDArray[np.float64] = field(default_factory=lambda: np.zeros(0))


class LapMemory:
    def __init__(self, cfg: LapConfig) -> None:
        self.cfg = cfg
        self.schedule = CapSchedule(cfg.v_cap_start_mps, cfg.v_cap_step_mps, cfg.v_cap_ceiling_mps)
        self.detector = LapDetector(
            cfg.min_lap_length_m, cfg.start_line_length_m, cfg.start_heading_tolerance_rad
        )
        self.safe_set = SafeSet()
        self.station_set = StationSet(
            min_filter_half_m=cfg.min_filter_half_m,
            caution_before_m=cfg.caution_before_m,
            caution_laps=cfg.caution_laps,
            floor_mps=cfg.v_bound_floor_mps,
            zone_merge=cfg.zone_merge,
            value_profile_mode=cfg.value_profile_mode,
            zone_floor_mode=cfg.zone_floor_mode,
            bound_mode=cfg.bound_mode,
            value_laps=cfg.value_laps,
        )
        #: K7: the stations (this lap's wheel distance) of the caution zones made on the lap.
        self._lap_cautions: list[float] = []
        #: reset_on_change: every reset as (lap in progress, reason), and the trigger streaks.
        self.resets: list[tuple[int, str]] = []
        self._length_out_streak = 0
        self._missed_streak = 0
        self._handled_suspect: set[int] = set()
        self.gate: StartScanGate | ExternalLapGate | None = (
            StartScanGate(cfg.gate) if cfg.lap_source == "start_scan" and cfg.gate else None
        )
        if cfg.lap_source in EXTERNAL_SOURCES and cfg.gate is not None:
            self.gate = ExternalLapGate(
                cfg.external or ExternalConfig(min_lap_length_m=cfg.min_lap_length_m),
                cfg.gate,
                cfg.lap_source,
            )
        self.records: list[LapRecord] = []
        self._recorder = LapRecorder(cfg.min_clearance_clean_m)
        self._driving_seen = False
        self._pose_ok = False
        self._last_pose_t = -math.inf
        self._wheel_speed = math.nan
        self._cmd_speed = math.nan
        self._cmd_steer = math.nan
        self._state = -1
        self._clearance = math.nan
        self._cap_this_lap = self.schedule.cap_mps
        self._lap_t0 = math.nan
        #: PLAN_PNP2 P1: (lap, stored, reason, coverage) of every closed lap on the station path.
        self.store_log: list[tuple[int, bool, str, float]] = []
        #: Stamp of the newest wheel odometry sample: the time of planner and brake notes, so a
        #: lap closed by a late external event is split at its crossing (PLAN_PNP2 P1).
        self._t_odom = math.nan
        self._last_sample_t = -math.inf
        self._recent: deque[tuple[float, float]] = deque(maxlen=RECENT_SAMPLES)  # station, speed
        self._low_clearance = False
        self._pending_zones: list[tuple[float, float, str, int]] = []  # station, speed, why, lap
        #: The lap whose clean closure set the station set's reference after a doubtful lap 1
        #: (`late_reference`), -1 when lap 1 set it or none was set.
        self.late_reference_lap = -1
        #: How many grid stations are limit stations after the last closure.
        self.limit_stations = 0
        self._timing_events = 0
        self._zone_count = 0
        self._gate_t1 = math.nan  # lap-1 closure time of the start-scan gate
        self._pose_t1 = math.nan  # lap-1 closure time of the pose detector
        self._pose_feeding = True
        self._lap1_start_t = math.nan  # effective time of the start scan (lap 1 begins)
        self._first_motion_t = math.nan  # first wheel sample at or above STANDSTILL_MPS after it
        # the last odometry samples (stamp, speed): the start scan's effective time is its header
        # stamp plus half a sweep, so odometry up to 0.05 s older than the scan's arrival is
        # already known when it starts lap 1
        self._answered = False  # a wheel sample at or above STANDSTILL_MPS (either way) since start
        self._cmd_moving_since = math.nan  # node clock: when the unanswered command run began
        self._clock_s = math.nan
        self.start_unanswered = False
        self._odom_tail: deque[tuple[float, float]] = deque(maxlen=200)
        # bound_hold_after_doubtful: the highest published min(cap, bound) per station bin of the
        # lap in progress and the highest cap published with no arrays; after a doubtful lap,
        # that lap's record is the hold of the next lap.
        self._bound_bins: dict[int, float] = {}
        self._bound_cap_only: float | None = None
        self._bound_hold: tuple[dict[int, float], float | None] | None = None

    # -- inputs ----------------------------------------------------------------------------

    @property
    def _started(self) -> bool:
        if self.gate is not None:
            return self.gate.started
        return self.detector.started

    def on_planner_status(self, state: int, clearance_m: float) -> None:
        prev_state = self._state
        self._state = int(state)
        self._clearance = float(clearance_m)
        if state == STATE_DRIVING:
            self._driving_seen = True
        if self._started:
            self._recorder.note_planner(int(state), float(clearance_m), self._t_odom)
            if self.gate is not None:
                if int(state) in CAUTION_STATES and prev_state not in CAUTION_STATES:
                    self._note_zone("blocked" if state == STATE_BLOCKED else "recovering")
                low = math.isfinite(clearance_m) and clearance_m < self.cfg.min_clearance_clean_m
                if low and not self._low_clearance:
                    self._note_zone("clearance")
                self._low_clearance = low

    def on_safety_event(self, phase: int, severity: int, source: str = "ttc") -> None:
        """A /safety/events record. `source` defaults to an obstacle gate so a caller that does
        not know it is conservative."""
        if (
            self.cfg.ttc_warning_zone_laps > 0
            and self.cfg.lap_mode == "v1"
            and self._started
            and phase == PHASE_ENGAGE
            and severity != SEVERITY_BRAKE
            and source == "ttc"
        ):
            self._note_zone("ttc_warning", hold_laps=self.cfg.ttc_warning_zone_laps)
            return
        if not (self._started and phase == PHASE_ENGAGE and severity == SEVERITY_BRAKE):
            return
        obstacle = source in OBSTACLE_SOURCES
        self._recorder.note_brake(obstacle, self._t_odom)
        if obstacle:
            self._note_zone("brake")
            if (
                self.cfg.reset_on_change
                and self.cfg.reset_on_brake
                and self._bound_above_lap1_here()
            ):
                self.reset("brake_where_bound_above_lap1_cap")
        else:
            self._timing_events += 1

    def on_wheel_speed(self, v_mps: float) -> None:
        self._wheel_speed = float(v_mps)

    def on_wheel_odom(self, t_s: float, v_mps: float) -> None:
        """Wheel odometry with its stamp (start-scan source): station, heading and lap samples."""
        self._wheel_speed = float(v_mps)
        gate = self.gate
        if gate is None:
            return
        if math.isfinite(t_s):
            self._t_odom = float(t_s)
        gate.on_odom(t_s, v_mps)
        self._odom_tail.append((float(t_s), float(v_mps)))
        # an external source starts lap 1 at the first odometry sample after the planner's first
        # DRIVING report (there is no start scan to wait for)
        if (
            isinstance(gate, ExternalLapGate)
            and not gate.started
            and self._driving_seen
            and gate.set_start(t_s)
        ):
            self._begin_lap(t_s)
            self._lap1_start_t = float(t_s)
            self._first_motion_t = next(
                (t for t, v in self._odom_tail if t >= t_s and v >= STANDSTILL_MPS),
                math.nan,
            )
        if not gate.started:
            return
        if abs(v_mps) >= STANDSTILL_MPS:
            self._answered = True
        if (
            math.isnan(self._first_motion_t)
            and t_s >= self._lap1_start_t
            and v_mps >= STANDSTILL_MPS
        ):
            self._first_motion_t = float(t_s)
        gate.poll_uncertain()
        station = gate.station_m
        self._recent.append((station, max(0.0, float(v_mps))))
        if t_s - self._last_sample_t >= SAMPLE_PERIOD_S:
            self._last_sample_t = t_s
            self._recorder.add_sample(
                t_s,
                math.nan,
                math.nan,
                math.nan,
                self._wheel_speed,
                self._cmd_speed,
                self._cmd_steer,
                self._state,
                self._clearance,
                station,
            )

    def on_drive(
        self, steering_rad: float, speed_mps: float = math.nan, t_s: float = math.nan
    ) -> None:
        """The gated steering angle from /drive (the heading integral of the gate). With the gated
        speed and the node clock it also tracks whether the car answers the commands (S6)."""
        if self.gate is not None:
            self.gate.on_steering(steering_rad)
        if not (math.isfinite(speed_mps) and math.isfinite(t_s)):
            return
        self._clock_s = float(t_s)
        if abs(speed_mps) >= CMD_MOVING_MPS and self._started and not self._answered:
            if math.isnan(self._cmd_moving_since):
                self._cmd_moving_since = float(t_s)
        else:
            self._cmd_moving_since = math.nan
        self._check_unanswered()

    def _check_unanswered(self) -> None:
        if (
            self.start_unanswered
            or self._answered
            or not self._started
            or math.isnan(self._cmd_moving_since)
            or not self._clock_s - self._cmd_moving_since > self.cfg.start_unanswered_s
        ):
            return
        self.start_unanswered = True
        if isinstance(self.gate, ExternalLapGate):
            self.gate.note_start_unanswered()

    def on_drive_raw(self, speed_mps: float, steering_rad: float) -> None:
        self._cmd_speed = float(speed_mps)
        self._cmd_steer = float(steering_rad)

    def on_pose_missing(self) -> None:
        """TF is missing or stale: hold state, never invent a lap."""
        self._pose_ok = False

    # -- the start-scan source -------------------------------------------------------------

    def on_scan(self, t_eff_s: float, points: NDArray[np.float64]) -> LapResult | None:
        """One scan as base_link points (body filtered) at its effective time (header stamp plus
        half the sweep). Returns the lap it closed, if any."""
        gate = self.gate
        if gate is None or isinstance(gate, ExternalLapGate):
            return None  # no scan work for an external source
        if not gate.started:
            if not self._driving_seen:
                return None
            if gate.set_start(t_eff_s, points):
                self._begin_lap(t_eff_s)
                self._lap1_start_t = float(t_eff_s)
                self._first_motion_t = next(
                    (t for t, v in self._odom_tail if t >= t_eff_s and v >= STANDSTILL_MPS),
                    math.nan,
                )
            return None
        crossing = gate.on_scan(t_eff_s, points)
        if crossing is None:
            return None
        return self._close_station_lap(crossing)

    # -- an external lap source (camera, truth) ----------------------------------------------

    def on_lap_source_status(
        self,
        t_arrival_s: float,
        state: str,
        laps: int,
        similarity: float | None,
        camera: dict[str, object] | None = None,
    ) -> None:
        """The source's own status with its arrival time (the camera's 1 Hz `/lap/status`): the
        ready decision and liveness only, never a lap."""
        if isinstance(self.gate, ExternalLapGate):
            self.gate.on_source_status(t_arrival_s, state, laps, similarity, camera)

    def on_lap_source_event(
        self, t_arrival_s: float, lap_no: int, t_cross_s: float, anchor: str | None = None
    ) -> LapResult | None:
        """One event of the source: arrival time, its number, its crossing time (the peak frame)
        and, from a counter with the P5 window rule, its `anchor` ("odometry": a missed crossing,
        a doubtful lap). Returns the lap it closed (judged by `ExternalLapGate`), or None when it
        was rejected."""
        gate = self.gate
        if not isinstance(gate, ExternalLapGate):
            return None
        crossing = gate.on_event(t_arrival_s, lap_no, t_cross_s, anchor)
        if crossing is None:
            return None
        return self._close_station_lap(crossing)

    def on_lap_source_malformed(self) -> None:
        """A source message that did not parse or lacked a field (counted, dropped)."""
        if isinstance(self.gate, ExternalLapGate):
            self.gate.note_malformed()

    def on_clock(self, t_s: float) -> None:
        """The node's clock tick (a silent source is noticed without any message)."""
        if math.isfinite(t_s):
            self._clock_s = float(t_s)
            self._check_unanswered()
        if isinstance(self.gate, ExternalLapGate):
            self.gate.on_clock(t_s)

    def _begin_lap(self, t_s: float) -> None:
        self._recorder = LapRecorder(self.cfg.min_clearance_clean_m)
        self._lap_cautions = []
        self._cap_this_lap = self._driven_cap()
        self._lap_t0 = t_s
        self._recent.clear()
        # The planner may already have left DRIVING between the report and this scan.
        self._recorder.note_planner(self._state, self._clearance, self._t_odom)

    def _note_zone(self, reason: str, hold_laps: int | None = None) -> None:
        """A caution zone before the car's current station, speed from the last metre."""
        gate = self.gate
        if gate is None or not gate.started:
            return
        s = gate.station_m
        lo = s - self.cfg.caution_before_m
        speeds = [v for st, v in self._recent if lo <= st <= s]
        speed = float(np.mean(speeds)) if speeds else max(0.0, self._wheel_speed)
        if not math.isfinite(speed):
            return
        self._zone_count += 1
        self._lap_cautions.append(float(s))
        if self.station_set.add_zone(s, speed, self.lap_in_progress, reason, hold_laps) is None:
            self._pending_zones.append((s, speed, reason, self.lap_in_progress))

    def _close_station_lap(self, crossing: GateCrossing) -> LapResult:
        assert self.gate is not None
        # PLAN_PNP2 P1: an external event (the camera counter's P5 window) arrives up to a quarter
        # lap after the crossing it reports. The gate measures the next lap from the crossing, so
        # the recorder must split there too: what was recorded after the crossing is the start of
        # the next lap, not the end of this one. Cut at arrival, the next lap missed its first
        # metre and a half and failed the 80 percent coverage rule every time (2026-12-02).
        split = isinstance(self.gate, ExternalLapGate) and math.isfinite(crossing.length_m)
        record = self._recorder.finish(
            crossing.lap_index,
            crossing.lap_time_s,
            crossing.length_m,
            self._cap_this_lap,
            missed_gate=crossing.missed,
            t_split_s=crossing.t_cross_s if split else math.nan,
            station_shift_m=crossing.length_m if split else 0.0,
        )
        # Samples are stamped in the odometry clock; make them lap relative for the station set.
        t_rel = record.t_s - self._lap_t0
        self.records.append(record)
        if crossing.lap_index == 1 and not crossing.missed:
            self._gate_t1 = crossing.t_cross_s
            if math.isfinite(self.gate.l_ref_m):
                self.station_set.set_reference_length(self.gate.l_ref_m)
            for s, v, why, _lap in self._pending_zones:
                self.station_set.add_zone(s, v, 1, why)
            self._pending_zones = []
        elif (
            self.cfg.late_reference
            and self.cfg.lap_mode != "v0"
            and not crossing.missed
            and not math.isfinite(self.station_set.l_ref_m)
            and math.isfinite(self.gate.l_ref_m)
        ):
            # A doubtful lap 1 (2026-12-07: the camera matched the standing reference a metre
            # early) set no reference, and without one no later lap was ever stored: the cap held
            # at the lap-1 cap for the whole run. The first lap that closes cleanly takes the
            # gate's reference instead. Zones of the doubtful lap had untrusted stations and go.
            self.station_set.set_reference_length(self.gate.l_ref_m)
            self.late_reference_lap = crossing.lap_index
            for s, v, why, lap in self._pending_zones:
                if lap == crossing.lap_index:
                    self.station_set.add_zone(s, v, lap, why)
            self._pending_zones = []
        stored = False
        reason = "doubtful" if crossing.missed else "unclean"
        coverage = math.nan
        if record.clean and not math.isfinite(self.station_set.l_ref_m):
            reason = "no_reference"
        if record.clean and math.isfinite(self.station_set.l_ref_m):
            stored = self.station_set.add_lap(
                crossing.lap_index,
                record.station_m,
                t_rel,
                record.wheel_speed_mps,
                crossing.lap_time_s,
                crossing.length_m,
                self._cap_this_lap,
                launch=split and crossing.lap_index == 1,
                cmd_speed_mps=record.cmd_speed_mps,
                cmd_steering_rad=record.cmd_steering_rad,
            )
            reason = self.station_set.last_add_reason
            coverage = self.station_set.last_coverage
        cap = self._cap_this_lap
        next_cap = self.schedule.finish_lap(
            record.clean, crossing.lap_index, hold=self._holds_cap(crossing, record)
        )
        still = self._reconcile_lengths(crossing.lap_index, stored)
        if stored and not still:
            reason = "length_reconcile"
        stored = still
        next_cap = self.schedule.cap_mps
        if self.cfg.lap_mode == "observe":
            next_cap = self.cfg.v_cap_start_mps
        if self.cfg.reset_on_change and crossing.lap_index >= 2:
            why = self._reset_triggers(crossing)
            if why:
                # logged on the lap just closed; the next lap starts from the lap-1 cap
                self.reset(why, lap=crossing.lap_index)
                next_cap = self.schedule.cap_mps
                stored, reason = False, "reset"
        self._note_limits(crossing, record)
        self._update_margin_bound(crossing, record, stored)
        self.station_set.expire_zones(crossing.lap_index + 1)
        if self.cfg.bound_hold_after_doubtful:
            self._bound_hold = (self._bound_bins, self._bound_cap_only) if crossing.missed else None
            self._bound_bins, self._bound_cap_only = {}, None
        self._lap_t0 = crossing.t_cross_s
        self._recent.clear()
        self._cap_this_lap = self._driven_cap()
        # The new lap starts with the state the planner is in now.
        self._recorder.note_planner(self._state, self._clearance, self._t_odom)
        self._low_clearance = False
        if self.cfg.lap_mode == "v1":
            next_cap = self._cap_this_lap
        self.store_log.append((crossing.lap_index, bool(stored), reason, float(coverage)))
        return LapResult(
            lap_index=crossing.lap_index,
            t_cross_s=crossing.t_cross_s,
            lap_time_s=crossing.lap_time_s,
            length_m=crossing.length_m,
            cap_mps=cap,
            safety_brakes=record.brake_count,
            min_clearance_m=record.min_clearance_m,
            clean=record.clean,
            stored=stored,
            next_cap_mps=next_cap,
            source=self.cfg.lap_source,
            missed_gate=crossing.missed,
            obstacle_brakes=record.obstacle_brake_count,
            timing_brakes=record.brake_count - record.obstacle_brake_count,
            heading_rad=crossing.heading_rad,
            n_candidates=crossing.n_candidates,
            spread_m=crossing.spread_m,
            launch_dwell_s=self.launch_dwell_s if crossing.lap_index == 1 else 0.0,
            line_source=crossing.line_source,
            store_reason=reason,
            coverage=coverage,
        )

    def _note_limits(self, crossing: GateCrossing, record: LapRecord) -> None:
        """2026-12-07: mark the stations this lap drove at the car's limit (no exploration there
        on later laps). A doubtful closure marks nothing (its stations are not trusted)."""
        ss = self.station_set
        if crossing.missed or not math.isfinite(ss.l_ref_m) or not (crossing.length_m > 0.0):
            return
        steer_limit = self.cfg.limit_steering_fraction * self.cfg.max_steering_rad
        self.limit_stations = ss.note_limits(
            record.station_m,
            crossing.length_m,
            record.plan_clearance_m,
            record.cmd_steering_rad,
            self.cfg.limit_clearance_m,
            steer_limit if self.cfg.limit_steering_fraction > 0.0 else math.nan,
            self.cfg.limit_lead_m,
        )

    def _update_margin_bound(self, crossing: GateCrossing, record: LapRecord, stored: bool) -> None:
        """K7 (PLAN_PNP2 P4): move the per-station bound with this lap's margins and caution
        zones. A doubtful closure moves nothing (its stations are not trusted)."""
        cautions, self._lap_cautions = self._lap_cautions, []
        ss = self.station_set
        if self.cfg.bound_mode != "margin" or crossing.missed or not math.isfinite(ss.l_ref_m):
            return
        if not (crossing.length_m > 0.0):
            return
        scale = ss.l_ref_m / crossing.length_m
        wheelbase = self.cfg.gate.wheelbase_m if self.cfg.gate is not None else math.inf
        g = ss.margin_score(
            record.station_m,
            crossing.length_m,
            record.plan_clearance_m,
            record.wheel_speed_mps,
            record.cmd_steering_rad,
            wheelbase,
            self.cfg.margin_clearance_ref_m,
            self.cfg.margin_a_lat_mps2,
        )
        caution = np.zeros(g.shape, dtype=bool)
        for c in cautions:
            caution |= ss.stations_before(c * scale, self.cfg.caution_before_m)
        ss.update_margin_bound(
            crossing.lap_index,
            g,
            caution,
            stored,
            self._cap_this_lap,
            self.cfg.v_cap_ceiling_mps,
            self.cfg.margin_step_up_mps,
            self.cfg.margin_step_down_mps,
            self.cfg.margin_a_coast_mps2,
        )

    def _holds_cap(self, crossing: GateCrossing, record: LapRecord) -> bool:
        """Owner decision 24: a doubtful lap whose reasons are all camera facts (length, heading,
        sequence), on a run whose reference is not suspect, with a clean drive, holds the cap."""
        gate = self.gate
        return bool(
            crossing.missed
            and crossing.reasons
            and set(crossing.reasons) <= CAMERA_ONLY_REASONS
            and not getattr(gate, "reference_suspect", False)
            and record.drive_clean
        )

    # -- reset on a changed configuration (brief 53) -----------------------------------------

    def reset(self, reason: str, lap: int | None = None) -> None:
        """Drop the stored laps and go back to the lap-1 cap (D v0: the schedule restarts). The
        reference length, zones and lap count stay. Logged in `resets` and the status."""
        self.station_set.clear_laps()
        self.schedule = CapSchedule(
            self.cfg.v_cap_start_mps, self.cfg.v_cap_step_mps, self.cfg.v_cap_ceiling_mps
        )
        self._length_out_streak = 0
        self._missed_streak = 0
        self.resets.append((self.lap_in_progress if lap is None else int(lap), str(reason)))
        self._cap_this_lap = self._driven_cap()

    def _bound_above_lap1_here(self) -> bool:
        gate = self.gate
        if self.cfg.lap_mode != "v1" or gate is None or not gate.started:
            return False
        if self.station_set.n_laps < 1:
            return False
        b = self.station_set.v_bound(gate.station_m, self.lap_in_progress, self.cfg.explore_dv_mps)
        return bool(math.isfinite(float(b[0])) and float(b[0]) > self.cfg.v_cap_start_mps + 1e-9)

    def _reset_triggers(self, crossing: GateCrossing) -> str:
        """After a closure: the reason to reset, or "" (two laps running out of the length band,
        or two missed or doubtful crossings running)."""
        ref = self.station_set.l_ref_m
        out = (
            math.isfinite(ref)
            and math.isfinite(crossing.length_m)
            and abs(crossing.length_m - ref) > self.cfg.reset_length_share * ref
        )
        self._length_out_streak = self._length_out_streak + 1 if out else 0
        self._missed_streak = self._missed_streak + 1 if crossing.missed else 0
        if self._length_out_streak >= 2:
            return "length_out_of_band_twice"
        if self._missed_streak >= 2:
            return "crossing_not_matched_twice"
        return ""

    def _reconcile_lengths(self, lap_index: int, stored: bool) -> bool:
        """After a closure: laps the gate now calls suspect leave the station set and the cap
        schedule history, and the stored laps are rescaled when the trusted lap length moved.
        Returns whether the lap just closed is still stored."""
        gate = self.gate
        assert gate is not None
        for idx in gate.suspect_laps:
            if idx in self._handled_suspect:
                continue
            self._handled_suspect.add(idx)
            self.station_set.remove_lap(idx)
            self.schedule.drop_lap(idx)
            if idx == lap_index:
                stored = False
        ref = self.station_set.l_ref_m
        value = gate.l_ref_m
        if (
            gate.l_ref_trusted
            and math.isfinite(ref)
            and math.isfinite(value)
            and abs(value - ref) > self.cfg.rescale_share * ref
        ):
            self.station_set.rescale(value)
        return stored

    def _driven_cap(self) -> float:
        """The cap handed out now: the lap-1 cap until a clean lap is stored, then (D v1) the
        highest speed bound of the lap capped at the ceiling; D v0 follows the schedule.

        While the lap position is uncertain (PLAN_PNP P4) the cap holds: it is no higher than
        the cap of the lap in progress, so it cannot rise, but it is not dropped to the lap-1
        cap either. It can still fall (a new zone, a closure reset)."""
        if self.cfg.lap_mode == "observe":
            return self.cfg.v_cap_start_mps  # the planner runs at its fixed cap
        cap = self._schedule_cap()
        if self._uncertain():
            return float(min(cap, self._cap_this_lap))
        return cap

    def _schedule_cap(self) -> float:
        """`_driven_cap` before the uncertain hold."""
        if self.cfg.lap_mode == "v1" and self.gate is not None:
            if self.station_set.n_laps >= 1:
                top = self.station_set.max_bound(self.lap_in_progress, self.cfg.explore_dv_mps)
                if math.isfinite(top):
                    return float(min(self.cfg.v_cap_ceiling_mps, max(top, 0.0)))
            return self.cfg.v_cap_start_mps
        return self.schedule.cap_mps

    def _uncertain(self) -> bool:
        return self.gate is not None and self.gate.poll_uncertain()

    # -- the map-pose source ---------------------------------------------------------------

    def on_pose(self, t_s: float, x: float, y: float, yaw: float) -> LapResult | None:
        """One pose sample in `map`. With `map_pose` returns the lap it completed, if any. With
        `start_scan` it only feeds the lap-1 cross-check and returns None."""
        self._pose_ok = True
        if t_s <= self._last_pose_t:
            return None
        self._last_pose_t = t_s
        if isinstance(self.gate, ExternalLapGate):
            return None
        if self.gate is not None:
            self._crosscheck_pose(t_s, x, y, yaw)
            return None
        result: LapResult | None = None
        if not self.detector.started:
            if not self._driving_seen:
                return None
            self.detector.set_start(t_s, x, y, yaw)
            self._recorder = LapRecorder(self.cfg.min_clearance_clean_m)
            self._cap_this_lap = self.schedule.cap_mps
            # The planner may already have left DRIVING between the report and this pose.
            self._recorder.note_planner(self._state, self._clearance, self._t_odom)
        else:
            crossing = self.detector.update(t_s, x, y, yaw)
            if crossing is not None:
                result = self._close_lap(
                    crossing.lap_index, crossing.t_cross_s, crossing.lap_time_s, crossing.length_m
                )
        self._recorder.add_sample(
            t_s,
            x,
            y,
            yaw,
            self._wheel_speed,
            self._cmd_speed,
            self._cmd_steer,
            self._state,
            self._clearance,
        )
        return result

    def _crosscheck_pose(self, t_s: float, x: float, y: float, yaw: float) -> None:
        """Lap 1 only: run the pose detector next to the gate, for the agree/disagree flag."""
        assert self.gate is not None
        if not self._pose_feeding:
            return
        if not self.gate.started:
            return
        if not self.detector.started:
            self.detector.set_start(t_s, x, y, yaw)
            return
        crossing = self.detector.update(t_s, x, y, yaw)
        if crossing is not None and crossing.lap_index == 1:
            self._pose_t1 = crossing.t_cross_s
        if math.isfinite(self._pose_t1) or (
            math.isfinite(self._gate_t1) and t_s > self._gate_t1 + self.cfg.crosscheck_window_s
        ):
            self._pose_feeding = False  # after lap 1 the pose is only logged

    @property
    def crosscheck(self) -> str:
        """`no_pose`, `pending`, `agree` or `disagree` for the lap-1 closure (start scan versus
        map pose)."""
        if self.gate is None or isinstance(self.gate, ExternalLapGate):
            return "off"
        if not self.detector.started and not math.isfinite(self._pose_t1):
            return "no_pose"
        if math.isfinite(self._gate_t1) and math.isfinite(self._pose_t1):
            ok = abs(self._gate_t1 - self._pose_t1) <= self.cfg.crosscheck_window_s
            return "agree" if ok else "disagree"
        if math.isfinite(self._gate_t1) and not self._pose_feeding:
            return "disagree"
        return "pending"

    def _close_lap(
        self, lap_index: int, t_cross_s: float, lap_time_s: float, length_m: float
    ) -> LapResult:
        cap = self._cap_this_lap
        record = self._recorder.finish(lap_index, lap_time_s, length_m, cap)
        self.records.append(record)
        stored = self.safe_set.add_lap(record)
        next_cap = self.schedule.finish_lap(record.clean)
        self._cap_this_lap = next_cap
        # The new lap starts with the state the planner is in now.
        self._recorder.note_planner(self._state, self._clearance, self._t_odom)
        return LapResult(
            lap_index=lap_index,
            t_cross_s=t_cross_s,
            lap_time_s=lap_time_s,
            length_m=length_m,
            cap_mps=cap,
            safety_brakes=record.brake_count,
            min_clearance_m=record.min_clearance_m,
            clean=record.clean,
            stored=stored,
            next_cap_mps=next_cap,
            source="map_pose",
            obstacle_brakes=record.obstacle_brake_count,
            timing_brakes=record.brake_count - record.obstacle_brake_count,
        )

    # -- outputs ---------------------------------------------------------------------------

    @property
    def launch_dwell_s(self) -> float:
        """Seconds from the start scan's effective time to the first wheel odometry sample at or
        above `STANDSTILL_MPS` (NaN until both are known)."""
        return self._first_motion_t - self._lap1_start_t

    @property
    def laps_completed(self) -> int:
        if self.gate is not None:
            return self.gate.laps_completed
        return self.detector.laps_completed

    @property
    def lap_in_progress(self) -> int:
        """Index of the lap being driven: 0 before the start line, then 1, 2, ..."""
        return self.laps_completed + 1 if self._started else 0

    @property
    def station_m(self) -> float:
        """Wheel distance since the last closure (NaN for the map-pose source)."""
        return self.gate.station_m if self.gate is not None and self.gate.started else math.nan

    def guidance(self) -> Guidance:
        empty = Guidance(self.lap_in_progress, self._cap_for_guidance())
        if self.gate is not None:
            if (
                self.cfg.lap_mode != "v1"
                or not self.gate.started
                or self.station_set.n_laps < 1
                or self._uncertain()
            ):
                return self._held(empty)
            s, v, q = self.station_set.arrays(
                self.gate.station_m,
                self.cfg.guidance_horizon_m,
                self.lap_in_progress,
                self.cfg.explore_dv_mps,
                GUIDANCE_SPACING_M,
                uncertainty=(
                    (self.cfg.station_uncertainty_rate, self.cfg.station_uncertainty_cap_m)
                    if self.cfg.station_uncertainty
                    else None
                ),
            )
            if s.shape[0] < 2:
                return self._held(empty)
            v_lap = np.zeros(0)
            if self.cfg.value_end_speed:
                v_lap = np.maximum(self.station_set.v_lap_at(s), 0.0)
            u_speed, u_steer = np.zeros(0), np.zeros(0)
            if self.cfg.memory_proposals:
                u_speed, u_steer = self.station_set.commands_at(s)
            return self._held(
                Guidance(
                    self.lap_in_progress,
                    self._cap_for_guidance(),
                    s,
                    v,
                    q,
                    v_lap,
                    u_speed,
                    u_steer,
                )
            )
        cap = self._cap_this_lap
        if not self.detector.started or self.detector.laps_completed < 1:
            return Guidance(self.lap_in_progress, cap)
        s, v, c = self.safe_set.horizon(
            self.detector.path_since_crossing_m, self.cfg.guidance_horizon_m
        )
        return Guidance(self.lap_in_progress, cap, s, v, c)

    def _held(self, g: Guidance) -> Guidance:
        """bound_hold_after_doubtful: clamp the bound of the lap after a doubtful lap to what
        that lap published in the same station bin (its cap alone where it published no arrays
        there; the lap-1 cap where it published neither), and record what is published."""
        if not self.cfg.bound_hold_after_doubtful or self.cfg.lap_mode != "v1":
            return g
        if g.s_m.shape[0] == 0:
            cap = float(g.v_cap_mps)
            prev = self._bound_cap_only
            self._bound_cap_only = cap if prev is None else max(prev, cap)
            return g
        bins = np.floor(g.s_m / GUIDANCE_SPACING_M + 1e-6).astype(np.int64)
        v = g.v_ref_mps
        if self._bound_hold is not None:
            hold_bins, hold_cap = self._bound_hold
            ref = np.array(
                [
                    max(
                        hold_bins.get(int(b), -math.inf),
                        -math.inf if hold_cap is None else hold_cap,
                    )
                    for b in bins
                ]
            )
            ref = np.where(np.isfinite(ref), ref, self.cfg.v_cap_start_mps)
            v = np.minimum(v, ref)
        eff = np.minimum(float(g.v_cap_mps), v)
        for b, e in zip(bins.tolist(), eff.tolist(), strict=True):
            if math.isfinite(e):
                self._bound_bins[b] = max(self._bound_bins.get(b, -math.inf), e)
        return Guidance(
            g.lap_index,
            g.v_cap_mps,
            g.s_m,
            v,
            g.cost_to_go_s,
            g.v_lap_mps,
            g.u_speed_mps,
            g.u_steering_rad,
        )

    def _cap_for_guidance(self) -> float:
        if self.gate is None:
            return self._cap_this_lap
        # Recomputed live: zones appear mid lap; a missed gate holds it (no rise).
        return self._driven_cap()

    def status(self) -> dict[str, object]:
        if not self._started:
            if not self._driving_seen:
                phase = "waiting_for_driving"
            else:
                phase = "waiting_for_scan" if self.gate is not None else "waiting_for_pose"
                if isinstance(self.gate, ExternalLapGate):
                    phase = "waiting_for_odometry"
        else:
            phase = "running"
        out: dict[str, object] = {
            "phase": phase,
            "lap_source": self.cfg.lap_source,
            "lap_mode": self.cfg.lap_mode,
            "pose_ok": self._pose_ok,
            "lap_in_progress": self.lap_in_progress,
            "laps_completed": self.laps_completed,
            "v_cap_mps": self._cap_for_guidance(),
            "safe_set_laps": self.station_set.n_laps if self.gate else self.safe_set.n_laps,
            "best_lap_time_s": (
                self.station_set.best_lap_time_s if self.gate else self.safe_set.best_lap_time_s
            ),
            "path_since_crossing_m": self.detector.path_since_crossing_m,
        }
        if self.gate is not None:
            out.update(self.gate.status())
            out["lap_source_check"] = self.crosscheck
            out["timing_events"] = self._timing_events
            out["caution_zones"] = len(self.station_set.zones)
            out["zones_created"] = self._zone_count
            out["why_no_lap"] = self._why_no_lap()
            # lap 1 is the launch lap: where it started and when the car first moved (NaN, null in
            # the node's JSON, until known)
            out["lap1_start_stamp_s"] = self._lap1_start_t
            out["first_motion_stamp_s"] = self._first_motion_t
            out["launch_dwell_s"] = self.launch_dwell_s
            out["start_unanswered"] = self.start_unanswered
            # PLAN_PNP2 P1: what the lap memory actually learned, never silently
            clean = [e for e in self.store_log if e[2] not in ("unclean", "doubtful")]
            out["laps_stored"] = sum(1 for e in self.store_log if e[1])
            out["laps_clean"] = len(clean)
            out["last_store_reason"] = self.store_log[-1][2] if self.store_log else ""
            out["coverage_last"] = self.store_log[-1][3] if self.store_log else math.nan
            out["not_stored"] = [
                {"lap": lap, "reason": why} for lap, ok, why, _ in clean if not ok
            ][-10:]
            # 2026-12-07: the lap that set the reference after a doubtful lap 1, and the limit
            # stations (no exploration there)
            out["late_reference_lap"] = self.late_reference_lap
            out["limit_stations"] = self.limit_stations
            # PLAN_PNP2 P6: which laps the value comes from, and how many laps old the newest is
            # (1 while it updates every lap; it grows when Q is frozen or laps go unstored)
            value = self.station_set.value_lap_indices
            out["value_profile_mode"] = self.cfg.value_profile_mode
            out["value_laps_used"] = value
            out["value_age_laps"] = self.lap_in_progress - max(value) if value else -1
            out["memory_proposals"] = self.cfg.memory_proposals
            out["memory_lap"] = self.station_set.memory_lap_index
            if self.cfg.bound_mode == "margin":
                # PLAN_PNP2 P4 (K7): the bound's range and what the last laps did to it
                b = self.station_set.margin_bound
                out["bound_mode"] = "margin"
                out["margin_bound_min"] = float(b.min()) if b.size else math.nan
                out["margin_bound_max"] = float(b.max()) if b.size else math.nan
                out["margin_steps"] = [
                    {
                        "lap": m.lap_index,
                        "up": m.up,
                        "hold": m.hold,
                        "down": m.down,
                        "caution": m.caution,
                        "g_max": m.g_max,
                    }
                    for m in self.station_set.margin_log[-10:]
                ]
            if self.cfg.reset_on_change:
                out["resets"] = [{"lap": lap, "reason": why} for lap, why in self.resets]
        return out

    def _why_no_lap(self) -> str:
        """One word for the status: why no lap has closed yet (empty once one has)."""
        gate = self.gate
        if gate is None or gate.laps_completed >= 1:
            return ""
        if not self._driving_seen:
            return "waiting_for_driving"
        if not gate.started:
            return (
                "waiting_for_odometry" if isinstance(gate, ExternalLapGate) else "waiting_for_scan"
            )
        if not gate.armed:
            return "gate_not_armed"
        return "armed_no_crossing_yet"
