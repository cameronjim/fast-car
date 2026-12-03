"""Per-lap record and the recorder that builds it. Pure numpy, no ROS.

A lap record holds the samples of one lap: time, pose in `map`, measured wheel speed, commanded
speed and steering, planner state and plan clearance, plus the lap's summary (time, length, cap,
brake count, clean flag). Samples are taken by the caller at the pose rate (20 Hz); the last
known wheel speed, command and planner values are attached to each pose sample.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from racer_laps.cap_schedule import lap_is_clean

FloatArray = NDArray[np.float64]

#: PlannerStatus.STATE_DRIVING (racer_pnp_msgs/msg/PlannerStatus.msg).
STATE_DRIVING = 1


@dataclass(frozen=True)
class LapRecord:
    lap_index: int
    lap_time_s: float
    length_m: float
    cap_mps: float
    brake_count: int
    non_driving_seen: bool
    min_clearance_m: float  # NaN when the planner reported no clearance during the lap
    clean: bool
    t_s: FloatArray
    x_m: FloatArray
    y_m: FloatArray
    yaw_rad: FloatArray
    wheel_speed_mps: FloatArray
    cmd_speed_mps: FloatArray
    cmd_steering_rad: FloatArray
    planner_state: FloatArray
    plan_clearance_m: FloatArray
    #: Obstacle-gate brake engagements (sources ttc and ttc_reverse) of the lap. These alone make
    #: a lap unclean; `brake_count` counts every BRAKE-severity engagement (watchdog and
    #: rate_limit timing events included). Defaults to `brake_count` when not given.
    obstacle_brake_count: int = -1
    #: Wheel distance since the lap start at each sample (start-scan source), else empty.
    station_m: FloatArray = field(default_factory=lambda: np.zeros(0))
    #: The lap does not count as a lap (a missed gate): never clean, never stored.
    missed_gate: bool = False
    #: The drive alone was clean (no obstacle brake, DRIVING throughout, clearance at or above the
    #: clean limit), whatever the gate said. `clean` is this and not `missed_gate`.
    drive_clean: bool = False


class LapRecorder:
    """Accumulates the samples of the lap in progress."""

    def __init__(self, min_clearance_clean_m: float) -> None:
        self.min_clearance_clean_m = float(min_clearance_clean_m)
        self._rows: list[tuple[float, ...]] = []
        #: (t_s, obstacle) per brake and (t_s, state, clearance) per planner status, so a lap can
        #: be split at its crossing time after the event arrives (PLAN_PNP2 P1). t_s is NaN when
        #: the caller has no time yet; such notes stay with the lap that is open when they came.
        self._brake_notes: list[tuple[float, bool]] = []
        self._planner_notes: list[tuple[float, int, float]] = []

    def note_brake(self, obstacle: bool = True, t_s: float = math.nan) -> None:
        """A safety event with phase ENGAGE and severity BRAKE happened during this lap.
        `obstacle` is True for the obstacle gate (ttc, ttc_reverse), False for the timing gates
        (watchdog, rate_limit): both count in `brake_count`, only the first makes the lap
        unclean. `t_s`: when, in the clock of the samples (for a split at the crossing)."""
        self._brake_notes.append((float(t_s), bool(obstacle)))

    def note_planner(self, state: int, clearance_m: float, t_s: float = math.nan) -> None:
        """Every planner status message (50 Hz), not only the ones at pose samples. Any state but
        DRIVING makes the lap unclean: NO_SCAN, NO_ODOM, BLOCKED (5), FAULT, and RECOVERING (7),
        the car backing out of a stuck pose. Low track confidence alone does not (it is still
        DRIVING). `t_s` as for `note_brake`."""
        self._planner_notes.append((float(t_s), int(state), float(clearance_m)))

    @property
    def _brakes(self) -> int:
        return len(self._brake_notes)

    @property
    def _obstacle_brakes(self) -> int:
        return sum(1 for _, obstacle in self._brake_notes if obstacle)

    @property
    def _non_driving(self) -> bool:
        return any(state != STATE_DRIVING for _, state, _ in self._planner_notes)

    def _min_clearance_or_nan(self) -> float:
        finite = [c for _, _, c in self._planner_notes if math.isfinite(c)]
        return min(finite) if finite else math.nan

    def add_sample(
        self,
        t_s: float,
        x: float,
        y: float,
        yaw: float,
        wheel_speed: float,
        cmd_speed: float,
        cmd_steering: float,
        planner_state: int,
        clearance_m: float,
        station_m: float = math.nan,
    ) -> None:
        self._rows.append(
            (
                t_s,
                x,
                y,
                yaw,
                wheel_speed,
                cmd_speed,
                cmd_steering,
                float(planner_state),
                clearance_m,
                station_m,
            )
        )

    @property
    def n_samples(self) -> int:
        return len(self._rows)

    @property
    def brake_count(self) -> int:
        return self._brakes

    @property
    def obstacle_brake_count(self) -> int:
        return self._obstacle_brakes

    def finish(
        self,
        lap_index: int,
        lap_time_s: float,
        length_m: float,
        cap_mps: float,
        missed_gate: bool = False,
        t_split_s: float = math.nan,
        station_shift_m: float = 0.0,
    ) -> LapRecord:
        """Close the lap, return its record and start the next one.

        Without `t_split_s` the next lap starts empty (the lap closed when its crossing was seen).
        With `t_split_s` (PLAN_PNP2 P1: an external lap event arrives after the crossing, up to a
        quarter lap late) only the samples and notes stamped at or before it close this lap; the
        later ones start the next lap, their stations moved back by `station_shift_m` (this lap's
        length: they were measured from this lap's start, the next lap starts at the crossing).
        Notes without a time stay with this lap."""
        split = math.isfinite(t_split_s)
        carry_rows: list[tuple[float, ...]] = []
        carry_brakes: list[tuple[float, bool]] = []
        carry_planner: list[tuple[float, int, float]] = []
        if split:
            keep = [r for r in self._rows if not r[0] > t_split_s]
            carry_rows = [(*r[:9], r[9] - station_shift_m) for r in self._rows if r[0] > t_split_s]
            self._rows = keep
            carry_brakes = [n for n in self._brake_notes if n[0] > t_split_s]
            self._brake_notes = [n for n in self._brake_notes if not n[0] > t_split_s]
            carry_planner = [n for n in self._planner_notes if n[0] > t_split_s]
            self._planner_notes = [n for n in self._planner_notes if not n[0] > t_split_s]
        a = np.array(self._rows, dtype=float).reshape(-1, 10)
        min_clearance = self._min_clearance_or_nan()
        drive_clean = lap_is_clean(
            self._obstacle_brakes, self._non_driving, min_clearance, self.min_clearance_clean_m
        )
        clean = not missed_gate and drive_clean
        record = LapRecord(
            lap_index=lap_index,
            lap_time_s=float(lap_time_s),
            length_m=float(length_m),
            cap_mps=float(cap_mps),
            brake_count=self._brakes,
            non_driving_seen=self._non_driving,
            min_clearance_m=float(min_clearance),
            clean=clean,
            t_s=a[:, 0],
            x_m=a[:, 1],
            y_m=a[:, 2],
            yaw_rad=a[:, 3],
            wheel_speed_mps=a[:, 4],
            cmd_speed_mps=a[:, 5],
            cmd_steering_rad=a[:, 6],
            planner_state=a[:, 7],
            plan_clearance_m=a[:, 8],
            obstacle_brake_count=self._obstacle_brakes,
            station_m=a[:, 9],
            missed_gate=missed_gate,
            drive_clean=drive_clean,
        )
        self._rows = carry_rows
        self._brake_notes = carry_brakes
        self._planner_notes = carry_planner
        return record
