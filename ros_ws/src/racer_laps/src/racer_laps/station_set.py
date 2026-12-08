"""The station set (D v1): what the car has learned about its own laps, indexed by station.
Numpy only, no ROS. `safe_set.py` keeps the map-pose version.

Station `s` is the wheel distance since the last lap closure (see `gate.py`). Every clean lap is
resampled on a station grid of 0.10 m (rounded so the grid closes on the reference lap length
`L_ref`), after rescaling its stations by `L_ref / lap length`, giving the wheel speed `v(s)` and
the time to finish `ctg(s)` (the lap time at s = 0, 0 at the end). Across the stored laps:

* `v_safe(s)` is the largest of the laps' `v(s)` after a MIN filter over plus or minus
  `min_filter_half_m` (0.4 m, periodic): station drift between laps must never make the profile
  optimistic, so a speed counts only where the lap was at least that fast over the whole window.
* `Q(s)` is the smallest `ctg(s)`. It is non-increasing. Past the lap end it continues as
  `Q(L_ref + x) = Q(x) - T_best` (T_best, the best stored lap time, equals `Q(0)`), so it is
  continuous and still non-increasing, and negative after the first lap end.
* Caution zones: the `caution_before_m` (1.0 m) of station before each of an obstacle-gate brake,
  a BLOCKED or RECOVERING planner state, or a plan clearance under the clean threshold, on ANY
  lap, stored or not. In a zone the bound is `min(v_safe, speed driven there - 0.1)` (never
  below 0) with no exploration, for the next `caution_laps` (2) laps; then the zone expires.
* The bound handed to the planner is `v_bound(s) = v_safe(s) + explore_dv_mps` outside zones.
  Exploration therefore adds at most `explore_dv_mps` over the best speed already driven.

Bound modes (PLAN_PNP2 P4). `achieved` (above, the default) locks wherever the planner, not the
bound, is the active limit: the car never reaches `v_safe + explore`, so `v_safe` stops rising
(2026-12-02: 0.05 to 0.10 m/s a lap where it binds, nothing where the shortfall passes 0.2).
`margin` (K7) keeps its own per-station bound `b(s)` instead:
* it starts at the cap of the first stored lap everywhere;
* after each stored lap a margin score `g(s)` (the largest normalised usage in a 0.5 m window:
  plan clearance against `clearance_ref_m`, lateral acceleration against `a_lat_ref_mps2`) moves
  it: `g < 0.9` steps up by `step_up_mps` (halved for 3 laps at a station that stepped down),
  `0.9 <= g <= 1.0` holds, `g > 1.0` steps down by `step_down_mps`;
* every caution zone made on the lap (any lap, stored or not) steps its stations down;
* then a backward pass, `b(s)^2 <= b(s + ds)^2 + 2 a_coast ds`, so the planner never meets a step
  down it must brake hard for, and the limits: the ceiling and the floor;
* outside a zone the bound is `b(s)` (no explore step: the step is in `b`), inside one the zone's.
A doubtful closure moves nothing. The score and the reason of every step are kept per lap.

Limit stations (2026-12-07, layout 2). A station where the newest lap with data there drove at the
car's limit, plan clearance under `limit_clearance_m` or steering at or past `limit_steering_rad`
(a share of vehicle_params steering.max_angle_rad), plus `limit_lead_m` before it, gets no
exploration: in `achieved` the bound there is `v_safe` (the best speed driven, no
`explore_dv_mps`), in `margin` the bound does not step up there. Lap 1 went round one corner at full
lock with 0.10 m to spare and lap 2, explored 0.2 m/s faster there, met the safety gate and was
boxed in. A later lap that passes the station off the limit releases it. See `note_limits`.

Honest limits. The set is (station, speed), not the full state: lateral position and heading are
constrained by the live scan in the planner, not by memory. The improvement proof of Learning MPC
(Rosolia and Borrelli) assumes a perfect model and a full-state safe set; neither holds here. That
is why the planner treats the bound as a soft trust region, why zones exist, and why the sim
battery decides whether D v1 goes on the car. Nothing here is a guarantee.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

FloatArray = NDArray[np.float64]

SPACING_M = 0.10
#: A lap is stored only if its samples span at least this share of the reference length.
MIN_COVERAGE = 0.8
_FORMAT_VERSION = 2
_FORMATS_READ = (1, 2)
BOUND_MODES = ("achieved", "margin")
#: K7 hold band of the margin score (Lambertini et al.'s progression rule; PLAN_PNP2 P4).
MARGIN_UP_BELOW = 0.9
MARGIN_DOWN_ABOVE = 1.0
#: Half the margin window (0.5 m) and how many laps a step down halves the step up there.
MARGIN_WINDOW_HALF_M = 0.25
MARGIN_HALVE_LAPS = 3


@dataclass(frozen=True)
class MarginStep:
    """What one lap did to the K7 bound (PLAN_PNP2 P4): station counts and the score."""

    lap_index: int
    up: int
    hold: int
    down: int
    caution: int
    no_data: int
    g_max: float
    stored: bool


@dataclass(frozen=True)
class StationLap:
    lap_index: int
    lap_time_s: float
    length_m: float  # wheel distance of the lap before rescaling
    cap_mps: float
    v_mps: FloatArray  # wheel speed at the grid stations
    ctg_s: FloatArray  # time to finish at the grid stations (grid_n + 1 values, last is 0)
    #: PLAN_PNP2 P6 memory proposals: the planner's commands (/drive_raw) at the grid
    #: stations, or None when the lap was stored without them.
    u_speed_mps: FloatArray | None = None
    u_steering_rad: FloatArray | None = None


@dataclass(frozen=True)
class CautionZone:
    centre_m: float  # station of the event on the reference lap grid
    length_m: float
    speed_mps: float  # speed driven in the zone on the offending lap
    created_lap: int  # lap in progress when it was created
    hold_laps: int  # it applies to laps created_lap + 1 .. created_lap + hold_laps
    reason: str

    def active_on(self, lap_in_progress: int) -> bool:
        return self.created_lap < lap_in_progress <= self.created_lap + self.hold_laps


VALUE_PROFILE_MODES = ("update", "freeze_after_first_clean_lap")
ZONE_FLOOR_MODES = ("floor_wins", "cap_wins")

#: Rounding allowance at the ends of a caution zone, metres (far below the 0.10 m station spacing).
ZONE_EDGE_EPS_M = 1e-9


def _periodic_min_filter(v: FloatArray, half: int) -> FloatArray:
    if half <= 0 or v.shape[0] == 0:
        return v.copy()
    out = v.copy()
    for k in range(1, half + 1):
        out = np.minimum(out, np.minimum(np.roll(v, k), np.roll(v, -k)))
    return out


#: Why `add_lap` did or did not store a lap (PLAN_PNP2 P1: never silently).
REASON_STORED = "stored"
REASON_NO_REFERENCE = "no_reference"
REASON_BAD_INPUT = "bad_input"
REASON_LOW_COVERAGE = "low_coverage"
REASON_NOT_FINITE = "not_finite"


def backward_coast_pass(b: FloatArray, ds_m: float, a_coast_mps2: float) -> FloatArray:
    """PLAN_PNP2 P4: lower `b` (a periodic speed bound on a grid of spacing `ds_m`) until no step
    down between neighbours needs more than `a_coast_mps2`: `b[i]^2 <= b[i+1]^2 + 2 a ds`.
    Two passes backward round the loop settle the wrap."""
    out = np.asarray(b, dtype=np.float64).copy()
    n = out.shape[0]
    if n == 0 or not (a_coast_mps2 > 0.0):
        return out
    reach = 2.0 * a_coast_mps2 * ds_m
    for _ in range(2):
        for i in range(n - 1, -1, -1):
            nxt = out[(i + 1) % n]
            lim = math.sqrt(max(nxt, 0.0) ** 2 + reach)
            out[i] = min(out[i], lim)
    return out


def resample_station_lap(
    station_m: FloatArray,
    t_s: FloatArray,
    speed_mps: FloatArray,
    lap_time_s: float,
    length_m: float,
    l_ref_m: float,
    n_grid: int,
    launch: bool = False,
) -> tuple[FloatArray, FloatArray] | None:
    """(v at the n_grid stations, ctg at n_grid + 1 stations) of one lap, or None when the lap has
    too little motion. `station_m`, `t_s` and `speed_mps` are the lap's samples: wheel distance
    and time since the lap start, and the wheel speed. The lap spans station [0, length_m] and
    time [0, lap_time_s]; the ends are anchored there. `launch`: the lap began with the car's
    launch (lap 1), see `resample_station_lap_reason`."""
    return resample_station_lap_reason(
        station_m, t_s, speed_mps, lap_time_s, length_m, l_ref_m, n_grid, launch
    )[0]


def resample_station_lap_reason(
    station_m: FloatArray,
    t_s: FloatArray,
    speed_mps: FloatArray,
    lap_time_s: float,
    length_m: float,
    l_ref_m: float,
    n_grid: int,
    launch: bool = False,
) -> tuple[tuple[FloatArray, FloatArray] | None, str]:
    """`resample_station_lap` with the reason (`REASON_*`) when it returns None.

    The launch patch: a lap that starts slower than the speed it ends with would bound the start
    line at its start speed for good, although every later lap crosses the line at its end speed.
    One sample under half the end speed triggers it on any lap (a standing start). On the launch
    lap any start slower than the end speed does (PLAN_PNP2 P1: on 2026-12-02 a rolling start at 0.43 m/s against an end
    speed of 0.85 missed the half-speed test by 0.01 and froze a 0.72 m/s dip at the line)."""
    if (
        station_m.shape[0] < 2
        or length_m <= 0.0
        or lap_time_s <= 0.0
        or l_ref_m <= 0.0
        or n_grid < 2
    ):
        return None, REASON_BAD_INPUT
    scale = l_ref_m / length_m
    s = np.clip(station_m * scale, 0.0, l_ref_m)
    if float(s.max() - s.min()) < MIN_COVERAGE * l_ref_m:
        return None, REASON_LOW_COVERAGE  # a stall, a lap of the wrong length, or a late cut
    t_rel = np.clip(t_s, 0.0, lap_time_s)
    # Anchor the ends: the lap starts at station 0, time 0 and ends at station L_ref, time T.
    s_k = np.concatenate([[0.0], s, [l_ref_m]])
    t_k = np.concatenate([[0.0], t_rel, [lap_time_s]])
    v_k = np.concatenate([[speed_mps[0]], speed_mps, [speed_mps[-1]]])
    s_k = np.maximum.accumulate(s_k)
    t_k = np.maximum.accumulate(t_k)
    keep = np.flatnonzero(np.concatenate([[True], np.diff(s_k) > 1e-9]))
    if keep.shape[0] < 2:
        return None, REASON_LOW_COVERAGE
    s_k, t_k, v_k = s_k[keep], t_k[keep], v_k[keep]
    if not np.all(np.isfinite(v_k)):
        return None, REASON_NOT_FINITE
    # A lap that starts from rest has speed 0 at its first stations, but the car crosses the line at
    # the speed it ends the lap with on every later lap: do not let the standing start become the
    # profile there (it would bound the start line at the dead zone for good).
    v_end = float(np.mean(speed_mps[-5:]))
    v0 = float(speed_mps[0])
    if v_end > 0.0 and (v0 < 0.5 * v_end or (launch and v0 < v_end)):
        reached = np.flatnonzero(speed_mps >= v_end)
        first = int(reached[0]) if reached.size else speed_mps.shape[0]
        speed_k = speed_mps.copy()
        speed_k[:first] = v_end
        v_k = np.concatenate([[v_end], speed_k, [speed_k[-1]]])[keep]
    h = l_ref_m / n_grid
    grid = np.arange(n_grid + 1) * h
    t_at = np.interp(grid, s_k, t_k)
    v_at = np.interp(grid[:n_grid], s_k, v_k)
    ctg = lap_time_s - t_at
    ctg[0] = lap_time_s
    ctg[-1] = 0.0
    return (v_at, np.maximum.accumulate(ctg[::-1])[::-1]), REASON_STORED


def resample_station_commands(
    station_m: FloatArray,
    length_m: float,
    l_ref_m: float,
    n_grid: int,
    cmd_speed_mps: FloatArray,
    cmd_steering_rad: FloatArray,
) -> tuple[FloatArray, FloatArray] | None:
    """(speed command, steering command) of one lap at the n_grid stations, or None when fewer
    than two samples carry a finite command. Stations are normalised to `l_ref_m` as in
    `resample_station_lap`; the profile is periodic (the lap end wraps to its start)."""
    if (
        station_m.shape[0] < 2
        or station_m.shape != cmd_speed_mps.shape
        or station_m.shape != cmd_steering_rad.shape
        or length_m <= 0.0
        or l_ref_m <= 0.0
        or n_grid < 2
    ):
        return None
    ok = np.isfinite(station_m) & np.isfinite(cmd_speed_mps) & np.isfinite(cmd_steering_rad)
    if int(ok.sum()) < 2:
        return None
    s = np.clip(station_m[ok] * (l_ref_m / length_m), 0.0, l_ref_m)
    order = np.argsort(s, kind="stable")
    s, us, ud = s[order], cmd_speed_mps[ok][order], cmd_steering_rad[ok][order]
    keep = np.concatenate([[True], np.diff(s) > 1e-9])
    s, us, ud = s[keep], us[keep], ud[keep]
    if s.shape[0] < 2:
        return None
    grid = np.arange(n_grid) * (l_ref_m / n_grid)
    us_at = np.interp(grid, s, us, period=l_ref_m)
    ud_at = np.interp(grid, s, ud, period=l_ref_m)
    return np.maximum(us_at, 0.0), ud_at


class StationSet:
    def __init__(
        self,
        spacing_m: float = SPACING_M,
        min_filter_half_m: float = 0.4,
        caution_before_m: float = 1.0,
        caution_laps: int = 2,
        floor_mps: float = 0.0,
        zone_merge: bool = True,
        value_profile_mode: str = "update",
        zone_floor_mode: str = "floor_wins",
        bound_mode: str = "achieved",
        value_laps: int = 0,
    ) -> None:
        if spacing_m <= 0.0 or min_filter_half_m < 0.0 or caution_before_m <= 0.0:
            raise ValueError("station set spacing and zone lengths must be positive")
        if caution_laps < 0:
            raise ValueError("caution_laps must not be negative")
        if value_profile_mode not in VALUE_PROFILE_MODES:
            raise ValueError(
                f"value_profile_mode must be one of {VALUE_PROFILE_MODES}, got {value_profile_mode!r}"
            )
        if zone_floor_mode not in ZONE_FLOOR_MODES:
            raise ValueError(
                f"zone_floor_mode must be one of {ZONE_FLOOR_MODES}, got {zone_floor_mode!r}"
            )
        if bound_mode not in BOUND_MODES:
            raise ValueError(f"bound_mode must be one of {BOUND_MODES}, got {bound_mode!r}")
        if value_laps < 0:
            raise ValueError("value_laps must not be negative")
        #: PLAN_PNP2 P6 (K8): in `update` mode Q comes from the newest `value_laps` stored laps
        #: (0: every stored lap, as registered), so the value follows the car lap by lap.
        self.value_laps = int(value_laps)
        #: PLAN_PNP2 P4: `achieved` (D v1 as registered) or `margin` (K7, `update_margin_bound`).
        self.bound_mode = bound_mode
        #: K7 per-station bound (empty until the first stored lap) and the lap through which each
        #: station's step up is halved after a step down.
        self._b: FloatArray = np.zeros(0)
        self._halve_until: FloatArray = np.zeros(0)
        #: One `MarginStep` per lap that moved (or tried to move) the K7 bound.
        self.margin_log: list[MarginStep] = []
        #: Limit stations (empty until `note_limits` runs on the grid): no exploration there.
        self._limit: NDArray[np.bool_] = np.zeros(0, dtype=bool)
        #: Brief 53 switch: `update` (registered) builds Q from every stored lap,
        #: `freeze_after_first_clean_lap` from the first stored lap only (the speed profile still
        #: learns from every lap).
        self.value_profile_mode = value_profile_mode
        #: Brief 53 switch (owner decision 5 of 2026-11-14): `floor_wins` (registered) lifts every
        #: bound to the floor; `cap_wins` never lifts a caution zone's bound, and one below the
        #: floor is published as 0 (hold).
        self.zone_floor_mode = zone_floor_mode
        self.spacing_m = float(spacing_m)
        self.min_filter_half_m = float(min_filter_half_m)
        self.caution_before_m = float(caution_before_m)
        self.caution_laps = int(caution_laps)
        #: No bound is below this: the planner cannot drive below its speed dead zone, so a bound
        #: under it is a stop, not a slow speed.
        self.floor_mps = float(floor_mps)
        #: False: `add_zone` always appends (no merging of a flickering state into one zone).
        self.zone_merge = bool(zone_merge)
        self._laps: list[StationLap] = []
        #: Why the last `add_lap` did or did not store its lap (`REASON_*`, "" before any).
        self.last_add_reason = ""
        #: Share of the reference length the last `add_lap`'s samples spanned (NaN before any).
        self.last_coverage = math.nan
        self._zones: list[CautionZone] = []
        self._l_ref = math.nan
        self._n = 0
        self._v_safe: FloatArray = np.zeros(0)
        self._q: FloatArray = np.zeros(0)  # n + 1 values
        self._t_best = math.nan
        #: PLAN_PNP2 P6: per station, the fastest any lap behind Q drove there (n values), and
        #: the indices of those laps.
        self._v_lap: FloatArray = np.zeros(0)
        self._value_lap_indices: list[int] = []
        #: PLAN_PNP2 P6 memory proposals: the fastest of the value laps stored with commands (its
        #: lap index, -1 when none).
        self._memory_lap = -1

    # -- laps ------------------------------------------------------------------------------

    @property
    def n_laps(self) -> int:
        return len(self._laps)

    @property
    def laps(self) -> tuple[StationLap, ...]:
        return tuple(self._laps)

    @property
    def l_ref_m(self) -> float:
        return self._l_ref

    @property
    def best_lap_time_s(self) -> float:
        return self._t_best

    @property
    def zones(self) -> tuple[CautionZone, ...]:
        return tuple(self._zones)

    def set_reference_length(self, l_ref_m: float) -> None:
        """Fix the reference lap length (the first closure). Once laps are stored it is final."""
        if not (math.isfinite(l_ref_m) and l_ref_m > self.spacing_m):
            raise ValueError(f"reference lap length must exceed the grid spacing, got {l_ref_m}")
        if self._laps:
            return
        self._l_ref = float(l_ref_m)
        self._n = max(2, round(l_ref_m / self.spacing_m))

    def add_lap(
        self,
        lap_index: int,
        station_m: FloatArray,
        t_s: FloatArray,
        speed_mps: FloatArray,
        lap_time_s: float,
        length_m: float,
        cap_mps: float,
        launch: bool = False,
        cmd_speed_mps: FloatArray | None = None,
        cmd_steering_rad: FloatArray | None = None,
    ) -> bool:
        """Store a CLEAN lap (the caller decides that). False if it has too little motion;
        `last_add_reason` says why either way. `launch`: the lap began with the car's launch.
        `cmd_speed_mps`, `cmd_steering_rad`: the commands at the samples (for memory proposals)."""
        if not math.isfinite(self._l_ref):
            self.last_add_reason = REASON_NO_REFERENCE
            return False
        self.last_coverage = math.nan
        if station_m.shape[0] >= 1 and length_m > 0.0:
            s_cov = np.clip(station_m * (self._l_ref / length_m), 0.0, self._l_ref)
            self.last_coverage = float((s_cov.max() - s_cov.min()) / self._l_ref)
        res, self.last_add_reason = resample_station_lap_reason(
            station_m, t_s, speed_mps, lap_time_s, length_m, self._l_ref, self._n, launch
        )
        if res is None:
            return False
        v, ctg = res
        u = None
        if cmd_speed_mps is not None and cmd_steering_rad is not None:
            u = resample_station_commands(
                station_m, length_m, self._l_ref, self._n, cmd_speed_mps, cmd_steering_rad
            )
        self._laps.append(
            StationLap(
                lap_index,
                lap_time_s,
                length_m,
                cap_mps,
                v,
                ctg,
                None if u is None else u[0],
                None if u is None else u[1],
            )
        )
        self._rebuild()
        return True

    def remove_lap(self, lap_index: int) -> bool:
        """Drop a stored lap (it turned out to be a suspect closure). True if it was stored."""
        kept = [lap for lap in self._laps if lap.lap_index != lap_index]
        if len(kept) == len(self._laps):
            return False
        self._laps = kept
        if self._laps:
            self._rebuild()
        else:
            self._v_safe = np.zeros(0)
            self._q = np.zeros(0)
            self._v_lap = np.zeros(0)
            self._value_lap_indices = []
            self._memory_lap = -1
            self._t_best = math.nan
        return True

    def rescale(self, l_ref_m: float) -> None:
        """Change the reference lap length. Stored laps are normalised to their own length, so
        they keep their shape: resample them on the grid of the new length (periodic in speed).
        Zone centres scale with the length."""
        if not (math.isfinite(l_ref_m) and l_ref_m > self.spacing_m):
            raise ValueError(f"reference lap length must exceed the grid spacing, got {l_ref_m}")
        if not math.isfinite(self._l_ref) or not self._laps:
            self._laps = []
            self._l_ref = float(l_ref_m)
            self._n = max(2, round(l_ref_m / self.spacing_m))
            return
        ratio = l_ref_m / self._l_ref
        n_old, n_new = self._n, max(2, round(l_ref_m / self.spacing_m))
        u_old = np.arange(n_old + 1) / n_old
        u_new = np.arange(n_new + 1) / n_new
        laps = []
        for lap in self._laps:
            v_ext = np.concatenate([lap.v_mps, lap.v_mps[:1]])
            v = np.interp(u_new[:n_new], u_old, v_ext)
            ctg = np.interp(u_new, u_old, lap.ctg_s)
            us = ud = None
            if lap.u_speed_mps is not None and lap.u_steering_rad is not None:
                us = np.interp(u_new[:n_new], u_old, np.append(lap.u_speed_mps, lap.u_speed_mps[0]))
                ud = np.interp(
                    u_new[:n_new], u_old, np.append(lap.u_steering_rad, lap.u_steering_rad[0])
                )
            laps.append(
                StationLap(lap.lap_index, lap.lap_time_s, lap.length_m, lap.cap_mps, v, ctg, us, ud)
            )
        self._laps = laps
        self._zones = [
            CautionZone(
                z.centre_m * ratio, z.length_m, z.speed_mps, z.created_lap, z.hold_laps, z.reason
            )
            for z in self._zones
        ]
        if self._b.size == n_old:
            self._b = np.interp(u_new[:n_new], u_old, np.concatenate([self._b, self._b[:1]]))
            h_ext = np.concatenate([self._halve_until, self._halve_until[:1]])
            self._halve_until = np.round(np.interp(u_new[:n_new], u_old, h_ext))
        if self._limit.size == n_old:
            lim_ext = np.concatenate([self._limit, self._limit[:1]]).astype(float)
            self._limit = np.interp(u_new[:n_new], u_old, lim_ext) > 0.0
        self._l_ref = float(l_ref_m)
        self._n = n_new
        self._rebuild()

    def _rebuild(self) -> None:
        half = round(self.min_filter_half_m / self.spacing_m)
        v = np.stack([_periodic_min_filter(lap.v_mps, half) for lap in self._laps])
        self._v_safe = v.max(axis=0)
        if self.value_profile_mode == "freeze_after_first_clean_lap":
            # the value profile of the first stored lap, kept while later laps are stored
            value = self._laps[:1]
        elif self.value_laps > 0:
            value = self._laps[-self.value_laps :]
        else:
            value = self._laps
        self._q = np.stack([lap.ctg_s for lap in value]).min(axis=0)
        self._t_best = float(min(lap.lap_time_s for lap in value))
        self._v_lap = np.stack([lap.v_mps for lap in value]).max(axis=0)
        self._value_lap_indices = [lap.lap_index for lap in value]
        with_u = [lap for lap in value if lap.u_speed_mps is not None]
        self._memory_lap = min(with_u, key=lambda lap: lap.lap_time_s).lap_index if with_u else -1
        # Q(0) = T_best by construction; make the lap end exactly Q(0) - T_best.
        self._q[-1] = self._q[0] - self._t_best

    # -- the K7 margin bound (PLAN_PNP2 P4) ---------------------------------------------------

    @property
    def margin_bound(self) -> FloatArray:
        """The K7 bound on the grid (empty before the first stored lap or in `achieved`)."""
        return self._b.copy()

    def margin_score(
        self,
        station_m: FloatArray,
        length_m: float,
        clearance_m: FloatArray,
        speed_mps: FloatArray,
        steering_rad: FloatArray,
        wheelbase_m: float,
        clearance_ref_m: float,
        a_lat_ref_mps2: float,
    ) -> FloatArray:
        """`g(s)` on the grid from one lap's samples: per sample the larger of `clearance_ref /
        plan clearance` and `|v^2 tan(steering) / wheelbase| / a_lat_ref`, then the largest
        within 0.25 m either side of each station (periodic). NaN where no sample fell."""
        n = self._n
        g = np.full(n, math.nan)
        if n == 0 or not (length_m > 0.0) or station_m.shape[0] == 0:
            return g
        s = np.mod(station_m * (self._l_ref / length_m), self._l_ref)
        with np.errstate(divide="ignore", invalid="ignore"):
            clear = np.where(clearance_m > 0.0, clearance_ref_m / clearance_m, math.inf)
            clear = np.where(np.isfinite(clearance_m), clear, 0.0)
            lat = np.abs(speed_mps**2 * np.tan(steering_rad) / wheelbase_m) / a_lat_ref_mps2
        u = np.maximum(clear, np.where(np.isfinite(lat), lat, 0.0))
        ok = np.isfinite(s)
        s, u = s[ok], u[ok]
        h = self._l_ref / n
        half = MARGIN_WINDOW_HALF_M
        for j in range(n):
            d = np.abs(np.mod(s - j * h + 0.5 * self._l_ref, self._l_ref) - 0.5 * self._l_ref)
            near = u[d <= half + 1e-9]
            if near.size:
                g[j] = float(np.max(near))
        return g

    def stations_before(self, centre_m: float, length_m: float) -> FloatArray:
        """Grid stations from `length_m` before `centre_m` up to it (periodic), as a bool mask."""
        n = self._n
        if n == 0:
            return np.zeros(0, dtype=bool)
        grid = np.arange(n) * (self._l_ref / n)
        behind = np.mod(centre_m - grid, self._l_ref)
        return (behind <= length_m + ZONE_EDGE_EPS_M) | (behind >= self._l_ref - ZONE_EDGE_EPS_M)

    def update_margin_bound(
        self,
        lap_index: int,
        g: FloatArray,
        caution: FloatArray,
        stored: bool,
        cap_mps: float,
        ceiling_mps: float,
        step_up_mps: float,
        step_down_mps: float,
        a_coast_mps2: float,
    ) -> MarginStep | None:
        """One lap's K7 update. `g` is `margin_score` (NaN: no data, hold); `caution` marks the
        stations of the caution zones made on the lap. A stored lap steps up, holds and steps
        down; a lap that was not stored (unclean) only steps down. The first stored lap starts
        the bound at its cap. None in `achieved` mode or before a reference length."""
        n = self._n
        if self.bound_mode != "margin" or n == 0:
            return None
        if self._b.size != n:
            if not stored:
                return None
            self._b = np.full(n, float(min(cap_mps, ceiling_mps)))
            self._halve_until = np.zeros(n)
        caution = np.asarray(caution, dtype=bool)
        healthy = np.isfinite(g) & (g < MARGIN_UP_BELOW) & ~caution
        over = np.isfinite(g) & (g > MARGIN_DOWN_ABOVE)
        down = caution | over
        up = healthy & bool(stored) & ~self._limit_on_grid()
        step = np.where(lap_index <= self._halve_until, 0.5 * step_up_mps, step_up_mps)
        b = self._b + np.where(up, step, 0.0)
        b = np.where(down, b - step_down_mps, b)
        self._halve_until = np.where(down, lap_index + MARGIN_HALVE_LAPS, self._halve_until)
        b = np.clip(b, self.floor_mps, ceiling_mps)
        self._b = backward_coast_pass(b, self._l_ref / n, a_coast_mps2)
        finite = g[np.isfinite(g)]
        rec = MarginStep(
            lap_index=int(lap_index),
            up=int(np.sum(up & ~down)),
            hold=int(np.sum(~up & ~down & np.isfinite(g))),
            down=int(np.sum(down)),
            caution=int(np.sum(caution)),
            no_data=int(np.sum(~np.isfinite(g))),
            g_max=float(finite.max()) if finite.size else math.nan,
            stored=bool(stored),
        )
        self.margin_log.append(rec)
        return rec

    # -- limit stations (2026-12-07) ---------------------------------------------------------

    @property
    def limit_mask(self) -> NDArray[np.bool_]:
        """Limit stations on the grid (no exploration there); empty before `note_limits`."""
        return self._limit_on_grid().copy()

    def _limit_on_grid(self) -> NDArray[np.bool_]:
        if self._limit.size != self._n:
            return np.zeros(self._n, dtype=bool)
        return self._limit

    def _limit_at(self, s_mod: FloatArray) -> NDArray[np.bool_]:
        """Whether the grid station nearest each (wrapped) station is a limit station."""
        lim = self._limit_on_grid()
        if not lim.any():
            return np.zeros(s_mod.shape, dtype=bool)
        idx = np.mod(np.rint(s_mod / (self._l_ref / self._n)).astype(int), self._n)
        return lim[idx]

    def note_limits(
        self,
        station_m: FloatArray,
        length_m: float,
        clearance_m: FloatArray,
        steering_rad: FloatArray,
        clearance_limit_m: float,
        steering_limit_rad: float,
        lead_m: float,
    ) -> int:
        """Mark the limit stations from one trusted (not doubtful) lap's samples. A sample is at
        the limit when its plan clearance is under `clearance_limit_m` or `|steering|` is at or
        past `steering_limit_rad` (either check off when its limit is not finite or not
        positive). A station within the margin window (0.25 m either side) of such a sample, or
        up to `lead_m` before one, is a limit station; a station the lap passed with no limit
        sample there is released; a station without samples keeps its mark. Returns how many
        stations are marked after the lap."""
        n = self._n
        if n == 0 or not (length_m > 0.0) or station_m.shape[0] == 0:
            return int(self._limit_on_grid().sum())
        if self._limit.size != n:
            self._limit = np.zeros(n, dtype=bool)
        s = np.mod(station_m * (self._l_ref / length_m), self._l_ref)
        at = np.zeros(s.shape, dtype=bool)
        if math.isfinite(clearance_limit_m) and clearance_limit_m > 0.0:
            with np.errstate(invalid="ignore"):
                at |= np.isfinite(clearance_m) & (clearance_m < clearance_limit_m)
        if math.isfinite(steering_limit_rad) and steering_limit_rad > 0.0:
            with np.errstate(invalid="ignore"):
                at |= np.isfinite(steering_rad) & (np.abs(steering_rad) >= steering_limit_rad)
        ok = np.isfinite(s)
        s, at = s[ok], at[ok]
        h = self._l_ref / n
        half = MARGIN_WINDOW_HALF_M
        seen = np.zeros(n, dtype=bool)
        hit = np.zeros(n, dtype=bool)
        for j in range(n):
            d = np.abs(np.mod(s - j * h + 0.5 * self._l_ref, self._l_ref) - 0.5 * self._l_ref)
            near = d <= half + 1e-9
            if near.any():
                seen[j] = True
                hit[j] = bool(at[near].any())
        lead = np.zeros(n, dtype=bool)
        if lead_m > 0.0:
            for j in np.flatnonzero(hit):
                lead |= self.stations_before(j * h, lead_m)
        self._limit = np.where(seen, hit, self._limit) | lead
        return int(self._limit.sum())

    # -- zones -----------------------------------------------------------------------------

    def add_zone(
        self,
        centre_m: float,
        speed_mps: float,
        created_lap: int,
        reason: str,
        hold_laps: int | None = None,
    ) -> CautionZone | None:
        """A caution zone ending at `centre_m` (station of the event). Needs the reference length
        (a zone before the first closure has no grid to live on and is not stored)."""
        if not (
            math.isfinite(self._l_ref) and math.isfinite(centre_m) and math.isfinite(speed_mps)
        ):
            return None
        centre = float(centre_m) % self._l_ref
        for k, old in enumerate(self._zones if self.zone_merge else ()):
            gap = abs(old.centre_m - centre)
            gap = min(gap, self._l_ref - gap)
            if (
                old.created_lap == int(created_lap)
                and gap <= 0.5 * self.caution_before_m
                and old.hold_laps == (self.caution_laps if hold_laps is None else int(hold_laps))
            ):
                # the same spot again on the same lap (a state that flickers): one zone, the
                # lower speed
                merged = CautionZone(
                    old.centre_m,
                    old.length_m,
                    min(old.speed_mps, max(0.0, float(speed_mps))),
                    old.created_lap,
                    old.hold_laps,
                    old.reason,
                )
                self._zones[k] = merged
                return merged
        zone = CautionZone(
            centre_m=centre,
            length_m=self.caution_before_m,
            speed_mps=max(0.0, float(speed_mps)),
            created_lap=int(created_lap),
            hold_laps=self.caution_laps if hold_laps is None else int(hold_laps),
            reason=reason,
        )
        self._zones.append(zone)
        return zone

    def expire_zones(self, lap_in_progress: int) -> None:
        self._zones = [z for z in self._zones if lap_in_progress <= z.created_lap + z.hold_laps]

    # -- the bound and the cost to go --------------------------------------------------------

    def _v_safe_at(self, s_mod: FloatArray) -> FloatArray:
        h = self._l_ref / self._n
        ext = np.concatenate([self._v_safe, self._v_safe[:1]])
        return np.interp(s_mod, np.arange(self._n + 1) * h, ext)

    def v_safe(self, s_m: FloatArray | float) -> FloatArray:
        s = np.atleast_1d(np.asarray(s_m, dtype=np.float64))
        if self._n == 0 or self.n_laps == 0:
            return np.full(s.shape, math.nan)
        return self._v_safe_at(np.mod(s, self._l_ref))

    def v_bound(
        self, s_m: FloatArray | float, lap_in_progress: int, explore_dv_mps: float
    ) -> FloatArray:
        """`v_safe + explore_dv_mps` outside caution zones; inside one `min(v_safe, speed - 0.1)`
        with no exploration. NaN when no lap is stored."""
        s = np.atleast_1d(np.asarray(s_m, dtype=np.float64))
        if self._n == 0 or self.n_laps == 0:
            return np.full(s.shape, math.nan)
        s_mod = np.mod(s, self._l_ref)
        safe = self._v_safe_at(s_mod)
        zone_cap = np.full(s.shape, math.inf)
        for z in self._zones:
            if not z.active_on(lap_in_progress):
                continue
            behind = np.mod(z.centre_m - s_mod, self._l_ref)  # distance back to the event
            # Both ends of the zone belong to it. `behind` is exact only up to rounding: the end
            # `centre - length` can come out as `length + 1e-16`, and a station at the event itself
            # as `l_ref - 1e-16` (a lap away).
            inside = (behind <= z.length_m + ZONE_EDGE_EPS_M) | (
                behind >= self._l_ref - ZONE_EDGE_EPS_M
            )
            zone_cap = np.where(inside, np.minimum(zone_cap, max(0.0, z.speed_mps - 0.1)), zone_cap)
        # inside any zone: the lowest of the zones' caps and v_safe, no exploration step
        in_zone = np.isfinite(zone_cap)
        if self.bound_mode == "margin" and self._b.size == self._n:
            # K7: the per-station bound; the exploration is in its steps
            ext = np.concatenate([self._b, self._b[:1]])
            b = np.interp(s_mod, np.arange(self._n + 1) * (self._l_ref / self._n), ext)
            bound = np.where(in_zone, np.minimum(b, zone_cap), b)
        else:
            explore = np.where(self._limit_at(s_mod), 0.0, explore_dv_mps)
            bound = np.where(in_zone, np.minimum(safe, zone_cap), safe + explore)
        if self.zone_floor_mode == "cap_wins":
            # owner decision 5: in a zone the cap wins, below the floor is a hold (0), never a raise
            lifted = np.maximum(bound, self.floor_mps)
            return np.where(in_zone, np.where(bound < self.floor_mps, 0.0, bound), lifted)
        return np.maximum(bound, self.floor_mps)

    def v_bound_uncertain(
        self,
        s_m: FloatArray | float,
        lap_in_progress: int,
        explore_dv_mps: float,
        half_width_m: FloatArray | float,
    ) -> FloatArray:
        """Brief 53 `station_uncertainty`: the lowest `v_bound` over [s - w, s + w] with w the
        half width at each station (0 is `v_bound` itself). NaN when no lap is stored."""
        s = np.atleast_1d(np.asarray(s_m, dtype=np.float64))
        w = np.broadcast_to(np.asarray(half_width_m, dtype=np.float64), s.shape)
        base = self.v_bound(s, lap_in_progress, explore_dv_mps)
        if self._n == 0 or self.n_laps == 0 or not np.any(w > 0.0):
            return base
        # The bound is piecewise linear between the grid knots and steps at zone ends, so its
        # lowest value over [s - w, s + w] is at an end, a knot or a zone end inside.
        lo, hi = s - w, s + w
        out = np.minimum(base, self.v_bound(lo, lap_in_progress, explore_dv_mps))
        out = np.minimum(out, self.v_bound(hi, lap_in_progress, explore_dv_mps))
        h = self._l_ref / self._n
        k_lo = np.ceil(lo / h - 1e-12)
        n_knots = math.ceil(2.0 * float(np.max(w)) / h) + 1
        for j in range(n_knots):
            p = (k_lo + j) * h
            inside = p <= hi + 1e-12
            if not np.any(inside):
                break
            out = np.where(
                inside, np.minimum(out, self.v_bound(p, lap_in_progress, explore_dv_mps)), out
            )
        for z in self._zones:
            if not z.active_on(lap_in_progress):
                continue
            for edge in (z.centre_m, z.centre_m - z.length_m):
                # the nearest copy of the edge (periodic) at or after lo, and points just inside
                p = edge + self._l_ref * np.ceil((lo - edge) / self._l_ref - 1e-12)
                for q in (p - 1e-6, p, p + 1e-6):
                    inside = (q >= lo) & (q <= hi)
                    out = np.where(
                        inside,
                        np.minimum(out, self.v_bound(q, lap_in_progress, explore_dv_mps)),
                        out,
                    )
        return out

    def clear_laps(self) -> None:
        """Brief 53 `reset_on_change`: drop every stored lap (zones and the reference length
        stay). The K7 bound goes with them (it restarts at the next stored lap's cap)."""
        self._b = np.zeros(0)
        self._halve_until = np.zeros(0)
        self._limit = np.zeros(0, dtype=bool)
        self._laps = []
        self._v_safe = np.zeros(0)
        self._q = np.zeros(0)
        self._t_best = math.nan
        self._v_lap = np.zeros(0)
        self._value_lap_indices = []
        self._memory_lap = -1

    def cost_to_go(self, s_m: FloatArray | float) -> FloatArray:
        """Q, unwrapped past the lap end. NaN when no lap is stored."""
        s = np.atleast_1d(np.asarray(s_m, dtype=np.float64))
        if self._n == 0 or self.n_laps == 0:
            return np.full(s.shape, math.nan)
        k = np.floor(s / self._l_ref)
        s_mod = s - k * self._l_ref
        h = self._l_ref / self._n
        return np.interp(s_mod, np.arange(self._n + 1) * h, self._q) - k * self._t_best

    @property
    def value_lap_indices(self) -> list[int]:
        """PLAN_PNP2 P6: the stored laps Q and `v_lap_at` come from (empty before any)."""
        return list(self._value_lap_indices)

    def v_lap_at(self, s_m: FloatArray | float) -> FloatArray:
        """PLAN_PNP2 P6 (K8): the fastest any lap behind Q drove at each station (periodic in the
        lap, linear between grid stations). The planner charges a rollout that ends faster than
        this: Q(s, v) knows nothing of a state no stored lap reached. NaN when no lap is
        stored."""
        s = np.atleast_1d(np.asarray(s_m, dtype=np.float64))
        if self._n == 0 or self.n_laps == 0 or self._v_lap.size != self._n:
            return np.full(s.shape, math.nan)
        h = self._l_ref / self._n
        s_mod = np.mod(s, self._l_ref)
        grid = np.arange(self._n + 1) * h
        return np.interp(s_mod, grid, np.concatenate([self._v_lap, self._v_lap[:1]]))

    @property
    def memory_lap_index(self) -> int:
        """PLAN_PNP2 P6 memory proposals: the lap `commands_at` replays (-1 when none)."""
        return self._memory_lap

    def commands_at(self, s_m: FloatArray | float) -> tuple[FloatArray, FloatArray]:
        """PLAN_PNP2 P6 memory proposals: (speed command, steering command) the memory lap gave at
        each station (periodic, linear between grid stations). Empty arrays when no value lap was
        stored with its commands."""
        s = np.atleast_1d(np.asarray(s_m, dtype=np.float64))
        lap = next((x for x in self._laps if x.lap_index == self._memory_lap), None)
        if lap is None or lap.u_speed_mps is None or lap.u_steering_rad is None:
            return np.zeros(0), np.zeros(0)
        if lap.u_speed_mps.size != self._n:
            return np.zeros(0), np.zeros(0)
        grid = np.arange(self._n + 1) * (self._l_ref / self._n)
        s_mod = np.mod(s, self._l_ref)
        us = np.interp(s_mod, grid, np.append(lap.u_speed_mps, lap.u_speed_mps[0]))
        ud = np.interp(s_mod, grid, np.append(lap.u_steering_rad, lap.u_steering_rad[0]))
        return us, ud

    def max_bound(self, lap_in_progress: int, explore_dv_mps: float) -> float:
        """Largest bound over the lap grid (NaN with no stored lap)."""
        if self._n == 0 or self.n_laps == 0:
            return math.nan
        grid = np.arange(self._n) * (self._l_ref / self._n)
        return float(np.max(self.v_bound(grid, lap_in_progress, explore_dv_mps)))

    def arrays(
        self,
        station_now_m: float,
        horizon_m: float,
        lap_in_progress: int,
        explore_dv_mps: float,
        spacing_m: float = SPACING_M,
        uncertainty: tuple[float, float] | None = None,
    ) -> tuple[FloatArray, FloatArray, FloatArray]:
        """The guidance arrays: stations every `spacing_m` from `station_now_m` over `horizon_m`
        (horizon / spacing + 1 of them), the bound and Q there. Empty before the first stored
        lap."""
        empty = np.zeros(0)
        if self._n == 0 or self.n_laps == 0 or not math.isfinite(station_now_m):
            return empty, empty, empty
        n = round(horizon_m / spacing_m) + 1
        s = station_now_m + spacing_m * np.arange(n)
        if uncertainty is None:
            bound = self.v_bound(s, lap_in_progress, explore_dv_mps)
        else:
            # (rate, cap): the half width grows with the wheel distance since the last accepted
            # crossing, which is the station itself
            rate, cap = uncertainty
            half = np.minimum(rate * np.maximum(s, 0.0), cap)
            bound = self.v_bound_uncertain(s, lap_in_progress, explore_dv_mps, half)
        return (s, np.maximum(bound, 0.0), self.cost_to_go(s))

    # -- persistence -----------------------------------------------------------------------

    def save(self, path: str | Path) -> None:
        """Write the stored laps and zones as one npz, atomically."""
        path = Path(path)
        data: dict[str, FloatArray] = {
            "format_version": np.array([_FORMAT_VERSION], dtype=float),
            "spacing_m": np.array([self.spacing_m]),
            "l_ref_m": np.array([self._l_ref]),
            "n_laps": np.array([len(self._laps)], dtype=float),
        }
        for i, lap in enumerate(self._laps):
            data[f"lap{i}_meta"] = np.array(
                [lap.lap_index, lap.lap_time_s, lap.length_m, lap.cap_mps], dtype=float
            )
            data[f"lap{i}_v"] = lap.v_mps
            data[f"lap{i}_ctg"] = lap.ctg_s
            if lap.u_speed_mps is not None and lap.u_steering_rad is not None:
                data[f"lap{i}_u"] = np.stack([lap.u_speed_mps, lap.u_steering_rad])
        data["zones"] = np.array(
            [
                [z.centre_m, z.length_m, z.speed_mps, z.created_lap, z.hold_laps]
                for z in self._zones
            ],
            dtype=float,
        ).reshape(-1, 5)
        # format 2 (PLAN_PNP2 P4): the K7 bound and its halving state (empty in `achieved`)
        data["bound_mode"] = np.array([BOUND_MODES.index(self.bound_mode)], dtype=float)
        data["margin_bound"] = self._b.astype(float)
        data["margin_halve_until"] = self._halve_until.astype(float)
        # optional in format 2 (2026-12-07): the limit stations
        data["limit"] = self._limit.astype(float)
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(path.name + ".tmp")
        with tmp.open("wb") as f:
            np.savez(f, **data)  # type: ignore[arg-type]
        os.replace(tmp, path)

    @classmethod
    def load(cls, path: str | Path) -> StationSet:
        with np.load(Path(path)) as z:
            version = int(z["format_version"][0])
            if version not in _FORMATS_READ:
                raise ValueError(f"{path}: unsupported station set format")
            mode = BOUND_MODES[int(z["bound_mode"][0])] if version >= 2 else "achieved"
            out = cls(float(z["spacing_m"][0]), bound_mode=mode)
            if version >= 2:
                out._b = np.asarray(z["margin_bound"], dtype=np.float64)
                out._halve_until = np.asarray(z["margin_halve_until"], dtype=np.float64)
                if "limit" in z.files:
                    out._limit = np.asarray(z["limit"], dtype=np.float64) > 0.5
            if math.isfinite(float(z["l_ref_m"][0])):
                out.set_reference_length(float(z["l_ref_m"][0]))
            for i in range(int(z["n_laps"][0])):
                meta = z[f"lap{i}_meta"]
                u = z[f"lap{i}_u"] if f"lap{i}_u" in z.files else None
                out._laps.append(
                    StationLap(
                        int(meta[0]),
                        float(meta[1]),
                        float(meta[2]),
                        float(meta[3]),
                        z[f"lap{i}_v"],
                        z[f"lap{i}_ctg"],
                        None if u is None else np.asarray(u[0], dtype=np.float64),
                        None if u is None else np.asarray(u[1], dtype=np.float64),
                    )
                )
            for row in z["zones"]:
                out._zones.append(
                    CautionZone(
                        float(row[0]),
                        float(row[1]),
                        float(row[2]),
                        int(row[3]),
                        int(row[4]),
                        "loaded",
                    )
                )
        if out._laps:
            out._rebuild()
        return out
