"""The session report: the checks an analyst did by hand after car session 1 (2026-11-22), as code.

    cd tools && uv run --project . --extra session python -m pnp_session session \\
        --bag BAG [--bag BAG] [--out report.json]

Read only, from a recorded bag (a bag that was not finalised is read as far as it goes). One block
per run of the bag (a run is a stretch of `/pnp/planner/status` with no gap over 5 s):

* the lap table: per lap the camera's peak similarity and distance, the lap node's length, the
  ratio of that length to the lap node's reference length, the cap, brakes, clearance, the clean
  flag and why a lap is not clean (brake, clearance, the lap node's doubtful reasons, a planner
  blip inside the lap, a state other than DRIVING inside the lap);
* the peak table: min, median and max camera peak of the run and the peaks under 0.88;
* missed crossings: a camera event whose distance is about two (or more) reference laps, and the
  laps the wheels drove against the camera events counted;
* blips: a short BLOCKED stretch between DRIVING ticks with the car moving (state, reason,
  duration, speed lost);
* planner samples (histogram over DRIVING ticks) and solve times;
* safety timing: every `watchdog` and `rate_limit` ENGAGE with the leg at fault (the safety cycle
  ran late, or `/drive_raw` had a publish gap), whether it came at the planner's first command,
  and the latch repeats and skips of `/safety/cycle`;
* the start: seconds from the first DRIVING command to the first wheel motion.

Added for phase P1 of docs/research/PLAN_PNP.md (what the 2026-12-01 review computed by hand):

* run boundaries: a run also ends where the planner's `cycle` counter restarts (a new planner
  process), with the planner ticks of each run;
* BLOCKED episodes: a stretch of BLOCKED ticks with one block reason, with the speed, cap,
  clearance and speed limiter (`/pnp/planner/timing`) at entry, and a count per reason;
* command drops: a planner speed command under 60 percent of the one before, with the cause
  (BLOCKED or another state, a tick gap, a safety event, a cap drop);
* wheel locks: wheel speed under 0.1 m/s within 0.25 s of a wheel speed over 0.4 m/s;
* the cap: the planner's cap against the cap the lap node logged for that lap (a mid-lap drop
  shows), and every fall of the `/pnp/lap/guidance` cap;
* planner sample-count decreases, counted from the status messages (not the log lines);
* track age and track confidence on DRIVING ticks, with the confidence dips;
* lap memory resets (the lap node's status `resets`);
* WARN and higher `/rosout` lines of the bag, grouped by node and text with the numbers taken out.

The added items carry times on two axes: `t_s` on the bag axis, and `t_status_s`, seconds from the
first planner status of the bag (the axis docs/research/VERIFY_PNP.md uses).

Nothing here drives a car, writes a parameter or judges a gate. The thresholds below are
conventions of this report (marked so), not registered numbers. Times are seconds on the bag axis
(after the log time of the first `/scan`), like the other `pnp_session` commands.
"""

from __future__ import annotations

import json
import math
import re
import statistics
from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

SCHEMA = "pnp-session-checks/2"

TOPIC_PLANNER = "/pnp/planner/status"
TOPIC_PNP_EVENT = "/pnp/lap/event"
TOPIC_PNP_STATUS = "/pnp/lap/status"
TOPIC_CAM_EVENT = "/lap/event"
TOPIC_SAFETY_EVENTS = "/safety/events"
TOPIC_SAFETY_CYCLE = "/safety/cycle"
TOPIC_ODOM = "/odom/wheel"
TOPIC_DRIVE_RAW = "/drive_raw"
TOPIC_TIMING = "/pnp/planner/timing"
TOPIC_GUIDANCE = "/pnp/lap/guidance"
TOPIC_ROSOUT = "/rosout"
TOPIC_MOTOR_CURRENT = "/telemetry/vesc/current_motor_a"
TOPICS = (
    TOPIC_PLANNER,
    TOPIC_PNP_EVENT,
    TOPIC_PNP_STATUS,
    TOPIC_CAM_EVENT,
    TOPIC_SAFETY_EVENTS,
    TOPIC_SAFETY_CYCLE,
    TOPIC_ODOM,
    TOPIC_DRIVE_RAW,
    TOPIC_TIMING,
    TOPIC_GUIDANCE,
    TOPIC_ROSOUT,
    TOPIC_MOTOR_CURRENT,
)

#: PLAN_PNP2 P1: motor current under this is active (regenerative) braking; an episode is a run of
#: such samples (the click of 2026-12-02 matched 1.2 episodes per lap ccw against 0.3 cw).
BRAKE_CURRENT_A = -1.0

STATE_DRIVING = 1
STATE_BLOCKED = 5
#: PlannerStatus.block_reason values.
BLOCK_NAMES = {
    0: "none",
    1: "all_collide",
    2: "below_speed_floor",
    3: "wheel_stalled",
    4: "gate_refusing",
    5: "recovery_exhausted",
}
PHASE_ENGAGE = 0
#: PlannerStatus.state values.
STATE_NAMES = {
    0: "STARTING",
    1: "DRIVING",
    2: "NO_TRACK",
    3: "NO_SCAN",
    4: "NO_ODOM",
    5: "BLOCKED",
    6: "FAULT",
    7: "RECOVERING",
}
#: PlannerTiming.speed_limiter values.
LIMITER_NAMES = {
    0: "none",
    1: "cap",
    2: "clearance",
    3: "terminal",
    4: "gate",
    5: "lap_bound",
    6: "validity",
    7: "sample_choice",
}
#: PlannerTiming.confidence_binding values (PLAN_PNP P3).
BINDING_NAMES = {
    0: "none",
    1: "no_track",
    2: "intrusion",
    3: "residual",
    4: "valid_count",
    5: "age",
    6: "rise",
    7: "learned",
}
#: rcl_interfaces/Log levels.
LOG_LEVELS = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}
LOG_WARN = 30

#: Convention: planner status further apart than this starts a new run (the analyst's rule).
RUN_GAP_S = 5.0
#: Convention: a BLOCKED stretch of at most this long, between DRIVING ticks, with the car
#: moving, is a blip; a longer one is a block.
BLIP_MAX_S = 0.5
#: Convention: the car counts as moving above this wheel speed (m/s).
MOVING_MPS = 0.3
#: Convention: the speed before a blip is the highest estimate in this window before it, and the
#: speed after it the lowest in the window after it (seconds).
BLIP_BEFORE_S = 0.3
BLIP_AFTER_S = 0.5
#: Convention: a camera event whose distance is at least this many reference laps missed one.
MISSED_RATIO = 1.6
#: Convention: the D10-C0 peak floor, to show the peaks under it.
PEAK_FLOOR = 0.88
#: Convention: a gate cycle longer than this is late (nominal 20 ms), a /drive_raw receive gap
#: longer than this is a publish gap (the watchdog's own limit is 60 ms).
LATE_CYCLE_S = 0.045
COMMAND_GAP_S = 0.050
#: Convention: look this far before an engagement's record, and a little after, for its cause.
CAUSE_BEFORE_S = 0.15
CAUSE_AFTER_S = 0.03
#: Convention: an engagement within this long after the first command of a run is "at start".
START_WINDOW_S = 0.5
#: Convention: wheels still after this long since the first DRIVING command: the car did not answer.
UNANSWERED_S = 3.0
#: Convention: the planner's full sample count (the session of 2026-11-22 ran the planner at 512).
PLANNER_FULL_SAMPLES = 512
#: Convention: a solve over this is a late solve (the sample budget's own halving limit).
LATE_SOLVE_S = 0.015
#: PLAN_PNP2 P2: the solve time p99 aim (the bench's pass line). Reporting only.
SOLVE_AIM_MS = 12.0
#: Convention: clean limit of the lap node (racer_laps.engine.LapEngineConfig.min_clearance_clean_m).
CLEAN_CLEARANCE_M = 0.08
#: A wheel odometry gap longer than this adds no distance (the lap gate's own rule).
MAX_ODOM_DT_S = 1.0
#: Convention (PLAN_PNP P1): a command under this share of the one before is a drop ...
DROP_SHARE = 0.6
#: ... when the one before was above this (m/s; about the ESC dead band of 0.22 m/s).
DROP_FROM_MPS = 0.2
#: The planner's own late-tick limit (mppi_planner_node `gap_reset_s` default): a status stamp gap
#: over this is a tick gap.
TICK_GAP_S = 0.05
#: Convention (PLAN_PNP P1): wheel lock, a wheel speed under LOCK_LOW_MPS within LOCK_WINDOW_S
#: after one over LOCK_HIGH_MPS; detections closer than LOCK_MERGE_S are one lock.
LOCK_LOW_MPS = 0.1
LOCK_HIGH_MPS = 0.4
LOCK_WINDOW_S = 0.25
LOCK_MERGE_S = 0.5
#: Convention: the context of a lock, the planner command over this long before it, and safety
#: events over LOCK_EVENT_S before it.
LOCK_CMD_S = 0.5
LOCK_EVENT_S = 1.0
#: Convention: a planner cap under this share of the lap's logged cap for at least CAP_DROP_MIN_S
#: is a cap drop (shorter ones are the few ticks a new lap cap takes to reach the planner).
CAP_DROP_SHARE = 0.8
CAP_DROP_MIN_S = 0.2
#: Convention: a guidance cap fall further than this from any lap event is mid lap.
MID_LAP_S = 1.0
#: The planner's confidence age ramp starts here (planner_logic.hpp conf_age_full_s).
TRACK_AGE_FULL_S = 0.25
#: Convention: how many of the deepest confidence dips the report lists.
DIPS_LISTED = 5


@dataclass
class SessionData:
    """The columns of one bag the checks read, all on the bag axis."""

    name: str
    t0_log_s: float = 0.0
    # planner: arrival, stamp, state, cmd speed, est speed, cap, clearance, solve, samples, reason
    st_t: list[float] = field(default_factory=list)
    st_stamp: list[float] = field(default_factory=list)
    st_state: list[int] = field(default_factory=list)
    st_cmd: list[float] = field(default_factory=list)
    st_est: list[float] = field(default_factory=list)
    st_cap: list[float] = field(default_factory=list)
    st_clear: list[float] = field(default_factory=list)
    st_solve: list[float] = field(default_factory=list)
    st_samples: list[int] = field(default_factory=list)
    st_reason: list[int] = field(default_factory=list)
    st_cycle: list[int] = field(default_factory=list)
    st_age: list[float] = field(default_factory=list)
    st_conf: list[float] = field(default_factory=list)
    # planner timing: arrival, cycle, speed limiter; P3 fields (None in a bag from before P3):
    # slowing, confidence binding
    tm_t: list[float] = field(default_factory=list)
    tm_cycle: list[int] = field(default_factory=list)
    tm_limiter: list[int] = field(default_factory=list)
    #: PLAN_PNP2 P6 memory proposals: per timing message, whether the best sample was a memory
    #: sample (None when the solve had no memory samples or the field is absent).
    tm_memory_best: list[bool | None] = field(default_factory=list)
    tm_slowing: list[bool | None] = field(default_factory=list)
    tm_binding: list[int | None] = field(default_factory=list)
    # lap guidance: arrival, cap
    gd_t: list[float] = field(default_factory=list)
    gd_cap: list[float] = field(default_factory=list)
    # /rosout: log time, level, node, text
    ro: list[tuple[float, int, str, str]] = field(default_factory=list)
    # the lap node: events (arrival, record) and status JSON (arrival, dict)
    pnp_events: list[tuple[float, dict[str, Any]]] = field(default_factory=list)
    pnp_status: list[tuple[float, dict[str, Any]]] = field(default_factory=list)
    mc_t: list[float] = field(default_factory=list)
    mc_a: list[float] = field(default_factory=list)
    # the camera's events (arrival, dict, with crossing_s on the bag axis)
    cam_events: list[tuple[float, dict[str, Any]]] = field(default_factory=list)
    # /safety/events: arrival, severity, phase, source, detail
    ev: list[tuple[float, int, int, str, str]] = field(default_factory=list)
    # /safety/cycle: arrival, has_command, raw age, raw count, dt
    cy_t: list[float] = field(default_factory=list)
    cy_has: list[bool] = field(default_factory=list)
    cy_age: list[float] = field(default_factory=list)
    cy_count: list[int] = field(default_factory=list)
    cy_dt: list[float] = field(default_factory=list)
    # wheel odometry: arrival, header stamp (or arrival), speed
    od_t: list[float] = field(default_factory=list)
    od_stamp: list[float] = field(default_factory=list)
    od_v: list[float] = field(default_factory=list)
    # /drive_raw: arrival, header stamp
    dr_t: list[float] = field(default_factory=list)
    dr_stamp: list[float] = field(default_factory=list)
    reports: list[Any] = field(default_factory=list)


def _stamp_s(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _json(data: str) -> dict[str, Any] | None:
    try:
        d = json.loads(data)
    except ValueError:
        return None
    return d if isinstance(d, dict) else None


def data_from_messages(
    name: str, t0_ns: int, messages: Sequence[tuple[int, str, Any]]
) -> SessionData:
    """Columns from decoded messages (log time ns, topic, message)."""
    out = SessionData(name=name, t0_log_s=t0_ns / 1e9)
    for t_ns, topic, m in messages:
        t = (t_ns - t0_ns) / 1e9
        if topic == TOPIC_PLANNER:
            out.st_t.append(t)
            out.st_stamp.append(_stamp_s(m.header.stamp) - out.t0_log_s)
            out.st_state.append(int(m.state))
            out.st_cmd.append(float(m.cmd_speed_mps))
            out.st_est.append(float(m.est_speed_mps))
            out.st_cap.append(float(m.v_cap_mps))
            out.st_clear.append(float(m.plan_min_clearance_m))
            out.st_solve.append(float(m.solve_time_s))
            out.st_samples.append(int(m.samples))
            out.st_reason.append(int(m.block_reason))
            out.st_cycle.append(int(m.cycle))
            out.st_age.append(float(m.track_age_s))
            out.st_conf.append(float(m.track_confidence))
        elif topic == TOPIC_TIMING:
            out.tm_t.append(t)
            out.tm_cycle.append(int(m.cycle))
            out.tm_limiter.append(int(m.speed_limiter))
            slowing = getattr(m, "slowing", None)
            binding = getattr(m, "confidence_binding", None)
            out.tm_slowing.append(None if slowing is None else bool(slowing))
            out.tm_binding.append(None if binding is None else int(binding))
            mem = int(getattr(m, "memory_samples", 0) or 0)
            out.tm_memory_best.append(bool(m.best_is_memory) if mem > 0 else None)
        elif topic == TOPIC_GUIDANCE:
            out.gd_t.append(t)
            out.gd_cap.append(float(m.v_cap_mps))
        elif topic == TOPIC_ROSOUT:
            out.ro.append((t, int(m.level), str(m.name), str(m.msg)))
        elif topic == TOPIC_PNP_EVENT:
            out.pnp_events.append(
                (
                    t,
                    {
                        "lap": int(m.lap_index),
                        "lap_time_s": float(m.lap_time_s),
                        "length_m": float(m.lap_length_m),
                        "cap_mps": float(m.v_cap_mps),
                        "brakes": int(m.safety_brakes),
                        "min_clearance_m": float(m.min_clearance_m),
                        "clean": bool(m.clean),
                    },
                )
            )
        elif topic == TOPIC_PNP_STATUS:
            d = _json(m.data)
            if d is not None:
                out.pnp_status.append((t, d))
        elif topic == TOPIC_CAM_EVENT:
            d = _json(m.data)
            if d is None or "lap" not in d or "crossing_time_s" not in d:
                continue
            out.cam_events.append(
                (
                    t,
                    {
                        "lap": int(d["lap"]),
                        "peak": _f(d.get("peak_similarity")),
                        "distance_m": _f(d.get("distance_m")),
                        "lap_time_s": _f(d.get("lap_time_s")),
                        "crossing_s": float(d["crossing_time_s"]) - out.t0_log_s,
                    },
                )
            )
        elif topic == TOPIC_SAFETY_EVENTS:
            out.ev.append((t, int(m.severity), int(m.phase), str(m.source), str(m.detail)))
        elif topic == TOPIC_SAFETY_CYCLE:
            out.cy_t.append(t)
            out.cy_has.append(bool(m.has_command))
            out.cy_age.append(float(m.drive_raw_age_s))
            out.cy_count.append(int(m.drive_raw_count))
            out.cy_dt.append(float(m.cycle_dt_s))
        elif topic == TOPIC_ODOM:
            stamp = _stamp_s(m.header.stamp)
            out.od_t.append(t)
            out.od_stamp.append(stamp - out.t0_log_s if stamp > 0.0 else t)
            out.od_v.append(float(m.twist.twist.linear.x))
        elif topic == TOPIC_MOTOR_CURRENT:
            out.mc_t.append(t)
            out.mc_a.append(float(m.data))
        elif topic == TOPIC_DRIVE_RAW:
            stamp = _stamp_s(m.header.stamp)
            out.dr_t.append(t)
            out.dr_stamp.append(stamp - out.t0_log_s if stamp > 0.0 else t)
    return out


def _f(x: Any) -> float:
    return float(x) if isinstance(x, (int, float)) else math.nan


def read_bag(path: Path) -> SessionData:
    """A bag read with the lenient stream reader."""
    from pnp_session import streamread

    t0_ns, messages, reports = streamread.read_topics(Path(path), TOPICS)
    data = data_from_messages(Path(path).name, t0_ns, messages)
    data.reports = reports
    return data


# -- small helpers ---------------------------------------------------------------------------------


def _pct(values: Sequence[float], q: float) -> float | None:
    a = np.asarray([v for v in values if math.isfinite(v)], dtype=float)
    return float(np.percentile(a, q)) if len(a) else None


def _rng(t: Sequence[float], a: float, b: float) -> slice:
    """Index range of the sorted `t` inside [a, b]."""
    arr = np.asarray(t, dtype=float)
    return slice(int(np.searchsorted(arr, a, "left")), int(np.searchsorted(arr, b, "right")))


def _wheel_distance(t: Sequence[float], v: Sequence[float]) -> float:
    if len(t) < 2:
        return 0.0
    tt = np.asarray(t, dtype=float)
    speed = np.maximum(np.asarray(v, dtype=float), 0.0)
    dt = np.diff(tt)
    step = np.where((dt > 0.0) & (dt <= MAX_ODOM_DT_S), 0.5 * (speed[1:] + speed[:-1]) * dt, 0.0)
    return float(np.sum(step))


def run_slices(d: SessionData) -> list[tuple[int, int, str]]:
    """(first, last) planner status index of each run and why the run before it ended: a status
    gap above RUN_GAP_S ("gap") or a restart of the planner's cycle counter ("cycle_restart")."""
    out: list[tuple[int, int, str]] = []
    if not d.st_t:
        return out
    start, why = 0, "first"
    for k in range(1, len(d.st_t)):
        restart = d.st_cycle[k] < d.st_cycle[k - 1] if d.st_cycle else False
        gap = d.st_t[k] - d.st_t[k - 1] > RUN_GAP_S
        if restart or gap:
            out.append((start, k - 1, why))
            start, why = k, "cycle_restart" if restart else "gap"
    out.append((start, len(d.st_t) - 1, why))
    return out


def find_runs(d: SessionData) -> list[tuple[float, float]]:
    """(first, last) planner status arrival of each run: a gap above RUN_GAP_S or a restart of
    the planner's cycle counter splits."""
    return [(d.st_t[i], d.st_t[j]) for i, j, _ in run_slices(d)]


def status_t0(d: SessionData) -> float:
    """The bag-axis time of the first planner status (zero of `t_status_s`)."""
    return d.st_t[0] if d.st_t else 0.0


# -- the pieces ------------------------------------------------------------------------------------


def blips(d: SessionData, a: float, b: float) -> list[dict[str, Any]]:
    """BLOCKED stretches inside the run, between DRIVING ticks, short, with the car moving."""
    sl = _rng(d.st_t, a, b)
    idx = range(sl.start, sl.stop)
    t = d.st_t
    out: list[dict[str, Any]] = []
    i = sl.start
    while i < sl.stop:
        if d.st_state[i] != STATE_BLOCKED:
            i += 1
            continue
        j = i
        while j + 1 < sl.stop and d.st_state[j + 1] == STATE_BLOCKED:
            j += 1
        before_ok = i > sl.start and d.st_state[i - 1] == STATE_DRIVING
        after_ok = j + 1 < sl.stop and d.st_state[j + 1] == STATE_DRIVING
        duration = t[j + 1] - t[i] if after_ok else t[j] - t[i]
        pre = [d.st_est[k] for k in idx if t[i] - BLIP_BEFORE_S <= t[k] < t[i]]
        post = [d.st_est[k] for k in idx if t[i] <= t[k] <= t[i] + BLIP_AFTER_S]
        v_before = max(pre) if pre else math.nan
        v_min = min(post) if post else math.nan
        is_blip = before_ok and after_ok and duration <= BLIP_MAX_S and v_before > MOVING_MPS
        out.append(
            {
                "kind": "blip" if is_blip else "block",
                "t_s": t[i],
                "ticks": j - i + 1,
                "duration_s": duration,
                "reason": BLOCK_NAMES.get(d.st_reason[i], str(d.st_reason[i])),
                "cmd_min_mps": min(d.st_cmd[i : j + 1]),
                "speed_before_mps": v_before,
                "speed_min_after_mps": v_min,
                "speed_lost_mps": v_before - v_min if math.isfinite(v_before + v_min) else None,
            }
        )
        i = j + 1
    return out


def samples_block(d: SessionData, a: float, b: float) -> dict[str, Any]:
    """Planner samples over DRIVING ticks and the solve times of every tick of the run."""
    sl = _rng(d.st_t, a, b)
    drv = [k for k in range(sl.start, sl.stop) if d.st_state[k] == STATE_DRIVING]
    hist = Counter(d.st_samples[k] for k in drv)
    # PLAN_PNP2 P2: one solve per planner cycle; a status message repeated for the same cycle is
    # not a second solve
    ticks = range(sl.start, sl.stop)
    unique = [
        k for k in ticks if not d.st_cycle or k == sl.start or d.st_cycle[k] != d.st_cycle[k - 1]
    ]
    solve_ms = [d.st_solve[k] * 1e3 for k in unique]
    top = max(hist) if hist else None
    return {
        "driving_ticks": len(drv),
        "histogram": {int(k): int(v) for k, v in sorted(hist.items())},
        "max_samples": top,
        "share_at_max": (hist[top] / len(drv)) if top is not None and drv else None,
        "share_at_full": (
            sum(v for k, v in hist.items() if k >= PLANNER_FULL_SAMPLES) / len(drv) if drv else None
        ),
        "median": float(statistics.median(d.st_samples[k] for k in drv)) if drv else None,
        "solve_ms": {
            "p50": _pct(solve_ms, 50),
            "p95": _pct(solve_ms, 95),
            "p99": _pct(solve_ms, 99),
            "max": max(solve_ms) if solve_ms else None,
            "late_over_15ms": int(sum(1 for s in solve_ms if s > LATE_SOLVE_S * 1e3)),
            "over_12ms": int(sum(1 for s in solve_ms if s > SOLVE_AIM_MS)),
            "solves": len(unique),
            "repeated_status": len(ticks) - len(unique),
        },
    }


def _first_command_s(d: SessionData, a: float, b: float) -> float | None:
    sl = _rng(d.st_t, a, b)
    for k in range(sl.start, sl.stop):
        if d.st_state[k] == STATE_DRIVING and d.st_cmd[k] > 0.1:
            return d.st_t[k]
    return None


def start_block(d: SessionData, a: float, b: float) -> dict[str, Any]:
    """Seconds from the first DRIVING command above 0.1 m/s to the first wheel speed above it."""
    t_cmd = _first_command_s(d, a, b)
    if t_cmd is None:
        return {"first_command_s": None, "wheel_response_s": None, "unanswered": False}
    sl = _rng(d.od_t, t_cmd, b)
    t_wheel = next((d.od_t[k] for k in range(sl.start, sl.stop) if d.od_v[k] > 0.1), None)
    resp = None if t_wheel is None else t_wheel - t_cmd
    return {
        "first_command_s": t_cmd,
        "wheel_response_s": resp,
        "unanswered": resp is None or resp > UNANSWERED_S,
    }


def _cause(d: SessionData, t: float) -> dict[str, Any]:
    """The leg at fault of an engagement recorded at `t`: the longest gate cycle and the longest
    /drive_raw receive gap (log time) in the window around it."""
    lo, hi = t - CAUSE_BEFORE_S, t + CAUSE_AFTER_S
    cs = _rng(d.cy_t, lo, hi)
    dt_max = max(d.cy_dt[cs], default=math.nan) if cs.stop > cs.start else math.nan
    age_max = max(d.cy_age[cs], default=math.nan) if cs.stop > cs.start else math.nan
    ds = _rng(d.dr_t, lo, hi)
    # receive gaps (log time: what the gate waited for); the message before the window counts only
    # when it is recent, so the first command after a silence is not a gap
    first = (
        ds.start - 1 if ds.start > 0 and lo - d.dr_t[ds.start - 1] <= CAUSE_BEFORE_S else ds.start
    )
    arrivals = d.dr_t[first : ds.stop]
    gap_max = float(np.max(np.diff(arrivals))) if len(arrivals) > 1 else math.nan
    late = math.isfinite(dt_max) and dt_max > LATE_CYCLE_S
    gap = math.isfinite(gap_max) and gap_max > COMMAND_GAP_S
    leg = (
        "both"
        if late and gap
        else "safety_cycle_late"
        if late
        else "command_gap"
        if gap
        else "undetermined"
    )
    return {
        "leg": leg,
        "cycle_dt_max_s": None if not math.isfinite(dt_max) else float(dt_max),
        "drive_raw_age_max_s": None if not math.isfinite(age_max) else float(age_max),
        "drive_raw_gap_max_s": None if not math.isfinite(gap_max) else float(gap_max),
    }


def engagements(d: SessionData, a: float, b: float) -> list[dict[str, Any]]:
    """Every watchdog and rate_limit ENGAGE of the run, with the leg at fault."""
    sl = _rng(d.dr_t, a - 1.0, b)
    first = d.dr_t[sl.start] if sl.stop > sl.start else None  # the planner's first /drive_raw
    out = []
    for t, severity, phase, source, detail in d.ev:
        if phase != PHASE_ENGAGE or not a <= t <= b or source not in ("watchdog", "rate_limit"):
            continue
        out.append(
            {
                "t_s": t,
                "source": source,
                "severity": severity,
                "at_first_command": first is not None and -0.05 <= t - first <= START_WINDOW_S,
                "detail": detail,
                **_cause(d, t),
            }
        )
    return out


def latch_block(d: SessionData, a: float, b: float) -> dict[str, Any]:
    """Gate cycles of the run: how often the latched command was the same as the cycle before (a
    repeat) or newer by more than one (a skip), the cycle time and the age of the command."""
    sl = _rng(d.cy_t, a, b)
    count = d.cy_count[sl]
    dt = [x * 1e3 for x in d.cy_dt[sl]]
    age = [x * 1e3 for x in d.cy_age[sl] if x >= 0.0]
    diffs = (
        np.diff(np.asarray(count, dtype=np.int64))
        if len(count) > 1
        else np.array([], dtype=np.int64)
    )
    return {
        "cycles": len(count),
        "repeated": int(np.sum(diffs == 0)),
        "skipped": int(np.sum(diffs > 1)),
        "dt_ms": {
            "p50": _pct(dt, 50),
            "p99": _pct(dt, 99),
            "max": max(dt) if dt else None,
            "over_45ms": int(sum(1 for x in dt if x > LATE_CYCLE_S * 1e3)),
        },
        "command_age_ms_p50": _pct(age, 50),
        "command_age_ms_p99": _pct(age, 99),
        "command_age_ms_max": max(age) if age else None,
    }


def _repeated_note(solve: dict[str, Any]) -> str:
    n = solve.get("repeated_status")
    return f" ({n} repeated status messages not counted)" if n else ""


def lap_table(
    d: SessionData, a: float, b: float, blip_list: list[dict[str, Any]]
) -> dict[str, Any]:
    """Per lap of the lap node: the camera's peak and distance, length and its ratio to the
    reference, cap, clean and why not; then the peak summary and the missed crossings."""
    ev = [(t, e) for t, e in d.pnp_events if a - 1.0 <= t <= b + 1.0]
    cam = [(t, e) for t, e in d.cam_events if a - 1.0 <= t <= b + 1.0]
    status = [(t, s) for t, s in d.pnp_status if a - 1.0 <= t <= b + 1.0]
    last = status[-1][1] if status else {}
    doubtful = {int(x["lap"]): list(x.get("reasons", [])) for x in last.get("doubtful_laps", [])}
    missed_gate = {int(k) for k in last.get("missed_gate_laps", [])}
    used: set[int] = set()
    rows: list[dict[str, Any]] = []
    prev_t = a
    for t, e in ev:
        # the camera event the lap node got this one from: the latest not used, just before it
        match = None
        for k in range(len(cam) - 1, -1, -1):
            if k not in used and cam[k][0] <= t + 0.1 and t - cam[k][0] <= 1.0:
                match = k
                break
        if match is not None:
            used.add(match)
        c = cam[match][1] if match is not None else {}
        ref = next((s.get("l_ref_m") for tt, s in reversed(status) if tt <= t), None)
        ref = ref if isinstance(ref, (int, float)) and ref > 0 else None
        nb = [x for x in blip_list if x["kind"] == "blip" and prev_t <= x["t_s"] <= t]
        sl = _rng(d.st_t, prev_t, t)
        not_driving = sum(1 for k in range(sl.start, sl.stop) if d.st_state[k] != STATE_DRIVING)
        why: list[str] = []
        if e["brakes"] > 0:
            why.append(f"brakes {e['brakes']}")
        if e["min_clearance_m"] < CLEAN_CLEARANCE_M:
            why.append(f"clearance {e['min_clearance_m']:.2f}")
        if e["lap"] in doubtful:
            why.append("doubtful " + "+".join(doubtful[e["lap"]]))
        if e["lap"] in missed_gate:
            why.append("gate missed")
        if nb:
            why.append(f"blip x{len(nb)}")
        if not_driving:
            why.append(f"not DRIVING x{not_driving}")
        rows.append(
            {
                "lap": e["lap"],
                "arrival_s": t,
                "peak": c.get("peak"),
                "camera_distance_m": c.get("distance_m"),
                "length_m": e["length_m"],
                "ref_m": ref,
                "ratio": e["length_m"] / ref if ref is not None else None,
                "lap_time_s": e["lap_time_s"],
                "cap_mps": e["cap_mps"],
                "brakes": e["brakes"],
                "min_clearance_m": e["min_clearance_m"],
                "clean": e["clean"],
                "doubtful": doubtful.get(e["lap"], []),
                "blips": len(nb),
                "why_not_clean": [] if e["clean"] else why,
                "other_flags": why if e["clean"] else [],
            }
        )
        prev_t = t
    peaks = [
        c["peak"] for _, c in cam if isinstance(c.get("peak"), float) and math.isfinite(c["peak"])
    ]
    cam_len = [c["distance_m"] for _, c in cam[1:] if math.isfinite(c["distance_m"])]
    lens = [r["ref_m"] for r in rows if r["ref_m"] is not None] or cam_len
    ref_m = statistics.median(lens) if lens else None
    missed = []
    if ref_m:
        for t, c in cam:
            ratio = c["distance_m"] / ref_m if math.isfinite(c["distance_m"]) else 0.0
            if ratio >= MISSED_RATIO:
                missed.append(
                    {
                        "camera_lap": c["lap"],
                        "arrival_s": t,
                        "distance_m": c["distance_m"],
                        "laps_in_it": round(ratio),
                        "missed": max(round(ratio) - 1, 1),
                    }
                )
    odom = _rng(d.od_stamp, a, b)
    wheel_m = _wheel_distance(d.od_stamp[odom], d.od_v[odom])
    return {
        "rows": rows,
        "camera_events": len(cam),
        "lap_node_events": len(ev),
        "peaks": {
            "n": len(peaks),
            "min": min(peaks, default=None),
            "median": statistics.median(peaks) if peaks else None,
            "max": max(peaks, default=None),
            "under_floor": sorted(round(p, 3) for p in peaks if p < PEAK_FLOOR),
            "floor": PEAK_FLOOR,
        },
        "reference_m": ref_m,
        "wheel_distance_m": wheel_m,
        "laps_driven": wheel_m / ref_m if ref_m else None,
        "missed_crossings": missed,
        "mode": last.get("lap_mode"),
        "source": last.get("lap_source"),
    }


# -- the P1 pieces (PLAN_PNP) ----------------------------------------------------------------------


def _limiters(d: SessionData, a: float, b: float) -> dict[int, int]:
    """cycle -> speed limiter of the timing messages of the run (cycles restart between runs)."""
    sl = _rng(d.tm_t, a - 0.5, b + 0.5)
    return {d.tm_cycle[k]: d.tm_limiter[k] for k in range(sl.start, sl.stop)}


def _limiter_name(lim: dict[int, int], cycle: int) -> str | None:
    v = lim.get(cycle)
    return None if v is None else LIMITER_NAMES.get(v, str(v))


def _state_name(state: int) -> str:
    return STATE_NAMES.get(state, str(state))


def _engages(d: SessionData, lo: float, hi: float) -> list[tuple[float, str]]:
    return [(t, src) for t, _, phase, src, _ in d.ev if phase == PHASE_ENGAGE and lo <= t <= hi]


def run_boundary(d: SessionData, i: int, j: int, why: str) -> dict[str, Any]:
    """Ticks, cycles and times of one run (indices into the planner status)."""
    t0 = status_t0(d)
    return {
        "ticks": j - i + 1,
        "first_cycle": d.st_cycle[i] if d.st_cycle else None,
        "last_cycle": d.st_cycle[j] if d.st_cycle else None,
        "start_status_s": d.st_t[i] - t0,
        "end_status_s": d.st_t[j] - t0,
        "split": why,
    }


def blocked_episodes(d: SessionData, a: float, b: float) -> dict[str, Any]:
    """Stretches of BLOCKED ticks with one block reason, with the state at entry."""
    sl = _rng(d.st_t, a, b)
    lim = _limiters(d, a, b)
    t0 = status_t0(d)
    eps: list[dict[str, Any]] = []
    k = sl.start
    while k < sl.stop:
        if d.st_state[k] != STATE_BLOCKED:
            k += 1
            continue
        j = k
        while (
            j + 1 < sl.stop
            and d.st_state[j + 1] == STATE_BLOCKED
            and d.st_reason[j + 1] == d.st_reason[k]
        ):
            j += 1
        before = k - 1 if k > sl.start else None
        eps.append(
            {
                "t_s": d.st_t[k],
                "t_status_s": d.st_t[k] - t0,
                "reason": BLOCK_NAMES.get(d.st_reason[k], str(d.st_reason[k])),
                "ticks": j - k + 1,
                "duration_s": d.st_t[j] - d.st_t[k],
                "speed_mps": d.st_est[k],
                "cmd_before_mps": d.st_cmd[before] if before is not None else None,
                "cap_mps": d.st_cap[k],
                "clearance_m": d.st_clear[k],
                "limiter": _limiter_name(lim, d.st_cycle[k]),
                "limiter_before": (
                    _limiter_name(lim, d.st_cycle[before]) if before is not None else None
                ),
            }
        )
        k = j + 1
    by: dict[str, dict[str, int]] = {}
    for e in eps:
        r = by.setdefault(e["reason"], {"episodes": 0, "ticks": 0})
        r["episodes"] += 1
        r["ticks"] += e["ticks"]
    return {"count": len(eps), "by_reason": by, "episodes": eps}


def command_drops(d: SessionData, a: float, b: float) -> list[dict[str, Any]]:
    """Planner speed commands under DROP_SHARE of the one before, with every cause found."""
    sl = _rng(d.st_t, a, b)
    t0 = status_t0(d)
    out: list[dict[str, Any]] = []
    for k in range(sl.start + 1, sl.stop):
        prev, cmd = d.st_cmd[k - 1], d.st_cmd[k]
        if not (prev > DROP_FROM_MPS and cmd < DROP_SHARE * prev):
            continue
        causes: list[str] = []
        state = d.st_state[k]
        if state == STATE_BLOCKED:
            causes.append("block " + BLOCK_NAMES.get(d.st_reason[k], str(d.st_reason[k])))
        elif state != STATE_DRIVING:
            causes.append("state " + _state_name(state))
        gap = d.st_stamp[k] - d.st_stamp[k - 1]
        if gap > TICK_GAP_S:
            causes.append(f"tick gap {gap * 1e3:.0f} ms")
        t = d.st_t[k]
        for _, src in _engages(d, t - CAUSE_BEFORE_S, t + CAUSE_AFTER_S):
            causes.append("safety " + src)
        if d.st_cap[k] < DROP_SHARE * d.st_cap[k - 1]:
            causes.append(f"cap {d.st_cap[k - 1]:.2f} to {d.st_cap[k]:.2f}")
        out.append(
            {
                "t_s": t,
                "t_status_s": t - t0,
                "from_mps": prev,
                "to_mps": cmd,
                "speed_mps": d.st_est[k],
                "state": _state_name(state),
                "tick_gap_s": gap,
                "causes": list(dict.fromkeys(causes)) or ["unexplained"],
            }
        )
    return out


def wheel_locks(d: SessionData, a: float, b: float) -> list[dict[str, Any]]:
    """Wheel speed under LOCK_LOW_MPS within LOCK_WINDOW_S after one over LOCK_HIGH_MPS, inside
    the run, with the planner command and the safety events just before."""
    sl = _rng(d.od_t, a, b)
    t0 = status_t0(d)
    hits: list[int] = []
    for k in range(sl.start, sl.stop):
        if d.od_v[k] >= LOCK_LOW_MPS:
            continue
        w = _rng(d.od_t, d.od_t[k] - LOCK_WINDOW_S, d.od_t[k])
        if any(d.od_v[x] > LOCK_HIGH_MPS for x in range(w.start, min(w.stop, k))):
            hits.append(k)
    groups: list[list[int]] = []
    for k in hits:
        if groups and d.od_t[k] - d.od_t[groups[-1][-1]] <= LOCK_MERGE_S:
            groups[-1].append(k)
        else:
            groups.append([k])
    out = []
    for g in groups:
        t = d.od_t[g[0]]
        w = _rng(d.od_t, t - LOCK_WINDOW_S, t)
        v_high = max(d.od_v[w.start : g[0]], default=math.nan)
        ps = _rng(d.st_t, t - LOCK_CMD_S, t)
        cmds = d.st_cmd[ps]
        states = sorted({_state_name(s) for s in d.st_state[ps]})
        out.append(
            {
                "t_s": t,
                "t_status_s": t - t0,
                "speed_before_mps": v_high,
                "speed_mps": d.od_v[g[0]],
                "cmd_min_mps": min(cmds) if cmds else None,
                "planner_states": states,
                "safety": list(dict.fromkeys(src for _, src in _engages(d, t - LOCK_EVENT_S, t))),
            }
        )
    return out


def cap_check(d: SessionData, a: float, b: float) -> dict[str, Any]:
    """The planner's cap on DRIVING ticks against the cap the lap node logged for each lap (the
    stretch since the lap event before), and every fall of the lap guidance cap. A drop is
    `from` "lap_guidance" when the guidance cap itself was under the line, else "planner_scaling"
    (the planner scales the cap down with the track confidence, speed_cap in planner_logic)."""
    t0 = status_t0(d)
    ev = [(t, e) for t, e in d.pnp_events if a - 1.0 <= t <= b + 1.0]
    laps: list[dict[str, Any]] = []
    drops: list[dict[str, Any]] = []
    prev_t = a
    for t, e in ev:
        sl = _rng(d.st_t, prev_t, t)
        drv = [k for k in range(sl.start, sl.stop) if d.st_state[k] == STATE_DRIVING]
        lap_cap = e["cap_mps"]
        caps = [d.st_cap[k] for k in drv]
        low = [k for k in drv if d.st_cap[k] < CAP_DROP_SHARE * lap_cap]
        laps.append(
            {
                "lap": e["lap"],
                "lap_cap_mps": lap_cap,
                "planner_cap_min_mps": min(caps) if caps else None,
                "planner_cap_median_mps": statistics.median(caps) if caps else None,
                "ticks_low": len(low),
            }
        )
        # stretches of low ticks with no DRIVING tick at or above the line between them
        start = None
        for n, k in enumerate(low):
            if start is None:
                start = k
            nxt = low[n + 1] if n + 1 < len(low) else None
            gap_ok = nxt is not None and all(
                d.st_state[x] != STATE_DRIVING for x in range(k + 1, nxt)
            )
            if not gap_ok and d.st_t[k] - d.st_t[start] < CAP_DROP_MIN_S:
                start = None
            elif not gap_ok:
                gi = _rng(d.gd_t, d.st_t[start] - 1.0, d.st_t[start])
                g_cap = d.gd_cap[gi.stop - 1] if gi.stop > gi.start else None
                drops.append(
                    {
                        "t_s": d.st_t[start],
                        "t_status_s": d.st_t[start] - t0,
                        "lap": e["lap"],
                        "lap_cap_mps": lap_cap,
                        "planner_cap_mps": min(d.st_cap[start : k + 1]),
                        "duration_s": d.st_t[k] - d.st_t[start],
                        "speed_mps": d.st_est[start],
                        "guidance_cap_mps": g_cap,
                        "from": (
                            "lap_guidance"
                            if g_cap is not None and g_cap < CAP_DROP_SHARE * lap_cap
                            else "planner_scaling"
                        ),
                    }
                )
                start = None
        prev_t = t
    lap_times = [t for t, _ in ev]
    gs = _rng(d.gd_t, a, b)
    steps = []
    for k in range(gs.start + 1, gs.stop):
        if d.gd_cap[k] < d.gd_cap[k - 1] - 1e-3:
            t = d.gd_t[k]
            near = min((abs(t - x) for x in lap_times), default=math.inf)
            steps.append(
                {
                    "t_s": t,
                    "t_status_s": t - t0,
                    "from_mps": d.gd_cap[k - 1],
                    "to_mps": d.gd_cap[k],
                    "mid_lap": near > MID_LAP_S,
                }
            )
    return {"laps": laps, "drops": drops, "guidance_falls": steps}


def sample_changes(d: SessionData, a: float, b: float) -> dict[str, Any]:
    """Planner sample-count decreases and increases from the status messages of every tick."""
    sl = _rng(d.st_t, a, b)
    t0 = status_t0(d)
    s = d.st_samples[sl]
    dec = [k for k in range(1, len(s)) if s[k] < s[k - 1]]
    return {
        "decreases": len(dec),
        "increases": sum(1 for k in range(1, len(s)) if s[k] > s[k - 1]),
        "min": min(s) if s else None,
        "first_decreases_status_s": [round(d.st_t[sl.start + k] - t0, 2) for k in dec[:10]],
    }


def track_quality(d: SessionData, a: float, b: float) -> dict[str, Any]:
    """Track age and confidence on DRIVING ticks, and the confidence dips (stretches of DRIVING
    ticks under 1), deepest first."""
    sl = _rng(d.st_t, a, b)
    t0 = status_t0(d)
    drv = [k for k in range(sl.start, sl.stop) if d.st_state[k] == STATE_DRIVING]
    age = [d.st_age[k] for k in drv]
    conf = [d.st_conf[k] for k in drv]
    dips: list[dict[str, Any]] = []
    k = sl.start
    while k < sl.stop:
        if not (d.st_state[k] == STATE_DRIVING and d.st_conf[k] < 1.0):
            k += 1
            continue
        j = k
        while j + 1 < sl.stop and d.st_state[j + 1] == STATE_DRIVING and d.st_conf[j + 1] < 1.0:
            j += 1
        m = min(range(k, j + 1), key=lambda x: d.st_conf[x])
        dips.append(
            {
                "t_s": d.st_t[k],
                "t_status_s": d.st_t[k] - t0,
                "ticks": j - k + 1,
                "conf_min": d.st_conf[m],
                "track_age_at_min_s": d.st_age[m],
                "cap_at_min_mps": d.st_cap[m],
            }
        )
        k = j + 1
    deepest = sorted(dips, key=lambda x: (x["conf_min"], x["t_s"]))[:DIPS_LISTED]
    return {
        "driving_ticks": len(drv),
        "age_s": {"p50": _pct(age, 50), "p99": _pct(age, 99), "max": max(age, default=None)},
        "age_over_full_ticks": sum(1 for x in age if x > TRACK_AGE_FULL_S),
        "conf_under_1_ticks": sum(1 for x in conf if x < 1.0),
        "conf_zero_ticks": sum(1 for x in conf if x <= 0.0),
        "dips": len(dips),
        "deepest_dips": deepest,
    }


def lap_resets(d: SessionData, a: float, b: float) -> list[dict[str, Any]]:
    """Lap memory resets: entries new in the lap node's status `resets` list inside the run."""
    t0 = status_t0(d)
    seen: list[Any] = []
    out = []
    for t, s in d.pnp_status:
        if t > b + 1.0:
            break
        resets = s.get("resets") or []
        if not isinstance(resets, list):
            continue
        if len(resets) < len(seen):
            seen = []  # a new lap node: its list starts again
        for r in resets[len(seen) :]:
            if a - 1.0 <= t:
                out.append(
                    {
                        "t_s": t,
                        "t_status_s": t - t0,
                        "lap": r.get("lap") if isinstance(r, dict) else None,
                        "reason": r.get("reason") if isinstance(r, dict) else str(r),
                    }
                )
        seen = list(resets)
    return out


def learning_block(d: SessionData, a: float, b: float) -> dict[str, Any]:
    """PLAN_PNP2 P1: what the lap memory learned in the run, and active braking per lap.

    From the lap node's last status in the run: laps stored (`laps_stored`, or `safe_set_laps` on
    a pre-P1 node), clean laps (`laps_clean`, else the clean lap node events of the run), the laps
    not stored with their reasons, the event latency. `fail` when clean laps were not stored: the
    2026-12-02 runs stored 3 and 2 of 20 and nothing said so."""
    last: dict[str, Any] | None = None
    for t, st in d.pnp_status:
        if a - 1.0 <= t <= b + 2.0:
            last = st
    clean_events = sum(1 for t, e in d.pnp_events if a <= t <= b + 2.0 and e["clean"])
    stored = None if last is None else last.get("laps_stored", last.get("safe_set_laps"))
    clean = None if last is None else last.get("laps_clean", clean_events)
    i, j = np.searchsorted(d.mc_t, a), np.searchsorted(d.mc_t, b, side="right")
    cur = np.asarray(d.mc_a[i:j], dtype=float)
    braking = cur < BRAKE_CURRENT_A
    episodes = int(np.sum(braking[1:] & ~braking[:-1]) + (1 if braking.size and braking[0] else 0))
    laps_run = sum(1 for t, _ in d.pnp_events if a <= t <= b + 2.0)
    i, j = np.searchsorted(d.tm_t, a), np.searchsorted(d.tm_t, b, side="right")
    mem_ticks = [x for x in d.tm_memory_best[i:j] if x is not None]
    return {
        "laps_stored": stored,
        "laps_clean": clean,
        "not_stored": [] if last is None else list(last.get("not_stored") or []),
        "last_store_reason": None if last is None else last.get("last_store_reason"),
        "event_latency_s_max": None if last is None else last.get("event_latency_s_max"),
        "fail": bool(
            isinstance(stored, int) and isinstance(clean, int) and clean > 0 and stored < clean
        ),
        "braking_episodes": episodes if cur.size else None,
        "braking_per_lap": (episodes / laps_run) if cur.size and laps_run else None,
        "motor_current_p1_a": _pct(cur.tolist(), 1.0) if cur.size else None,
        # PLAN_PNP2 P4 (K7): the margin bound's range and its steps per lap
        "bound_mode": None if last is None else last.get("bound_mode"),
        "margin_bound_min": None if last is None else last.get("margin_bound_min"),
        "margin_bound_max": None if last is None else last.get("margin_bound_max"),
        "margin_steps": [] if last is None else list(last.get("margin_steps") or []),
        # PLAN_PNP2 P6 (K8): the laps behind the value and how old the newest is
        "value_profile_mode": None if last is None else last.get("value_profile_mode"),
        "value_laps_used": [] if last is None else list(last.get("value_laps_used") or []),
        "value_age_laps": None if last is None else last.get("value_age_laps"),
        # PLAN_PNP2 P6 memory proposals: the lap replayed and the share of solves it won
        "memory_lap": None if last is None else last.get("memory_lap"),
        "memory_ticks": len(mem_ticks),
        "memory_best_share": (sum(mem_ticks) / len(mem_ticks)) if mem_ticks else None,
    }


_NUMBER = re.compile(r"(?<![A-Za-z_\d.])[-+]?\d+(?:\.\d+)?")


def _pattern(text: str) -> str:
    """The text of a log line with its free-standing numbers as `#` (not digits inside a name)."""
    return _NUMBER.sub("#", text)


def warnings(d: SessionData) -> list[dict[str, Any]]:
    """WARN and higher /rosout lines grouped by node, level and text with the numbers taken out,
    most frequent first."""
    t0 = status_t0(d)
    groups: dict[tuple[str, int, str], dict[str, Any]] = {}
    for t, level, name, msg in d.ro:
        if level < LOG_WARN:
            continue
        key = (name, level, _pattern(msg))
        g = groups.get(key)
        if g is None:
            groups[key] = {
                "node": name,
                "level": LOG_LEVELS.get(level, str(level)),
                "pattern": key[2],
                "count": 1,
                "first_status_s": t - t0,
                "last_status_s": t - t0,
                "example": msg,
            }
        else:
            g["count"] += 1
            g["last_status_s"] = t - t0
    return sorted(groups.values(), key=lambda g: (-g["count"], g["first_status_s"]))


def stop_check(d: SessionData, a: float, b: float) -> dict[str, Any]:
    """PLAN_PNP P3 acceptance: BLOCKED ticks with the car moving (estimate over MOVING_MPS),
    reverse commands, slowing ticks and episodes, and what held the track confidence under 1 on
    DRIVING ticks. The last two need the P3 timing fields (None for a bag from before P3)."""
    sl = _rng(d.st_t, a, b)
    blocked_moving = sum(
        1 for k in range(sl.start, sl.stop)
        if d.st_state[k] == STATE_BLOCKED and d.st_est[k] > MOVING_MPS
    )  # fmt: skip
    reverse = sum(1 for k in range(sl.start, sl.stop) if d.st_cmd[k] < 0.0)
    tl = _rng(d.tm_t, a, b)
    flags = [d.tm_slowing[k] for k in range(tl.start, tl.stop) if k < len(d.tm_slowing)]
    have_p3 = any(f is not None for f in flags)
    slowing_ticks = episodes = None
    binding: dict[str, int] | None = None
    if have_p3:
        slowing_ticks = sum(1 for f in flags if f)
        episodes = sum(1 for i, f in enumerate(flags) if f and (i == 0 or not flags[i - 1]))
        by_cycle = {
            d.tm_cycle[k]: d.tm_binding[k]
            for k in range(tl.start, tl.stop)
            if k < len(d.tm_binding)
        }
        counts: Counter[str] = Counter()
        for k in range(sl.start, sl.stop):
            if d.st_state[k] != STATE_DRIVING or not d.st_conf[k] < 1.0:
                continue
            v = by_cycle.get(d.st_cycle[k])
            if v is not None:
                counts[BINDING_NAMES.get(v, str(v))] += 1
        binding = dict(counts.most_common())
    return {
        "blocked_moving_ticks": blocked_moving,
        "reverse_commands": reverse,
        "slowing_ticks": slowing_ticks,
        "slowing_episodes": episodes,
        "confidence_binding": binding,
    }


def run_block(
    d: SessionData, index: int, a: float, b: float, boundary: dict[str, Any] | None = None
) -> dict[str, Any]:
    bl = blips(d, a, b)
    return {
        "run": index,
        "start_s": a,
        "end_s": b,
        "duration_s": b - a,
        "boundary": boundary,
        "start": start_block(d, a, b),
        "laps": lap_table(d, a, b, bl),
        "blips": [x for x in bl if x["kind"] == "blip"],
        "blocks": [x for x in bl if x["kind"] == "block"],
        "planner": samples_block(d, a, b),
        "engagements": engagements(d, a, b),
        "latch": latch_block(d, a, b),
        "blocked_episodes": blocked_episodes(d, a, b),
        "command_drops": command_drops(d, a, b),
        "wheel_locks": wheel_locks(d, a, b),
        "cap": cap_check(d, a, b),
        "sample_changes": sample_changes(d, a, b),
        "track": track_quality(d, a, b),
        "lap_resets": lap_resets(d, a, b),
        "learning": learning_block(d, a, b),
        "stop_check": stop_check(d, a, b),
    }


def analyse(d: SessionData) -> dict[str, Any]:
    runs = [
        run_block(d, n + 1, d.st_t[i], d.st_t[j], run_boundary(d, i, j, why))
        for n, (i, j, why) in enumerate(run_slices(d))
    ]
    return {
        "schema": SCHEMA,
        "bag": d.name,
        "t0_log_s": d.t0_log_s,
        "status_t0_s": status_t0(d),
        "runs": runs,
        "warnings": warnings(d),
    }


# -- text ------------------------------------------------------------------------------------------


def _n(x: Any, fmt: str = ".2f") -> str:
    return "-" if x is None or (isinstance(x, float) and math.isnan(x)) else format(x, fmt)


def _p1_lines(r: dict[str, Any]) -> list[str]:
    """The P1 tables of one run (times t= from the first planner status)."""
    lines: list[str] = []
    be = r["blocked_episodes"]
    by = ", ".join(f"{k} {v['episodes']} ({v['ticks']} ticks)" for k, v in be["by_reason"].items())
    lines.append(f"BLOCKED episodes: {be['count']}" + (f" ({by})." if by else "."))
    lines += [
        f"- t={x['t_status_s']:.2f}: {x['reason']}, {x['ticks']} ticks, speed "
        f"{_n(x['speed_mps'])}, command before {_n(x['cmd_before_mps'])}, cap {_n(x['cap_mps'])}, "
        f"clearance {_n(x['clearance_m'], '.3f')}, limiter {x['limiter'] or '-'} "
        f"(before {x['limiter_before'] or '-'})"
        for x in be["episodes"]
    ]
    drops = r["command_drops"]
    lines.append(
        f"Command drops over {100 * (1 - DROP_SHARE):.0f} percent in one message: {len(drops)}"
        + ("." if not drops else "")
    )
    lines += [
        f"- t={x['t_status_s']:.2f}: {x['from_mps']:.2f} to {x['to_mps']:.2f} m/s at speed "
        f"{_n(x['speed_mps'])}, {x['state']}; cause {', '.join(x['causes'])}"
        for x in drops
    ]
    locks = r["wheel_locks"]
    lines.append(f"Wheel locks: {len(locks)}" + ("." if not locks else ""))
    lines += [
        f"- t={x['t_status_s']:.2f}: wheel {_n(x['speed_before_mps'])} to {_n(x['speed_mps'])} m/s, "
        f"planner command min {_n(x['cmd_min_mps'])}, states {'/'.join(x['planner_states']) or '-'}"
        + (f", safety {', '.join(x['safety'])}" if x["safety"] else "")
        for x in locks
    ]
    cap = r["cap"]
    lines.append(
        f"Cap drops (planner cap under {CAP_DROP_SHARE:.0%} of the lap's logged cap): "
        f"{len(cap['drops'])}" + ("." if not cap["drops"] else "")
    )
    lines += [
        f"- t={x['t_status_s']:.2f}: lap {x['lap']} logged {x['lap_cap_mps']:.2f}, planner "
        f"{x['planner_cap_mps']:.2f} for {x['duration_s']:.2f} s at speed {_n(x['speed_mps'])}, "
        f"guidance {_n(x['guidance_cap_mps'])} (from {x['from']})"
        for x in cap["drops"]
    ]
    falls = cap["guidance_falls"]
    lines.append(
        "Guidance cap falls: "
        + (
            "; ".join(
                f"t={x['t_status_s']:.2f} {x['from_mps']:.2f} to {x['to_mps']:.2f}"
                + (" (mid lap)" if x["mid_lap"] else "")
                for x in falls
            )
            or "none"
        )
        + "."
    )
    sc = r["sample_changes"]
    lines.append(
        f"Sample count (status messages): {sc['decreases']} decreases, {sc['increases']} "
        f"increases, min {sc['min']}."
    )
    tq = r["track"]
    lines.append(
        f"Track on {tq['driving_ticks']} DRIVING ticks: age p50 {_n(tq['age_s']['p50'], '.3f')}, "
        f"p99 {_n(tq['age_s']['p99'], '.3f')}, max {_n(tq['age_s']['max'], '.3f')} s, over "
        f"{TRACK_AGE_FULL_S} s {tq['age_over_full_ticks']}; confidence under 1 "
        f"{tq['conf_under_1_ticks']}, at 0 {tq['conf_zero_ticks']}; dips {tq['dips']}"
        + (
            ", deepest: "
            + "; ".join(
                f"t={x['t_status_s']:.2f} {x['conf_min']:.2f} ({x['ticks']} ticks, age "
                f"{x['track_age_at_min_s']:.3f} s)"
                for x in tq["deepest_dips"]
            )
            if tq["deepest_dips"]
            else ""
        )
        + "."
    )
    st = r["stop_check"]
    p3 = (
        f"slowing {st['slowing_ticks']} ticks in {st['slowing_episodes']} episodes; confidence "
        "under 1 held by "
        + (", ".join(f"{k} {v}" for k, v in st["confidence_binding"].items()) or "nothing")
        if st["slowing_ticks"] is not None
        else "slowing and confidence binding not in this bag (before P3)"
    )
    lines.append(
        f"Stop check (P3): BLOCKED ticks at speed over {MOVING_MPS} m/s "
        f"{st['blocked_moving_ticks']}, reverse commands {st['reverse_commands']}; {p3}."
    )
    resets = r["lap_resets"]
    lines.append(
        "Lap memory resets: "
        + (
            "; ".join(
                f"t={x['t_status_s']:.2f} after lap {x['lap']}: {x['reason']}" for x in resets
            )
            or "none"
        )
        + "."
    )
    return lines


def markdown(doc: dict[str, Any]) -> str:
    lines = [f"# Session report: {doc['bag']}", ""]
    if not doc["runs"]:
        return "\n".join([*lines, "No planner status in the bag: no run found.", ""])
    t0 = doc.get("status_t0_s", 0.0)
    lines += [
        f"Times t= are seconds from the first planner status (bag axis {t0:.2f} s).",
        "",
        "| run | planner ticks | cycles | t= start | t= end | split |",
        "|---|---|---|---|---|---|",
    ]
    for r in doc["runs"]:
        bd = r.get("boundary") or {}
        if bd:
            lines.append(
                f"| {r['run']} | {bd['ticks']} | {bd['first_cycle']} to {bd['last_cycle']} | "
                f"{bd['start_status_s']:.2f} | {bd['end_status_s']:.2f} | {bd['split']} |"
            )
    lines.append("")
    for r in doc["runs"]:
        laps = r["laps"]
        lines += [
            (
                f"## Run {r['run']}: {r['start_s']:.1f} to {r['end_s']:.1f} s "
                f"({r['duration_s']:.0f} s), log time {doc['t0_log_s'] + r['start_s']:.3f} to "
                f"{doc['t0_log_s'] + r['end_s']:.3f} (for tools/lap_replay.py --t-from, --t-to)"
            ),
            "",
            (
                f"Lap source {laps['source']}, mode {laps['mode']}. Camera events "
                f"{laps['camera_events']}, lap node events {laps['lap_node_events']}, wheels drove "
                f"{_n(laps['wheel_distance_m'], '.1f')} m = {_n(laps['laps_driven'], '.1f')} laps "
                f"of {_n(laps['reference_m'])} m."
            ),
        ]
        st = r["start"]
        if st["first_command_s"] is not None:
            lines.append(
                f"Start: first command at {st['first_command_s']:.2f} s, wheels moved "
                f"{_n(st['wheel_response_s'])} s later"
                + (
                    f". CAR DID NOT ANSWER (over {UNANSWERED_S:.0f} s)."
                    if st["unanswered"]
                    else "."
                )
            )
        lines += [
            "",
            "| lap | peak | cam m | len m | ref m | ratio | time s | cap | brakes | clear m | clean | why not |",
            "|---|---|---|---|---|---|---|---|---|---|---|---|",
        ]
        for x in laps["rows"]:
            why = ", ".join(x["why_not_clean"]) if not x["clean"] else ", ".join(x["other_flags"])
            lines.append(
                f"| {x['lap']} | {_n(x['peak'], '.3f')} | {_n(x['camera_distance_m'])} | "
                f"{_n(x['length_m'])} | {_n(x['ref_m'])} | {_n(x['ratio'])} | {_n(x['lap_time_s'])} | "
                f"{_n(x['cap_mps'])} | {x['brakes']} | {_n(x['min_clearance_m'], '.3f')} | "
                f"{'yes' if x['clean'] else 'NO'} | {why} |"
            )
        p = laps["peaks"]
        lines += [
            "",
            (
                f"Peaks: n {p['n']}, min {_n(p['min'], '.3f')}, median {_n(p['median'], '.3f')}, "
                f"max {_n(p['max'], '.3f')}; under {p['floor']}: {p['under_floor'] or 'none'}."
            ),
        ]
        if laps["missed_crossings"]:
            lines.append(
                "Missed crossings: "
                + "; ".join(
                    f"camera lap {m['camera_lap']} ({m['distance_m']:.2f} m, about {m['laps_in_it']} laps, "
                    f"{m['missed']} missed)"
                    for m in laps["missed_crossings"]
                )
            )
        else:
            lines.append("Missed crossings: none.")
        ln = r.get("learning") or {}
        if ln.get("laps_stored") is not None:
            ns = ", ".join(f"lap {x.get('lap')} {x.get('reason')}" for x in ln["not_stored"])
            lines.append(
                f"{'FAIL ' if ln['fail'] else ''}Lap memory: stored {ln['laps_stored']} of "
                f"{ln['laps_clean']} clean laps"
                + (f" (not stored: {ns})" if ns else "")
                + (
                    f", event latency max {_n(ln['event_latency_s_max'])} s"
                    if ln.get("event_latency_s_max") is not None
                    else ""
                )
                + "."
            )
        if ln.get("braking_episodes") is not None:
            lines.append(
                f"Active braking (motor current under {BRAKE_CURRENT_A:.0f} A): "
                f"{ln['braking_episodes']} episodes, {_n(ln['braking_per_lap'])} per lap, "
                f"current p1 {_n(ln['motor_current_p1_a'])} A."
            )
        if ln.get("bound_mode") == "margin":
            steps = "; ".join(
                f"lap {x.get('lap')} up {x.get('up')} down {x.get('down')} "
                f"g max {_n(x.get('g_max'))}"
                for x in ln.get("margin_steps") or []
            )
            lines.append(
                f"K7 margin bound {_n(ln.get('margin_bound_min'))} to "
                f"{_n(ln.get('margin_bound_max'))} m/s"
                + (f" (stations stepped, last laps: {steps})" if steps else "")
                + "."
            )
        if ln.get("value_profile_mode") is not None:
            lines.append(
                f"Value ({ln['value_profile_mode']}): from laps {ln.get('value_laps_used')}, "
                f"newest {ln.get('value_age_laps')} laps old at the end."
            )
        if ln.get("memory_ticks"):
            lines.append(
                f"Memory proposals: lap {ln.get('memory_lap')} replayed, best sample in "
                f"{100.0 * ln['memory_best_share']:.0f}% of {ln['memory_ticks']} solves."
            )
        lines.append("")
        if r["blips"]:
            lines.append("Blips (short BLOCKED while driving):")
            lines += [
                f"- {x['t_s']:.2f} s: {x['reason']}, {x['ticks']} ticks, {x['duration_s'] * 1e3:.0f} ms, "
                f"commanded min {x['cmd_min_mps']:.2f}, speed {_n(x['speed_before_mps'])} to "
                f"{_n(x['speed_min_after_mps'])} m/s (lost {_n(x['speed_lost_mps'])})"
                for x in r["blips"]
            ]
        else:
            lines.append("Blips: none.")
        if r["blocks"]:
            lines.append("Blocks (long, or the car was not moving):")
            lines += [
                f"- {x['t_s']:.2f} s: {x['reason']}, {x['duration_s']:.2f} s, {x['ticks']} ticks"
                for x in r["blocks"]
            ]
        pl = r["planner"]
        s = pl["solve_ms"]
        share = pl["share_at_max"]
        lines += [
            "",
            (
                f"Planner samples over {pl['driving_ticks']} DRIVING ticks: {pl['histogram']}; "
                f"median {_n(pl['median'], '.0f')}, at {PLANNER_FULL_SAMPLES}: "
                f"{_n(None if pl['share_at_full'] is None else 100 * pl['share_at_full'], '.1f')} percent, "
                f"at the most seen ({pl['max_samples']}): {_n(None if share is None else 100 * share, '.0f')} percent. "
                f"Solve ms p50 {_n(s['p50'], '.1f')}, p95 {_n(s['p95'], '.1f')}, p99 {_n(s['p99'], '.1f')}, "
                f"max {_n(s['max'], '.1f')}; over 12 ms: {s.get('over_12ms', '-')}, over 15 ms: "
                f"{s['late_over_15ms']}, of {s.get('solves', '-')} solves"
                f"{_repeated_note(s)}."
            ),
        ]
        lt = r["latch"]
        lines.append(
            f"Safety cycles {lt['cycles']}: dt p50 {_n(lt['dt_ms']['p50'], '.1f')} ms, p99 "
            f"{_n(lt['dt_ms']['p99'], '.1f')}, max {_n(lt['dt_ms']['max'], '.1f')}, over 45 ms "
            f"{lt['dt_ms']['over_45ms']}; latch repeated {lt['repeated']}, skipped {lt['skipped']}; "
            f"command age p50 {_n(lt['command_age_ms_p50'], '.1f')} ms, p99 "
            f"{_n(lt.get('command_age_ms_p99'), '.1f')}, max {_n(lt.get('command_age_ms_max'), '.1f')}."
        )
        if r["engagements"]:
            lines.append("Watchdog and rate_limit engagements:")
            lines += [
                f"- {x['t_s']:.2f} s {x['source']}: leg {x['leg']} (cycle dt max "
                f"{_n(None if x['cycle_dt_max_s'] is None else x['cycle_dt_max_s'] * 1e3, '.0f')} ms, "
                f"/drive_raw gap max "
                f"{_n(None if x['drive_raw_gap_max_s'] is None else x['drive_raw_gap_max_s'] * 1e3, '.0f')} ms)"
                + (", at the first command" if x["at_first_command"] else "")
                for x in r["engagements"]
            ]
        else:
            lines.append("Watchdog and rate_limit engagements: none.")
        if "blocked_episodes" in r:
            lines += ["", *_p1_lines(r)]
        lines.append("")
    warn = doc.get("warnings") or []
    lines.append(
        f"/rosout WARN and higher, grouped: {len(warn)} groups" + ("." if not warn else "")
    )
    lines += [
        f"- {g['count']} x {g['node']} {g['level']}: {g['pattern']} (t={g['first_status_s']:.1f} "
        f"to {g['last_status_s']:.1f})"
        for g in warn
    ]
    lines.append("")
    return "\n".join(lines)


#: PLAN_PNP2 P1: the racer app's operator marks of a run, in its bag folder (wall clock seconds).
OPERATOR_MARKS_FILE = "operator_marks.json"
#: A braking episode or command drop this close to a mark is listed with it.
MARK_NEAR_S = 1.0


def read_marks(bag: Path) -> list[dict[str, Any]]:
    """The operator marks of a bag folder ([] when there is no file or it is unreadable)."""
    try:
        marks = json.loads((Path(bag) / OPERATOR_MARKS_FILE).read_text())
    except (OSError, ValueError):
        return []
    if not isinstance(marks, list):
        return []
    return [m for m in marks if isinstance(m, dict) and isinstance(m.get("t_unix_s"), (int, float))]


def marks_block(d: SessionData, marks: Sequence[dict[str, Any]]) -> list[dict[str, Any]]:
    """Each operator mark on the bag's time axis, with the braking episodes (motor current under
    BRAKE_CURRENT_A) that start within MARK_NEAR_S of it and the planner command there."""
    cur = np.asarray(d.mc_a, dtype=float)
    braking = cur < BRAKE_CURRENT_A
    starts = [d.mc_t[k] for k in range(len(cur)) if braking[k] and (k == 0 or not braking[k - 1])]
    out = []
    for m in marks:
        t = float(m["t_unix_s"]) - d.t0_log_s
        k = int(np.searchsorted(d.st_t, t)) if d.st_t else 0
        cmd = d.st_cmd[min(k, len(d.st_cmd) - 1)] if d.st_cmd else None
        out.append(
            {
                "t_s": t,
                "note": str(m.get("note", "")),
                "braking_near_s": [round(x - t, 2) for x in starts if abs(x - t) <= MARK_NEAR_S],
                "cmd_mps": cmd,
            }
        )
    return out


def run(bags: Sequence[Path]) -> tuple[dict[str, Any], str]:
    """(report, text) of one or more bags."""
    docs = []
    text = []
    for b in bags:
        d = read_bag(Path(b))
        for rep in d.reports:
            if not rep.complete:
                text.append(f"NOTE: {rep.say()}")
        doc = analyse(d)
        marks = marks_block(d, read_marks(Path(b)))
        doc["operator_marks"] = marks
        docs.append(doc)
        text.append(markdown(doc))
        if marks:
            text.append("Operator marks (racer app), bag time:")
            text += [
                f"- {x['t_s']:.2f} s{' ' + x['note'] if x['note'] else ''}: braking episodes at "
                f"{x['braking_near_s'] or 'none'} s from it, command {_n(x['cmd_mps'])} m/s"
                for x in marks
            ]
    return {"schema": SCHEMA, "bags": docs}, "\n".join(text)
