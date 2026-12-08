"""The Plug-and-Play monitor's logic (PLAN_PNP P1), ROS free.

`Monitor` keeps the latest message of each layer of the driver and a few running counts, and
turns them into one JSON-able snapshot (published on /pnp/monitor at 5 Hz by
pnp_monitor_node.py) and one log line (once a second). It reads, never writes: nothing here is on
the command path.

Inputs, as the node hands them over (attribute access, so the tests use plain namespaces):

* PlannerStatus (`/pnp/planner/status`): state, block reason, commanded and estimated speed, cap,
  samples, solve time, track age and confidence, clearance, collision fraction, cycle;
* PlannerTiming (`/pnp/planner/timing`): the speed limiter and the final sequence, and (PLAN_PNP
  P3) whether the planner is slowing, what holds the track confidence, the speed floor and the
  best moving and standing costs;
* the perception node's JSON status (`/pnp/perception/status`, 1 Hz);
* the lap node's JSON status (`/pnp/lap/status`, 1 Hz) and its LapGuidance (`/pnp/lap/guidance`);
* the camera lap counter's JSON status (`/lap/status`, 1 Hz);
* SafetyEvent (`/safety/events`).

Warnings (`warnings`, a list of short names, also at the end of the log line): `counter_missed_2`
when the camera counter's `/lap/status` says two or more laps in a row were missed (no crossing in
the expected-line window, placed by odometry: PLAN_PNP P5); `lap_not_stored` when the lap memory
has stored fewer laps than it judged clean (PLAN_PNP2 P1; the log line shows `stored n/m`).

Running counts: BLOCKED ticks and the largest solve over the last second, planner sample-count
decreases and planner restarts (the cycle counter going back) since the monitor started, and the
safety engagements per source. Each input carries its age; an input older than its limit (or
never seen) is listed under `stale`. NaN and inf are written as null (strict JSON).
"""

from __future__ import annotations

import json
import math
from collections import Counter, deque
from typing import Any

SCHEMA = "pnp-monitor/1"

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
STATE_BLOCKED = 5
BLOCK_NAMES = {
    0: "none",
    1: "all_collide",
    2: "below_speed_floor",
    3: "wheel_stalled",
    4: "gate_refusing",
    5: "recovery_exhausted",
}
BINDING_NAMES = {
    0: "none",
    1: "no_track",
    2: "intrusion",
    3: "residual",
    4: "valid_count",
    5: "age",
    6: "rise",
}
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
FINAL_NAMES = {0: "mean", 1: "fallback", 2: "all_collide", 3: "creep"}
SEVERITY_NAMES = {0: "info", 1: "warning", 2: "brake"}
PHASE_ENGAGE = 0

#: Seconds after which an input counts as stale: five planner ticks for the 50 Hz topics, a few
#: periods for the 10 Hz guidance and the 1 Hz JSON statuses.
STALE_S = {
    "planner": 0.1,
    "timing": 0.1,
    "guidance": 0.5,
    "perception": 3.0,
    "laps": 3.0,
    "counter": 3.0,
}
#: The window of the running planner counts (s).
WINDOW_S = 1.0
#: PLAN_PNP P5: this many missed crossings in a row (the counter's `missed_streak`) is a warning.
MISSED_STREAK_WARN = 2
WARN_COUNTER_MISSED = "counter_missed_2"
#: PLAN_PNP2 P1: a clean lap the lap memory did not store (it stopped learning silently on
#: 2026-12-02: 3 and 2 of 20 laps stored).
WARN_NOT_STORED = "lap_not_stored"


def _num(x: Any) -> float | None:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _round(x: Any, nd: int = 3) -> float | None:
    v = _num(x)
    return None if v is None else round(v, nd)


def _json_dict(text: str) -> dict[str, Any] | None:
    try:
        d = json.loads(text)
    except (TypeError, ValueError):
        return None
    return d if isinstance(d, dict) else None


class Monitor:
    """Latest inputs and running counts; `snapshot(now_s)` and `line(snapshot)`."""

    def __init__(self) -> None:
        self._t: dict[str, float] = {}
        self._planner: dict[str, Any] = {}
        self._timing: dict[str, Any] = {}
        self._perception: dict[str, Any] = {}
        self._laps: dict[str, Any] = {}
        self._guidance: dict[str, Any] = {}
        self._counter: dict[str, Any] = {}
        self._ticks: deque[tuple[float, bool, float]] = deque()
        self._last_cycle: int | None = None
        self._last_samples: int | None = None
        self.sample_decreases = 0
        self.planner_restarts = 0
        self.engages: Counter[str] = Counter()
        self._last_event: dict[str, Any] | None = None
        self.malformed = 0

    # -- inputs --------------------------------------------------------------------------------

    def on_planner(self, msg: Any, now_s: float) -> None:
        cycle = int(msg.cycle)
        samples = int(msg.samples)
        if self._last_cycle is not None and cycle < self._last_cycle:
            self.planner_restarts += 1
            self._last_samples = None  # a new planner: its first count is not a decrease
        elif self._last_samples is not None and samples < self._last_samples:
            self.sample_decreases += 1
        self._last_cycle = cycle
        self._last_samples = samples
        state = int(msg.state)
        solve_ms = float(msg.solve_time_s) * 1e3
        self._ticks.append((now_s, state == STATE_BLOCKED, solve_ms))
        self._planner = {
            "state": STATE_NAMES.get(state, str(state)),
            "block_reason": BLOCK_NAMES.get(int(msg.block_reason), str(msg.block_reason)),
            "cmd_mps": _round(msg.cmd_speed_mps),
            "speed_mps": _round(msg.est_speed_mps),
            "cap_mps": _round(msg.v_cap_mps),
            "samples": samples,
            "solve_ms": _round(solve_ms, 2),
            "track_age_s": _round(msg.track_age_s),
            "track_conf": _round(msg.track_confidence),
            "clearance_m": _round(msg.plan_min_clearance_m),
            "collision_fraction": _round(msg.collision_fraction),
            "cycle": cycle,
        }
        self._t["planner"] = now_s

    def on_timing(self, msg: Any, now_s: float) -> None:
        lim = int(msg.speed_limiter)
        fin = int(msg.final_sequence)
        bind = int(getattr(msg, "confidence_binding", 0))
        self._timing = {
            "limiter": LIMITER_NAMES.get(lim, str(lim)),
            "final_sequence": FINAL_NAMES.get(fin, str(fin)),
            "slowing": bool(getattr(msg, "slowing", False)),
            "conf_binding": BINDING_NAMES.get(bind, str(bind)),
            "floor_mps": _round(getattr(msg, "speed_floor_mps", math.nan)),
            "move_cost": _round(getattr(msg, "best_move_cost", math.nan)),
            "still_cost": _round(getattr(msg, "best_still_cost", math.nan)),
        }
        self._t["timing"] = now_s

    def on_perception_status(self, text: str, now_s: float) -> None:
        d = _json_dict(text)
        if d is None:
            self.malformed += 1
            return
        lat = d.get("latency_ms") if isinstance(d.get("latency_ms"), dict) else {}
        self._perception = {
            "backend": d.get("backend"),
            "model_id": d.get("model_id"),
            "state": d.get("state"),
            "latency_ms_p50": _round(lat.get("p50"), 2),
            "latency_ms_p99": _round(lat.get("p99"), 2),
            "valid_count_mean": _round(d.get("valid_count_mean"), 2),
            "scan_age_s": _round(d.get("scan_age_s")),
        }
        self._t["perception"] = now_s

    def on_lap_status(self, text: str, now_s: float) -> None:
        d = _json_dict(text)
        if d is None:
            self.malformed += 1
            return
        resets = d.get("resets") if isinstance(d.get("resets"), list) else []
        missed = d.get("missed_gate_laps") if isinstance(d.get("missed_gate_laps"), list) else []
        last_reset = resets[-1] if resets and isinstance(resets[-1], dict) else None
        self._laps = {
            "mode": d.get("lap_mode"),
            "source": d.get("lap_source"),
            "phase": d.get("phase"),
            "lap": d.get("lap_in_progress"),
            "laps_completed": d.get("laps_completed"),
            "v_cap_mps": _round(d.get("v_cap_mps")),
            "station_uncertain": d.get("station_uncertain"),
            "missed_gates": len(missed),
            "resets": len(resets),
            "last_reset": last_reset,
            "source_ready": d.get("source_ready"),
            "stored": d.get("laps_stored", d.get("safe_set_laps")),
            "clean": d.get("laps_clean"),
        }
        self._t["laps"] = now_s

    def on_guidance(self, msg: Any, now_s: float) -> None:
        self._guidance = {
            "lap": int(msg.lap_index),
            "v_cap_mps": _round(msg.v_cap_mps),
            "stations": len(msg.s_m),
        }
        self._t["guidance"] = now_s

    def on_counter_status(self, text: str, now_s: float) -> None:
        d = _json_dict(text)
        if d is None:
            self.malformed += 1
            return
        self._counter = {
            "state": d.get("state"),
            "laps": d.get("laps"),
            "similarity": _round(d.get("similarity")),
            "last_lap_s": _round(d.get("last_lap_s"), 2),
            "best_lap_s": _round(d.get("best_lap_s"), 2),
            "camera_fresh": d.get("camera_fresh"),
            "missed_streak": d.get("missed_streak"),
            "missed_laps": d.get("missed_laps"),
        }
        self._t["counter"] = now_s

    def on_safety_event(self, msg: Any, now_s: float) -> None:
        source = str(msg.source)
        phase = int(msg.phase)
        if phase == PHASE_ENGAGE:
            self.engages[source] += 1
        sev = int(msg.severity)
        self._last_event = {
            "source": source,
            "severity": SEVERITY_NAMES.get(sev, str(sev)),
            "phase": "engage" if phase == PHASE_ENGAGE else "release",
            "detail": str(msg.detail)[:120],
            "t": now_s,
        }

    # -- outputs -------------------------------------------------------------------------------

    def _age(self, key: str, now_s: float) -> float | None:
        t = self._t.get(key)
        return None if t is None else round(max(now_s - t, 0.0), 3)

    def snapshot(self, now_s: float) -> dict[str, Any]:
        while self._ticks and self._ticks[0][0] < now_s - WINDOW_S:
            self._ticks.popleft()
        blocked = sum(1 for _, b, _ in self._ticks if b)
        solve_max = max((s for _, _, s in self._ticks), default=None)
        stale = [
            k
            for k, limit in STALE_S.items()
            if self._t.get(k) is None or now_s - self._t[k] > limit
        ]
        last = None
        if self._last_event is not None:
            last = {k: v for k, v in self._last_event.items() if k != "t"}
            last["age_s"] = round(max(now_s - self._last_event["t"], 0.0), 3)
        warnings = []
        streak = self._counter.get("missed_streak")
        if (
            isinstance(streak, int)
            and not isinstance(streak, bool)
            and streak >= MISSED_STREAK_WARN
        ):
            warnings.append(WARN_COUNTER_MISSED)
        stored, clean = self._laps.get("stored"), self._laps.get("clean")
        if (
            isinstance(stored, int)
            and isinstance(clean, int)
            and not isinstance(stored, bool)
            and not isinstance(clean, bool)
            and stored < clean
        ):
            warnings.append(WARN_NOT_STORED)
        return {
            "schema": SCHEMA,
            "t": now_s,
            "planner": {
                **self._planner,
                "age_s": self._age("planner", now_s),
                "blocked_ticks_1s": blocked,
                "solve_ms_max_1s": _round(solve_max, 2),
                "sample_decreases": self.sample_decreases,
                "restarts": self.planner_restarts,
            },
            "timing": {**self._timing, "age_s": self._age("timing", now_s)},
            "perception": {**self._perception, "age_s": self._age("perception", now_s)},
            "laps": {**self._laps, "age_s": self._age("laps", now_s)},
            "guidance": {**self._guidance, "age_s": self._age("guidance", now_s)},
            "counter": {**self._counter, "age_s": self._age("counter", now_s)},
            "safety": {"engages": dict(sorted(self.engages.items())), "last": last},
            "stale": stale,
            "malformed": self.malformed,
            "warnings": warnings,
        }

    @staticmethod
    def to_json(snapshot: dict[str, Any]) -> str:
        return json.dumps(_finite(snapshot), allow_nan=False, separators=(",", ":"))

    @staticmethod
    def line(snap: dict[str, Any]) -> str:
        """One line of a snapshot, for the log once a second."""
        p, tm, pe = snap["planner"], snap["timing"], snap["perception"]
        la, g, c = snap["laps"], snap["guidance"], snap["counter"]

        def f(x: Any, fmt: str = ".2f") -> str:
            return "-" if x is None else format(x, fmt)

        state = p.get("state", "-")
        if state == "BLOCKED":
            state += f"({p.get('block_reason')})"
        elif state == "DRIVING" and tm.get("slowing"):
            state += "(slowing)"
        binding = tm.get("conf_binding")
        n_stored, n_clean = la.get("stored"), la.get("clean")
        stored = (
            ""
            if n_stored is None and n_clean is None
            else f" stored {'-' if n_stored is None else n_stored}/"
            f"{'-' if n_clean is None else n_clean}"
        )
        engages = " ".join(f"{k}:{v}" for k, v in snap["safety"]["engages"].items()) or "none"
        return (
            f"{state} v {f(p.get('speed_mps'))}/{f(p.get('cap_mps'))} cmd {f(p.get('cmd_mps'))} "
            f"lim {tm.get('limiter', '-')} | samples {p.get('samples', '-')} solve "
            f"{f(p.get('solve_ms'), '.1f')}/{f(p.get('solve_ms_max_1s'), '.1f')} ms cuts "
            f"{p['sample_decreases']} blocked {p['blocked_ticks_1s']} restarts {p['restarts']} | "
            f"track age {f(p.get('track_age_s'))} conf {f(p.get('track_conf'))}"
            f"{'' if binding in (None, 'none') else f' ({binding})'} | perception "
            f"{pe.get('backend', '-')} {f(pe.get('latency_ms_p50'), '.1f')} ms | lap "
            f"{la.get('lap', '-')} {la.get('mode', '-')} cap {f(la.get('v_cap_mps'))} guide "
            f"{f(g.get('v_cap_mps'))}{stored} resets {la.get('resets', '-')} missed "
            f"{la.get('missed_gates', '-')} | counter {c.get('laps', '-')}"
            f"{'' if not c.get('missed_laps') else ' missed ' + str(c.get('missed_laps'))} sim "
            f"{f(c.get('similarity'))} | safety {engages} | stale "
            f"{','.join(snap['stale']) or '-'}"
            + (f" | WARN {','.join(snap['warnings'])}" if snap.get("warnings") else "")
        )


def _finite(x: Any) -> Any:
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: _finite(v) for k, v in x.items()}
    if isinstance(x, list):
        return [_finite(v) for v in x]
    return x
