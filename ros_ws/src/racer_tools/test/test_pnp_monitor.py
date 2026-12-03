"""L1: racer_tools/pnp_monitor.py (PLAN_PNP P1), the monitor's logic without ROS."""

from __future__ import annotations

import json
import math
from types import SimpleNamespace as NS

from racer_tools.pnp_monitor import STALE_S, Monitor


def planner(cycle: int = 1, state: int = 1, samples: int = 512, solve: float = 0.005, **kw) -> NS:
    fields = {
        "cycle": cycle,
        "state": state,
        "samples": samples,
        "solve_time_s": solve,
        "block_reason": 0,
        "cmd_speed_mps": 1.1,
        "est_speed_mps": 1.0,
        "v_cap_mps": 1.3,
        "track_age_s": 0.17,
        "track_confidence": 1.0,
        "plan_min_clearance_m": 0.3,
        "collision_fraction": 0.0,
    }
    fields.update(kw)
    return NS(**fields)


def everything(m: Monitor, t: float) -> None:
    m.on_planner(planner(), t)
    m.on_timing(NS(speed_limiter=5, final_sequence=0), t)
    m.on_perception_status(
        json.dumps(
            {
                "backend": "net",
                "model_id": "trackperc-v2-2026-11-14",
                "state": "running",
                "latency_ms": {"p50": 12.61, "p99": 52.2, "max": 160.0},
                "valid_count_mean": 15.06,
                "scan_age_s": 0.08,
            }
        ),
        t,
    )
    m.on_lap_status(
        json.dumps(
            {
                "phase": "running",
                "lap_source": "camera",
                "lap_mode": "v0",
                "lap_in_progress": 9,
                "laps_completed": 8,
                "v_cap_mps": 1.3,
                "station_uncertain": False,
                "missed_gate_laps": [8],
                "resets": [{"lap": 11, "reason": "brake_where_bound_above_lap1_cap"}],
                "source_ready": True,
            }
        ),
        t,
    )
    m.on_guidance(NS(lap_index=9, v_cap_mps=0.5, s_m=[0.0, 1.0]), t)
    m.on_counter_status(
        json.dumps(
            {
                "state": "running",
                "laps": 8,
                "similarity": 0.29,
                "last_lap_s": 5.12,
                "best_lap_s": 4.78,
                "camera_fresh": True,
            }
        ),
        t,
    )


def test_a_snapshot_has_every_layer_and_nothing_stale() -> None:
    m = Monitor()
    everything(m, 10.0)
    s = m.snapshot(10.05)
    assert s["schema"] == "pnp-monitor/1" and s["stale"] == []
    p = s["planner"]
    assert p["state"] == "DRIVING" and p["cap_mps"] == 1.3 and p["samples"] == 512
    assert p["solve_ms"] == 5.0 and p["track_conf"] == 1.0 and p["age_s"] == 0.05
    assert s["timing"]["limiter"] == "lap_bound" and s["timing"]["final_sequence"] == "mean"
    assert s["perception"]["backend"] == "net" and s["perception"]["latency_ms_p50"] == 12.61
    la = s["laps"]
    assert (la["mode"], la["lap"], la["missed_gates"], la["resets"]) == ("v0", 9, 1, 1)
    assert la["last_reset"] == {"lap": 11, "reason": "brake_where_bound_above_lap1_cap"}
    assert s["guidance"] == {"lap": 9, "v_cap_mps": 0.5, "stations": 2, "age_s": 0.05}
    assert s["counter"]["laps"] == 8 and s["counter"]["similarity"] == 0.29
    assert s["safety"] == {"engages": {}, "last": None}
    json.loads(Monitor.to_json(s))


def test_inputs_never_seen_or_too_old_are_stale() -> None:
    m = Monitor()
    s = m.snapshot(0.0)
    assert s["stale"] == list(STALE_S)
    assert s["planner"]["age_s"] is None and s["planner"]["blocked_ticks_1s"] == 0
    everything(m, 10.0)
    s = m.snapshot(10.0 + 2.0)  # the 1 Hz statuses are still fresh, the fast topics are not
    assert s["stale"] == ["planner", "timing", "guidance"]
    assert m.snapshot(14.0)["stale"] == list(STALE_S)


def test_blocked_ticks_and_the_largest_solve_over_the_last_second() -> None:
    m = Monitor()
    for k in range(100):  # 2 s at 50 Hz; BLOCKED at 0.5 s and at 1.5 s, a slow solve at 0.6 s
        t = k * 0.02
        blocked = k in (25, 26, 75)
        m.on_planner(
            planner(cycle=k + 1, state=5 if blocked else 1, solve=0.03 if k == 30 else 0.005), t
        )
    s = m.snapshot(1.98)
    assert s["planner"]["blocked_ticks_1s"] == 1
    assert s["planner"]["solve_ms_max_1s"] == 5.0
    m2 = Monitor()
    for k in range(50):
        m2.on_planner(
            planner(
                cycle=k + 1,
                state=5 if k == 10 else 1,
                solve=0.03 if k == 20 else 0.005,
                block_reason=2,
            ),
            k * 0.02,
        )
    s2 = m2.snapshot(0.98)
    assert s2["planner"]["blocked_ticks_1s"] == 1 and s2["planner"]["solve_ms_max_1s"] == 30.0


def test_sample_decreases_and_planner_restarts() -> None:
    m = Monitor()
    for k, n in enumerate([512, 256, 320, 400, 200, 250]):
        m.on_planner(planner(cycle=k + 1, samples=n), k * 0.02)
    assert m.sample_decreases == 2 and m.planner_restarts == 0
    m.on_planner(planner(cycle=1, samples=128), 1.0)  # a new planner: not a decrease
    m.on_planner(planner(cycle=2, samples=64), 1.02)
    s = m.snapshot(1.02)
    assert s["planner"]["restarts"] == 1 and s["planner"]["sample_decreases"] == 3


def test_safety_engages_per_source_and_the_last_event() -> None:
    m = Monitor()
    m.on_safety_event(NS(source="ttc", severity=0, phase=0, detail="ttc 0.69"), 1.0)
    m.on_safety_event(NS(source="ttc", severity=2, phase=0, detail="ttc 0.59"), 2.0)
    m.on_safety_event(NS(source="ttc", severity=2, phase=1, detail="clear"), 2.5)
    m.on_safety_event(NS(source="watchdog", severity=2, phase=0, detail="x" * 300), 3.0)
    s = m.snapshot(3.5)
    assert s["safety"]["engages"] == {"ttc": 2, "watchdog": 1}
    last = s["safety"]["last"]
    assert last["source"] == "watchdog" and last["severity"] == "brake"
    assert last["phase"] == "engage" and last["age_s"] == 0.5 and len(last["detail"]) == 120
    m.on_safety_event(NS(source="ttc", severity=7, phase=1, detail=""), 3.6)
    assert m.snapshot(3.6)["safety"]["last"]["severity"] == "7"


def test_malformed_json_is_counted_and_does_not_replace_the_last_status() -> None:
    m = Monitor()
    everything(m, 1.0)
    for f in (m.on_perception_status, m.on_lap_status, m.on_counter_status):
        f("not json", 2.0)
        f("[1, 2]", 2.0)
    s = m.snapshot(2.0)
    assert s["malformed"] == 6
    assert s["perception"]["backend"] == "net" and s["perception"]["age_s"] == 1.0
    m.on_lap_status(json.dumps({"resets": "bad", "missed_gate_laps": None}), 3.0)
    la = m.snapshot(3.0)["laps"]
    assert la["resets"] == 0 and la["missed_gates"] == 0 and la["last_reset"] is None
    m.on_perception_status(json.dumps({"latency_ms": None, "valid_count_mean": "x"}), 3.0)
    pe = m.snapshot(3.0)["perception"]
    assert pe["latency_ms_p50"] is None and pe["valid_count_mean"] is None


def test_json_is_strict_with_nan_and_inf_as_null() -> None:
    m = Monitor()
    m.on_planner(planner(track_age_s=math.inf, collision_fraction=math.nan), 1.0)
    s = m.snapshot(1.0)
    assert s["planner"]["track_age_s"] is None and s["planner"]["collision_fraction"] is None
    s["extra"] = [math.nan, {"x": math.inf}]
    assert json.loads(Monitor.to_json(s))["extra"] == [None, {"x": None}]


def test_the_log_line_names_every_layer() -> None:
    m = Monitor()
    everything(m, 10.0)
    m.on_planner(planner(cycle=2, state=5, block_reason=2), 10.0)
    m.on_safety_event(NS(source="ttc", severity=2, phase=0, detail=""), 10.0)
    line = Monitor.line(m.snapshot(10.0))
    for part in (
        "BLOCKED(below_speed_floor) v 1.00/1.30 cmd 1.10",
        "lim lap_bound",
        "samples 512 solve 5.0/5.0 ms",
        "blocked 1",
        "track age 0.17 conf 1.00",
        "perception net 12.6 ms",
        "lap 9 v0 cap 1.30 guide 0.50 resets 1 missed 1",
        "counter 8 sim 0.29",
        "safety ttc:1",
        "stale -",
    ):
        assert part in line, (part, line)
    empty = Monitor.line(Monitor().snapshot(0.0))
    assert empty.startswith("- v -/- cmd -") and "safety none" in empty
    assert "stale planner,timing,guidance,perception,laps,counter" in empty


def test_p3_timing_fields_slowing_and_the_confidence_binding() -> None:
    m = Monitor()
    everything(m, 10.0)
    m.on_timing(
        NS(
            speed_limiter=6, final_sequence=0, slowing=True, confidence_binding=5,
            speed_floor_mps=0.25, best_move_cost=-3.2, best_still_cost=float("nan"),
        ),
        10.0,
    )  # fmt: skip
    m.on_planner(planner(cycle=2, track_confidence=0.8), 10.0)
    snap = m.snapshot(10.0)
    tm = json.loads(Monitor.to_json(snap))["timing"]
    assert tm["slowing"] is True and tm["conf_binding"] == "age"
    assert tm["floor_mps"] == 0.25 and tm["move_cost"] == -3.2 and tm["still_cost"] is None
    line = Monitor.line(snap)
    assert "DRIVING(slowing)" in line and "conf 0.80 (age)" in line
    # a timing message from before P3 (no such fields): not slowing, nothing named
    m.on_timing(NS(speed_limiter=1, final_sequence=0), 10.1)
    line = Monitor.line(m.snapshot(10.1))
    assert "(slowing)" not in line and "conf 0.80 |" in line


def _counter(m: Monitor, t: float, **extra) -> None:
    m.on_counter_status(json.dumps({"state": "running", "laps": 8, "similarity": 0.3, **extra}), t)


def test_two_missed_crossings_in_a_row_are_a_warning() -> None:
    # PLAN_PNP P5: the counter's missed_streak (laps placed by odometry, no crossing in the window)
    m = Monitor()
    everything(m, 10.0)
    s = m.snapshot(10.0)
    assert s["warnings"] == [] and s["counter"]["missed_streak"] is None
    assert "WARN" not in Monitor.line(s)
    _counter(m, 10.0, missed_streak=1, missed_laps=1)
    s = m.snapshot(10.0)
    assert s["warnings"] == [] and s["counter"]["missed_laps"] == 1
    assert "counter 8 missed 1 sim 0.30" in Monitor.line(s)
    _counter(m, 10.0, missed_streak=2, missed_laps=2)
    s = m.snapshot(10.0)
    assert s["warnings"] == ["counter_missed_2"]
    assert Monitor.line(s).endswith("| WARN counter_missed_2")
    json.loads(Monitor.to_json(s))
    _counter(m, 10.0, missed_streak=0, missed_laps=2)  # a camera lap ends the streak
    assert m.snapshot(10.0)["warnings"] == []


def test_a_malformed_streak_is_no_warning() -> None:
    m = Monitor()
    for bad in ("2", True, None, 1.5):
        _counter(m, 10.0, missed_streak=bad)
        assert m.snapshot(10.0)["warnings"] == [], bad


def test_a_clean_lap_the_memory_did_not_store_is_a_warning() -> None:
    # PLAN_PNP2 P1: on 2026-12-02 the lap memory stored 3 of 20 clean laps and nothing said so
    m = Monitor()
    everything(m, 10.0)
    m.on_lap_status(json.dumps({"lap_mode": "external", "laps_stored": 3, "laps_clean": 3}), 10.0)
    s = m.snapshot(10.0)
    assert s["warnings"] == [] and "stored 3/3" in Monitor.line(s)
    m.on_lap_status(json.dumps({"lap_mode": "external", "laps_stored": 3, "laps_clean": 5}), 10.0)
    s = m.snapshot(10.0)
    assert s["warnings"] == ["lap_not_stored"] and "stored 3/5" in Monitor.line(s)
    # an engine from before P1 reports safe_set_laps only: shown, no warning
    m.on_lap_status(json.dumps({"lap_mode": "external", "safe_set_laps": 4}), 10.0)
    s = m.snapshot(10.0)
    assert s["warnings"] == [] and "stored 4/-" in Monitor.line(s)
    m.on_lap_status(json.dumps({"laps_stored": True, "laps_clean": "5"}), 10.0)
    assert m.snapshot(10.0)["warnings"] == []
