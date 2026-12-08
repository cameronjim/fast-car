"""L1: the two lap memory fixes from the 2026-12-07 car session (layout 2).

1. A doubtful lap 1 (the camera matched the standing reference a metre early: heading off) set no
   station set reference, so every later clean lap was refused `no_reference` and the D v1 cap
   held at the lap-1 cap for the whole run. Now the first lap that closes cleanly sets it.
2. Lap 1 went round a corner at full lock with 0.10 m to spare; lap 2, explored 0.2 m/s faster
   there, met the safety gate and was boxed in. Now a station driven at the limit (low plan
   clearance or saturated steering) gets no exploration on later laps."""

from __future__ import annotations

import math

import numpy as np
import pytest
from external_support import DT, LAP_M, EngineRig, memory, steering_for
from racer_laps.lap_record import STATE_DRIVING
from racer_laps.station_set import StationSet

EARLY = 0.75  # share of a lap at which the camera matched lap 1 (heading 1.5 rad short: doubtful)


def _run_doubtful_lap1(mode: str, n_clean: int, **kw: object) -> EngineRig:
    rig = EngineRig(mode=mode, **kw)
    first = rig.event(EARLY * LAP_M, 1)
    assert first is not None and first.missed_gate and not first.stored
    assert rig.mem.gate.doubtful[-1]["reasons"] == ["heading"]  # type: ignore[union-attr]
    for k in range(1, n_clean + 1):
        rig.event((EARLY + k) * LAP_M, 1 + k)
    return rig


# -- 1. the reference after a doubtful lap 1 ------------------------------------------------------


def test_after_a_doubtful_lap_1_the_first_clean_lap_sets_the_reference_and_is_stored() -> None:
    rig = _run_doubtful_lap1("v1", 3)
    ss = rig.mem.station_set
    assert ss.l_ref_m == pytest.approx(LAP_M, abs=0.05)
    assert rig.mem.late_reference_lap == 2
    assert [r.stored for r in rig.results] == [False, True, True, True]
    assert rig.mem.status()["laps_stored"] == 3
    assert rig.mem.status()["last_store_reason"] != "no_reference"
    # the cap left the lap-1 cap from the first stored lap (the 12-07 run held 0.9 for 12 laps)
    assert rig.mem.guidance().v_cap_mps > 0.5 + 1e-6


def test_without_the_switch_no_lap_is_ever_stored_as_on_the_car() -> None:
    rig = _run_doubtful_lap1("v1", 3, late_reference=False)
    assert math.isnan(rig.mem.station_set.l_ref_m)
    assert [r.stored for r in rig.results] == [False, False, False, False]
    assert rig.mem.status()["last_store_reason"] == "no_reference"
    assert rig.mem.guidance().v_cap_mps == pytest.approx(0.5)


def test_d_v0_is_unchanged_by_the_late_reference() -> None:
    on = _run_doubtful_lap1("v0", 3)
    off = _run_doubtful_lap1("v0", 3, late_reference=False)
    assert [r.next_cap_mps for r in on.results] == [r.next_cap_mps for r in off.results]
    assert math.isnan(on.mem.station_set.l_ref_m) and on.mem.late_reference_lap == -1


def test_a_clean_lap_1_still_sets_the_reference_itself() -> None:
    rig = EngineRig(mode="v1")
    rig.laps(2)
    assert rig.mem.late_reference_lap == -1
    assert [r.stored for r in rig.results] == [True, True]


# -- 2. limit stations -------------------------------------------------------------------------------


def _lap(ss: StationSet, idx: int, speed: float) -> None:
    n = 200
    s = np.linspace(0.0, ss.l_ref_m, n, endpoint=False)
    t = s / speed
    assert ss.add_lap(idx, s, t, np.full(n, speed), ss.l_ref_m / speed, ss.l_ref_m, 0.5)


def _limits(ss: StationSet, clear_low: tuple[float, float] | None, steer_low=None) -> int:
    n = 400
    s = np.linspace(0.0, ss.l_ref_m, n, endpoint=False)
    clear = np.full(n, 0.3)
    steer = np.zeros(n)
    if clear_low is not None:
        clear[(s >= clear_low[0]) & (s <= clear_low[1])] = 0.10
    if steer_low is not None:
        steer[(s >= steer_low[0]) & (s <= steer_low[1])] = -0.44
    return ss.note_limits(s, ss.l_ref_m, clear, steer, 0.15, 0.9 * 0.449, 0.5)


def test_achieved_bound_does_not_explore_at_a_low_clearance_station() -> None:
    ss = StationSet()
    ss.set_reference_length(5.0)
    _lap(ss, 1, 0.8)
    assert _limits(ss, (2.0, 2.5)) > 0
    b = ss.v_bound(np.array([1.0, 1.6, 2.2, 2.5, 3.5]), 2, 0.2)
    # far from the corner: best driven + explore; at it and in the 0.5 m lead: no exploration
    assert b[0] == pytest.approx(1.0) and b[4] == pytest.approx(1.0)
    assert b[1] == pytest.approx(0.8) and b[2] == pytest.approx(0.8) and b[3] == pytest.approx(0.8)


def test_saturated_steering_marks_the_station_too() -> None:
    ss = StationSet()
    ss.set_reference_length(5.0)
    _lap(ss, 1, 0.8)
    _limits(ss, None, steer_low=(3.0, 3.4))
    assert ss.v_bound(np.array([3.2]), 2, 0.2)[0] == pytest.approx(0.8)
    assert ss.v_bound(np.array([1.0]), 2, 0.2)[0] == pytest.approx(1.0)


def test_a_later_lap_off_the_limit_releases_the_station() -> None:
    ss = StationSet()
    ss.set_reference_length(5.0)
    _lap(ss, 1, 0.8)
    _limits(ss, (2.0, 2.5))
    assert _limits(ss, None) == 0
    assert ss.v_bound(np.array([2.2]), 3, 0.2)[0] == pytest.approx(1.0)


def test_the_checks_turn_off_at_zero_or_nan() -> None:
    ss = StationSet()
    ss.set_reference_length(5.0)
    _lap(ss, 1, 0.8)
    n = 100
    s = np.linspace(0.0, 5.0, n, endpoint=False)
    assert ss.note_limits(s, 5.0, np.full(n, 0.05), np.full(n, 0.44), 0.0, math.nan, 0.5) == 0


def test_margin_bound_does_not_step_up_at_a_limit_station() -> None:
    ss = StationSet(bound_mode="margin")
    ss.set_reference_length(5.0)
    _lap(ss, 1, 0.8)
    n = ss.margin_bound.size or round(5.0 / 0.1)
    g = np.full(n, 0.5)  # healthy everywhere: every station would step up
    ss.update_margin_bound(1, g, np.zeros(n, dtype=bool), True, 0.5, 1.3, 0.1, 0.15, 1.0)
    _limits(ss, (2.0, 2.5))
    ss.update_margin_bound(2, g, np.zeros(n, dtype=bool), True, 0.5, 1.3, 0.1, 0.15, 1.0)
    b = ss.margin_bound
    grid = np.arange(n) * (5.0 / n)
    at = (grid >= 2.0) & (grid <= 2.5)
    # lap 1 started the bound at its cap and stepped up (0.6); lap 2 stepped up only off the limit
    assert np.allclose(b[at], 0.6) and np.allclose(b[grid < 1.0], 0.7)


def test_limit_stations_survive_save_and_load(tmp_path) -> None:  # type: ignore[no-untyped-def]
    ss = StationSet()
    ss.set_reference_length(5.0)
    _lap(ss, 1, 0.8)
    _limits(ss, (2.0, 2.5))
    ss.save(tmp_path / "s.npz")
    back = StationSet.load(tmp_path / "s.npz")
    assert np.array_equal(back.limit_mask, ss.limit_mask)


def test_the_engine_marks_a_tight_corner_of_lap_1_and_holds_its_speed_there() -> None:
    """A v1 run whose lap 1 passes 0.10 m from a wall over 1 m of the lap: on lap 2 the bound at
    that corner is the speed driven there, not 0.2 m/s more."""
    mem = memory("camera", "v1")
    speed = 0.7
    mem.on_drive(steering_for(LAP_M))
    mem.on_lap_source_status(0.0, "running", 0, 1.0)
    mem.on_planner_status(STATE_DRIVING, 0.3)
    mem.on_wheel_odom(0.0, speed)
    t, k, next_status = 0.0, 0, 1.0
    t_cross = LAP_M / speed
    while t < t_cross + 0.16:
        k += 1
        t = k * DT
        if t >= next_status:
            mem.on_lap_source_status(t, "running", 0, 1.0)
            next_status += 1.0
        mem.on_wheel_odom(t, speed)
        station = (t * speed) % LAP_M
        mem.on_planner_status(STATE_DRIVING, 0.10 if 2.0 <= station <= 3.0 else 0.3)
    r = mem.on_lap_source_event(t, 1, t_cross, None)
    assert r is not None and r.stored and r.clean
    assert mem.status()["limit_stations"] > 0
    ss = mem.station_set
    corner = ss.v_bound(np.array([2.5]), 2, 0.2)[0]
    open_ = ss.v_bound(np.array([4.5]), 2, 0.2)[0]
    assert corner == pytest.approx(speed, abs=0.02)
    assert open_ == pytest.approx(speed + 0.2, abs=0.02)


def test_the_engine_reads_saturated_steering_against_the_vehicle_limit() -> None:
    steer = steering_for(LAP_M)
    # the lap is at 95% lock throughout
    rig = EngineRig(mode="v1", max_steering_rad=steer / 0.95, limit_steering_fraction=0.9)
    rig.mem.on_drive_raw(1.0, -steer)  # the planner's command (/drive_raw) is what is judged
    rig.laps(1)
    assert rig.mem.status()["limit_stations"] == rig.mem.station_set.limit_mask.size
    off = EngineRig(mode="v1", max_steering_rad=steer / 0.5, limit_steering_fraction=0.9)
    off.mem.on_drive_raw(1.0, -steer)
    off.laps(1)
    assert off.mem.status()["limit_stations"] == 0


def test_the_steering_check_is_off_by_default() -> None:
    """Layout 1 (car 2026-12-07) is driven near full lock most of the lap: a lap at 95% lock with
    room to spare marks no limit station unless the steering check is turned on."""
    steer = steering_for(LAP_M)
    rig = EngineRig(mode="v1", max_steering_rad=steer / 0.95)
    rig.mem.on_drive_raw(1.0, -steer)
    rig.laps(2)
    assert rig.mem.status()["limit_stations"] == 0
