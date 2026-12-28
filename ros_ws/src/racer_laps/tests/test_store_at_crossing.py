"""PLAN_PNP2 P1: lap memory stores every clean lap when the lap event arrives late.

On 2026-12-02 the camera counter (P5 window rule) published each crossing 1.0 to 1.8 s after the
line, stamped at the line. The recorder was cut at the arrival while the gate measured the next
lap from the crossing, so every lap from lap 3 or 4 covered 70 to 78 percent of the lap, failed the
80 percent coverage rule and was dropped without a word: 3 of 20 laps stored clockwise, 2 of 20
counter-clockwise. These tests fail on the pre-P1 engine.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from external_support import LAP_M, EngineRig
from racer_laps.external_gate import HISTORY_S, ExternalConfig
from racer_laps.station_set import (
    MIN_COVERAGE,
    REASON_LOW_COVERAGE,
    REASON_NO_REFERENCE,
    REASON_STORED,
    StationSet,
    resample_station_lap,
    resample_station_lap_reason,
)

#: The P5 window closes at 1.25 lap lengths: at 1 m/s on a 5.2 m lap, 1.3 s after the line.
LATE_S = 0.25 * LAP_M


@pytest.mark.parametrize("latency_s", [0.16, 1.0, LATE_S, 1.8])
def test_every_clean_lap_is_stored_whatever_the_event_latency(latency_s: float) -> None:
    rig = EngineRig(mode="v1")
    for i in range(8):
        rig.event(LAP_M * (i + 1), i + 1, latency_s=latency_s)
    assert len(rig.results) == 8 and all(r.clean for r in rig.results)
    assert [r.stored for r in rig.results] == [True] * 8
    assert all(r.store_reason == REASON_STORED for r in rig.results)
    assert all(r.coverage >= 0.98 for r in rig.results[1:])
    status = rig.mem.status()
    assert status["safe_set_laps"] == 8 and status["laps_stored"] == 8
    assert status["laps_clean"] == 8 and status["not_stored"] == []


def test_the_next_lap_starts_at_the_crossing_not_at_the_arrival() -> None:
    rig = EngineRig(mode="v1")
    rig.event(LAP_M, 1, latency_s=LATE_S)
    rig.event(2 * LAP_M, 2, latency_s=LATE_S)
    lap2 = rig.mem.records[-1]
    assert lap2.station_m.min() < 0.05  # it begins at the line
    assert lap2.station_m.max() <= LAP_M + 0.05  # and nothing after the next line is in it
    assert lap2.t_s.min() >= LAP_M - 1e-9 and lap2.t_s.max() <= 2 * LAP_M + 1e-9


def test_a_clean_lap_that_is_not_stored_says_why() -> None:
    station = StationSet()
    assert not station.add_lap(
        1, np.linspace(0, 5, 50), np.linspace(0, 5, 50), np.ones(50), 5.0, 5.0, 0.5
    )
    assert station.last_add_reason == REASON_NO_REFERENCE
    station.set_reference_length(5.0)
    short = np.linspace(1.5, 5.0, 40)  # the first 1.5 m missing: 70 percent
    assert not station.add_lap(2, short, short, np.ones(40), 5.0, 5.0, 0.5)
    assert station.last_add_reason == REASON_LOW_COVERAGE
    assert (
        station.last_coverage == pytest.approx(0.7, abs=0.01)
        and station.last_coverage < MIN_COVERAGE
    )
    full = np.linspace(0.0, 5.0, 50)
    assert station.add_lap(3, full, full, np.ones(50), 5.0, 5.0, 0.5)
    assert station.last_add_reason == REASON_STORED


def _rolling_launch(v0: float = 0.43, v_end: float = 0.85, n: int = 60):
    """Lap 1 of the 2026-12-02 ccw run: the car already rolling at 0.43 m/s, ending at 0.85."""
    v = np.concatenate([np.linspace(v0, v_end, n // 3), np.full(n - n // 3, v_end)])
    t = np.cumsum(np.full(n, 0.1))
    t -= t[0]
    s = np.concatenate([[0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) * 0.1)])
    return s, t, v


def test_a_rolling_launch_leaves_no_slow_patch_at_the_line_on_lap_1() -> None:
    s, t, v = _rolling_launch()
    length, lap_t = float(s[-1]), float(t[-1])
    old = resample_station_lap(s, t, v, lap_t, length, length, 50)
    assert old is not None and old[0][0] == pytest.approx(0.43, abs=0.01)  # the pre-P1 dip
    new = resample_station_lap(s, t, v, lap_t, length, length, 50, launch=True)
    assert new is not None and new[0].min() >= 0.85 - 1e-9


def test_the_launch_patch_does_not_touch_a_later_lap_that_starts_at_speed() -> None:
    s, t, _ = _rolling_launch()
    v = np.full(s.shape, 0.9)
    v[-10:] = 0.6  # slower at the end than at the start
    res, why = resample_station_lap_reason(
        s, t, v, float(t[-1]), float(s[-1]), float(s[-1]), 50, True
    )
    assert why == REASON_STORED and res is not None
    assert math.isclose(float(res[0][0]), 0.9)


def test_the_engine_applies_the_launch_patch_to_lap_1_only() -> None:
    # rolling at 0.6 then 1.0 m/s: over half the end speed, so the pre-P1 one-sample test missed it
    rig = EngineRig(mode="v1", speed=0.6)
    rig.drive_until(0.5)
    rig.speed = 1.0
    t_cross = 0.5 + (LAP_M - 0.5 * 0.6) / 1.0
    rig.event(t_cross, 1, latency_s=LATE_S)
    bound = rig.mem.station_set.v_bound(0.05, 2, 0.0)
    assert bound >= 0.99  # lap 1's start speed (0.6) is not the profile at the line


#: The track of 2026-12-27: 19.8 m, 26.5 s a lap, window rule events 6.4 to 6.7 s late.
LONG_LAP_M, LONG_SPEED = 19.8, 0.75


def _long_track(latency_s: float, max_event_latency_s: float, laps: int = 8) -> EngineRig:
    rig = EngineRig(
        lap_m=LONG_LAP_M,
        speed=LONG_SPEED,
        mode="v1",
        ext=ExternalConfig(
            max_event_latency_s=max_event_latency_s, length_ratio_min=0.75, length_ratio_max=1.5
        ),
    )
    for i in range(laps):
        rig.event(LONG_LAP_M / LONG_SPEED * (i + 1), i + 1, latency_s=latency_s)
    return rig


def test_the_registered_latency_rejects_every_window_rule_lap_of_a_20_m_track() -> None:
    rig = _long_track(6.6, ExternalConfig().max_event_latency_s)
    assert rig.results == []
    status = rig.mem.status()
    assert status["rejected_events"]["latency"] == 8 and status["laps_stored"] == 0


@pytest.mark.parametrize("latency_s", [6.4, 6.72, 9.0])
def test_a_10_s_latency_stores_every_lap_of_a_20_m_track_and_the_cap_rises(
    latency_s: float,
) -> None:
    rig = _long_track(latency_s, 10.0)
    assert len(rig.results) == 8 and all(r.clean and r.stored for r in rig.results)
    assert all(r.coverage >= 0.98 for r in rig.results[1:])
    assert all(r.length_m == pytest.approx(LONG_LAP_M, abs=0.02) for r in rig.results)
    status = rig.mem.status()
    assert status["rejected_events"]["latency"] == 0 and status["laps_stored"] == 8
    assert max(rig.caps[-50:]) > rig.caps[0]  # the point of it: the car may go faster


def test_the_raised_latency_stays_inside_the_odometry_history() -> None:
    assert 10.0 < HISTORY_S
    rig = _long_track(10.5, 10.0, laps=3)
    assert rig.results == [] and rig.mem.status()["rejected_events"]["latency"] == 3
