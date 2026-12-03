"""PLAN_PNP2 P6 (K8): the value Q(s, v) updated every lap.

K6 froze Q after the first stored lap. K8 builds Q from the newest `value_laps` stored laps, and
publishes `v_lap_mps`, the fastest any of those laps drove at each station, so the planner can
charge a rollout that ends in a state no stored lap reached.
"""

from __future__ import annotations

import numpy as np
import pytest
from racer_laps.station_set import StationSet

L = 5.0


def _lap(s: StationSet, index: int, speed: float, slow_at: tuple[float, float] | None = None):
    st = np.linspace(0.0, L, 101)
    v = np.full(st.shape, speed)
    if slow_at is not None:
        v[(st >= slow_at[0]) & (st <= slow_at[1])] = speed * 0.5
    dt = np.diff(st) / v[:-1]
    t = np.concatenate([[0.0], np.cumsum(dt)])
    assert s.add_lap(index, st, t, v, float(t[-1]), L, speed)
    return float(t[-1])


def _set(**kw) -> StationSet:
    s = StationSet(**kw)
    s.set_reference_length(L)
    return s


def test_q_comes_from_the_newest_value_laps_and_follows_the_car() -> None:
    s = _set(value_profile_mode="update", value_laps=3)
    t1 = _lap(s, 1, 2.0)  # the fastest lap of the run comes first
    for k, v in ((2, 0.8), (3, 0.9), (4, 1.0)):
        _lap(s, k, v)
    assert s.value_lap_indices == [2, 3, 4]
    # Q(0) is the best of the value laps (lap 4), not lap 1 (which left the window)
    assert s.cost_to_go(0.0)[0] == pytest.approx(L / 1.0, rel=1e-3)
    assert s.cost_to_go(0.0)[0] > t1
    every = _set(value_profile_mode="update")  # value_laps 0: as registered
    _lap(every, 1, 2.0)
    _lap(every, 2, 0.8)
    assert every.value_lap_indices == [1, 2]
    assert every.cost_to_go(0.0)[0] == pytest.approx(t1, rel=1e-3)
    frozen = _set(value_profile_mode="freeze_after_first_clean_lap", value_laps=3)
    _lap(frozen, 1, 0.8)
    _lap(frozen, 2, 1.0)
    assert frozen.value_lap_indices == [1]


def test_q_is_monotone_in_station_whatever_the_laps() -> None:
    s = _set(value_profile_mode="update", value_laps=3)
    _lap(s, 1, 0.9, slow_at=(1.0, 2.0))
    _lap(s, 2, 1.1, slow_at=(3.0, 4.0))
    _lap(s, 3, 1.0)
    q = s.cost_to_go(np.linspace(0.0, 2.0 * L, 401))
    assert np.all(np.diff(q) <= 1e-9)


def test_v_lap_is_the_fastest_value_lap_at_each_station() -> None:
    s = _set(value_profile_mode="update", value_laps=2)
    assert np.isnan(s.v_lap_at(1.0)[0])
    _lap(s, 1, 1.5)  # leaves the window
    _lap(s, 2, 1.0, slow_at=(1.0, 2.0))
    _lap(s, 3, 0.8)
    v = s.v_lap_at(np.array([0.5, 1.5, 3.0, L + 0.5]))
    assert v == pytest.approx([1.0, 0.8, 1.0, 1.0], abs=1e-6)
    s.remove_lap(3)
    s.remove_lap(2)
    s.remove_lap(1)
    assert np.isnan(s.v_lap_at(1.0)[0]) and s.value_lap_indices == []


def test_value_laps_is_never_negative() -> None:
    with pytest.raises(ValueError, match="value_laps"):
        StationSet(value_laps=-1)


def test_the_engine_publishes_v_lap_and_the_value_age_only_when_asked() -> None:
    from external_support import LAP_M, EngineRig

    k8 = EngineRig(
        mode="v1", speed=0.6, value_profile_mode="update", value_laps=3, value_end_speed=True
    )
    k7 = EngineRig(mode="v1", speed=0.6, value_profile_mode="freeze_after_first_clean_lap")
    for rig in (k8, k7):
        for i in range(5):
            rig.event(LAP_M / 0.6 * (i + 1), i + 1)
        rig.drive_until(rig.t + 0.5)
    g8 = k8.mem.guidance()
    assert g8.s_m.shape[0] >= 2 and g8.v_lap_mps.shape == g8.s_m.shape
    assert g8.v_lap_mps == pytest.approx(np.full(g8.s_m.shape, 0.6), abs=0.02)
    st = k8.mem.status()
    assert st["value_laps_used"] == [3, 4, 5] and st["value_age_laps"] == 1
    assert st["value_profile_mode"] == "update"
    g7 = k7.mem.guidance()
    assert g7.s_m.shape[0] >= 2 and g7.v_lap_mps.shape == (0,)
    st7 = k7.mem.status()
    assert st7["value_laps_used"] == [1] and st7["value_age_laps"] == 5
