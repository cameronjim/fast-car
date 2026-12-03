"""PLAN_PNP2 P4 (K7): the margin-driven speed bound.

D v1's bound is the best speed already driven plus 0.2 m/s. Where the planner, not the bound, is
the active limit the car never reaches the bound, so it stops rising for good (2026-12-02). K7's
bound rises at a station while that station's margins are healthy, whether or not the car reached
it, and backs off only locally.
"""

from __future__ import annotations

import itertools
import math

import numpy as np
import pytest
from external_support import LAP_M, EngineRig
from racer_laps.station_set import StationSet, backward_coast_pass

L = 5.0
N = 50  # 0.10 m stations


def _margin_set() -> StationSet:
    s = StationSet(floor_mps=0.4, bound_mode="margin")
    s.set_reference_length(L)
    full = np.linspace(0.0, L, 51)
    assert s.add_lap(1, full, full / 0.6, np.full(51, 0.6), L / 0.6, L, 0.6)
    return s


def _update(s: StationSet, lap: int, g: np.ndarray, caution=None, stored: bool = True):
    c = np.zeros(N, dtype=bool) if caution is None else caution
    return s.update_margin_bound(lap, g, c, stored, 0.6, 1.3, 0.10, 0.15, 1.0)


def test_a_station_the_car_never_reaches_still_rises_while_its_margins_are_healthy() -> None:
    s = _margin_set()
    healthy = np.full(N, 0.5)
    for lap in range(1, 6):
        _update(s, lap, healthy)
    # the car drove 0.6 every lap; the bound went 0.6 -> 1.1 in five laps
    assert np.allclose(s.margin_bound, 1.1)
    assert s.v_bound(np.array([1.0, 3.0]), 6, 0.2) == pytest.approx([1.1, 1.1])
    for lap in range(6, 12):
        _update(s, lap, healthy)
    assert np.allclose(s.margin_bound, 1.3)  # the ceiling


def test_the_hold_band_holds_and_an_over_used_margin_steps_down() -> None:
    s = _margin_set()
    g = np.full(N, 0.95)
    g[10] = 1.2
    g[30] = 0.5
    step = _update(s, 1, g)
    b = s.margin_bound
    assert b[30] == pytest.approx(0.7) and b[20] == pytest.approx(0.6)
    assert b[10] == pytest.approx(0.45)  # 0.6 - 0.15
    assert step is not None and step.up == 1 and step.down == 1 and step.hold == N - 2


def test_a_caution_lowers_only_its_window_and_recovers_after_clean_passes() -> None:
    s = _margin_set()
    healthy = np.full(N, 0.5)
    for lap in range(1, 4):
        _update(s, lap, healthy)  # 0.9 everywhere
    caution = s.stations_before(3.0, 1.0)  # a brake at 3.0 m: 2.0 to 3.0 m
    assert caution.sum() == 11
    _update(s, 4, healthy, caution)
    b = s.margin_bound
    assert np.allclose(b[caution], 0.75)
    far = np.arange(N) < 10
    assert np.allclose(b[far], 1.0)  # away from it the bound kept rising
    # the stations just before the window come down only as far as coasting needs
    assert b[19] <= math.sqrt(0.75**2 + 2 * 1.0 * 0.1) + 1e-9
    seen = [float(b[25])]
    for lap in range(5, 9):
        _update(s, lap, healthy)
        seen.append(float(s.margin_bound[25]))
    assert all(b2 > b1 for b1, b2 in itertools.pairwise(seen))  # rises every pass
    assert seen[2] == pytest.approx(0.85)  # halved step (0.05) for 3 laps after the step down
    assert seen[-1] >= 0.9  # back to where it was


def test_a_lap_that_was_not_stored_only_steps_down() -> None:
    s = _margin_set()
    healthy = np.full(N, 0.5)
    assert _update(s, 1, healthy, stored=False) is None  # nothing to move before a stored lap
    _update(s, 1, np.full(N, math.nan))  # the first stored lap starts it at its cap (0.6)
    caution = s.stations_before(1.0, 1.0)
    _update(s, 2, healthy, caution, stored=False)
    b = s.margin_bound
    assert np.allclose(b[caution], 0.45)
    assert np.allclose(b[~caution & (np.arange(N) > 25)], 0.6)  # no step up


def test_no_data_holds() -> None:
    s = _margin_set()
    g = np.full(N, math.nan)
    step = _update(s, 1, g)
    assert np.allclose(s.margin_bound, 0.6) and step is not None and step.no_data == N


def test_the_backward_pass_removes_any_step_down_that_needs_more_than_a_coast() -> None:
    b = np.full(N, 1.3)
    b[30] = 0.5
    out = backward_coast_pass(b, 0.1, 1.0)
    for i in range(N):
        nxt = out[(i + 1) % N]
        assert out[i] ** 2 <= nxt**2 + 2 * 1.0 * 0.1 + 1e-9
    assert out[30] == 0.5 and out[29] == pytest.approx(math.sqrt(0.25 + 0.2))
    assert out[31] == 1.3  # only the approach is lowered, not the exit
    # periodic: a dip at station 0 lowers the end of the loop
    b = np.full(N, 1.3)
    b[0] = 0.5
    out = backward_coast_pass(b, 0.1, 1.0)
    assert out[N - 1] == pytest.approx(math.sqrt(0.25 + 0.2))


def test_the_margin_score_takes_the_worst_usage_in_half_a_metre() -> None:
    s = _margin_set()
    st = np.linspace(0.0, L, 101)[:-1]
    clear = np.full(100, 0.3)
    clear[40] = 0.1  # at 2.0 m: 0.15 / 0.1 = 1.5
    g = s.margin_score(st, L, clear, np.full(100, 0.6), np.zeros(100), 0.33, 0.15, 2.0)
    assert g[20] == pytest.approx(1.5)
    assert g[18] == pytest.approx(1.5) and g[22] == pytest.approx(1.5)  # within 0.25 m
    assert g[17] == pytest.approx(0.5) and g[23] == pytest.approx(0.5)
    # lateral: v^2 tan(delta) / wheelbase against a_lat
    g = s.margin_score(
        st, L, clear * 0 + 1.0, np.full(100, 1.0), np.full(100, 0.3), 0.33, 0.15, 2.0
    )
    assert g[5] == pytest.approx(math.tan(0.3) / 0.33 / 2.0)


def test_achieved_mode_is_unchanged() -> None:
    s = StationSet(floor_mps=0.4)
    s.set_reference_length(L)
    full = np.linspace(0.0, L, 51)
    s.add_lap(1, full, full / 0.6, np.full(51, 0.6), L / 0.6, L, 0.6)
    assert _update(s, 1, np.full(N, 0.5)) is None
    assert s.v_bound(np.array([1.0]), 2, 0.2) == pytest.approx([0.8])


def test_save_and_load_keep_the_margin_bound_and_read_format_1(tmp_path) -> None:
    s = _margin_set()
    _update(s, 1, np.full(N, 0.5))
    s.save(tmp_path / "m.npz")
    back = StationSet.load(tmp_path / "m.npz")
    assert back.bound_mode == "margin" and np.allclose(back.margin_bound, 0.7)
    # a format 1 file (before P4) loads as `achieved`
    a = StationSet(floor_mps=0.4)
    a.set_reference_length(L)
    a.save(tmp_path / "a.npz")
    with np.load(tmp_path / "a.npz") as z:
        old = {k: z[k] for k in z.files if not k.startswith(("bound_mode", "margin_"))}
    old["format_version"] = np.array([1.0])
    np.savez(tmp_path / "old.npz", **old)
    assert StationSet.load(tmp_path / "old.npz").bound_mode == "achieved"


def test_a_reset_drops_the_margin_bound() -> None:
    s = _margin_set()
    _update(s, 1, np.full(N, 0.5))
    s.clear_laps()
    assert s.margin_bound.size == 0


def test_the_engine_raises_the_bound_where_the_planner_is_the_limit() -> None:
    # the planner holds the car at 0.6 m/s every lap: achieved stops at 0.6 + 0.2, K7 climbs
    k6 = EngineRig(mode="v1", speed=0.6)
    k7 = EngineRig(mode="v1", speed=0.6, bound_mode="margin")
    for rig in (k6, k7):
        for i in range(6):
            rig.event(LAP_M / 0.6 * (i + 1), i + 1)
    s = np.array([1.0, 2.5, 4.0])
    b6 = k6.mem.station_set.v_bound(s, 7, k6.mem.cfg.explore_dv_mps)
    b7 = k7.mem.station_set.v_bound(s, 7, k7.mem.cfg.explore_dv_mps)
    assert np.allclose(b6, 0.8, atol=0.02)
    assert np.all(b7 >= 0.95)  # 0.5 lap-1 cap + 0.1 per stored lap, to the 1.0 ceiling
    st = k7.mem.status()
    assert st["bound_mode"] == "margin" and len(st["margin_steps"]) == 6
    assert st["margin_bound_max"] == pytest.approx(1.0)


def test_a_doubtful_closure_moves_nothing() -> None:
    k7 = EngineRig(mode="v1", speed=0.6, bound_mode="margin")
    k7.event(LAP_M / 0.6, 1)
    before = k7.mem.station_set.margin_bound
    k7.event(2 * LAP_M / 0.6, 2, anchor="odometry")  # placed by odometry: doubtful
    assert k7.results[-1].missed_gate
    assert np.array_equal(k7.mem.station_set.margin_bound, before)
