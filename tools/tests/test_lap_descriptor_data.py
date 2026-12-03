"""Tests for tools/lap_descriptor_data.py: the place labels of the learned lap descriptor's data
(PLAN_PNP2 P10). The bag reading is lap_replay's (tested there)."""

from __future__ import annotations

import lap_descriptor_data as ldd
import numpy as np
import pytest


def test_base_lap_length_ignores_intervals_of_several_laps() -> None:
    assert ldd.base_lap_length(np.array([5.2, 10.4, 5.3, 20.6, 5.1])) == pytest.approx(5.2)


def test_station_labels_split_a_missed_crossing_by_odometry_and_drop_a_stop() -> None:
    # crossings at d = 0, 5, 15 (two laps: one missed), 27 (a 12 m "lap": a stop, dropped)
    t = np.linspace(0.0, 27.0, 271)
    d = t.copy()  # 1 m/s
    lap, st, lengths = ldd.station_labels(t, d, [0.0, 5.0, 15.0, 27.0], [0.0, 5.0, 15.0, 27.0])
    assert lengths.tolist() == [5.0, 5.0, 5.0]
    i = np.searchsorted(t, 7.0)
    assert lap[i] == 1 and st[i] == pytest.approx(2.0)
    i = np.searchsorted(t, 12.0)
    assert lap[i] == 2 and st[i] == pytest.approx(2.0)
    assert (lap[t >= 15.0] == -1).all() and np.isnan(st[t >= 15.0]).all()
    assert (st[lap >= 0] >= 0).all() and (st[lap >= 0] < 5.0).all()


def test_station_labels_need_two_crossings() -> None:
    lap, st, lengths = ldd.station_labels(np.arange(3.0), np.arange(3.0), [1.0], [1.0])
    assert (lap == -1).all() and np.isnan(st).all() and len(lengths) == 0


def test_live_runs_start_at_the_reference_capture_and_skip_odometry_anchors() -> None:
    events = [
        (10.0, {"lap": 1, "crossing_time_s": 10.0, "lap_time_s": 6.0}),
        (16.0, {"lap": 2, "crossing_time_s": 16.0, "lap_time_s": 6.0}),
        (22.0, {"lap": 3, "crossing_time_s": 22.0, "lap_time_s": 6.0, "anchor": "odometry"}),
        (30.0, {"lap": 1, "crossing_time_s": 30.0, "lap_time_s": 5.0}),
        (31.0, {"lap": "bad"}),
        (36.0, {"lap": 2, "crossing_time_s": 36.0, "lap_time_s": 6.0}),
    ]
    assert ldd.live_runs(events) == [[4.0, 10.0, 16.0], [25.0, 30.0, 36.0]]


def test_live_runs_drop_a_run_with_no_lap_after_its_start() -> None:
    assert ldd.live_runs([(5.0, {"lap": 3, "crossing_time_s": 5.0, "lap_time_s": 5.0})]) == []


def test_run_direction_is_the_sign_of_the_mean_steering() -> None:
    t = np.arange(10.0)
    assert ldd.run_direction(t, np.full(10, 0.2), 0.0, 10.0) == 1
    assert ldd.run_direction(t, np.full(10, -0.2), 0.0, 10.0) == -1
    assert ldd.run_direction(t, np.full(10, 0.2), 20.0, 30.0) == 0
