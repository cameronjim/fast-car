"""Lap 1 by the first metres of driving (2026-12-27): the aim of the car at the start must not
matter. A synthetic loop: every place has its own random view, neighbouring places look alike."""

from __future__ import annotations

import numpy as np
import pytest
from racer_perception.lap_counter import LapConfig, LapCounter, unit_signature

LOOP_M = 20.0
CELL_M = 0.5
RNG = np.random.default_rng(5)
CELLS = RNG.normal(size=(round(LOOP_M / CELL_M), 200))
ELSEWHERE = RNG.normal(size=200)


def place(x_m: float) -> np.ndarray:
    k, f = divmod(x_m / CELL_M, 1.0)
    n = len(CELLS)
    v = unit_signature((1 - f) * CELLS[int(k) % n] + f * CELLS[(int(k) + 1) % n])
    assert v is not None
    return v


def drive(cfg, laps, speed=1.0, dx=0.03, start_view=None, view=place):
    """Events with the path at which each was published. The first frame is `start_view`."""
    c = LapCounter(cfg)
    c.reset(capture_next_frame=True)
    c.update_odom(0.0, 0.0, 0.0)
    c.update_signature(0.0, place(0.0) if start_view is None else start_view)
    out, x, t = [], 0.0, 0.0
    while x < laps * LOOP_M:
        x += dx
        t += dx / speed
        c.update_odom(t, speed, x)
        e = c.update_signature(t, view(x))
        if e is not None:
            out.append((e, x))
    return c, out


def cfg(**kw) -> LapConfig:
    return LapConfig(driving_reference=True, **{"start_stretch": True, **kw})


MISAIMED = unit_signature(ELSEWHERE)


def test_a_misaimed_start_counts_nothing_without_the_stretch_and_every_lap_with_it():
    _, without = drive(cfg(start_stretch=False), 3.6, start_view=MISAIMED)
    assert without == []
    _, with_it = drive(cfg(), 3.6, start_view=MISAIMED)
    assert [e.lap for e, _ in with_it] == [1, 2, 3]
    assert not any(e.missed for e, _ in with_it)
    for e, _ in with_it:
        assert e.distance_m == pytest.approx(LOOP_M, abs=0.2)


def test_lap_1_is_stamped_at_the_start_line_and_reported_a_stretch_later():
    c, events = drive(cfg(), 1.3, start_view=MISAIMED, speed=0.8)
    ((e, at),) = events
    assert e.crossing_time_s == pytest.approx(LOOP_M / 0.8, abs=0.3)
    assert c.cfg.stretch_end_m < at - LOOP_M < c.cfg.stretch_end_m + 0.8


def test_a_well_aimed_start_is_counted_exactly_as_before():
    _, old = drive(cfg(start_stretch=False), 4.6)
    _, new = drive(cfg(), 4.6)
    assert len(old) == 4
    assert [(e.to_dict(), x) for e, x in new] == [(e.to_dict(), x) for e, x in old]


def test_a_track_that_never_repeats_counts_nothing():
    far = RNG.normal(size=(400, 200))

    def view(x):
        k, f = divmod(x / CELL_M, 1.0)
        return unit_signature((1 - f) * far[int(k)] + f * far[int(k) + 1])

    _, events = drive(cfg(), 5.0, start_view=MISAIMED, view=view)
    assert events == []


def test_a_repeat_shorter_than_the_shortest_lap_is_not_a_lap():
    _, events = drive(cfg(), 0.38, start_view=MISAIMED, view=lambda x: place(x % 2.8))
    assert events == []


def test_slow_frames_and_a_camera_gap_still_count():
    seen = {}

    def view(x):  # the view freezes for 0.4 m, well after the stretch was kept
        if 8.0 < x < 8.4:
            return seen["v"]
        seen["v"] = place(x)
        return seen["v"]

    _, events = drive(cfg(), 2.4, start_view=MISAIMED, dx=0.13, view=view)
    assert [e.lap for e, _ in events] == [1, 2]


def test_reset_forgets_the_stretch():
    c, events = drive(cfg(), 0.6, start_view=MISAIMED)
    assert events == [] and c.status()["stretch_similarity"] is not None
    c.reset()
    assert c.status()["stretch_similarity"] is None
    assert c._stretch == [] and not c._recent


@pytest.mark.parametrize(
    "kw",
    [
        {"driving_reference": False, "start_stretch": True},
        {"driving_reference": True, "start_stretch": True, "stretch_begin_m": 2.3},
        {"driving_reference": True, "start_stretch": True, "stretch_threshold": 0.0},
    ],
)
def test_bad_stretch_settings_are_refused(kw):
    with pytest.raises(ValueError, match="stretch"):
        LapConfig(**kw).validate()
