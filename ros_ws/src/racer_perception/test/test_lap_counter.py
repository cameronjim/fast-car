"""L1 tests for racer_perception.lap_counter (no ROS, no OpenCV, numpy only).

Synthetic "driving": a looping panorama (a smooth random texture that wraps around) and a camera
that slides along it. A frame at position p is the 64-pixel-wide window of the panorama starting
at p, so frames one lap apart (p differs by the panorama length) are identical and frames a few
pixels apart are similar, the way two views a few centimetres apart are.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest
from racer_perception.lap_counter import (
    STATE_RUNNING,
    STATE_WAITING,
    LapConfig,
    LapCounter,
    blur3,
    make_signature,
    resize_area,
    unit_signature,
)

VIEW_W, VIEW_H = 64, 48
LOOP_PX = 400  # panorama length: one lap is 400 px of camera travel
FPS = 15.0
PX_PER_FRAME = 4  # 60 px/s: a lap takes 400 / 60 = 6.67 s
LAP_S = LOOP_PX / PX_PER_FRAME / FPS


def make_world(seed: int = 0, length: int = LOOP_PX) -> np.ndarray:
    """Wrap-around texture, correlated over about 12 px horizontally and 6 px vertically."""
    rng = np.random.default_rng(seed)
    w = rng.normal(size=(VIEW_H, length)).astype(np.float32)
    kx = np.ones(13, dtype=np.float32) / 13
    ky = np.ones(7, dtype=np.float32) / 7
    wide = np.concatenate([w, w, w], axis=1)
    wide = np.apply_along_axis(lambda r: np.convolve(r, kx, mode="same"), 1, wide)
    wide = np.apply_along_axis(lambda c: np.convolve(c, ky, mode="same"), 0, wide)
    out = wide[:, length : 2 * length]
    out = (out - out.min()) / (out.max() - out.min())
    return (out * 200.0 + 20.0).astype(np.float32)


def view(world: np.ndarray, pos: float, width: int = VIEW_W) -> np.ndarray:
    cols = (round(pos) + np.arange(width)) % world.shape[1]
    return world[:, cols]


def fast_cfg(**kw) -> LapConfig:
    base = {"min_lap_time_s": 3.0, "min_lap_distance_m": 1.0, "start_speed_mps": 0.3}
    base.update(kw)
    return LapConfig(**base)


class Drive:
    """Feeds a LapCounter the way the node does: odometry at 50 Hz, frames at 15 Hz."""

    def __init__(self, counter: LapCounter, world=None, speed_mps: float = 1.0, seed: int = 1):
        self.c = counter
        self.world = make_world() if world is None else world
        self.speed = speed_mps
        self.t = 0.0
        self.pos = 0.0
        self.x = 0.0
        self.rng = np.random.default_rng(seed)
        self.events = []
        self.sims: list[float] = []

    def step(self, dt: float = 1.0 / FPS, moving: bool = True, frame=None):
        """Advance dt seconds: 50 Hz odometry for the interval, then one frame."""
        speed = self.speed if moving else 0.0
        n = max(round(dt * 50), 1)
        for _ in range(n):
            self.t += dt / n
            self.x += speed * dt / n
            self.c.update_odom(self.t, speed, self.x)
        if moving:
            self.pos += PX_PER_FRAME * dt * FPS
        img = view(self.world, self.pos) if frame is None else frame
        event = self.c.update_frame(self.t, img)
        if self.c.similarity is not None:
            self.sims.append(self.c.similarity)
        if event is not None:
            self.events.append(event)
        return event

    def run_laps(self, laps: float, **kw):
        frames = round(laps * LOOP_PX / PX_PER_FRAME)
        for _ in range(frames):
            self.step(**kw)
        return self.events


# --------------------------------------------------------------------------- image maths


def test_resize_area_integer_ratio_is_the_block_mean():
    a = np.arange(8 * 12, dtype=np.float32).reshape(8, 12)
    out = resize_area(a, 3, 2)
    assert out.shape == (2, 3)
    assert out[0, 0] == pytest.approx(a[0:4, 0:4].mean())
    assert out[1, 2] == pytest.approx(a[4:8, 8:12].mean())


def test_resize_area_non_integer_ratio_keeps_shape_and_mean_of_constant():
    out = resize_area(np.full((180, 320), 77, dtype=np.uint8), 64, 48)
    assert out.shape == (48, 64)
    assert np.allclose(out, 77.0)


def test_resize_area_same_size_is_identity_and_smaller_source_is_sampled():
    a = np.arange(6 * 8, dtype=np.float32).reshape(6, 8)
    assert np.array_equal(resize_area(a, 8, 6), a)
    up = resize_area(a, 16, 12)  # source smaller than the target in both directions
    assert up.shape == (12, 16)
    assert up[0, 0] == a[0, 0] and up[-1, -1] == a[-1, -1]


def test_resize_area_rejects_colour_input():
    with pytest.raises(ValueError, match="2-D"):
        resize_area(np.zeros((4, 4, 3)), 2, 2)


def test_blur3_keeps_a_constant_and_spreads_an_impulse():
    assert np.allclose(blur3(np.full((5, 6), 3.0, dtype=np.float32)), 3.0)
    a = np.zeros((5, 5), dtype=np.float32)
    a[2, 2] = 16.0
    b = blur3(a)
    assert b[2, 2] == pytest.approx(4.0)
    assert b[2, 1] == pytest.approx(2.0)
    assert b[1, 1] == pytest.approx(1.0)
    assert b.sum() == pytest.approx(16.0)


def test_unit_signature_is_zero_mean_unit_norm_and_flat_is_none():
    sig = unit_signature(np.random.default_rng(0).normal(size=(10, 10)).astype(np.float32))
    assert float(sig.mean()) == pytest.approx(0.0, abs=1e-6)
    assert float(np.linalg.norm(sig)) == pytest.approx(1.0, abs=1e-6)
    assert unit_signature(np.full((10, 10), 5.0, dtype=np.float32)) is None
    low = np.random.default_rng(0).normal(scale=0.5, size=(10, 10)).astype(np.float32)
    assert unit_signature(low, min_std=2.0) is None
    assert unit_signature(low, min_std=0.0) is not None
    bad = np.full((4, 4), np.nan, dtype=np.float32)
    assert unit_signature(bad) is None


def test_identical_frames_have_similarity_one_and_brightness_does_not_matter():
    cfg = LapConfig()
    w = make_world()
    a = make_signature(view(w, 10), cfg)
    assert float(a @ a) == pytest.approx(1.0, abs=1e-5)
    brighter = make_signature(view(w, 10) * 0.5 + 40.0, cfg)  # gain and offset
    assert float(a @ brighter) == pytest.approx(1.0, abs=1e-4)
    inverted = make_signature(255.0 - view(w, 10), cfg)
    assert float(a @ inverted) == pytest.approx(-1.0, abs=1e-4)


def test_blur_off_compares_the_raw_thumbnail():
    w = make_world()
    raw = make_signature(view(w, 0), LapConfig(blur=False))
    blurred = make_signature(view(w, 0), LapConfig(blur=True))
    assert float(raw @ raw) == pytest.approx(1.0, abs=1e-5)
    assert float(raw @ blurred) < 0.999  # a different vector: the blur did something


def test_similarity_falls_with_distance_and_unrelated_scenes_are_near_zero():
    cfg = LapConfig()
    w = make_world()
    ref = make_signature(view(w, 0), cfg)
    sims = [float(ref @ make_signature(view(w, d), cfg)) for d in (0, 2, 6, 12, 24, 48)]
    assert sims == sorted(sims, reverse=True)
    assert sims[1] > 0.8 > sims[3]
    other = make_signature(view(make_world(seed=99), 0), cfg)
    assert abs(float(ref @ other)) < 0.35


# --------------------------------------------------------------------------- config


@pytest.mark.parametrize(
    "kwargs",
    [
        {"similarity_threshold": 0.5, "rearm_threshold": 0.6},
        {"similarity_threshold": 0.5, "rearm_threshold": 0.5},
        {"similarity_threshold": 1.5},
        {"rearm_threshold": 0.0},
        {"min_lap_time_s": -1.0},
        {"min_lap_distance_m": -0.1},
        {"peak_window_max_s": 0.0},
        {"thumb_width_px": 2},
        {"thumb_height_px": 3},
        {"min_reference_std": -1.0},
        {"similarity_threshold": float("nan")},
        {"min_lap_time_s": float("inf")},
    ],
)
def test_bad_config_is_refused(kwargs):
    with pytest.raises(ValueError):
        LapCounter(LapConfig(**kwargs))


def test_field_names_list_every_tunable():
    names = LapConfig.field_names()
    assert "similarity_threshold" in names and "min_lap_distance_m" in names
    assert len(names) == len(set(names))


# --------------------------------------------------------------------------- starting


def test_waits_for_the_car_to_move_then_takes_the_next_frame_as_the_reference():
    c = LapCounter(fast_cfg())
    d = Drive(c)
    for _ in range(10):
        d.step(moving=False)
    assert c.state == STATE_WAITING and c.similarity is None
    c.update_odom(d.t, 0.29, d.x)  # just under the speed threshold
    d.step(moving=False)
    assert c.state == STATE_WAITING
    c.update_odom(d.t, 0.3, d.x)
    d.step()
    assert c.state == STATE_RUNNING and c.start_time_s == pytest.approx(d.t)
    assert c.similarity == 1.0


def test_start_speed_zero_starts_on_the_first_frame_without_odometry():
    c = LapCounter(LapConfig(start_speed_mps=0.0))
    c.update_frame(0.0, view(make_world(), 0))
    assert c.state == STATE_RUNNING


def test_blank_frame_is_never_a_reference():
    c = LapCounter(LapConfig(start_speed_mps=0.0))
    c.update_frame(0.0, np.zeros((48, 64), dtype=np.uint8))
    assert c.state == STATE_WAITING
    c.update_frame(0.1, np.full((48, 64), 3, dtype=np.uint8))
    assert c.state == STATE_WAITING
    c.update_frame(0.2, view(make_world(), 0))
    assert c.state == STATE_RUNNING


def test_non_finite_time_is_ignored():
    c = LapCounter(LapConfig(start_speed_mps=0.0))
    assert c.update_frame(float("nan"), view(make_world(), 0)) is None
    assert c.state == STATE_WAITING


# --------------------------------------------------------------------------- lap detection


def test_identical_frame_returning_counts_a_lap_with_the_right_time_and_distance():
    d = start_driving()
    d.run_laps(3.2)
    assert [e.lap for e in d.events] == [1, 2, 3]
    for e in d.events:
        assert e.lap_time_s == pytest.approx(LAP_S, abs=2.0 / FPS)
        assert e.peak_similarity > 0.97
        assert e.distance_m == pytest.approx(LAP_S * 1.0, abs=0.15)
    assert d.c.laps == 3
    assert d.c.best_lap_s == min(e.lap_time_s for e in d.events)
    assert d.c.last_lap_s == d.events[-1].lap_time_s
    assert d.events[-1].best_lap_s == d.c.best_lap_s


def start_driving(cfg=None, **kw) -> Drive:
    """A counter started the normal way: odometry says moving, first frame is the reference."""
    c = LapCounter(cfg or fast_cfg())
    d = Drive(c, **kw)
    c.update_odom(0.0, d.speed, 0.0)
    assert c.update_frame(0.0, view(d.world, 0)) is None
    assert c.state == STATE_RUNNING
    return d


def test_no_lap_before_the_loop_is_closed():
    d = start_driving()
    d.run_laps(0.9)
    assert d.events == []
    assert max(d.sims[5:]) < 0.8


def test_noise_does_not_break_detection_and_does_not_invent_laps():
    cfg = fast_cfg()
    d = start_driving(cfg)
    rng = np.random.default_rng(5)
    for _ in range(int(2.2 * LOOP_PX / PX_PER_FRAME)):
        d.pos += PX_PER_FRAME
        d.t += 1.0 / FPS
        d.x += 1.0 / FPS
        d.c.update_odom(d.t, 1.0, d.x)
        noisy = view(d.world, d.pos) + rng.normal(scale=12.0, size=(VIEW_H, VIEW_W))
        event = d.c.update_frame(d.t, np.clip(noisy, 0, 255))
        if event:
            d.events.append(event)
    assert [e.lap for e in d.events] == [1, 2]
    assert all(e.peak_similarity > 0.8 for e in d.events)


def test_lighting_change_between_laps_still_counts():
    d = start_driving()
    for i in range(int(2.2 * LOOP_PX / PX_PER_FRAME)):
        d.pos += PX_PER_FRAME
        d.t += 1.0 / FPS
        d.x += 1.0 / FPS
        d.c.update_odom(d.t, 1.0, d.x)
        lap_index = d.pos / LOOP_PX
        gain = 1.0 - 0.45 * lap_index  # the room gets darker every lap
        img = np.clip(view(d.world, d.pos) * gain + 10.0 * lap_index, 0, 255)
        event = d.c.update_frame(d.t, img)
        if event:
            d.events.append(event)
    assert [e.lap for e in d.events] == [1, 2]


def _drive_with_start_line_edit(edit, laps=2.3, seed=1):
    """Drive `laps` laps; `edit(frame, near_line)` may alter the frame within 12 px of the line."""
    d = start_driving()
    for _ in range(int(laps * LOOP_PX / PX_PER_FRAME)):
        d.pos += PX_PER_FRAME
        d.t += 1.0 / FPS
        d.x += 1.0 / FPS
        d.c.update_odom(d.t, 1.0, d.x)
        phase = d.pos % LOOP_PX
        near = phase > LOOP_PX - 12 or phase < 12
        frame = view(d.world, d.pos)
        event = d.c.update_frame(d.t, edit(frame, near, int(d.pos // LOOP_PX)) if near else frame)
        d.sims.append(d.c.similarity)
        if event:
            d.events.append(event)
    return d


def test_start_line_drifting_a_few_pixels_each_lap_still_counts():
    # The car a little to one side of the line on each pass: the view shifts by a few pixels.
    drift = {1: 2, 2: -3, 3: 2}

    def edit(frame, near, lap):
        return np.roll(frame, drift.get(lap, 0), axis=1)

    d = _drive_with_start_line_edit(edit, laps=2.3)
    assert [e.lap for e in d.events] == [1, 2]
    assert all(0.8 < e.peak_similarity < 1.0 for e in d.events)


def test_a_small_occluder_at_the_line_still_counts_a_big_one_does_not():
    rng = np.random.default_rng(11)
    clutter = rng.uniform(20, 220, size=(VIEW_H, VIEW_W)).astype(np.float32)

    def occlude(fraction):
        cols = int(VIEW_W * fraction)

        def edit(frame, near, lap):
            out = frame.copy()
            if lap >= 1:  # the reference lap (lap 0) is clean
                out[:, :cols] = clutter[:, :cols]
            return out

        return edit

    small = _drive_with_start_line_edit(occlude(0.12), laps=1.3)
    assert small.c.laps == 1
    big = _drive_with_start_line_edit(occlude(0.6), laps=1.3)
    assert big.c.laps == 0
    assert max(big.sims[20:]) < 0.8  # the first frames are still next to the reference


def test_a_different_place_never_counts():
    d = start_driving()
    other = make_world(seed=42)
    for _ in range(int(3 * LOOP_PX / PX_PER_FRAME)):
        d.pos += PX_PER_FRAME
        d.t += 1.0 / FPS
        d.x += 1.0 / FPS
        d.c.update_odom(d.t, 1.0, d.x)
        assert d.c.update_frame(d.t, view(other, d.pos)) is None
    assert d.c.laps == 0


def test_crossing_is_stamped_at_the_peak_not_at_the_threshold():
    d = start_driving()
    d.run_laps(1.3)
    (event,) = d.events
    # The frame exactly one lap on is the one with similarity ~1; it is not the first one over
    # the threshold (that is a couple of frames earlier).
    expected = LOOP_PX / PX_PER_FRAME / FPS
    assert event.crossing_time_s == pytest.approx(expected, abs=1e-6)
    assert event.peak_similarity == pytest.approx(1.0, abs=1e-3)


def test_peak_is_the_max_inside_the_window_even_when_it_is_not_the_last_sample():
    cfg = fast_cfg(min_lap_time_s=0.0, min_lap_distance_m=0.0)
    c = LapCounter(cfg)
    w = make_world()
    c.update_odom(0.0, 1.0, 0.0)
    c.update_frame(0.0, view(w, 0))
    t = 0.0
    out = None
    # drive away, then approach the start line from -8 px to +8 px in 2 px steps
    for pos in range(60, 400, 4):
        t += 0.1
        c.update_odom(t, 1.0, t)
        c.update_frame(t, view(w, pos))
    approach = [392, 396, 400, 404, 408]
    times = {}
    for pos in approach + [440]:
        t += 0.1
        times[pos] = t
        c.update_odom(t, 1.0, t)
        out = c.update_frame(t, view(w, pos)) or out
    assert out is not None
    assert out.crossing_time_s == pytest.approx(times[400])
    assert out.peak_similarity == pytest.approx(1.0, abs=1e-3)


# --------------------------------------------------------------------------- hysteresis


def test_parked_in_front_of_the_start_counts_once_not_every_frame():
    d = start_driving()
    d.run_laps(1.0)
    assert d.events == []
    assert d.c.similarity > 0.99  # stopped exactly on the line: the window is open
    # stop in the bright zone and sit there for many seconds
    for _ in range(200):
        d.step(moving=False)
    assert d.c.laps == 1  # window closed by peak_window_max_s, then disarmed
    assert d.sims[-1] > 0.9


def test_similarity_flickering_around_the_threshold_counts_once():
    cfg = fast_cfg(min_lap_time_s=0.0, min_lap_distance_m=0.0)
    c = LapCounter(cfg)
    w = make_world()
    c.update_odom(0.0, 1.0, 0.0)
    c.update_frame(0.0, view(w, 0))
    t = 0.0
    for pos in range(40, 400, 4):  # drive away: similarity drops under the rearm threshold
        t += 0.1
        c.update_odom(t, 1.0, t)
        c.update_frame(t, view(w, pos))
    events = []
    # approach and wobble around the 0.8 contour (offset 3 to 7 px), then leave
    for pos in (392, 394, 389, 395, 391, 396, 400, 405, 393, 406, 392, 408, 420, 460):
        t += 0.1
        c.update_odom(t, 1.0, t)
        e = c.update_frame(t, view(w, pos))
        if e:
            events.append(e)
    for pos in (395, 400, 404, 398):  # back in the bright zone without ever dropping below rearm
        t += 0.1
        c.update_odom(t, 1.0, t)
        e = c.update_frame(t, view(w, pos))
        if e:
            events.append(e)
    assert c.laps == 1


def test_a_second_lap_needs_the_rearm_dip():
    cfg = fast_cfg(min_lap_time_s=0.0, min_lap_distance_m=0.0)
    c = LapCounter(cfg)
    w = make_world()
    c.update_odom(0.0, 1.0, 0.0)
    c.update_frame(0.0, view(w, 0))
    t = 0.0
    laps_at = []
    # Hover near the start (offset about 14 px: similarity between rearm and threshold, never
    # below rearm) for a long time: the start disarms, so nothing is counted.
    for _ in range(100):
        t += 0.1
        c.update_odom(t, 1.0, t)
        c.update_frame(t, view(w, 6))
    laps_at.append(c.laps)
    assert c.similarity > 0.8 or c.similarity > c.cfg.rearm_threshold
    # Even at the start line itself, never having dipped under rearm => still not armed.
    for _ in range(20):
        t += 0.1
        c.update_odom(t, 1.0, t)
        c.update_frame(t, view(w, 0))
    laps_at.append(c.laps)
    assert laps_at == [0, 0]
    assert c.status()["armed"] is False


# --------------------------------------------------------------------------- gates


def test_a_return_before_min_lap_time_is_ignored_and_the_next_real_one_counts():
    # A 400 px loop at 60 px/s is 6.7 s; with a 10 s minimum the first pass is ignored.
    d = start_driving(fast_cfg(min_lap_time_s=10.0))
    d.run_laps(1.1)
    assert d.events == []
    d.run_laps(1.0)  # the second pass is 13.3 s after the start
    assert [e.lap for e in d.events] == [1]
    assert d.events[0].lap_time_s == pytest.approx(2 * LAP_S, abs=2.0 / FPS)


def test_a_bright_stretch_that_starts_before_the_gate_is_discarded_whole():
    # Gate opens in the middle of the bright stretch (min lap time = 6.7 s +- a few frames).
    d = start_driving(fast_cfg(min_lap_time_s=LAP_S + 0.05))
    d.run_laps(1.0 + 12 / LOOP_PX * PX_PER_FRAME)  # through the bright stretch
    assert d.events == []


def test_a_slow_crawl_never_passes_the_distance_gate():
    # The same views, but the odometry says the car only moved 0.2 m in the lap (a crawl or a
    # frozen wheel-odometry): min_lap_distance_m = 1 m blocks it.
    c = LapCounter(fast_cfg())
    w = make_world()
    c.update_odom(0.0, 0.31, 0.0)
    c.update_frame(0.0, view(w, 0))
    t = 0.0
    for i, pos in enumerate(range(4, 440, 4), start=1):
        t += 0.1
        c.update_odom(t, 0.31, 0.002 * i)
        assert c.update_frame(t, view(w, pos)) is None
    assert c.laps == 0


def test_distance_is_path_length_so_reversing_adds_to_it():
    c = LapCounter(fast_cfg())
    for x in (0.0, 1.0, 2.0, 1.0, 0.0):
        c.update_odom(0.0, 0.5, x)
    assert c.distance_m == pytest.approx(4.0)


def test_distance_without_a_position_integrates_speed_and_ignores_gaps_and_garbage():
    c = LapCounter(fast_cfg())
    c.update_odom(0.0, 2.0)
    c.update_odom(0.5, 2.0)  # 1 m
    c.update_odom(10.0, 2.0)  # a 9.5 s gap counts as at most 0.5 s: 1 m
    c.update_odom(float("nan"), 2.0)
    c.update_odom(10.1, float("inf"))
    c.update_odom(10.2, 1.0, float("nan"))  # NaN position falls back to speed: 0.2 m
    assert c.distance_m == pytest.approx(2.2)
    assert c.odom_seen and c.speed_mps == 1.0


# --------------------------------------------------------------------------- reset


def test_reset_clears_everything_and_the_next_frame_is_the_new_reference():
    d = start_driving()
    d.run_laps(1.2)
    assert d.c.laps == 1
    d.c.reset()
    assert d.c.state == STATE_WAITING
    assert d.c.laps == 0 and d.c.best_lap_s is None and d.c.last_lap_s is None
    assert d.c.similarity is None
    dist_before = d.c.distance_m
    new_world = make_world(seed=7)
    d.world = new_world
    d.step(moving=False)  # even standing still: reset asked for the next frame
    assert d.c.state == STATE_RUNNING
    assert d.c.distance_m == dist_before  # odometry keeps running through a reset
    d.pos = 0.0
    d.run_laps(1.3)
    assert d.c.laps == 1


def test_reset_without_capture_waits_for_motion_again():
    c = LapCounter(fast_cfg())
    c.update_odom(0.0, 1.0, 0.0)
    c.update_frame(0.0, view(make_world(), 0))
    c.reset(capture_next_frame=False)
    c.update_odom(1.0, 0.0, 0.0)
    c.update_frame(1.0, view(make_world(), 0))
    assert c.state == STATE_WAITING
    c.update_odom(2.0, 1.0, 1.0)
    c.update_frame(2.0, view(make_world(), 0))
    assert c.state == STATE_RUNNING


# --------------------------------------------------------------------------- heading cross-check


def test_heading_turns_integrate_yaw_rate_per_lap_and_are_signed():
    d = start_driving()
    omega = 2.0 * math.pi / LAP_S  # one left turn per lap
    t_last = 0.0
    for _ in range(int(2.3 * LOOP_PX / PX_PER_FRAME)):
        d.pos += PX_PER_FRAME
        d.t += 1.0 / FPS
        d.x += 1.0 / FPS
        d.c.update_odom(d.t, 1.0, d.x)
        d.c.update_yaw_rate(d.t, omega)
        e = d.c.update_frame(d.t, view(d.world, d.pos))
        if e:
            d.events.append(e)
        t_last = d.t
    assert len(d.events) == 2
    for e in d.events:
        assert e.heading_turns == pytest.approx(1.0, abs=0.05)
    assert d.c.status()["heading_turns"] == pytest.approx(0.3, abs=0.06)
    assert t_last > 0


def test_clockwise_laps_report_negative_turns():
    d = start_driving()
    omega = -2.0 * math.pi / LAP_S
    for _ in range(int(1.2 * LOOP_PX / PX_PER_FRAME)):
        d.pos += PX_PER_FRAME
        d.t += 1.0 / FPS
        d.x += 1.0 / FPS
        d.c.update_odom(d.t, 1.0, d.x)
        d.c.update_yaw_rate(d.t, omega)
        e = d.c.update_frame(d.t, view(d.world, d.pos))
        if e:
            d.events.append(e)
    assert d.events[0].heading_turns == pytest.approx(-1.0, abs=0.05)


def test_heading_never_counts_or_vetoes_a_lap():
    # Spinning on the spot with no repeat in the camera view: turns pile up, laps stay 0.
    d = start_driving()
    other = make_world(seed=3)
    for i in range(200):
        d.t += 0.1
        d.c.update_odom(d.t, 1.0, d.t)
        d.c.update_yaw_rate(d.t, 3.0)
        assert d.c.update_frame(d.t, view(other, 4 * i)) is None
    assert d.c.laps == 0
    assert d.c.status()["heading_turns"] > 5.0
    # And a lap with NO turning (a straight there and back) still counts.
    d2 = start_driving()
    d2.run_laps(1.2)
    assert d2.c.laps == 1
    assert d2.events[0].heading_turns is None  # no yaw source seen: reported as unknown


def test_yaw_gaps_are_capped_and_garbage_is_ignored():
    c = LapCounter(fast_cfg())
    c.update_yaw_rate(0.0, 1.0)
    c.update_yaw_rate(100.0, 1.0)  # a 100 s gap integrates as 0.5 s
    c.update_yaw_rate(float("nan"), 1.0)
    c.update_yaw_rate(101.0, float("nan"))
    assert c.yaw_rad == pytest.approx(0.5)
    assert c.yaw_seen


# --------------------------------------------------------------------------- reporting


def test_event_and_status_are_json_serialisable_with_the_documented_keys():
    d = start_driving()
    d.c.update_yaw_rate(0.0, 0.0)
    d.run_laps(1.2)
    event = json.loads(json.dumps(d.events[0].to_dict(), allow_nan=False))
    assert set(event) == {
        "lap",
        "lap_time_s",
        "best_lap_s",
        "peak_similarity",
        "crossing_time_s",
        "distance_m",
        "heading_turns",
    }
    status = json.loads(json.dumps(d.c.status(), allow_nan=False))
    assert set(status) == {
        "state",
        "similarity",
        "laps",
        "last_lap_s",
        "best_lap_s",
        "armed",
        "speed_mps",
        "distance_m",
        "heading_turns",
        "odom_seen",
    }
    assert status["state"] == STATE_RUNNING and status["laps"] == 1


def test_status_before_the_start_is_all_empty():
    status = LapCounter().status()
    assert status["state"] == STATE_WAITING
    assert status["similarity"] is None and status["laps"] == 0
    assert status["best_lap_s"] is None and status["heading_turns"] is None
    assert status["distance_m"] == 0.0


def test_best_lap_tracks_the_minimum_across_laps():
    d = start_driving()
    d.run_laps(1.2)  # lap 1 at 1x speed
    # then drive twice as fast: 8 px per frame
    for _ in range(int(2.3 * LOOP_PX / 8)):
        d.pos += 8
        d.t += 1.0 / FPS
        d.x += 2.0 / FPS
        d.c.update_odom(d.t, 2.0, d.x)
        e = d.c.update_frame(d.t, view(d.world, d.pos))
        if e:
            d.events.append(e)
    laps = [e.lap_time_s for e in d.events]
    assert len(laps) >= 3
    assert laps[0] > laps[1]
    assert d.events[-1].best_lap_s == pytest.approx(min(laps))


# ------------------------------- S4 and P5: driving reference and expected-line window (L1, L2)
#
# These feed signatures straight in (update_signature): unit vectors in R^8 where coordinate 0 is
# the standing reference, so a frame `sig(s)` has similarity s to it, and `sig(s, k)` with another
# k puts the frame on a different axis, so it is similar to nothing else.


def sig(s: float, k: int = 1, axis: int = 0) -> np.ndarray:
    v = np.zeros(8, dtype=np.float32)
    v[axis] = s
    v[k] = math.sqrt(max(1.0 - s * s, 0.0))
    return v


LOW = sig(0.2, 3)  # far from the start: similar to neither reference


def at(s: float) -> np.ndarray:
    """A frame with similarity s to the standing reference and 0.9 s to WinDrive's default
    driving reference (sig(0.9)): s is what the counter sees."""
    return sig(s, 4)


class SigDrive:
    """1 m/s, a frame every 0.1 s (0.1 m), odometry before each frame (the registered counter)."""

    def __init__(self, **kw):
        cfg = LapConfig(min_lap_time_s=1.0, min_lap_distance_m=1.0, start_speed_mps=0.3, **kw)
        self.c = LapCounter(cfg)
        self.t = 0.0
        self.x = 0.0
        self.events = []
        self.c.update_odom(self.t, 1.0, self.x)
        assert self.c.update_signature(self.t, sig(1.0)) is None  # the standing reference
        assert self.c.state == STATE_RUNNING

    def step(self, vec: np.ndarray):
        self.t += 0.1
        self.x += 0.1
        self.c.update_odom(self.t, 1.0, self.x)
        e = self.c.update_signature(self.t, vec)
        if e is not None:
            self.events.append(e)
        return e

    def lap(self, length_m: float, peak: np.ndarray, width: int = 3):
        """Far from the mark for `length_m` minus a few frames, then `width` frames of `peak`,
        then away again until the event closes."""
        n = round(length_m / 0.1)
        for i in range(n):
            self.step(peak if n - width <= i < n else LOW)
        self.step(LOW)  # the window closes on the first frame under the threshold


def test_driving_reference_off_is_the_registered_counter():
    d = SigDrive()
    assert d.c.cfg.driving_reference is False
    d.lap(6.0, sig(0.85))
    d.lap(6.0, sig(0.85))
    assert [e.lap for e in d.events] == [1, 2]
    assert all(e.reference is None and "reference" not in e.to_dict() for e in d.events)
    assert all(e.anchor is None and "anchor" not in e.to_dict() for e in d.events)
    status = d.c.status()
    for key in ("driving_reference", "lap_gate_m", "window_close_m", "missed_streak"):
        assert key not in status, key
    assert d.c.distance_gate_m() == 1.0  # the fixed gate, whatever the lap length


def test_the_same_alias_counts_with_the_fixed_gate():
    d = SigDrive()  # driving_reference off: the fixed 1 m gate lets a 4.2 m alias count
    d.lap(6.0, sig(0.9))
    d.lap(0.7 * 6.0, sig(0.95))
    assert [e.lap for e in d.events] == [1, 2]
    assert d.events[1].distance_m < 0.75 * d.events[0].distance_m


class WinDrive:
    """driving_reference on. 1 m/s, a frame every 0.05 m by default, odometry before each frame.
    Positions are absolute metres from the standing reference; lap 1 is counted at `lap1_m` by
    the registered rule (a 0.9 peak), so from lap 2 the window runs with L = lap1_m."""

    def __init__(self, lap1_m: float = 6.0, lap1_peak: np.ndarray | None = None, **kw):
        kw.setdefault("min_lap_time_s", 1.0)
        cfg = LapConfig(driving_reference=True, start_speed_mps=0.3, **kw)
        self.c = LapCounter(cfg)
        self.t = 0.0
        self.x = 0.0
        self.events = []
        self.emitted_at = []
        self.c.update_odom(self.t, 1.0, self.x)
        assert self.c.update_signature(self.t, sig(1.0)) is None  # the standing reference
        if lap1_m:
            self.to(lap1_m - 0.05)
            self.frame(sig(0.9) if lap1_peak is None else lap1_peak, dx=lap1_m - self.x)
            self.frame(LOW)  # under the threshold: lap 1 closes at its peak
            assert [e.lap for e in self.events] == [1]
            assert self.c.lap_length_m() == pytest.approx(lap1_m, abs=1e-6)

    def frame(self, vec, dx: float = 0.05, speed: float = 1.0):
        self.t += dx / max(speed, 0.05) if dx > 0.0 else 0.05
        self.x += dx
        self.c.update_odom(self.t, speed, self.x)
        e = self.c.update_signature(self.t, vec)
        if e is not None:
            self.events.append(e)
            self.emitted_at.append(self.x)
        return e

    def to(self, x_m: float, vec=LOW, dx: float = 0.05):
        while self.x < x_m - 1e-9:
            self.frame(vec, dx)

    def x_of(self, e) -> float:
        """Absolute station of an event's crossing."""
        i = self.events.index(e)
        return sum(ev.distance_m for ev in self.events[: i + 1])


def test_the_peak_frame_of_lap_1_becomes_the_driving_reference():
    peak = sig(0.85)  # lap 1 closes on a mediocre view of the start
    d = WinDrive(lap1_peak=peak)
    assert d.events[0].reference == "standing" and d.events[0].anchor == "camera"
    assert d.c.status()["driving_reference"] is True
    # lap 2 sees that same view: 0.85 against the standing frame, 1.0 against the lap 1 peak
    d.to(6.0 + 5.9)
    d.frame(peak)
    d.to(6.0 + 7.6)
    e = d.events[1]
    assert e.reference == "driving" and e.peak_similarity == pytest.approx(1.0, abs=1e-5)
    assert e.to_dict()["reference"] == "driving" and e.to_dict()["anchor"] == "camera"


def test_the_standing_reference_still_scores_when_it_is_the_better_match():
    d = WinDrive(lap1_peak=sig(0.85))
    d.to(6.0 + 5.9)
    d.frame(sig(1.0))  # the start view itself: 1.0 standing, 0.85 against the lap 1 peak
    d.to(6.0 + 7.6)
    assert d.events[1].reference == "standing"
    assert d.events[1].peak_similarity == pytest.approx(1.0, abs=1e-5)


def test_window_runs_from_the_gate_ratio_to_the_close_ratio_of_the_lap_length():
    d = WinDrive()
    assert d.c.distance_gate_m() == pytest.approx(0.85 * 6.0)
    assert d.c.window_close_m() == pytest.approx(1.25 * 6.0)
    s = d.c.status()
    assert s["lap_gate_m"] == pytest.approx(5.1) and s["window_close_m"] == pytest.approx(7.5)
    assert s["window_open"] is False and s["missed_streak"] == 0 and s["missed_laps"] == 0
    d.to(6.0 + 5.2)
    assert d.c.status()["window_open"] is True
    fresh = WinDrive(lap1_m=0.0)
    assert fresh.c.window_close_m() is None and fresh.c.distance_gate_m() == 3.0  # lap 1 rule


def test_the_crossing_is_the_best_peak_of_the_window_not_the_first_that_falls():
    # 2026-11-30 run 4 after the brake: a 0.78 bump, a dip, then the line at 0.99
    d = WinDrive()
    d.to(6.0 + 5.3)
    d.frame(at(0.78))
    for _ in range(4):
        d.frame(sig(0.3, 2))
    d.to(6.0 + 5.9, sig(0.5, 2))
    d.frame(at(0.99))
    assert len(d.events) == 1  # nothing yet: the window is still open
    d.to(6.0 + 7.6)
    e = d.events[1]
    assert e.anchor == "camera" and e.peak_similarity == pytest.approx(0.99, abs=1e-5)
    assert d.x_of(e) == pytest.approx(6.0 + 5.95, abs=0.03)
    # published when the window closed (1.25 x 6 m after the last crossing), stamped at the peak
    assert d.emitted_at[1] == pytest.approx(6.0 + 7.5, abs=0.06)
    assert e.crossing_time_s < d.t - 1.0


def test_an_alias_before_the_window_is_never_counted():
    d = WinDrive()
    d.to(6.0 + 0.77 * 6.0)
    for _ in range(3):
        d.frame(at(0.95))  # bright, 0.77 of the lap: before the window opens at 0.85
    d.to(6.0 + 5.9)
    d.frame(at(0.9))
    d.to(6.0 + 7.6)
    assert [e.anchor for e in d.events] == ["camera", "camera"]
    assert d.x_of(d.events[1]) == pytest.approx(6.0 + 5.95, abs=0.03)


def test_a_peak_on_the_first_sample_of_the_window_is_missed_and_anchored_there():
    # the window opens on the falling slope of a crossing just before it
    d = WinDrive()
    d.to(6.0 + 5.05)
    d.frame(at(0.85))  # 5.10 m: the first sample of the window, its highest
    d.to(6.0 + 7.6, sig(0.3, 2))
    e = d.events[1]
    assert e.anchor == "odometry" and e.missed and e.to_dict()["anchor"] == "odometry"
    assert e.peak_similarity == pytest.approx(0.85, abs=1e-5)
    assert d.x_of(e) == pytest.approx(6.0 + 5.1, abs=0.03)  # at the best sample (>= the floor)


def test_a_window_peak_under_the_floor_is_missed_and_anchored_at_the_expected_line():
    d = WinDrive()
    d.to(6.0 + 5.5)
    d.frame(at(0.65))  # a peak, but under window_floor 0.70
    d.to(6.0 + 7.6, sig(0.2, 2))
    e = d.events[1]
    assert e.anchor == "odometry" and e.peak_similarity == pytest.approx(0.65, abs=1e-5)
    assert e.distance_m == pytest.approx(6.0, abs=0.06)  # the first frame at L of path
    assert d.c.missed_streak == 1 and d.c.missed_laps == 1


def test_a_peak_with_no_fall_before_the_window_closes_is_missed():
    d = WinDrive()
    d.to(6.0 + 7.2, sig(0.6, 2))
    d.to(6.0 + 7.6, at(0.8))  # still rising at the close: 0.8 with no fall of 0.15 after it
    e = d.events[1]
    assert e.anchor == "odometry"
    assert d.x_of(e) == pytest.approx(6.0 + 7.25, abs=0.06)  # the first 0.8 sample


def test_peak_fall_and_floor_are_what_decide():
    # the same trace counts with a smaller fall, and with a lower floor
    for kw, anchor in (({}, "odometry"), ({"peak_fall": 0.05}, "camera")):
        d = WinDrive(**kw)
        d.to(6.0 + 5.9)
        d.frame(at(0.8))
        d.to(6.0 + 7.6, at(0.7))  # falls 0.1 only
        assert d.events[1].anchor == anchor, kw
    for kw, anchor in (({}, "odometry"), ({"window_floor": 0.6}, "camera")):
        d = WinDrive(**kw)
        d.to(6.0 + 5.9)
        d.frame(at(0.65))
        d.to(6.0 + 7.6)
        assert d.events[1].anchor == anchor, kw


def test_missed_laps_stay_out_of_the_lap_length_best_and_last_lap():
    d = WinDrive()
    best, last = d.c.best_lap_s, d.c.last_lap_s
    d.to(6.0 + 7.6)  # nothing in the window
    e = d.events[1]
    assert e.anchor == "odometry" and e.best_lap_s == best
    assert d.c.best_lap_s == best and d.c.last_lap_s == last
    assert d.c.lap_length_m() == pytest.approx(6.0)
    assert d.c._drive_ref is not None


def test_missed_streak_counts_misses_in_a_row_and_a_camera_lap_ends_it():
    d = WinDrive()
    d.to(6.0 + 7.6)
    x2 = 6.0 + d.events[1].distance_m
    d.to(x2 + 7.6)
    assert [e.anchor for e in d.events[1:]] == ["odometry", "odometry"]
    assert d.c.missed_streak == 2 and d.c.status()["missed_streak"] == 2
    x3 = x2 + d.events[2].distance_m
    d.to(x3 + 5.9)
    d.frame(at(0.9))
    d.to(x3 + 7.6)
    assert d.events[3].anchor == "camera"
    assert d.c.missed_streak == 0 and d.c.missed_laps == 2
    assert [e.lap for e in d.events] == [1, 2, 3, 4]


def test_a_car_standing_past_the_expected_line_after_the_peak_closes_the_window():
    d = WinDrive()
    d.to(6.0 + 5.9)
    d.frame(at(0.9))
    d.to(6.0 + 6.2)
    assert len(d.events) == 1
    d.frame(LOW, dx=0.0, speed=0.0)  # stopped 0.3 m past the line: the last lap of a run
    assert len(d.events) == 2 and d.events[1].anchor == "camera"
    assert d.x_of(d.events[1]) == pytest.approx(6.0 + 5.95, abs=0.03)


def test_a_car_standing_before_the_expected_line_counts_nothing():
    d = WinDrive()
    d.to(6.0 + 5.3)
    d.frame(at(0.8))  # an alias inside the window
    d.to(6.0 + 5.6)
    for _ in range(50):  # blocked before the line: no more path, no event
        d.frame(LOW, dx=0.0, speed=0.0)
    assert len(d.events) == 1


def test_lap_length_is_a_median_of_camera_laps():
    d = WinDrive()
    x = 6.0
    for length in (6.0, 6.0, 7.0, 6.0):
        d.to(x + length - 0.05)
        d.frame(at(0.9))
        d.to(x + length + 1.6)
        x += d.events[-1].distance_m
    assert [e.anchor for e in d.events] == ["camera"] * 5
    assert d.c.lap_length_m() == pytest.approx(6.0, abs=0.06)


def test_reset_clears_both_references_the_lap_length_and_the_misses():
    d = WinDrive()
    d.to(6.0 + 7.6)
    assert d.c.missed_streak == 1
    d.c.reset(capture_next_frame=True)
    assert d.c.lap_length_m() is None
    assert d.c.distance_gate_m() == d.c.cfg.min_lap_distance_m
    assert d.c.update_signature(d.t + 0.1, at(1.0)) is None  # the new standing reference
    s = d.c.status()
    assert s["driving_reference"] is False and d.c.laps == 0
    assert s["missed_streak"] == 0 and s["missed_laps"] == 0
    assert d.c._drive_ref is None and d.c._lap_distances == []


def test_window_parameters_are_validated():
    for bad in (0.0, -0.1, 1.5, float("nan")):
        with pytest.raises(ValueError):
            LapConfig(lap_gate_ratio=bad).validate()
    LapConfig(lap_gate_ratio=1.0).validate()
    for name, bads in (
        ("window_close_ratio", (1.0, 0.9, 2.5, float("inf"))),
        ("window_floor", (0.0, 1.1)),
        ("peak_fall", (0.0, 1.0, -0.1)),
    ):
        for bad in bads:
            with pytest.raises(ValueError):
                LapConfig(**{name: bad}).validate()
    defaults = LapConfig()
    assert (defaults.window_close_ratio, defaults.window_floor, defaults.peak_fall) == (
        1.25,
        0.70,
        0.15,
    )


@pytest.mark.parametrize("seed", range(8))
def test_property_window_events_are_peaks_in_the_window_or_marked_missed(seed):
    """L2: random similarities against both references. From lap 2 every event is either a
    camera event whose peak reached the floor and whose lap is at least the gate long, or an
    odometry-anchored one; no lap is longer than the close; the numbers run 1, 2, 3, ..."""
    rng = np.random.default_rng(seed)
    d = WinDrive()
    for _ in range(3000):
        k = int(rng.integers(1, 8))
        s = float(rng.choice([0.1, 0.4, 0.6, 0.75, 0.82, 0.9, 0.97]))
        before = (d.c.distance_gate_m(), d.c.window_close_m())
        n = len(d.events)
        d.frame(sig(s, k, axis=int(rng.integers(0, 2))), dx=0.1)
        if len(d.events) > n:
            e = d.events[-1]
            gate, close = before
            assert e.distance_m <= close + 0.1 + 1e-6  # the first frame at or past the close
            if e.anchor == "camera":
                assert e.peak_similarity >= d.c.cfg.window_floor
                assert e.distance_m >= gate - 1e-6
            else:
                assert e.anchor == "odometry" and e.missed
    assert all(e.lap == i + 1 for i, e in enumerate(d.events))
    assert d.c.missed_laps == sum(1 for e in d.events if e.missed)


# --------------------------------------------- P5 fixtures: two crossings from the car's bags
#
# Per-frame similarities of one lap against the standing and the driving reference, replayed from
# the bags with tools/lap_replay.py (the header of each file says how). The test rebuilds unit
# vectors with exactly those two similarities, so the counter sees the same numbers it saw (or
# would have seen) on the car.

FIXTURES = Path(__file__).parent / "fixtures"


def _load_window_fixture(name: str):
    meta: dict[str, float] = {}
    rows = []
    for line in (FIXTURES / name).read_text().splitlines():
        if line.startswith("#"):
            for part in line[1:].split():
                key, sep, value = part.partition("=")
                if sep and key in ("references_similarity", "lap_length_m"):
                    meta[key] = float(value)
            continue
        if line.startswith("t_s"):
            continue
        rows.append(tuple(float(x) for x in line.split(",")))
    return meta, rows


def _vec(a: float, b: float, c: float) -> np.ndarray:
    """A unit vector with similarity a to e0 (the standing reference) and b to the driving
    reference c e0 + sqrt(1 - c^2) e1."""
    v = np.zeros(8, dtype=np.float64)
    v[0] = a
    if c < 1.0:
        v[1] = (b - a * c) / math.sqrt(1.0 - c * c)
    v[2] = math.sqrt(max(1.0 - v[0] ** 2 - v[1] ** 2, 0.0))
    return (v / np.linalg.norm(v)).astype(np.float32)


def _replay_window_fixture(name: str, standing_only: bool = False, **kw):
    """Lap 1 counted at the fixture's lap length on its driving reference frame, then the
    fixture's lap. Returns the counter's events of that lap and the fixture rows."""
    meta, rows = _load_window_fixture(name)
    c = 1.0 if standing_only else meta["references_similarity"]
    lap1 = meta["lap_length_m"]
    d = WinDrive(lap1_m=lap1, lap1_peak=_vec(c, 1.0, c), **kw)
    t0, x0 = d.t, lap1
    for t, dist, s_stand, s_drive in rows:
        if dist <= 0.05:
            continue
        b = s_stand if standing_only else s_drive
        d.t = t0 + t - 1e-9
        d.x = x0 + dist - 1e-9
        d.frame(_vec(s_stand, b, c), dx=1e-9)
    return d.events[1:], rows


def test_fixture_2026_11_30_run3_the_missed_crossing_is_counted():
    events, _ = _replay_window_fixture("lap_window_2026_11_30_run3_missed.csv")
    assert len(events) == 1
    e = events[0]
    assert e.anchor == "camera" and e.reference == "driving"
    assert e.peak_similarity == pytest.approx(0.838, abs=0.002)
    assert e.distance_m == pytest.approx(5.16, abs=0.02)


def test_fixture_2026_11_30_run3_standing_alone_the_window_counts_0_763():
    # the live counter had only the standing reference: 0.763 against its 0.80 threshold
    events, rows = _replay_window_fixture(
        "lap_window_2026_11_30_run3_missed.csv", standing_only=True
    )
    lap = [r[2] for r in rows if r[1] > 0.05]  # row 0 is the crossing of lap 8 itself
    assert max(lap) == pytest.approx(0.7635, abs=1e-4)
    assert max(lap) < LapConfig().similarity_threshold
    assert len(events) == 1 and events[0].anchor == "camera"
    assert events[0].peak_similarity == pytest.approx(0.7635, abs=0.002)
    assert events[0].distance_m == pytest.approx(5.16, abs=0.02)


def test_fixture_2026_11_22_cw_alias_is_not_counted_the_mark_is():
    events, rows = _replay_window_fixture("lap_window_2026_11_22_cw_alias.csv")
    alias = [r for r in rows if 3.9 < r[1] < 4.5]  # 0.76 to 0.84 of the 5.31 m lap
    assert max(r[2] for r in alias) > 0.80  # bright enough for the threshold rule
    assert len(events) == 1
    e = events[0]
    assert e.anchor == "camera" and e.distance_m == pytest.approx(5.54, abs=0.02)
    assert e.peak_similarity == pytest.approx(0.998, abs=0.002)


def test_fixture_2026_11_22_cw_alias_the_registered_counter_counts_it():
    # driving_reference off (51c): past the fixed 3 m gate, the alias at 4.46 m makes a lap
    meta, rows = _load_window_fixture("lap_window_2026_11_22_cw_alias.csv")
    c = LapCounter(LapConfig(start_speed_mps=0.3, min_lap_time_s=1.0))
    c.update_odom(0.0, 1.0, 0.0)
    c.update_signature(0.0, _vec(1.0, 1.0, 1.0))
    t, x = 0.0, 0.0
    while x < meta["lap_length_m"] - 0.05:
        t, x = t + 0.05, x + 0.05
        c.update_odom(t, 1.0, x)
        c.update_signature(t, LOW)
    c.update_odom(t + 0.05, 1.0, meta["lap_length_m"])
    c.update_signature(t + 0.05, _vec(0.9, 0.9, 1.0))
    t0, x0 = t + 0.05, meta["lap_length_m"]
    events = []
    for tr, dist, s_stand, _ in rows:
        if dist <= 0.05:
            continue
        c.update_odom(t0 + tr, 1.0, x0 + dist)
        e = c.update_signature(t0 + tr, _vec(s_stand, s_stand, 1.0))
        if e is not None:
            events.append(e)
    assert events and events[0].lap == 1  # lap 1 closes on the first low frame
    assert len(events) >= 2 and events[1].distance_m == pytest.approx(4.46, abs=0.02)
