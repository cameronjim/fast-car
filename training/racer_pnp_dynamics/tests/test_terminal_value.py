"""PLAN_PNP2 P9: the learned first-lap terminal value fitter and its bundle."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest
import yaml
from racer_pnp_dynamics import terminal_value as tv


def stadium(
    radius: float = 1.0, straight: float = 2.0, n: int = 400
) -> tuple[np.ndarray, np.ndarray]:
    """A stadium loop (two straights, two half circles), counter-clockwise."""
    pts = []
    per = 2 * straight + 2 * math.pi * radius
    for s in np.linspace(0.0, per, n, endpoint=False):
        if s < straight:
            pts.append((s, -radius))
        elif s < straight + math.pi * radius:
            a = (s - straight) / radius - math.pi / 2
            pts.append((straight + radius * math.cos(a), radius * math.sin(a)))
        elif s < 2 * straight + math.pi * radius:
            pts.append((straight - (s - straight - math.pi * radius), radius))
        else:
            a = (s - 2 * straight - math.pi * radius) / radius + math.pi / 2
            pts.append((radius * math.cos(a), radius * math.sin(a)))
    arr = np.array(pts)
    return arr[:, 0], arr[:, 1]


def drive(track: tv.LoopTrack, laps: float, v_straight: float, v_bend: float, dt: float = 0.02):
    """Odometry rows (t, x, y, yaw, v) of a car on the centreline that slows in the bends."""
    rows, s, t = [], 0.0, 0.0
    while s < laps * track.length_m:
        k = float(track.kappa_at(np.array([s]))[0])
        v = v_bend if k > 0.3 else v_straight
        u = (s % track.length_m) / track.spacing_m
        i, f = int(u) % len(track.x), u - int(u)
        j = (i + 1) % len(track.x)
        px = track.x[i] + f * (track.x[j] - track.x[i])
        py = track.y[i] + f * (track.y[j] - track.y[i])
        rows.append((t, px, py, 0.0, v))
        s += v * dt
        t += dt
    return np.array(rows)


@pytest.fixture
def loop() -> tv.LoopTrack:
    x, y = stadium()
    return tv.LoopTrack(x, y, half_width_m=0.4)


def test_curvature_matches_the_planner_formula_on_a_circle():
    a = np.linspace(0, 2 * math.pi, 63, endpoint=False)
    x, y = 2.0 * np.cos(a), 2.0 * np.sin(a)
    k = tv.polyline_curvature(x, y, loop=True)
    assert np.allclose(k, 0.5, rtol=0.01)
    k_open = tv.polyline_curvature(x[:10], y[:10], loop=False)
    assert k_open[0] == pytest.approx(k_open[1]) and k_open[-1] == pytest.approx(k_open[-2])
    assert np.all(tv.polyline_curvature(np.arange(2.0), np.zeros(2), loop=False) == 0)


def test_projection_unwraps_laps(loop):
    rows = drive(loop, 2.5, 1.0, 1.0)
    s = loop.project(rows[:, 1], rows[:, 2])
    assert s[-1] == pytest.approx(2.5 * loop.length_m, abs=0.3)
    assert np.all(np.diff(s) > -0.05)


def test_labels_are_elapsed_time_ratios_and_bends_cost_more(loop):
    rows = drive(loop, 3.0, 1.0, 0.5)
    result = {"driving_first_s": 0.0, "guidance_cap_series": [[0.0, 1.0]]}
    suf = tv.label_run(loop, rows, result, run="r-stadium-ccw")
    assert len(suf.ratio) > 100 and suf.censored["run_end"] > 0
    # On the straight at full speed the next metre takes the nominal time; in the bend twice that.
    straight = (suf.x[:, 2] < 0.01) & (suf.x[:, 6] < 0.01)
    bend = suf.x[:, 2] > 0.3
    assert np.median(suf.ratio[straight]) == pytest.approx(1.0, abs=0.05)
    assert np.median(suf.ratio[bend]) == pytest.approx(2.0, abs=0.1)
    assert np.all(suf.x[:, 7] == 0.4)


def test_suffixes_with_events_stalls_or_before_driving_are_censored(loop):
    rows = drive(loop, 2.0, 1.0, 1.0)
    rows[300:320, 4] = 0.0
    rows[300:, 0] += 30.0  # a 30 s stall at tick 300
    result = {
        "driving_first_s": 1.0,
        "v_lap1_mps": 1.0,
        "safety_events": [{"t_s": 2.0}, {"t_s": -1.0}],
        "contact_points": [{"t_s": 4.0}],
    }
    suf = tv.label_run(loop, rows, result, run="r")
    assert suf.censored["not_driving"] == 50
    assert suf.censored["event"] > 0 and suf.censored["stall"] > 0
    assert tv.cap_at(np.array([0.0, 5.0]), [[1.0, 0.9], [4.0, 1.1]], 0.7).tolist() == pytest.approx(
        [0.9, 1.1]
    )


def test_fit_learns_the_bend_correction_and_beats_the_baselines(loop):
    rows = drive(loop, 6.0, 1.0, 0.5)
    result = {"driving_first_s": 0.0, "guidance_cap_series": [[0.0, 1.0]]}
    suf = tv.label_run(loop, rows, result, run="r", stride=2)
    n = len(suf.ratio)
    model = tv.fit(
        suf.x[: n // 2], suf.ratio[: n // 2], suf.x[n // 2 :], suf.ratio[n // 2 :], epochs=60
    )
    sc = tv.score(model, suf.x[n // 2 :], suf.ratio[n // 2 :], float(np.mean(suf.ratio - 1)))
    assert sc["rmse"] < 0.5 * sc["rmse_constant"] and sc["rmse"] < 0.5 * sc["rmse_nominal"]
    plain = tv.fit(suf.x, suf.ratio, epochs=2)
    assert plain.w1.shape == (tv.HIDDEN, len(tv.FEATURES))


def test_correction_is_bounded_and_vanishes_outside_the_support(loop):
    rows = drive(loop, 3.0, 1.0, 0.5)
    suf = tv.label_run(loop, rows, {"guidance_cap_series": [[0.0, 1.0]]}, run="r")
    model = tv.fit(suf.x, suf.ratio, epochs=20)
    far = suf.x[:1].copy()
    far[0, 1] = model.support_hi[1] + 10.0  # a cap far beyond anything in the data
    assert model.correction(far)[0] == 0.0
    near = suf.x[:1].copy()
    assert model.support_weight(near)[0] == 1.0
    huge = tv.TerminalModel(**{**model.__dict__, "b2": 50.0})
    assert np.all(huge.correction(suf.x) <= tv.G_MAX)


def test_bundle_round_trip_and_refusals(loop, tmp_path):
    rows = drive(loop, 2.0, 1.0, 0.5)
    suf = tv.label_run(loop, rows, {"guidance_cap_series": [[0.0, 1.0]]}, run="r")
    model = tv.fit(suf.x, suf.ratio, epochs=5)
    out = tv.write_bundle(model, tmp_path / "b", "term-test", "abc", {"runs": ["r"]}, {"rmse": 0.1})
    back = tv.load_bundle(out)
    assert np.allclose(back.correction(suf.x), model.correction(suf.x))
    payload = out / tv.PAYLOAD_FILE
    payload.write_bytes(payload.read_bytes() + b"\n")
    with pytest.raises(ValueError, match="sha256"):
        tv.load_bundle(out)
    manifest = yaml.safe_load((out / "manifest.yaml").read_text())
    manifest["terminal_schema_version"] = 2
    (out / "manifest.yaml").write_text(yaml.safe_dump(manifest))
    with pytest.raises(ValueError, match="schema"):
        tv.load_bundle(out)
    d = model.to_dict()
    with pytest.raises(ValueError, match="features"):
        tv.TerminalModel.from_dict({**d, "features": ["x"]})
    with pytest.raises(ValueError, match="wrong size"):
        tv.TerminalModel.from_dict({**d, "b1": [0.0]})
    with pytest.raises(ValueError, match="positive"):
        tv.TerminalModel.from_dict({**d, "scale": [0.0] * len(tv.FEATURES)})


def test_load_runs_split_and_stack(loop, tmp_path):
    rows = drive(loop, 2.0, 1.0, 0.5)
    for name in ("k7-stadium-ccw", "k7-chicane-ccw", "k7-stadium-cw"):
        np.savez(tmp_path / f"{name}.npz", odom=rows)
        meta = {"track": name.split("-")[1], "reverse": False, "guidance_cap_series": [[0, 1.0]]}
        (tmp_path / f"{name}.json").write_text(json.dumps(meta))
    np.savez(tmp_path / "orphan.npz", odom=rows)
    np.savez(tmp_path / "short-x-ccw.npz", odom=rows[:3])
    (tmp_path / "short-x-ccw.json").write_text('{"track": "x"}')
    runs = tv.load_runs(tmp_path, lambda name, rev: loop)
    assert sorted(r.run for r in runs) == ["k7-chicane-ccw", "k7-stadium-ccw", "k7-stadium-cw"]
    train, val, test = tv.split_runs(runs, {"chicane"}, {"k7-stadium-cw"})
    assert [r.run for r in test] == ["k7-chicane-ccw"] and [r.run for r in val] == ["k7-stadium-cw"]
    x, y = tv.stack(train)
    assert x.shape == (len(y), len(tv.FEATURES))
    assert tv.stack([])[0].shape == (0, len(tv.FEATURES))
