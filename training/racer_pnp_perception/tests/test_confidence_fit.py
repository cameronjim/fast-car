"""PLAN_PNP2 P8: the confidence fit (monotone logistic, temperature, scores) and the bundle it
writes, which the runtime loader must accept."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest
from racer_pnp_perception import confidence_fit as cf
from racer_track_perception import bundle as bd
from racer_track_perception import track as tr
from racer_track_perception.confidence import SIGNS, ConfidenceTable

ROS_TESTS = Path(__file__).resolve().parents[3] / "ros_ws/src/racer_track_perception/tests"


def synthetic(n: int, seed: int, temperature: float = 1.0):
    rng = np.random.default_rng(seed)
    x = np.column_stack(
        [
            rng.integers(2, 17, n).astype(float),
            rng.uniform(0.0, 0.3, n),
            rng.uniform(0.0, 0.1, n),
            rng.normal(-3.0, 0.5, n),
        ]
    )
    logit = 0.4 * (x[:, 0] - 9.0) - 10.0 * (x[:, 1] - 0.1) - 1.0 * (x[:, 3] + 3.0)
    y = (rng.uniform(size=n) < 1.0 / (1.0 + np.exp(-logit / temperature))).astype(float)
    return x, y


def test_the_fit_keeps_the_monotone_signs_and_separates_the_classes() -> None:
    x, y = synthetic(4000, 0)
    mean, scale, w, b = cf.fit_logistic(x, y)
    assert np.all(w * np.array(SIGNS) >= 0.0)
    table = ConfidenceTable(8, 0.1, tuple(mean), tuple(scale), tuple(w), b, 1.0)
    p = table.predict_features(x)
    assert p[y == 1].mean() > p[y == 0].mean() + 0.3
    assert cf.ece(p, y) < 0.05
    # a feature whose evidence runs the wrong way gets weight 0, never the wrong sign
    _m, _s, w2, _b = cf.fit_logistic(x, 1.0 - y)
    assert np.all(w2 * np.array(SIGNS) >= 0.0)


def test_the_temperature_recovers_an_overconfident_logit() -> None:
    x, y = synthetic(6000, 1, temperature=2.0)
    logit = 0.4 * (x[:, 0] - 9.0) - 10.0 * (x[:, 1] - 0.1) - 1.0 * (x[:, 3] + 3.0)
    assert cf.fit_temperature(logit, y) == pytest.approx(2.0, rel=0.15)


def test_scores_and_ramps() -> None:
    y = np.array([1.0, 0.0, 1.0, 0.0])
    assert cf.brier(y, y) == 0.0 and cf.ece(y, y) == 0.0
    assert cf.ece(np.full(4, 0.5), y) == pytest.approx(0.0)
    x = np.array([[16.0, 0.0, 0.0, -3.0], [5.5, 0.0, 0.0, -3.0], [16.0, 0.2, 0.0, -3.0]])
    x = np.vstack([x, [16.0, 0.0, 0.09, -3.0], [np.nan] * 4])
    assert cf.ramp_confidence(x) == pytest.approx([1.0, 0.5, 0.5, 0.5, 0.0])


def test_the_label_is_the_error_over_the_stations_valid_in_both() -> None:
    t = tr.LocalTrackData()
    t.x_m = np.arange(tr.K_STATIONS, dtype=np.float32) * 0.2
    t.valid_count = 10
    label = np.zeros((tr.K_STATIONS, 5), dtype=np.float32)
    label[:, 0] = t.x_m
    assert cf.label_of(t, label, 16, 8, 0.10) == 1.0
    label[7, 1] = 0.15  # station 7 off by 0.15 m
    assert cf.label_of(t, label, 16, 8, 0.10) == 0.0
    assert cf.label_of(t, label, 7, 8, 0.10) == 1.0  # the label holds 7 stations only
    assert cf.label_of(t, label, 1, 8, 0.10) == 0.0  # fewer than 2: not a pass


def test_the_written_bundle_loads_with_its_table(tmp_path: Path, live) -> None:
    sys.path.insert(0, str(ROS_TESTS))
    try:
        from bundle_fixture import write_bundle
    finally:
        sys.path.remove(str(ROS_TESTS))
    src = write_bundle(tmp_path / "src", live)
    x, y = synthetic(2000, 2)
    mean, scale, w, b = cf.fit_logistic(x, y)
    table = ConfidenceTable(8, 0.1, tuple(mean), tuple(scale), tuple(w), b, 1.3)
    cf.write_bundle(src, table, tmp_path / "dst", "trackperc-test-c", ["fit note"])
    loaded = bd.load_bundle(tmp_path / "dst", "track_perception", live)
    assert loaded.model_id == "trackperc-test-c"
    got = loaded.confidence_table
    assert got is not None and got.temperature == pytest.approx(1.3)
    assert np.allclose(got.weights, w)
    assert bd.load_bundle(src, "track_perception", live).confidence_table is None


# --- second fit (PLAN_PNP2 P8 fit 2): cells, extra features, drive windows, verdict ---------


def straight_track(n: int = 10) -> tr.LocalTrackData:
    t = tr.LocalTrackData()
    t.x_m = np.arange(tr.K_STATIONS, dtype=np.float32) * 0.2
    t.y_m = np.zeros(tr.K_STATIONS, dtype=np.float32)
    t.valid_count = n
    return t


def test_max_turn_is_the_largest_heading_step_within_the_horizon() -> None:
    t = straight_track()
    assert cf.max_turn(t, 8) == pytest.approx(0.0)
    # a 0.7 rad kink at station 4: inside an 8 station horizon, outside a 4 station one
    t.x_m[5:] = t.x_m[4] + np.cos(0.7) * 0.2 * np.arange(1, tr.K_STATIONS - 4)
    t.y_m[5:] = np.sin(0.7) * 0.2 * np.arange(1, tr.K_STATIONS - 4)
    assert cf.max_turn(t, 8) == pytest.approx(0.7, abs=1e-5)
    assert cf.max_turn(t, 4) == pytest.approx(0.0, abs=1e-6)
    assert cf.max_turn(t, 8) >= cf.CORNER_TURN_RAD
    t.valid_count = 2  # fewer than 3 stations: no heading change to measure
    assert cf.max_turn(t, 8) == 0.0


def test_disagreement_is_the_largest_shared_station_distance_capped() -> None:
    a, b = straight_track(10), straight_track(6)
    b.y_m = b.y_m + 0.05
    b.y_m[5] = 0.3
    b.y_m[7] = 9.0  # beyond b's valid stations: ignored
    assert cf.disagreement(a, b, 8) == pytest.approx(0.3)
    assert cf.disagreement(a, b, 3) == pytest.approx(0.05)
    b.y_m[2] = 5.0
    assert cf.disagreement(a, b, 8) == cf.DISAGREEMENT_CAP_M
    assert cf.disagreement(a, tr.no_track(), 8) == cf.DISAGREEMENT_CAP_M


def test_bag_specs_parse_windows_and_overlaps() -> None:
    whole = cf.BagSpec.parse("bagA")
    assert whole == cf.BagSpec("bagA") and math.isinf(whole.t0) and math.isinf(whole.t1)
    d1, d2 = cf.BagSpec.parse("bagA@:100"), cf.BagSpec.parse("bagA@100:200.5")
    assert (d1.t0, d1.t1) == (-math.inf, 100.0) and (d2.t0, d2.t1) == (100.0, 200.5)
    assert not cf.specs_overlap(d1, d2)  # [t0, t1): adjacent drives share no scan
    assert cf.specs_overlap(whole, d2) and cf.specs_overlap(cf.BagSpec.parse("bagA@150:"), d2)
    assert not cf.specs_overlap(cf.BagSpec("bagB"), whole)
    for bad in ("bagA@100", "@1:2", "bagA@5:5", "bagA@x:3"):
        with pytest.raises(ValueError):
            cf.BagSpec.parse(bad)


def test_overlapping_drives_in_two_splits_are_refused() -> None:
    with pytest.raises(SystemExit):
        cf.main(
            ["--bundle", "b", "--labels", "l", "--bags-root", "r", "--out-dir", "o"]
            + ["--fit", "bagA@:200", "--cal", "bagA@150:", "--test", "bagB"]
        )


def test_collect_keeps_only_the_window_and_finds_its_own_direction(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    n = 6
    stamps = np.arange(n, dtype=np.float64) * 10.0
    scans = cf.sl.ScanSet(stamps, np.ones((n, 4), np.float32), 0.0, 1.0, 0.1, 10.0)
    monkeypatch.setattr(cf.sl, "load_scanset", lambda *_a, **_k: (scans, stamps, np.full(n, 1.0)))
    path = np.zeros((n, 3, 2))
    path[:, :, 0] = [0.0, 1.0, 2.0]
    path[:3, -1, 1] = -0.5  # scans 0-2 bend right (cw), 3-5 left (ccw)
    path[3:, -1, 1] = 0.5
    label = np.zeros((n, tr.K_STATIONS, 5), np.float32)
    label[:, :, 0] = np.arange(tr.K_STATIONS) * 0.2
    np.savez(
        tmp_path / "bagA.npz",
        index=np.arange(n),
        label=label,
        valid_count=np.full(n, 16),
        path_xy=path,
    )

    class Fixed:
        def process(self, *_a: object) -> tr.LocalTrackData:
            t = straight_track(10)
            t.boundary_residual_m, t.intrusion_fraction = 0.05, 0.0
            t.sigma_m = np.full(tr.K_STATIONS, 0.05, np.float32)
            return t

    out = cf.Samples()
    spec = cf.BagSpec.parse("bagA@30:")
    cf.collect(spec, tmp_path / "bagA", tmp_path, Fixed(), 8, 0.1, out, tracer=Fixed())
    a = out.arrays()
    assert len(a["y"]) == 3 and set(a["direction"]) == {"ccw"}
    assert set(a["bag"]) == {"bagA@30:inf"}
    assert np.all(a["y"] == 1.0) and np.allclose(a["extra"][:, 1], 0.0)
    assert not a["corner"].any()
    out2 = cf.Samples()
    cf.collect(cf.BagSpec("bagA"), tmp_path / "bagA", tmp_path, Fixed(), 8, 0.1, out2)
    a2 = out2.arrays()
    assert len(a2["y"]) == n and np.all(a2["extra"][:, 1] == cf.DISAGREEMENT_CAP_M)


def sets_for_model(seed: int, n: int = 3000):
    x, y = synthetic(n, seed)
    rng = np.random.default_rng(seed + 10)
    extra = np.column_stack([rng.uniform(0.0, 1.0, n), rng.uniform(0.0, 0.5, n)])
    direction = np.where(rng.uniform(size=n) < 0.5, "cw", "ccw")
    return {
        "x": x,
        "y": y,
        "extra": extra,
        "corner": extra[:, 0] >= cf.CORNER_TURN_RAD,
        "direction": direction,
        "bag": np.array(["b"] * n),
        "speed": np.ones(n),
    }


def test_model_forms_and_which_can_be_a_runtime_table() -> None:
    fit, cal, test = sets_for_model(3), sets_for_model(4), sets_for_model(5)
    plain = cf.Model((), False)
    plain.fit(fit, cal)
    table = plain.table(8, 0.1)
    assert table is not None
    p_t, _p_p = plain.predict(test)
    assert np.allclose(p_t, table.predict_features(test["x"]))  # the shipped table is the model
    assert cf.ece(p_t, test["y"]) < 0.05
    extra = cf.Model(("curvature", "disagreement"), False)
    extra.fit(fit, cal)
    assert extra.table(8, 0.1) is None
    assert np.all(extra.parts["all"]["weights"] * np.array(extra.signs()) >= 0.0)
    cells = cf.Model((), True)
    cells.fit(fit, cal)
    assert set(cells.parts) == {"corner", "arc"} and cells.table(8, 0.1) is None
    s = cf.score(cells, test)
    for key in ("all", "cw", "ccw", "cw/corner", "cw/arc", "ccw/corner", "ccw/arc"):
        assert key in s
    assert s["cw/corner"]["n"] + s["cw/arc"]["n"] == s["cw"]["n"]
    assert json.loads(json.dumps(cells.to_dict()))["per_cell"] is True


def test_platt_recovers_slope_and_offset() -> None:
    rng = np.random.default_rng(7)
    logit = rng.normal(0.0, 2.0, 20000)
    y = (rng.uniform(size=logit.size) < 1.0 / (1.0 + np.exp(-(0.5 * logit + 1.0)))).astype(float)
    a, b = cf.fit_platt(logit, y)
    assert a == pytest.approx(0.5, abs=0.05) and b == pytest.approx(1.0, abs=0.08)


def test_the_verdict_needs_every_target_in_both_directions() -> None:
    good = {"ece_learned": 0.03, "brier_improvement": 0.2}
    assert cf.verdict({"cw": good, "ccw": good}, 0.1)["met"]
    assert not cf.verdict({"cw": good, "ccw": good}, 0.31)["met"]  # head over 0.3 ms
    assert not cf.verdict({"cw": good, "ccw": good}, None)["met"]  # head cost unknown
    assert not cf.verdict({"cw": good}, 0.1)["met"]  # no held-out ccw
    v = cf.verdict({"cw": good, "ccw": {"ece_learned": 0.05, "brier_improvement": 0.5}}, 0.1)
    assert not v["met"] and not v["ccw"]["met"]  # ECE must be under 0.05
    v = cf.verdict({"cw": {"ece_learned": 0.01, "brier_improvement": 0.09}, "ccw": good}, 0.1)
    assert not v["cw"]["met"]
