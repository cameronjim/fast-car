"""PLAN_PNP2 P8: the confidence fit (monotone logistic, temperature, scores) and the bundle it
writes, which the runtime loader must accept."""

from __future__ import annotations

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
