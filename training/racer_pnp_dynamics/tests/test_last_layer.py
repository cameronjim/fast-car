"""L1 and L2: the Python reference of the planner's between-lap last-layer adaptation
(last_layer.py, PLAN_PNP2 P7 step 3): converges on a plant in the model family, holds the box,
applies only at a clean lap boundary, falls back to the bundle on an unclean one or a bad window,
cannot be loosened by its parameters, and the committed C++ parity fixture is current (the C++
test test_last_layer_adaptation.cpp replays the same file and must agree to 1e-9)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
from hypothesis import given, settings
from hypothesis import strategies as st
from racer_pnp_dynamics import last_layer as ll

REPO = Path(__file__).resolve().parents[3]
FIXTURE = REPO / "ros_ws/src/racer_planner/test/fixtures/last_layer_rls/parity.csv"
N = 9


def bundle(seed: int = 1) -> list[float]:
    return [float(x) for x in np.random.default_rng(seed).normal(0.0, 0.4, 2 * N)]


def feed(est, true_row, n, noise=0.0, seed=0):
    """Windows of a plant whose row 0 is true_row: e = S . (true_row - applied) + noise."""
    rng = np.random.default_rng(seed)
    for _ in range(n):
        s = rng.uniform(-0.25, 0.25, N)
        s[-1] = rng.uniform(0.05, 0.25)
        err = float(s @ (np.asarray(true_row) - np.asarray(est.applied[:N])))
        est.update(s, err + (rng.normal(0, noise) if noise else 0.0), 1.0, 0.5, True)


def test_disabled_does_nothing() -> None:
    b = bundle()
    est = ll.LastLayerAdaptation(ll.LastLayerParams(enabled=False), b)
    assert not est.update([0.1] * N, 0.02, 1.0, 0.5, True)
    st_ = est.lap_end(1, True)
    assert not st_.enabled and not st_.applied and st_.laps == 1
    assert est.applied == b


def test_bad_bundle_disables() -> None:
    for rows in ([0.1] * 3, [0.1] * 2, [math.nan] * 18, [0.1] * (2 * 34)):
        est = ll.LastLayerAdaptation(ll.LastLayerParams(), rows)
        assert not est.p.enabled and est.n == 0
        assert not est.update([0.1] * N, 0.0, 1.0, 0.5, True)


def test_estimate_converges_inside_the_box_and_is_applied_only_at_a_clean_lap() -> None:
    b = bundle()
    est = ll.LastLayerAdaptation(ll.LastLayerParams(), b)
    true_row = [b[j] + 0.5 * est.half[j] * (1 if j % 2 else -1) for j in range(N)]
    feed(est, true_row, 300, 0.002, 2)
    assert est.applied == b  # nothing applied inside the lap
    assert np.allclose(est.theta, true_row, atol=0.2 * min(est.half))
    s = est.lap_end(1, True)
    assert s.applied and s.windows_used == 300 and s.at_box == 0
    assert est.applied[:N] == est.theta and est.applied[N:] == b[N:]  # row 1 is the bundle's
    assert 0.3 < s.drift_max_box < 0.7 and s.drift_rms > 0.0
    # after applying, the plant error is small: the next lap's innovation drops
    feed(est, true_row, 100, 0.0, 3)
    s2 = est.lap_end(2, True)
    assert s2.innovation_rms_mps < 0.2 * s.innovation_rms_mps


def test_the_box_holds() -> None:
    b = bundle()
    est = ll.LastLayerAdaptation(ll.LastLayerParams(), b)
    far = [w + 1.0 for w in b[:N]]
    feed(est, far, 300)
    s = est.lap_end(1, True)
    # clamping each weight is not a constrained least squares fit: some weights end on the edge,
    # none outside it
    assert s.at_box >= 1 and s.drift_max_box == pytest.approx(1.0)
    for j in range(N):
        assert b[j] - est.half[j] <= est.applied[j] <= b[j] + est.half[j]
        assert est.half[j] == max(0.2 * abs(b[j]), 0.05)


def test_unclean_lap_or_bad_window_falls_back_to_the_bundle() -> None:
    b = bundle()
    est = ll.LastLayerAdaptation(ll.LastLayerParams(), b)
    feed(est, [w + 0.03 for w in b[:N]], 100)
    est.lap_end(1, True)
    assert est.applied != b
    s = est.lap_end(2, False)
    assert not s.applied and est.applied == b and est.theta == b[:N] and s.resets == 1
    assert s.drift_max_box == 0.0 and s.drift_rms == 0.0
    feed(est, [w + 0.03 for w in b[:N]], 100)
    assert not est.update([0.1] * N, math.nan, 1.0, 0.5, True)
    feed(est, [w + 0.03 for w in b[:N]], 10)
    s = est.lap_end(3, True)  # clean, but the lap had a bad window
    assert not s.applied and est.applied == b and s.resets == 2
    est.lap_end(4, True)  # the next lap is a normal one again
    assert est.last.applied


def test_reset_returns_to_the_bundle() -> None:
    b = bundle()
    est = ll.LastLayerAdaptation(ll.LastLayerParams(), b)
    feed(est, [w + 0.03 for w in b[:N]], 100)
    est.lap_end(1, True)
    est.reset()
    assert est.applied == b and est.theta == b[:N] and est.resets == 1


def test_gated_windows_are_skipped() -> None:
    est = ll.LastLayerAdaptation(ll.LastLayerParams(), bundle())
    s = [0.1] * N
    for args in [
        (s, 0.02, 1.0, 0.5, False),
        (s, 0.02, 0.1, 0.5, True),
        (s, 0.0, 1.0, 0.01, True),
        (s, 0.02, 1.0, 2.5, True),
        (s, 3.0, 1.0, 0.5, True),
    ]:
        assert not est.update(*args)
    st_ = est.lap_end(1, True)
    assert st_.windows_skipped == 5 and st_.windows_used == 0 and st_.innovation_rms_mps == 0.0


def test_parameters_cannot_loosen_the_box_or_the_forgetting() -> None:
    p = ll.LastLayerParams(
        box_fraction=5.0,
        box_abs=math.nan,
        forgetting=0.1,
        initial_variance=math.inf,
        variance_max=-1.0,
        error_sigma_mps=0.0,
    )
    est = ll.LastLayerAdaptation(p, bundle())
    assert est.p.box_fraction == 0.2 and est.p.box_abs == 0.0 and est.p.forgetting == 0.9
    assert est.p.initial_variance == 0.01 and est.p.variance_max == 0.01
    assert est.p.error_sigma_mps == 0.05
    est = ll.LastLayerAdaptation(ll.LastLayerParams(box_abs=1.0), bundle())
    assert est.p.box_abs == 0.05


def test_covariance_ceiling_and_symmetry() -> None:
    est = ll.LastLayerAdaptation(ll.LastLayerParams(forgetting=0.9), bundle())
    for _ in range(500):  # one feature excited only: the others' variance would wind up
        s = [0.0] * N
        s[0] = 0.2
        est.update(s, 0.0, 1.0, 0.5, True)
    assert max(est.P[i][i] for i in range(N)) <= est.p.variance_max + 1e-15
    assert all(est.P[i][j] == est.P[j][i] for i in range(N) for j in range(N))


@settings(max_examples=40, deadline=None)
@given(
    st.lists(
        st.tuples(
            st.lists(st.floats(-3, 3), min_size=N, max_size=N),
            st.floats(-3, 3) | st.just(math.nan),
            st.floats(-1, 3),
            st.floats(0, 2.5),
            st.booleans(),
            st.integers(0, 30),
        ),
        max_size=200,
    )
)
def test_always_finite_and_inside_the_box(samples) -> None:
    b = bundle(5)
    est = ll.LastLayerAdaptation(ll.LastLayerParams(), b)
    for s, err, v0, span, fwd, lap in samples:
        est.update(s, err, v0, span, fwd)
        if lap == 0:
            est.lap_end(1, fwd)
        for j in range(N):
            for x in (est.theta[j], est.applied[j]):
                assert math.isfinite(x)
                assert b[j] - est.half[j] <= x <= b[j] + est.half[j]
        assert est.applied[N:] == b[N:]


def test_committed_parity_fixture_is_current(tmp_path) -> None:
    out = tmp_path / "parity.csv"
    ll.write_parity_fixture(out)
    assert out.read_bytes() == FIXTURE.read_bytes(), (
        "regenerate with: uv run python -m racer_pnp_dynamics.last_layer " + str(FIXTURE)
    )
    rows = FIXTURE.read_text().splitlines()
    assert rows[0] == ll.parity_header()
    kinds = [r.split(",")[0] for r in rows[1:]]
    assert kinds[0] == "bundle" and kinds.count("lap") == 12 and kinds.count("update") == 588
    rets = [r.split(",")[14] for r in rows[2:] if r.startswith("update")]
    assert rets.count("1") > 400 and rets.count("0") > 40  # used and gated windows both covered


def test_overflowing_window_restarts_from_the_bundle() -> None:
    b = bundle()
    est = ll.LastLayerAdaptation(ll.LastLayerParams(), b)
    feed(est, [w + 0.03 for w in b[:N]], 50)
    assert not est.update([1e200] * N, 0.01, 1.0, 0.5, True)  # finite, but phi' P phi is inf
    assert est.theta == b[:N]
    assert not est.lap_end(1, True).applied
