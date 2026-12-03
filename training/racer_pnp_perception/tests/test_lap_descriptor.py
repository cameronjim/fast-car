"""Tests of the lap descriptor recipe (PLAN_PNP2 P10): labels, batches, the loss, the judgement
and the bundle round trip through the car's numpy runtime. Torch parts are marked."""

from __future__ import annotations

import numpy as np
import pytest
from racer_pnp_perception import lap_descriptor as L

rt = L.rt
DIM = rt.WIDTH * rt.HEIGHT


def unit(v: np.ndarray) -> np.ndarray:
    v = v - v.mean(axis=-1, keepdims=True)
    return (v / np.linalg.norm(v, axis=-1, keepdims=True)).astype(np.float32)


def synthetic_bag(name="bag", laps=4, per_lap=50, loop=5.0, seed=0, direction=1) -> L.BagSet:
    """Each station has a fixed view plus a little noise per lap."""
    rng = np.random.default_rng(seed)
    places = unit(rng.normal(size=(per_lap, DIM)))
    sig, st, lap = [], [], []
    for k in range(laps):
        for i in range(per_lap):
            sig.append(unit(places[i] + 0.2 / np.sqrt(DIM) * rng.normal(size=DIM)))
            st.append(i * loop / per_lap)
            lap.append(k)
    n = len(lap)
    return L.BagSet(
        name,
        np.asarray(sig),
        np.asarray(st),
        np.asarray(lap),
        np.zeros(n, int),
        np.full(n, direction),
        loop,
    )


def test_circ_dist_wraps_around_the_loop() -> None:
    np.testing.assert_allclose(L.circ_dist(np.array([0.1, 4.9, 2.0]), 0.0, 5.0), [0.1, 0.1, 2.0])


def test_pair_masks_positives_are_near_on_another_lap_and_same_direction() -> None:
    st = np.array([0.0, 0.1, 0.05, 3.0, 4.95])
    lap = np.array([0, 0, 1, 1, 2])
    dirn = np.array([1, 1, 1, 1, -1])
    pos, neg = L.pair_masks(st, lap, dirn, 5.0)
    assert pos[0, 2] and not pos[0, 1]  # same lap is not a positive
    assert not pos[0, 4]  # other direction is never compared
    assert neg[0, 3] and not neg[0, 2] and not neg[0, 4]
    assert (pos == pos.T).all() and (neg == neg.T).all()


def test_sample_batch_pairs_every_anchor_with_a_positive_and_a_far_lookalike() -> None:
    bag = synthetic_bag()
    idx = L.sample_batch(bag, 16, np.random.default_rng(1))
    assert len(idx) == 48
    a, p, h = idx[0::3], idx[1::3], idx[2::3]
    assert (bag.lap[a] != bag.lap[p]).all()
    assert (L.circ_dist(bag.station_m[a], bag.station_m[p], bag.loop_m) < L.POS_M).all()
    assert (L.circ_dist(bag.station_m[a], bag.station_m[h], bag.loop_m) > L.NEG_M).all()
    plain = L.sample_batch(bag, 16, np.random.default_rng(1), hard=False)
    assert len(plain) == 32


def test_sample_batch_of_a_single_lap_has_no_positives() -> None:
    assert len(L.sample_batch(synthetic_bag(laps=1), 8, np.random.default_rng(0))) == 0


def test_augment_keeps_unit_zero_mean_rows_close_to_the_input() -> None:
    rng = np.random.default_rng(0)
    smooth = np.stack(
        [np.kron(rng.normal(size=(6, 8)), np.ones((8, 8))).ravel() for _ in range(20)]
    )  # camera views are smooth at 64 x 48, so a 2 px shift keeps them alike
    sig = unit(smooth)
    out = L.augment(sig, np.random.default_rng(0))
    np.testing.assert_allclose(np.linalg.norm(out, axis=1), 1.0, rtol=1e-5)
    np.testing.assert_allclose(out.mean(axis=1), 0.0, atol=1e-6)
    assert (np.einsum("ij,ij->i", out, sig) > 0.5).all()


def test_the_loss_is_lower_when_positives_agree() -> None:
    rng = np.random.default_rng(0)
    st = np.array([0.0, 0.05, 2.0, 2.05])
    lap = np.array([0, 1, 0, 1])
    pos, neg = L.pair_masks(st, lap, np.ones(4, int), 5.0)
    a, b = unit(rng.normal(size=16)), unit(rng.normal(size=16))
    good = np.stack([a, a, b, b])
    bad = np.stack([a, b, b, a])
    assert L.supcon_loss_np(good, pos, neg, 0.1) < L.supcon_loss_np(bad, pos, neg, 0.1)
    assert L.supcon_loss_np(good, np.zeros_like(pos), neg, 0.1) == 0.0


def test_score_runs_sees_every_crossing_and_the_off_line_level() -> None:
    bag = synthetic_bag(laps=4)
    scores = L.score_runs([bag], [bag.sig])
    assert len(scores) == 1 and len(scores[0].crossing_peaks) == 3
    assert min(scores[0].crossing_peaks) > 0.9 and scores[0].off_line_max < 0.3
    th = L.calibrate_thresholds(scores)
    assert scores[0].off_line_max < th["similarity_threshold"] < min(scores[0].crossing_peaks)
    assert th["rearm_threshold"] < th["similarity_threshold"]
    assert th["window_floor"] == pytest.approx(th["similarity_threshold"] - L.WINDOW_FLOOR_BELOW)
    j = L.judge(scores, th["similarity_threshold"])
    assert j["misses"] == 0 and j["false_matches"] == 0 and j["crossings"] == 3
    assert j["margin"] > 0.5
    bad = L.judge(scores, 0.999)
    assert bad["misses"] == 3


def test_calibration_with_no_gap_puts_false_matches_first() -> None:
    s = L.RunScore("b", 0, [0.7], 0.8, np.array([0.1, 0.8]))
    th = L.calibrate_thresholds([s])
    assert th["similarity_threshold"] == pytest.approx(0.8 + L.THRESHOLD_FLOOR_GAP)
    assert L.judge([s], th["similarity_threshold"])["false_matches"] == 0


def test_split_is_by_session() -> None:
    bags = [synthetic_bag(name) for name in ("a", L.VAL_BAGS[0], L.TEST_BAGS[0], "b")]
    tr, va, te = L.split(bags)
    assert [b.name for b in tr] == ["a", "b"]
    assert [b.name for b in va] == [L.VAL_BAGS[0]] and [b.name for b in te] == [L.TEST_BAGS[0]]


def test_load_bag_keeps_labelled_frames_and_rescales_each_lap(tmp_path) -> None:
    sig = unit(np.random.default_rng(0).normal(size=(5, DIM))).astype(np.float16)
    np.savez(
        tmp_path / "x.npz",
        sig=sig,
        station_m=np.array([np.nan, 1.0, 2.0, 1.1, 2.2]),
        lap=np.array([-1, 0, 0, 1, 1]),
        run=np.array([-1, 0, 0, 0, 0]),
        run_dir=np.array([-1]),
        lap_length_m=np.array([5.0, 5.5]),
    )
    bag = L.load_bag(tmp_path / "x.npz")
    assert bag.name == "x" and len(bag.lap) == 4 and bag.loop_m == pytest.approx(5.25)
    np.testing.assert_allclose(bag.station_m[[0, 2]], [1.0 * 5.25 / 5.0, 1.1 * 5.25 / 5.5])
    assert (bag.direction == -1).all()
    assert [b.name for b in L.load_dir(tmp_path)] == ["x"]


def test_a_written_bundle_loads_in_the_car_runtime(tmp_path) -> None:
    rng = np.random.default_rng(0)
    w = {k: rng.normal(0.0, 0.1, size=s).astype(np.float32) for k, s in rt.SHAPES.items()}
    th = {"similarity_threshold": 0.9, "rearm_threshold": 0.6, "window_floor": 0.8}
    out = L.write_bundle(tmp_path / "b", w, th, "lapdesc-x", {"m": 1}, {"train": ["a"]})
    desc = rt.load_descriptor(out)
    assert desc.model_id == "lapdesc-x" and desc.thresholds == th
    e = L.embed_all(desc, synthetic_bag().sig[:3])
    assert e.shape == (3, rt.EMBEDDING)
    assert L.embed_all(desc, np.zeros((0, DIM))).shape == (0, rt.EMBEDDING)


@pytest.mark.torch
def test_the_torch_network_is_the_numpy_runtime(tmp_path) -> None:
    torch = pytest.importorskip("torch")
    model = L.torch_descriptor()
    w = L.weights_of(model)
    desc = rt.LapDescriptor("t", w, {})
    sig = synthetic_bag().sig[:4]
    with torch.no_grad():
        ref = model(torch.from_numpy(sig)).numpy()
    np.testing.assert_allclose(L.embed_all(desc, sig), ref, rtol=1e-4, atol=1e-5)
