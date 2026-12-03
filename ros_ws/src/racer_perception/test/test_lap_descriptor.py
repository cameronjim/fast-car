"""L1 tests of the learned lap descriptor runtime (PLAN_PNP2 P10): the numpy network, the bundle
loader's refusals and the shadow counter. No ROS, no torch."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import numpy as np
import pytest
from racer_perception import lap_descriptor as ld
from racer_perception.lap_counter import (
    STATE_RUNNING,
    LapConfig,
    LapCounter,
    make_thumb,
    signature_from_thumb,
)

THRESHOLDS = {"similarity_threshold": 0.999, "rearm_threshold": 0.99, "window_floor": 0.9}


def random_weights(seed: int = 0) -> dict[str, np.ndarray]:
    rng = np.random.default_rng(seed)
    return {k: rng.normal(0.0, 0.3, size=s).astype(np.float32) for k, s in ld.SHAPES.items()}


def write_bundle(
    d: Path,
    weights: dict[str, np.ndarray] | None = None,
    thresholds: dict | None = None,
    **manifest_over,
) -> Path:
    d.mkdir(parents=True, exist_ok=True)
    w = weights if weights is not None else random_weights()
    np.savez(d / "weights.npz", **w)
    m = {
        "descriptor_schema_version": ld.SCHEMA_VERSION,
        "kind": ld.KIND,
        "model_id": "lapdesc-test",
        "input": {"width": ld.WIDTH, "height": ld.HEIGHT, "blur": True},
        "channels": list(ld.CHANNELS),
        "embedding": ld.EMBEDDING,
        "thresholds": dict(THRESHOLDS if thresholds is None else thresholds),
        "payload": [
            {
                "file": "weights.npz",
                "sha256": hashlib.sha256((d / "weights.npz").read_bytes()).hexdigest(),
            }
        ],
    }
    m.update(manifest_over)
    (d / "manifest.json").write_text(json.dumps(m))
    return d


def naive_conv(x: np.ndarray, w: np.ndarray, b: np.ndarray) -> np.ndarray:
    _c, h, wd = x.shape
    p = np.pad(x, ((0, 0), (1, 1), (1, 1)))
    out = np.zeros((w.shape[0], h // 2, wd // 2))
    for o in range(w.shape[0]):
        for i in range(h // 2):
            for j in range(wd // 2):
                out[o, i, j] = (p[:, 2 * i : 2 * i + 3, 2 * j : 2 * j + 3] * w[o]).sum() + b[o]
    return np.maximum(out, 0.0)


def texture(seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    small = rng.uniform(0, 255, size=(6, 8))
    return np.kron(small, np.ones((30, 40)))  # 180 x 320 gray


def sig_of(gray: np.ndarray) -> np.ndarray:
    cfg = LapConfig()
    s = signature_from_thumb(make_thumb(gray, cfg), cfg)
    assert s is not None
    return s


def test_the_im2col_convolution_is_a_plain_3x3_stride_2_convolution() -> None:
    rng = np.random.default_rng(1)
    x = rng.normal(size=(3, 8, 10)).astype(np.float32)
    w = rng.normal(size=(4, 3, 3, 3)).astype(np.float32)
    b = rng.normal(size=4).astype(np.float32)
    np.testing.assert_allclose(ld._conv3x3_s2(x, w, b), naive_conv(x, w, b), rtol=1e-5, atol=1e-5)


def test_embed_is_unit_norm_deterministic_and_passes_a_blank_frame_through(tmp_path) -> None:
    desc = ld.load_descriptor(write_bundle(tmp_path / "b"))
    s = sig_of(texture(3))
    e = desc.embed(s)
    assert e is not None and e.shape == (ld.EMBEDDING,) and e.dtype == np.float32
    assert math.isclose(float(np.linalg.norm(e)), 1.0, rel_tol=1e-5)
    np.testing.assert_array_equal(e, desc.embed(s.copy()))
    assert desc.embed(None) is None
    assert desc.thresholds == THRESHOLDS and desc.model_id == "lapdesc-test"


def test_an_all_zero_network_output_is_a_blank_frame() -> None:
    w = {k: np.zeros(s, np.float32) for k, s in ld.SHAPES.items()}
    assert ld.LapDescriptor("z", w, THRESHOLDS).embed(sig_of(texture(1))) is None


def test_embed_matches_a_naive_forward_pass(tmp_path) -> None:
    w = random_weights(5)
    desc = ld.load_descriptor(write_bundle(tmp_path / "b", w))
    s = sig_of(texture(7))
    x = s.reshape(1, ld.HEIGHT, ld.WIDTH) * math.sqrt(ld.WIDTH * ld.HEIGHT)
    for i in (1, 2, 3):
        x = naive_conv(x, w[f"conv{i}_w"], w[f"conv{i}_b"])
    e = w["fc_w"] @ x.reshape(-1) + w["fc_b"]
    np.testing.assert_allclose(desc.embed(s), e / np.linalg.norm(e), rtol=1e-4, atol=1e-5)


@pytest.mark.parametrize(
    ("change", "why"),
    [
        ({"descriptor_schema_version": 2}, "descriptor_schema_version"),
        ({"kind": "terminal_value"}, "kind"),
        ({"input": {"width": 32, "height": 48, "blur": True}}, "input"),
        ({"input": {"width": 64, "height": 48, "blur": False}}, "input"),
        ({"channels": [8, 16, 16]}, "architecture"),
        ({"embedding": 8}, "architecture"),
        ({"thresholds": {"similarity_threshold": 0.9, "rearm_threshold": 0.5}}, "thresholds"),
        (
            {"thresholds": {**THRESHOLDS, "rearm_threshold": 0.9995}},
            "out of order",
        ),
        ({"thresholds": {**THRESHOLDS, "rearm_threshold": -0.1}}, "out of order"),
        ({"thresholds": {**THRESHOLDS, "window_floor": float("nan")}}, "out of order"),
        ({"payload": []}, "exactly one"),
        ({"payload": [{"file": "missing.npz", "sha256": "0"}]}, "missing"),
        ({"payload": [{"file": "weights.npz", "sha256": "0" * 64}]}, "sha256"),
    ],
)
def test_the_loader_refuses_a_manifest_that_does_not_match(tmp_path, change, why) -> None:
    with pytest.raises(ld.DescriptorRefused, match=why):
        ld.load_descriptor(write_bundle(tmp_path / "b", **change))


def test_the_loader_refuses_bad_weights_and_unreadable_manifests(tmp_path) -> None:
    with pytest.raises(ld.DescriptorRefused, match="unreadable"):
        ld.load_descriptor(tmp_path / "nothing")
    (tmp_path / "list").mkdir()
    (tmp_path / "list" / "manifest.json").write_text("[1, 2]")
    with pytest.raises(ld.DescriptorRefused, match="not a mapping"):
        ld.load_descriptor(tmp_path / "list")
    w = random_weights()
    w["fc_b"] = np.zeros(8, np.float32)
    with pytest.raises(ld.DescriptorRefused, match="fc_b shape"):
        ld.load_descriptor(write_bundle(tmp_path / "shape", w))
    w = random_weights()
    w["conv2_w"][0, 0, 0, 0] = np.inf
    with pytest.raises(ld.DescriptorRefused, match="non finite"):
        ld.load_descriptor(write_bundle(tmp_path / "inf", w))
    w = random_weights()
    w["extra"] = np.zeros(1, np.float32)
    with pytest.raises(ld.DescriptorRefused, match="weights"):
        ld.load_descriptor(write_bundle(tmp_path / "extra", w))


def test_shadow_config_changes_only_the_thresholds(tmp_path) -> None:
    desc = ld.load_descriptor(write_bundle(tmp_path / "b"))
    base = LapConfig(driving_reference=True, min_lap_distance_m=2.5)
    cfg = ld.shadow_config(base, desc)
    assert cfg.similarity_threshold == 0.999 and cfg.rearm_threshold == 0.99
    assert cfg.window_floor == 0.9
    assert cfg.driving_reference is True and cfg.min_lap_distance_m == 2.5
    assert cfg.peak_window_max_s == base.peak_window_max_s


def test_the_shadow_counts_the_start_view_coming_back_like_a_counter_on_embeddings(
    tmp_path,
) -> None:
    desc = ld.load_descriptor(write_bundle(tmp_path / "b"))
    cfg = LapConfig(min_lap_time_s=0.0, min_lap_distance_m=0.0, start_speed_mps=0.0)
    shadow = ld.ShadowCounter(cfg, desc)
    reference = LapCounter(ld.shadow_config(cfg, desc))
    views = [texture(s) for s in (10, 11, 12, 11, 12, 10, 11)]
    events, ref_events = [], []
    for i, gray in enumerate(views):
        t = float(i)
        shadow.update_odom(t, 1.0, 0.5 * i)
        shadow.update_yaw_rate(t, 0.1)
        reference.update_odom(t, 1.0, 0.5 * i)
        e = shadow.update_thumb(t, make_thumb(gray, cfg))
        r = reference.update_signature(t, desc.embed(sig_of(gray)))
        events += [e] if e else []
        ref_events += [r] if r else []
    assert [e.lap for e in events] == [1] == [e.lap for e in ref_events]
    assert events[0].crossing_time_s == ref_events[0].crossing_time_s == 5.0
    st = shadow.status()
    assert st == {
        "model_id": "lapdesc-test",
        "state": STATE_RUNNING,
        "laps": 1,
        "similarity": st["similarity"],
        "last_lap_s": 5.0,
    }
    assert shadow.update_thumb(9.0, None) is None
    assert shadow.update_thumb(float("nan"), make_thumb(views[0], cfg)) is None
    shadow.reset()
    assert shadow.status()["laps"] == 0


def test_the_shadow_refuses_a_blank_reference_like_the_live_counter(tmp_path) -> None:
    desc = ld.load_descriptor(write_bundle(tmp_path / "b"))
    shadow = ld.ShadowCounter(LapConfig(start_speed_mps=0.0), desc)
    shadow.update_thumb(0.0, np.full((48, 64), 128.0, np.float32))
    assert shadow.status()["state"] != STATE_RUNNING
    shadow.update_thumb(1.0, make_thumb(texture(1), shadow.counter.cfg))
    assert shadow.status()["state"] == STATE_RUNNING
