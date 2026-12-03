"""The learned lap place descriptor (PLAN_PNP2 P10): the counter's signature -> a unit 16-D vector.

The camera lap counter compares unit vectors by their dot product (lap_counter.py). The classical
vector is the signature itself: the zero-mean, unit-norm, blurred 64 x 48 thumbnail. This module
maps that same signature through a tiny CNN, trained off the car on the project's own crossings
(training/racer_pnp_perception lap_descriptor.py), to a unit 16-D embedding, so the dot product of
two embeddings is a learned place similarity. The counter, its window, its time, heading and
distance plausibility checks and its doubtful-odometry semantics are unchanged: only the vector
it compares changes. It runs in shadow (lap_counter_node `descriptor_bundle`) until replay shows
fewer misses at an equal false-match threshold.

Pure numpy, no torch: about 0.5 MFLOP a frame.

Network (all convolutions 3 x 3, stride 2, padding 1, ReLU after each):
    signature * sqrt(3072) as a 1 x 48 x 64 image -> 8 x 24 x 32 -> 16 x 12 x 16 -> 32 x 6 x 8
    -> flatten (1536, channel major) -> linear 16 -> unit norm.

Bundle: a directory with manifest.json and the weights file it names:
    {"descriptor_schema_version": 1, "kind": "lap_descriptor", "model_id": ...,
     "input": {"width": 64, "height": 48, "blur": true},
     "channels": [8, 16, 32], "embedding": 16,
     "thresholds": {"similarity_threshold": ..., "rearm_threshold": ..., "window_floor": ...},
     "payload": [{"file": "weights.npz", "sha256": ...}], ...}
The thresholds are the counter's, calibrated for the learned similarity on held out sessions.
Any mismatch is a refusal (DescriptorRefused), never a warning.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import numpy as np

from racer_perception.lap_counter import (
    STATE_WAITING,
    LapConfig,
    LapCounter,
    LapEvent,
    signature_from_thumb,
)

SCHEMA_VERSION = 1
KIND = "lap_descriptor"
WIDTH = 64
HEIGHT = 48
CHANNELS = (8, 16, 32)
EMBEDDING = 16
#: The weight arrays of the payload and their shapes.
SHAPES = {
    "conv1_w": (CHANNELS[0], 1, 3, 3),
    "conv1_b": (CHANNELS[0],),
    "conv2_w": (CHANNELS[1], CHANNELS[0], 3, 3),
    "conv2_b": (CHANNELS[1],),
    "conv3_w": (CHANNELS[2], CHANNELS[1], 3, 3),
    "conv3_b": (CHANNELS[2],),
    "fc_w": (EMBEDDING, CHANNELS[2] * (HEIGHT // 8) * (WIDTH // 8)),
    "fc_b": (EMBEDDING,),
}
THRESHOLD_KEYS = ("similarity_threshold", "rearm_threshold", "window_floor")


class DescriptorRefused(RuntimeError):
    """The bundle does not match this code: never downgraded to a warning."""


def _conv3x3_s2(x: np.ndarray, w: np.ndarray, b: np.ndarray) -> np.ndarray:
    """(C, H, W) -> (O, H/2, W/2): a 3 x 3 convolution, stride 2, zero padding 1, then ReLU."""
    c, h, wd = x.shape
    p = np.zeros((c, h + 2, wd + 2), dtype=x.dtype)
    p[:, 1:-1, 1:-1] = x
    ho, wo = h // 2, wd // 2
    # im2col: (C * 9, Ho * Wo), ordered (c, ky, kx) to match w.reshape(O, C * 9)
    cols = np.empty((c, 3, 3, ho, wo), dtype=x.dtype)
    for ky in range(3):
        for kx in range(3):
            cols[:, ky, kx] = p[:, ky : ky + 2 * ho : 2, kx : kx + 2 * wo : 2]
    out = w.reshape(w.shape[0], -1) @ cols.reshape(c * 9, ho * wo) + b[:, None]
    return np.maximum(out, 0.0).reshape(w.shape[0], ho, wo)


@dataclass(frozen=True)
class LapDescriptor:
    model_id: str
    weights: dict[str, np.ndarray]
    thresholds: dict[str, float]

    def embed(self, signature: np.ndarray | None) -> np.ndarray | None:
        """The unit 16-D embedding of a counter signature (None stays None: a blank frame)."""
        if signature is None:
            return None
        x = np.asarray(signature, dtype=np.float32).reshape(1, HEIGHT, WIDTH)
        x = x * np.float32(math.sqrt(WIDTH * HEIGHT))
        w = self.weights
        x = _conv3x3_s2(x, w["conv1_w"], w["conv1_b"])
        x = _conv3x3_s2(x, w["conv2_w"], w["conv2_b"])
        x = _conv3x3_s2(x, w["conv3_w"], w["conv3_b"])
        e = w["fc_w"] @ x.reshape(-1) + w["fc_b"]
        n = float(np.linalg.norm(e))
        if not math.isfinite(n) or n <= 1e-9:
            return None
        return (e / n).astype(np.float32)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_descriptor(directory: str | Path) -> LapDescriptor:
    """Load a bundle, refusing (DescriptorRefused) on anything that does not match this code."""
    d = Path(directory)
    mpath = d / "manifest.json"
    try:
        m = json.loads(mpath.read_text())
    except (OSError, ValueError) as exc:
        raise DescriptorRefused(f"{mpath}: unreadable manifest ({exc})") from exc
    if not isinstance(m, dict):
        raise DescriptorRefused(f"{mpath}: not a mapping")
    if m.get("descriptor_schema_version") != SCHEMA_VERSION:
        raise DescriptorRefused(
            f"descriptor_schema_version {m.get('descriptor_schema_version')!r}, this code reads "
            f"{SCHEMA_VERSION}"
        )
    if m.get("kind") != KIND:
        raise DescriptorRefused(f"kind {m.get('kind')!r}, expected {KIND!r}")
    inp = m.get("input") or {}
    if (inp.get("width"), inp.get("height"), inp.get("blur")) != (WIDTH, HEIGHT, True):
        raise DescriptorRefused(f"input {inp!r}, this code computes {WIDTH} x {HEIGHT} blurred")
    if tuple(m.get("channels") or ()) != CHANNELS or m.get("embedding") != EMBEDDING:
        raise DescriptorRefused(
            f"architecture channels {m.get('channels')!r} embedding {m.get('embedding')!r}, "
            f"this code runs {list(CHANNELS)} / {EMBEDDING}"
        )
    th = m.get("thresholds") or {}
    try:
        thresholds = {k: float(th[k]) for k in THRESHOLD_KEYS}
    except (KeyError, TypeError, ValueError) as exc:
        raise DescriptorRefused(f"thresholds {th!r} need {THRESHOLD_KEYS}") from exc
    if not all(math.isfinite(v) for v in thresholds.values()) or not (
        0.0 < thresholds["rearm_threshold"] < thresholds["similarity_threshold"] <= 1.0
        and 0.0 <= thresholds["window_floor"] <= thresholds["similarity_threshold"]
    ):
        raise DescriptorRefused(f"thresholds out of order: {thresholds}")
    payload = m.get("payload")
    if not isinstance(payload, list) or len(payload) != 1 or not isinstance(payload[0], dict):
        raise DescriptorRefused("payload must list exactly one weights file")
    wpath = d / str(payload[0].get("file", ""))
    if not wpath.is_file():
        raise DescriptorRefused(f"payload {wpath} missing")
    if _sha256(wpath) != payload[0].get("sha256"):
        raise DescriptorRefused(f"payload {wpath.name} sha256 mismatch")
    with np.load(wpath, allow_pickle=False) as z:
        if set(z.files) != set(SHAPES):
            raise DescriptorRefused(f"weights {sorted(z.files)}, expected {sorted(SHAPES)}")
        weights = {k: np.asarray(z[k], dtype=np.float32) for k in SHAPES}
    for k, shape in SHAPES.items():
        if weights[k].shape != shape:
            raise DescriptorRefused(f"{k} shape {weights[k].shape}, expected {shape}")
        if not np.isfinite(weights[k]).all():
            raise DescriptorRefused(f"{k} has a non finite value")
    return LapDescriptor(str(m.get("model_id", "")), weights, thresholds)


def shadow_config(cfg: LapConfig, desc: LapDescriptor) -> LapConfig:
    """The live counter's configuration with the bundle's thresholds for the learned similarity
    (every gate, window and plausibility check unchanged)."""
    out = replace(cfg, **desc.thresholds)
    out.validate()
    return out


class ShadowCounter:
    """A second LapCounter on the learned similarity, fed the live counter's own thumbnails and
    odometry. Its events are published apart (/lap/shadow/event) and never feed anything: the
    live count, its events and everything downstream are unchanged."""

    def __init__(self, cfg: LapConfig, desc: LapDescriptor) -> None:
        self.desc = desc
        self.counter = LapCounter(shadow_config(cfg, desc))

    def update_odom(self, t: float, speed_mps: float, x_m: float | None = None) -> None:
        self.counter.update_odom(t, speed_mps, x_m)

    def update_yaw_rate(self, t: float, yaw_rate_rps: float) -> None:
        self.counter.update_yaw_rate(t, yaw_rate_rps)

    def reset(self, capture_next_frame: bool = True) -> None:
        self.counter.reset(capture_next_frame)

    def update_thumb(self, t: float, thumb: np.ndarray | None) -> LapEvent | None:
        """One thumbnail (the live counter's last_thumb, before the blur)."""
        if thumb is None or not math.isfinite(t):
            return None
        cfg = self.counter.cfg
        waiting = self.counter.state == STATE_WAITING
        sig = signature_from_thumb(thumb, cfg, cfg.min_reference_std if waiting else 0.0)
        return self.counter.update_signature(t, self.desc.embed(sig))

    def status(self) -> dict[str, Any]:
        s = self.counter.status()
        return {
            "model_id": self.desc.model_id,
            "state": s["state"],
            "laps": s["laps"],
            "similarity": s["similarity"],
            "last_lap_s": s["last_lap_s"],
        }
