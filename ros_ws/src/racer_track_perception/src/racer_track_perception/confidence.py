"""PLAN_PNP2 P8: a learned, calibrated track confidence.

A small logistic model of the perception output's own self-description predicts the probability
that the centreline error over the first `horizon_stations` stations is under `target_error_m`.
It is fitted offline (training/racer_pnp_perception confidence_fit) on bags the net never trained
on, with the temperature fitted on separate calibration bags, and ships in the perception bundle
as a JSON table (manifest io.confidence). The planner takes the minimum of it and its hand-set
ramps, so it can only lower the confidence.

The map is monotone by construction: confidence never rises with the boundary residual, the
intrusion fraction or the sigma, and never falls with the valid station count (the fit constrains
the weight signs and `ConfidenceTable.from_dict` refuses a table that breaks them).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np
from numpy.typing import NDArray

from racer_track_perception import track as tr

CONFIDENCE_VERSION = 1
FEATURES = ("valid_count", "boundary_residual_m", "intrusion_fraction", "mean_log_sigma")
#: The direction each feature may move the confidence: +1 never lowers it, -1 never raises it.
SIGNS = (1.0, -1.0, -1.0, -1.0)
_SIGMA_CLIP = (1e-3, 10.0)


def track_features(track: tr.LocalTrackData, horizon_stations: int) -> NDArray[np.float64] | None:
    """The four features of one track, or None when the track is unusable (no valid station, or
    a self-check that is not finite)."""
    if track.valid_count < 1 or not track.arrays_ok():
        return None
    res, intr = float(track.boundary_residual_m), float(track.intrusion_fraction)
    if not (math.isfinite(res) and math.isfinite(intr)):
        return None
    sig = np.clip(np.asarray(track.sigma_m[:horizon_stations], dtype=np.float64), *_SIGMA_CLIP)
    return np.array(
        [
            float(track.valid_count),
            min(max(res, 0.0), 1.0),
            min(max(intr, 0.0), 1.0),
            float(np.mean(np.log(sig))),
        ]
    )


@dataclass(frozen=True)
class ConfidenceTable:
    horizon_stations: int
    target_error_m: float
    mean: tuple[float, ...]
    scale: tuple[float, ...]
    weights: tuple[float, ...]
    bias: float
    temperature: float

    @classmethod
    def from_dict(cls, d: Any) -> ConfidenceTable:
        """Parse and check a table; ValueError on anything this code does not implement."""
        if not isinstance(d, dict):
            raise ValueError("confidence table must be a mapping")  # noqa: TRY004 (one error type for the loader)
        if d.get("version") != CONFIDENCE_VERSION:
            raise ValueError(f"confidence table version {d.get('version')!r} is not 1")
        if tuple(d.get("features", ())) != FEATURES:
            raise ValueError(f"confidence table features must be {list(FEATURES)}")
        try:
            h = int(d["horizon_stations"])
            target = float(d["target_error_m"])
            vecs = [tuple(float(x) for x in d[k]) for k in ("mean", "scale", "weights")]
            bias, temp = float(d["bias"]), float(d["temperature"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"confidence table is incomplete: {exc}") from exc
        if not 2 <= h <= tr.K_STATIONS:
            raise ValueError(f"horizon_stations must be in [2, {tr.K_STATIONS}], got {h}")
        if not (math.isfinite(target) and target > 0.0):
            raise ValueError("target_error_m must be finite and positive")
        if any(len(v) != len(FEATURES) for v in vecs):
            raise ValueError("mean, scale and weights need one value per feature")
        flat = [x for v in vecs for x in v] + [bias, temp]
        if not all(math.isfinite(x) for x in flat):
            raise ValueError("confidence table values must be finite")
        if not all(s > 0.0 for s in vecs[1]) or not temp > 0.0:
            raise ValueError("scale and temperature must be positive")
        if any(w * s < 0.0 for w, s in zip(vecs[2], SIGNS, strict=True)):
            raise ValueError("confidence table weights break the monotone signs")
        return cls(h, target, vecs[0], vecs[1], vecs[2], bias, temp)

    def to_dict(self) -> dict[str, Any]:
        return {
            "version": CONFIDENCE_VERSION,
            "features": list(FEATURES),
            "horizon_stations": self.horizon_stations,
            "target_error_m": self.target_error_m,
            "mean": list(self.mean),
            "scale": list(self.scale),
            "weights": list(self.weights),
            "bias": self.bias,
            "temperature": self.temperature,
        }

    def logit(self, features: NDArray[np.float64]) -> NDArray[np.float64]:
        """The calibrated logit of one feature row or of rows [n, 4]."""
        z = (np.asarray(features, dtype=np.float64) - np.array(self.mean)) / np.array(self.scale)
        return (z @ np.array(self.weights) + self.bias) / self.temperature

    def predict_features(self, features: NDArray[np.float64]) -> NDArray[np.float64]:
        return 1.0 / (1.0 + np.exp(-np.clip(self.logit(features), -40.0, 40.0)))

    def predict(self, track: tr.LocalTrackData) -> float:
        """The confidence of one track: 0 for an unusable track."""
        f = track_features(track, self.horizon_stations)
        if f is None:
            return 0.0
        return float(self.predict_features(f))
