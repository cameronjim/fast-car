"""PLAN_PNP2 P8: fit the learned, calibrated track confidence and build a bundle that carries it.

For every self-labelled scan of the given bags the perceiver's own track gives four features
(`racer_track_perception.confidence.track_features`) and the label says whether the centreline
error over the first `horizon` stations (both valid) is under `target` metres. A logistic model
with monotone weight signs is fitted on the fit bags; its temperature on separate calibration
bags; both are scored on the test bags against the planner's hand-set ramps (without the age
ramp, which the planner keeps applying). Splits are by bag, never by frame. Only bags the net
never trained on may be used (the bundle's `data` notes list its training segments).

    uv run python -m racer_pnp_perception.confidence_fit --bundle <trackperc dir> \\
        --labels <selflabels dir> [<dir> ...] --bags-root <bags dir> [<dir> ...] \\
        --fit A B --cal C --test D --out-dir <dir> [--new-bundle <dir> --model-id <id>]

A bag that holds several drives is named `<bag>@<t0>:<t1>`: only its labelled scans whose stamp
(epoch seconds) is in [t0, t1) are used, and the spec is that split's "bag" (its direction is
found from those scans alone). Drives in one bag must never go to different splits by frame,
only by drive.

Second fit (PLAN_PNP2 P8, the first note's "next fit" list), all offline diagnostics:
- every score is also reported per cell, corner or arc, from the net's own track (its largest
  heading change between consecutive stations within the horizon, `CORNER_TURN_RAD`);
- `--extra-features curvature disagreement` adds that heading change and the largest distance
  between the net's and the geometric tracer's centrelines on the same scan to the model;
- `--per-cell` fits one model and temperature per cell;
- the report also scores a two-parameter (Platt) recalibration on the temperature split;
- `timing` is the per-scan cost of the head, the curvature and the tracer on this machine.
None of these can go into a bundle: the runtime table has the four `FEATURES` and one
temperature, and `--new-bundle` is refused unless every held-out target is met.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import logging
import math
import shutil
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from numpy.typing import NDArray
from racer_track_perception import track as tr
from racer_track_perception.confidence import FEATURES, SIGNS, ConfidenceTable, track_features
from racer_track_perception.core import BACKEND_GEOMETRIC, BACKEND_NET, TrackPerceiver
from racer_track_perception.vehicle import load_live_vehicle

from racer_pnp_perception import selflabel as sl
from racer_pnp_perception.eval_bags import build_perceivers

log = logging.getLogger(__name__)

DEFAULT_HORIZON = 8  # stations: 1.6 m at 0.2 m, about the planner's horizon at the speed cap
DEFAULT_TARGET_M = 0.10
#: The planner's ramp ends (racer_planner LogicParams defaults, planner_logic.hpp).
RAMPS = {"intrusion": (0.03, 0.15), "residual": (0.10, 0.30), "valid": (3.0, 8.0)}
SPEED_BINS = (0.5, 1.0)  # m/s: slow, medium, fast
#: A scan is in the corner cell when the net's centreline turns by at least this between two
#: consecutive stations (0.20 m) within the horizon: a local radius under about 0.33 m. Stated
#: before the second fit; about the top quartile of the labelled scans.
CORNER_TURN_RAD = 0.6
#: Offline-only features (the runtime table cannot carry them) and their monotone signs.
EXTRA_FEATURES = ("curvature", "disagreement")
EXTRA_SIGNS = (-1.0, -1.0)
DISAGREEMENT_CAP_M = 1.0  # also the value when the two tracks share no valid station
CELLS = ("all", "corner", "arc")
#: The P8 targets on held-out data, per direction (PLAN_PNP2 P8 tuning; never moved).
TARGET_ECE = 0.05
TARGET_BRIER_GAIN = 0.10
TARGET_HEAD_MS = 0.3


@dataclass
class Samples:
    bag: list[str] = field(default_factory=list)
    x: list[NDArray[np.float64]] = field(default_factory=list)  # NaN row: unusable track
    y: list[float] = field(default_factory=list)
    speed: list[float] = field(default_factory=list)
    direction: list[str] = field(default_factory=list)
    extra: list[NDArray[np.float64]] = field(default_factory=list)  # EXTRA_FEATURES per scan

    def arrays(self) -> dict[str, NDArray[Any]]:
        extra = np.array(self.extra, dtype=np.float64).reshape(-1, len(EXTRA_FEATURES))
        return {
            "bag": np.array(self.bag),
            "x": np.array(self.x, dtype=np.float64).reshape(-1, len(FEATURES)),
            "y": np.array(self.y, dtype=np.float64),
            "speed": np.array(self.speed, dtype=np.float64),
            "direction": np.array(self.direction),
            "extra": extra,
            "corner": extra[:, 0] >= CORNER_TURN_RAD,
        }


def label_of(
    track: tr.LocalTrackData,
    label: NDArray[np.float32],
    label_valid: int,
    horizon: int,
    target_m: float,
) -> float:
    """1 when the centreline error over the first stations valid in both (at most `horizon`, at
    least 2) is under `target_m` at every one of them, else 0."""
    n = min(horizon, int(track.valid_count), int(label_valid))
    if n < 2:
        return 0.0
    err = np.hypot(track.x_m[:n] - label[:n, 0], track.y_m[:n] - label[:n, 1])
    return float(np.all(err < target_m))


def max_turn(track: tr.LocalTrackData, horizon: int) -> float:
    """The largest heading change (rad) of the centreline between consecutive stations within
    the first `horizon` valid stations; 0 with fewer than 3."""
    n = min(horizon, int(track.valid_count))
    if n < 3:
        return 0.0
    h = np.arctan2(np.diff(track.y_m[:n]), np.diff(track.x_m[:n])).astype(np.float64)
    return float(np.max(np.abs(np.angle(np.exp(1j * np.diff(h))))))


def disagreement(a: tr.LocalTrackData, b: tr.LocalTrackData, horizon: int) -> float:
    """The largest centreline distance (m) over the first stations valid in both tracks (at most
    `horizon`), capped at DISAGREEMENT_CAP_M, which is also the value when none is shared."""
    n = min(horizon, int(a.valid_count), int(b.valid_count))
    if n < 1:
        return DISAGREEMENT_CAP_M
    d = np.hypot(a.x_m[:n] - b.x_m[:n], a.y_m[:n] - b.y_m[:n])
    return float(min(np.max(d), DISAGREEMENT_CAP_M))


@dataclass(frozen=True)
class BagSpec:
    """`name` or `name@t0:t1` (scan stamps in epoch seconds, [t0, t1))."""

    name: str
    t0: float = -math.inf
    t1: float = math.inf

    @classmethod
    def parse(cls, spec: str) -> BagSpec:
        if "@" not in spec:
            return cls(spec)
        name, _, window = spec.partition("@")
        a, sep, b = window.partition(":")
        if not name or not sep:
            raise ValueError(f"bag spec {spec!r} is not <bag> or <bag>@<t0>:<t1>")
        t0 = float(a) if a else -math.inf
        t1 = float(b) if b else math.inf
        if not t0 < t1:
            raise ValueError(f"bag spec {spec!r}: t0 must be before t1")
        return cls(name, t0, t1)


def specs_overlap(a: BagSpec, b: BagSpec) -> bool:
    """True when two specs can share a scan (same bag, overlapping windows)."""
    return a.name == b.name and a.t0 < b.t1 and b.t0 < a.t1


def find_in(dirs: list[Path], name: str) -> Path:
    """The first `dir / name` that exists."""
    for d in dirs:
        if (d / name).exists():
            return d
    raise FileNotFoundError(f"{name} is in none of {[str(d) for d in dirs]}")


def bag_direction(path_xy: NDArray[np.float64]) -> str:
    """ccw when the driven path ahead bends left on most scans, else cw."""
    left = 0
    total = 0
    for p in path_xy:
        ok = np.all(np.isfinite(p), axis=-1)
        if ok.sum() < 2:
            continue
        end = p[ok][-1]
        total += 1
        left += int(end[1] > 0.0)
    return "ccw" if total and left / total > 0.5 else "cw"


def collect(
    spec: BagSpec,
    bag_dir: Path,
    labels_dir: Path,
    perceiver: TrackPerceiver,
    horizon: int,
    target_m: float,
    out: Samples,
    tracer: TrackPerceiver | None = None,
) -> None:
    """Append the labelled scans of `spec` (inside its window) to `out`. With `tracer` (the
    geometric backend) the disagreement is computed, else it reads the cap."""
    scans, speed_t, speed_mps = sl.load_scanset(bag_dir, labels_dir / "cache")
    with np.load(labels_dir / f"{bag_dir.name}.npz") as z:
        index, label, label_valid, path_xy = z["index"], z["label"], z["valid_count"], z["path_xy"]
    stamp = scans.stamp_s[index] if len(index) else np.zeros(0)
    keep = (stamp >= spec.t0) & (stamp < spec.t1)
    index, label, label_valid, path_xy = index[keep], label[keep], label_valid[keep], path_xy[keep]
    direction = bag_direction(path_xy)
    speed = np.interp(scans.stamp_s[index], speed_t, np.abs(speed_mps)) if len(index) else []
    name = (
        spec.name
        if math.isinf(spec.t0) and math.isinf(spec.t1)
        else f"{spec.name}@{spec.t0:.0f}:{spec.t1:.0f}"
    )
    for k, i in enumerate(index):
        args = (
            scans.ranges[int(i)],
            scans.angle_min,
            scans.angle_increment,
            scans.range_min,
            scans.range_max,
        )
        t = perceiver.process(*args)
        f = track_features(t, horizon)
        dis = disagreement(t, tracer.process(*args), horizon) if tracer else DISAGREEMENT_CAP_M
        out.bag.append(name)
        out.x.append(np.full(len(FEATURES), np.nan) if f is None else f)
        out.y.append(label_of(t, label[k], int(label_valid[k]), horizon, target_m))
        out.speed.append(float(speed[k]))
        out.direction.append(direction)
        out.extra.append(np.array([max_turn(t, horizon), dis]))


def ramp_confidence(x: NDArray[np.float64]) -> NDArray[np.float64]:
    """The planner's three track ramps (the age ramp aside) on feature rows; 0 for NaN rows."""

    def down(v: NDArray[np.float64], full: float, zero: float) -> NDArray[np.float64]:
        return np.clip((zero - v) / (zero - full), 0.0, 1.0)

    def up(v: NDArray[np.float64], zero: float, full: float) -> NDArray[np.float64]:
        return np.clip((v - zero) / (full - zero), 0.0, 1.0)

    c = np.minimum(
        np.minimum(down(x[:, 2], *RAMPS["intrusion"]), down(x[:, 1], *RAMPS["residual"])),
        up(x[:, 0], *RAMPS["valid"]),
    )
    return np.where(np.all(np.isfinite(x), axis=1), c, 0.0)


def fit_logistic(
    x: NDArray[np.float64],
    y: NDArray[np.float64],
    l2: float = 1e-3,
    iters: int = 4000,
    signs: tuple[float, ...] = SIGNS,
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64], float]:
    """(mean, scale, weights, bias) of a logistic fit with the weight signs projected onto
    `signs` after every step (convex, so plain projected gradient descent converges)."""
    mean = x.mean(axis=0)
    scale = x.std(axis=0)
    scale = np.where(scale > 1e-9, scale, 1.0)
    z = (x - mean) / scale
    w = np.zeros(z.shape[1])
    b = float(np.log((y.mean() + 1e-6) / (1.0 - y.mean() + 1e-6)))
    sg = np.array(signs)
    lr = 0.5
    for _ in range(iters):
        p = 1.0 / (1.0 + np.exp(-np.clip(z @ w + b, -40.0, 40.0)))
        g = p - y
        w -= lr * (z.T @ g / len(y) + l2 * w)
        b -= lr * float(g.mean())
        w = np.where(w * sg < 0.0, 0.0, w)
    return mean, scale, w, b


def fit_temperature(logit: NDArray[np.float64], y: NDArray[np.float64]) -> float:
    """The temperature in [0.2, 5] minimising the negative log likelihood (grid, then refine)."""

    def nll(t: float) -> float:
        p = np.clip(1.0 / (1.0 + np.exp(-np.clip(logit / t, -40.0, 40.0))), 1e-9, 1.0 - 1e-9)
        return float(-np.mean(y * np.log(p) + (1.0 - y) * np.log(1.0 - p)))

    grid = np.exp(np.linspace(np.log(0.2), np.log(5.0), 81))
    best = float(grid[int(np.argmin([nll(t) for t in grid]))])
    fine = best * np.exp(np.linspace(-0.05, 0.05, 41))
    return float(fine[int(np.argmin([nll(t) for t in fine]))])


def ece(p: NDArray[np.float64], y: NDArray[np.float64], bins: int = 10) -> float:
    """Expected calibration error with equal width bins."""
    if len(p) == 0:
        return math.nan
    edges = np.linspace(0.0, 1.0, bins + 1)
    idx = np.clip(np.digitize(p, edges[1:-1]), 0, bins - 1)
    total = 0.0
    for b in range(bins):
        m = idx == b
        if m.any():
            total += m.mean() * abs(float(p[m].mean()) - float(y[m].mean()))
    return total


def brier(p: NDArray[np.float64], y: NDArray[np.float64]) -> float:
    return float(np.mean((p - y) ** 2)) if len(p) else math.nan


def fit_platt(
    logit: NDArray[np.float64], y: NDArray[np.float64], iters: int = 3000
) -> tuple[float, float]:
    """(slope, offset) of a two-parameter recalibration p = sigmoid(slope * logit + offset), the
    slope held non-negative (a diagnostic: the runtime table has a temperature only)."""
    a, b = 1.0, 0.0
    for _ in range(iters):
        p = 1.0 / (1.0 + np.exp(-np.clip(a * logit + b, -40.0, 40.0)))
        g = p - y
        a = max(a - 0.1 * float(np.mean(g * logit)), 0.0)
        b -= 0.5 * float(g.mean())
    return a, b


def sigmoid(v: NDArray[np.float64]) -> NDArray[np.float64]:
    return 1.0 / (1.0 + np.exp(-np.clip(v, -40.0, 40.0)))


@dataclass
class Model:
    """A monotone logistic over chosen columns (the four FEATURES, then any EXTRA_FEATURES),
    with a temperature, and one per cell with `per_cell`. `platt` is the diagnostic
    recalibration of the raw logit, fitted on the temperature split."""

    extras: tuple[str, ...]
    per_cell: bool
    parts: dict[str, dict[str, Any]] = field(default_factory=dict)

    def columns(self, a: dict[str, NDArray[Any]]) -> NDArray[np.float64]:
        idx = [EXTRA_FEATURES.index(e) for e in self.extras]
        return np.column_stack([a["x"], a["extra"][:, idx]]) if idx else a["x"]

    def signs(self) -> tuple[float, ...]:
        return SIGNS + tuple(EXTRA_SIGNS[EXTRA_FEATURES.index(e)] for e in self.extras)

    def cells(self, a: dict[str, NDArray[Any]]) -> dict[str, NDArray[np.bool_]]:
        n = len(a["y"])
        if not self.per_cell:
            return {"all": np.ones(n, dtype=bool)}
        return {"corner": a["corner"], "arc": ~a["corner"]}

    def fit(self, fit: dict[str, NDArray[Any]], cal: dict[str, NDArray[Any]]) -> None:
        xf, xc = self.columns(fit), self.columns(cal)
        okf, okc = np.all(np.isfinite(xf), axis=1), np.all(np.isfinite(xc), axis=1)
        cf_, cc = self.cells(fit), self.cells(cal)
        for name in cf_:
            m = okf & cf_[name]
            mean, scale, w, b = fit_logistic(xf[m], fit["y"][m], signs=self.signs())
            part = {"mean": mean, "scale": scale, "weights": w, "bias": b}
            mc = okc & cc[name]
            raw = self._raw(part, xc[mc])
            part["temperature"] = fit_temperature(raw, cal["y"][mc])
            part["platt"] = fit_platt(raw, cal["y"][mc])
            self.parts[name] = part

    @staticmethod
    def _raw(part: dict[str, Any], x: NDArray[np.float64]) -> NDArray[np.float64]:
        return ((x - part["mean"]) / part["scale"]) @ part["weights"] + part["bias"]

    def predict(
        self, a: dict[str, NDArray[Any]]
    ) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """(temperature-calibrated, Platt-recalibrated) confidence; 0 for an unusable track."""
        x = self.columns(a)
        ok = np.all(np.isfinite(x), axis=1)
        p_t, p_p = np.zeros(len(x)), np.zeros(len(x))
        for name, m in self.cells(a).items():
            part, mm = self.parts[name], ok & m
            raw = self._raw(part, x[mm])
            p_t[mm] = sigmoid(raw / part["temperature"])
            slope, offset = part["platt"]
            p_p[mm] = sigmoid(slope * raw + offset)
        return p_t, p_p

    def table(self, horizon: int, target_m: float) -> ConfidenceTable | None:
        """The runtime table, or None when the model has extras or cells (not representable)."""
        if self.extras or self.per_cell:
            return None
        p = self.parts["all"]
        return ConfidenceTable(
            horizon,
            target_m,
            tuple(float(v) for v in p["mean"]),
            tuple(float(v) for v in p["scale"]),
            tuple(float(v) for v in p["weights"]),
            float(p["bias"]),
            float(p["temperature"]),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "features": list(FEATURES) + list(self.extras),
            "per_cell": self.per_cell,
            "parts": {
                k: {
                    kk: (list(map(float, vv)) if isinstance(vv, (np.ndarray, tuple)) else float(vv))
                    for kk, vv in v.items()
                }
                for k, v in self.parts.items()
            },
        }


def score(model: Model, a: dict[str, NDArray[Any]]) -> dict[str, Any]:
    """ECE and Brier of the learned confidence (and its Platt diagnostic) and of the ramps, per
    direction x cell (all, corner, arc) and overall."""
    learned, platt = model.predict(a)
    ramps = ramp_confidence(a["x"])
    out: dict[str, Any] = {}
    for d in ("all", "cw", "ccw"):
        dm = np.ones(len(a["y"]), dtype=bool) if d == "all" else a["direction"] == d
        for cell in CELLS:
            m = dm if cell == "all" else dm & (a["corner"] if cell == "corner" else ~a["corner"])
            if not m.any():
                continue
            y = a["y"][m]
            bl, br, bp = brier(learned[m], y), brier(ramps[m], y), brier(platt[m], y)
            out[d if cell == "all" else f"{d}/{cell}"] = {
                "n": int(m.sum()),
                "positive_share": float(y.mean()),
                "mean_confidence": float(learned[m].mean()),
                "ece_learned": ece(learned[m], y),
                "ece_ramps": ece(ramps[m], y),
                "brier_learned": bl,
                "brier_ramps": br,
                "brier_improvement": (br - bl) / br if br > 0.0 else math.nan,
                "ece_platt": ece(platt[m], y),
                "brier_improvement_platt": (br - bp) / br if br > 0.0 else math.nan,
            }
    return out


def verdict(test_scores: dict[str, Any], head_ms: float | None) -> dict[str, Any]:
    """The P8 targets on the test split, per direction (both must hold in each)."""
    out: dict[str, Any] = {}
    for d in ("cw", "ccw"):
        s = test_scores.get(d)
        if s is None:
            out[d] = {"met": False, "why": "no held-out scans in this direction"}
            continue
        e, g = s["ece_learned"], s["brier_improvement"]
        out[d] = {"ece": e, "brier_gain": g, "met": bool(e < TARGET_ECE and g >= TARGET_BRIER_GAIN)}
    out["head_ms"] = head_ms
    out["head_met"] = head_ms is not None and head_ms <= TARGET_HEAD_MS
    out["met"] = bool(out["cw"]["met"] and out["ccw"]["met"] and out["head_met"])
    return out


def timing(
    scan_args: list[tuple[Any, ...]],
    perceiver: TrackPerceiver,
    tracer: TrackPerceiver,
    table: ConfidenceTable,
    horizon: int,
) -> dict[str, float]:
    """Per-scan cost on this machine (ms, p50/p99): the net, the head (features + table), the
    curvature feature and the tracer on the same scan (the disagreement's extra work)."""
    t: dict[str, list[float]] = {"net": [], "head": [], "curvature": [], "tracer": []}
    for args in scan_args:
        t0 = time.perf_counter()
        track = perceiver.process(*args)
        t1 = time.perf_counter()
        table.predict(track)
        t2 = time.perf_counter()
        max_turn(track, horizon)
        t3 = time.perf_counter()
        tracer.process(*args)
        t4 = time.perf_counter()
        for k, v in zip(t, (t1 - t0, t2 - t1, t3 - t2, t4 - t3), strict=True):
            t[k].append(v * 1e3)
    out: dict[str, float] = {}
    for k, v in t.items():
        out[f"{k}_p50_ms"] = float(np.percentile(v, 50))
        out[f"{k}_p99_ms"] = float(np.percentile(v, 99))
    return out


def counts(a: dict[str, NDArray[Any]]) -> dict[str, int]:
    """Label counts per direction x speed bin x bag (the bag stands for the layout cell)."""
    out: dict[str, int] = {}
    sbin = np.digitize(a["speed"], SPEED_BINS)
    names = ("slow", "medium", "fast")
    for bag, d, s in zip(a["bag"], a["direction"], sbin, strict=True):
        key = f"{d}/{names[int(s)]}/{bag}"
        out[key] = out.get(key, 0) + 1
    return dict(sorted(out.items()))


def write_bundle(
    src: Path, table: ConfidenceTable, dst: Path, model_id: str, notes: list[str]
) -> None:
    """A copy of bundle `src` with the confidence table as a checksummed payload file and
    io.confidence, under a new model_id. `src` is not touched."""
    manifest = yaml.safe_load((src / "manifest.yaml").read_text())
    dst.mkdir(parents=True, exist_ok=False)
    for entry in manifest["payload"]:
        shutil.copy2(src / entry["file"], dst / entry["file"])
    name = "confidence.json"
    body = json.dumps(table.to_dict(), indent=2) + "\n"
    (dst / name).write_text(body)
    manifest["payload"].append({"file": name, "sha256": hashlib.sha256(body.encode()).hexdigest()})
    manifest["io"]["confidence"] = {"file": name, "version": 1}
    manifest["data"] = (
        list(manifest.get("data") or [])
        + [f"PLAN_PNP2 P8: {model_id} is {manifest['model_id']} with a learned confidence table"]
        + notes
    )
    manifest["model_id"] = model_id
    (dst / "manifest.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--bundle", type=Path, required=True)
    ap.add_argument("--labels", type=Path, nargs="+", required=True)
    ap.add_argument("--bags-root", type=Path, nargs="+", required=True)
    ap.add_argument("--fit", nargs="+", required=True)
    ap.add_argument("--cal", nargs="+", required=True)
    ap.add_argument("--test", nargs="+", required=True)
    ap.add_argument("--horizon", type=int, default=DEFAULT_HORIZON)
    ap.add_argument("--target-m", type=float, default=DEFAULT_TARGET_M)
    ap.add_argument("--extra-features", nargs="*", choices=EXTRA_FEATURES, default=[])
    ap.add_argument("--per-cell", action="store_true")
    ap.add_argument(
        "--car-net-p50-ms",
        type=float,
        default=None,
        help="the net's measured on-car p50 (ms, /pnp/perception/status latency); the head cost on "
        "the car is estimated as this machine's head time times on-car / this-machine net time",
    )
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--new-bundle", type=Path, default=None)
    ap.add_argument("--model-id", default=None)
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    try:
        specs = {k: [BagSpec.parse(s) for s in getattr(args, k)] for k in ("fit", "cal", "test")}
    except ValueError as exc:
        ap.error(str(exc))
    for i, a in enumerate(("fit", "cal", "test")):
        for b in ("fit", "cal", "test")[i + 1 :]:
            if any(specs_overlap(x, y) for x in specs[a] for y in specs[b]):
                ap.error("fit, cal and test bags must be disjoint")
    live = load_live_vehicle()
    perceivers = build_perceivers(live, args.bundle)
    perceiver, tracer = perceivers[BACKEND_NET], perceivers[BACKEND_GEOMETRIC]
    need_tracer = "disagreement" in args.extra_features
    sets: dict[str, dict[str, NDArray[Any]]] = {}
    for split in ("fit", "cal", "test"):
        s = Samples()
        for spec in specs[split]:
            labels_dir = find_in(args.labels, f"{spec.name}.npz")
            bag_dir = find_in(args.bags_root, spec.name) / spec.name
            collect(
                spec,
                bag_dir,
                labels_dir,
                perceiver,
                args.horizon,
                args.target_m,
                s,
                tracer if need_tracer else None,
            )
            log.info("%s %s: %d labelled scans so far", split, spec.name, len(s.y))
        sets[split] = s.arrays()
    model = Model(tuple(args.extra_features), args.per_cell)
    model.fit(sets["fit"], sets["cal"])
    # Timing on the first labelled scans of the first fit bag, with a four-feature table.
    first = specs["fit"][0]
    scans, _, _ = sl.load_scanset(
        find_in(args.bags_root, first.name) / first.name,
        find_in(args.labels, f"{first.name}.npz") / "cache",
    )
    with np.load(find_in(args.labels, f"{first.name}.npz") / f"{first.name}.npz") as z:
        idx = z["index"][:300]
    head_table = Model((), False)
    head_table.fit(sets["fit"], sets["cal"])
    table4 = head_table.table(args.horizon, args.target_m)
    assert table4 is not None
    tm = timing(
        [
            (
                scans.ranges[int(i)],
                scans.angle_min,
                scans.angle_increment,
                scans.range_min,
                scans.range_max,
            )
            for i in idx
        ],
        perceiver,
        tracer,
        table4,
        args.horizon,
    )
    if args.car_net_p50_ms:
        tm["car_net_p50_ms"] = args.car_net_p50_ms
        tm["car_time_factor"] = args.car_net_p50_ms / tm["net_p50_ms"]
        head = tm["head_p50_ms"] + ("curvature" in args.extra_features) * tm["curvature_p50_ms"]
        head += need_tracer * tm["tracer_p50_ms"]
        tm["head_on_car_est_ms"] = head * tm["car_time_factor"]
    scores = {k: score(model, v) for k, v in sets.items()}
    report = {
        "bundle": str(args.bundle),
        "horizon_stations": args.horizon,
        "target_error_m": args.target_m,
        "corner_turn_rad": CORNER_TURN_RAD,
        "bags": {k: list(getattr(args, k)) for k in ("fit", "cal", "test")},
        "model": model.to_dict(),
        "scores": scores,
        "timing": tm,
        "verdict": verdict(scores["test"], tm.get("head_on_car_est_ms")),
        "counts": {k: counts(v) for k, v in sets.items()},
    }
    table = model.table(args.horizon, args.target_m)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    if table is not None:
        (args.out_dir / "confidence.json").write_text(json.dumps(table.to_dict(), indent=2) + "\n")
    (args.out_dir / "report.json").write_text(json.dumps(report, indent=2, allow_nan=True) + "\n")
    print(json.dumps({"verdict": report["verdict"], "test": scores["test"]}, indent=2))
    if args.new_bundle is not None:
        if not args.model_id:
            ap.error("--new-bundle needs --model-id")
        if table is None:
            ap.error("--new-bundle: extra features or per-cell models cannot go into a bundle")
        if not report["verdict"]["met"]:
            ap.error("--new-bundle: the held-out targets are not met (see report verdict)")
        write_bundle(
            args.bundle,
            table,
            args.new_bundle,
            args.model_id,
            [
                (
                    f"confidence fit bags {args.fit}, temperature bags {args.cal}, test bags "
                    f"{args.test}; horizon {args.horizon} stations, target {args.target_m} m; "
                    f"report {args.out_dir / 'report.json'}"
                )
            ],
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
