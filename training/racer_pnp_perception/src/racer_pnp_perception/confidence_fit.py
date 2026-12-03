"""PLAN_PNP2 P8: fit the learned, calibrated track confidence and build a bundle that carries it.

For every self-labelled scan of the given bags the perceiver's own track gives four features
(`racer_track_perception.confidence.track_features`) and the label says whether the centreline
error over the first `horizon` stations (both valid) is under `target` metres. A logistic model
with monotone weight signs is fitted on the fit bags; its temperature on separate calibration
bags; both are scored on the test bags against the planner's hand-set ramps (without the age
ramp, which the planner keeps applying). Splits are by bag, never by frame. Only bags the net
never trained on may be used (the bundle's `data` notes list its training segments).

    uv run python -m racer_pnp_perception.confidence_fit --bundle <trackperc dir> \\
        --labels <selflabels dir> --bags-root <bags dir> --fit A B --cal C --test D \\
        --out-dir <dir> [--new-bundle <dir> --model-id <id>]
"""

from __future__ import annotations

import argparse
import hashlib
import json
import logging
import math
import shutil
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml
from numpy.typing import NDArray
from racer_track_perception import track as tr
from racer_track_perception.confidence import FEATURES, SIGNS, ConfidenceTable, track_features
from racer_track_perception.core import BACKEND_NET, TrackPerceiver
from racer_track_perception.vehicle import load_live_vehicle

from racer_pnp_perception import selflabel as sl
from racer_pnp_perception.eval_bags import build_perceivers

log = logging.getLogger(__name__)

DEFAULT_HORIZON = 8  # stations: 1.6 m at 0.2 m, about the planner's horizon at the speed cap
DEFAULT_TARGET_M = 0.10
#: The planner's ramp ends (racer_planner LogicParams defaults, planner_logic.hpp).
RAMPS = {"intrusion": (0.03, 0.15), "residual": (0.10, 0.30), "valid": (3.0, 8.0)}
SPEED_BINS = (0.5, 1.0)  # m/s: slow, medium, fast


@dataclass
class Samples:
    bag: list[str] = field(default_factory=list)
    x: list[NDArray[np.float64]] = field(default_factory=list)  # NaN row: unusable track
    y: list[float] = field(default_factory=list)
    speed: list[float] = field(default_factory=list)
    direction: list[str] = field(default_factory=list)

    def arrays(self) -> dict[str, NDArray[Any]]:
        return {
            "bag": np.array(self.bag),
            "x": np.array(self.x, dtype=np.float64).reshape(-1, len(FEATURES)),
            "y": np.array(self.y, dtype=np.float64),
            "speed": np.array(self.speed, dtype=np.float64),
            "direction": np.array(self.direction),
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
    bag_dir: Path,
    labels_dir: Path,
    perceiver: TrackPerceiver,
    horizon: int,
    target_m: float,
    out: Samples,
) -> None:
    scans, speed_t, speed_mps = sl.load_scanset(bag_dir, labels_dir / "cache")
    with np.load(labels_dir / f"{bag_dir.name}.npz") as z:
        index, label, label_valid, path_xy = z["index"], z["label"], z["valid_count"], z["path_xy"]
    direction = bag_direction(path_xy)
    speed = np.interp(scans.stamp_s[index], speed_t, np.abs(speed_mps)) if len(index) else []
    for k, i in enumerate(index):
        t = perceiver.process(
            scans.ranges[int(i)],
            scans.angle_min,
            scans.angle_increment,
            scans.range_min,
            scans.range_max,
        )
        f = track_features(t, horizon)
        out.bag.append(bag_dir.name)
        out.x.append(np.full(len(FEATURES), np.nan) if f is None else f)
        out.y.append(label_of(t, label[k], int(label_valid[k]), horizon, target_m))
        out.speed.append(float(speed[k]))
        out.direction.append(direction)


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
    x: NDArray[np.float64], y: NDArray[np.float64], l2: float = 1e-3, iters: int = 4000
) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64], float]:
    """(mean, scale, weights, bias) of a logistic fit with the weight signs projected onto
    `SIGNS` after every step (convex, so plain projected gradient descent converges)."""
    mean = x.mean(axis=0)
    scale = x.std(axis=0)
    scale = np.where(scale > 1e-9, scale, 1.0)
    z = (x - mean) / scale
    w = np.zeros(z.shape[1])
    b = float(np.log((y.mean() + 1e-6) / (1.0 - y.mean() + 1e-6)))
    signs = np.array(SIGNS)
    lr = 0.5
    for _ in range(iters):
        p = 1.0 / (1.0 + np.exp(-np.clip(z @ w + b, -40.0, 40.0)))
        g = p - y
        w -= lr * (z.T @ g / len(y) + l2 * w)
        b -= lr * float(g.mean())
        w = np.where(w * signs < 0.0, 0.0, w)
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


def score(table: ConfidenceTable, a: dict[str, NDArray[Any]]) -> dict[str, Any]:
    """ECE and Brier of the learned confidence and of the ramps, per direction and overall."""
    usable = np.all(np.isfinite(a["x"]), axis=1)
    learned = np.zeros(len(a["y"]))
    if usable.any():
        learned[usable] = table.predict_features(a["x"][usable])
    ramps = ramp_confidence(a["x"])
    out: dict[str, Any] = {}
    for name in ("all", "cw", "ccw"):
        m = np.ones(len(a["y"]), dtype=bool) if name == "all" else a["direction"] == name
        if not m.any():
            continue
        y = a["y"][m]
        bl, br = brier(learned[m], y), brier(ramps[m], y)
        out[name] = {
            "n": int(m.sum()),
            "positive_share": float(y.mean()),
            "ece_learned": ece(learned[m], y),
            "ece_ramps": ece(ramps[m], y),
            "brier_learned": bl,
            "brier_ramps": br,
            "brier_improvement": (br - bl) / br if br > 0.0 else math.nan,
        }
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
    ap.add_argument("--labels", type=Path, required=True)
    ap.add_argument("--bags-root", type=Path, required=True)
    ap.add_argument("--fit", nargs="+", required=True)
    ap.add_argument("--cal", nargs="+", required=True)
    ap.add_argument("--test", nargs="+", required=True)
    ap.add_argument("--horizon", type=int, default=DEFAULT_HORIZON)
    ap.add_argument("--target-m", type=float, default=DEFAULT_TARGET_M)
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--new-bundle", type=Path, default=None)
    ap.add_argument("--model-id", default=None)
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    if (
        set(args.fit) & set(args.cal)
        or set(args.fit) & set(args.test)
        or set(args.cal) & set(args.test)
    ):
        ap.error("fit, cal and test bags must be disjoint")
    live = load_live_vehicle()
    perceiver = build_perceivers(live, args.bundle)[BACKEND_NET]
    sets: dict[str, dict[str, NDArray[Any]]] = {}
    for split in ("fit", "cal", "test"):
        s = Samples()
        for name in getattr(args, split):
            collect(args.bags_root / name, args.labels, perceiver, args.horizon, args.target_m, s)
            log.info("%s %s: %d labelled scans so far", split, name, len(s.y))
        sets[split] = s.arrays()
    fit = sets["fit"]
    ok = np.all(np.isfinite(fit["x"]), axis=1)
    mean, scale, w, b = fit_logistic(fit["x"][ok], fit["y"][ok])
    raw = ConfidenceTable(
        args.horizon, args.target_m, tuple(mean), tuple(scale), tuple(w), float(b), 1.0
    )
    cal = sets["cal"]
    okc = np.all(np.isfinite(cal["x"]), axis=1)
    temp = fit_temperature(raw.logit(cal["x"][okc]), cal["y"][okc])
    table = ConfidenceTable.from_dict({**raw.to_dict(), "temperature": temp})
    report = {
        "bundle": str(args.bundle),
        "horizon_stations": args.horizon,
        "target_error_m": args.target_m,
        "bags": {k: list(getattr(args, k)) for k in ("fit", "cal", "test")},
        "table": table.to_dict(),
        "scores": {k: score(table, v) for k, v in sets.items()},
        "counts": {k: counts(v) for k, v in sets.items()},
    }
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "confidence.json").write_text(json.dumps(table.to_dict(), indent=2) + "\n")
    (args.out_dir / "report.json").write_text(json.dumps(report, indent=2, allow_nan=True) + "\n")
    print(json.dumps(report["scores"], indent=2))
    if args.new_bundle is not None:
        if not args.model_id:
            ap.error("--new-bundle needs --model-id")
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
