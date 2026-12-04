"""C's learned first-lap terminal value (PLAN_PNP2 P9).

On an unseen track lap memory has nothing to give on lap 1. This model gives MPPI a learned
terminal cost from the first tick: from a rollout's end state on the local track (station s,
speed v, under the speed cap v_cap in force) it predicts how long the car will take to cover the
next PREVIEW_M metres of track, as the ratio to the nominal PREVIEW_M / v_cap. The planner already
rewards progress (the nominal reference); the learned part is the bounded correction g = ratio - 1,
costed as w_progress * PREVIEW_M * g, so a rollout that ends fast into a bend pays for the slowing
it forces and one that ends slow on a straight pays for the speed it must win back.

Inputs (FEATURES, all computable by the planner from the local track it receives):
v / v_cap, v_cap, the unsigned curvature at 0, 0.25, 0.5, 0.75 and 1.0 m ahead of the end station
(three point heading change on a 0.20 m polyline, as racer_planner TrackProjector::curvature), and
the smallest half width over the next PREVIEW_M metres.

Labels are elapsed-time outcomes of the car's own safe completed suffixes (sim ground truth
traces from track_family_runner --trace-out): the time from each odometry tick until the car's
station along the true centreline is PREVIEW_M further on. A suffix that holds a safety event or a
wall contact, or does not finish before the run ends, or stalls, is censored: counted, never fit.
The target is a time, never a driver action.

The exported model (8 inputs, 16 tanh hidden, 1 output) carries its support box (per feature
percentile range of the fit data); the planner shrinks the correction to zero outside it and clamps
it to [G_MIN, G_MAX], and it makes the per solve table monotonic in progress.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

TERMINAL_SCHEMA_VERSION = 1
KIND = "terminal_value"
PREVIEW_M = 1.0
STATION_SPACING_M = 0.20
CURVATURE_OFFSETS_M = (0.0, 0.25, 0.5, 0.75, 1.0)
FEATURES = (
    "v_ratio",
    "v_cap_mps",
    "kappa_0",
    "kappa_25",
    "kappa_50",
    "kappa_75",
    "kappa_100",
    "half_width_min_m",
)
HIDDEN = 16
G_MIN = -0.25
G_MAX = 1.5
SUPPORT_PERCENTILES = (1.0, 99.0)
#: Outside the support box the correction falls linearly to zero over this fraction of the box
#: width (per feature, the weights multiply).
SUPPORT_MARGIN = 0.25
#: A suffix slower than this many nominal times is a stall: censored.
STALL_RATIO = 6.0
PAYLOAD_FILE = "terminal.yaml"


# ---------------------------------------------------------------- geometry


def resample_loop(x: np.ndarray, y: np.ndarray, spacing: float) -> tuple[np.ndarray, np.ndarray]:
    """A closed polyline resampled at `spacing` metres of arc length (the last point is not the
    first again)."""
    px = np.append(np.asarray(x, float), x[0])
    py = np.append(np.asarray(y, float), y[0])
    seg = np.hypot(np.diff(px), np.diff(py))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    length = float(s[-1])
    n = max(3, round(length / spacing))
    t = np.linspace(0.0, length, n, endpoint=False)
    return np.interp(t, s, px), np.interp(t, s, py)


def polyline_curvature(x: np.ndarray, y: np.ndarray, loop: bool = True) -> np.ndarray:
    """Unsigned curvature per vertex: the heading change from the segment before it to the one
    after it over the mean of their lengths (racer_planner TrackProjector::curvature; on an open
    polyline the end vertices take their neighbour's)."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    if loop:
        dx = np.diff(np.append(x, x[0]))
        dy = np.diff(np.append(y, y[0]))
        prev_dx, prev_dy = np.roll(dx, 1), np.roll(dy, 1)
        lens, prev_lens = np.hypot(dx, dy), np.hypot(prev_dx, prev_dy)
        cross = prev_dx * dy - prev_dy * dx
        dot = prev_dx * dx + prev_dy * dy
        mean_len = 0.5 * (lens + prev_lens)
        return np.where(
            mean_len > 1e-9, np.abs(np.arctan2(cross, dot)) / np.maximum(mean_len, 1e-9), 0.0
        )
    n = len(x)
    out = np.zeros(n)
    if n < 3:
        return out
    dx, dy = np.diff(x), np.diff(y)
    lens = np.hypot(dx, dy)
    for i in range(n):
        k = min(max(i, 1), n - 2)
        cross = dx[k - 1] * dy[k] - dy[k - 1] * dx[k]
        dot = dx[k - 1] * dx[k] + dy[k - 1] * dy[k]
        ln = 0.5 * (lens[k - 1] + lens[k])
        out[i] = abs(math.atan2(cross, dot)) / ln if ln > 1e-9 else 0.0
    return out


@dataclass
class LoopTrack:
    """A closed centreline resampled at STATION_SPACING_M, with its curvature, half width and
    a projection that returns the unwrapped station of a sequence of points."""

    x: np.ndarray
    y: np.ndarray
    half_width_m: float
    kappa: np.ndarray = field(init=False)
    length_m: float = field(init=False)

    def __post_init__(self) -> None:
        self.x, self.y = resample_loop(self.x, self.y, STATION_SPACING_M)
        self.kappa = polyline_curvature(self.x, self.y, loop=True)
        self.length_m = float(
            np.sum(
                np.hypot(
                    np.diff(np.append(self.x, self.x[0])), np.diff(np.append(self.y, self.y[0]))
                )
            )
        )

    @property
    def spacing_m(self) -> float:
        return self.length_m / len(self.x)

    def project(self, px: np.ndarray, py: np.ndarray) -> np.ndarray:
        """Unwrapped arc length of each point (nearest vertex plus the along-segment part); the
        lap count is unwrapped so the station grows along the run."""
        n = len(self.x)
        sp = self.spacing_m
        out = np.empty(len(px))
        turns = 0
        prev = None
        for i, (a, b) in enumerate(zip(px, py, strict=True)):
            d2 = (self.x - a) ** 2 + (self.y - b) ** 2
            k = int(np.argmin(d2))
            k1 = (k + 1) % n
            ux, uy = self.x[k1] - self.x[k], self.y[k1] - self.y[k]
            ln = math.hypot(ux, uy)
            along = ((a - self.x[k]) * ux + (b - self.y[k]) * uy) / ln if ln > 0 else 0.0
            s = (k * sp + along) % self.length_m
            if prev is not None:
                if s - prev < -0.5 * self.length_m:
                    turns += 1
                elif s - prev > 0.5 * self.length_m:
                    turns -= 1
            prev = s
            out[i] = s + turns * self.length_m
        return out

    def kappa_at(self, s: np.ndarray) -> np.ndarray:
        n = len(self.x)
        idx = np.rint(np.asarray(s) / self.spacing_m).astype(int) % n
        return self.kappa[idx]


def features_at(track: LoopTrack, s: np.ndarray, v: np.ndarray, v_cap: np.ndarray) -> np.ndarray:
    """FEATURES for end states (s, v) under cap v_cap on a known loop."""
    s = np.asarray(s, float)
    cols = [np.asarray(v, float) / np.asarray(v_cap, float), np.asarray(v_cap, float)]
    cols += [track.kappa_at(s + off) for off in CURVATURE_OFFSETS_M]
    cols.append(np.full_like(s, track.half_width_m))
    return np.stack(cols, axis=1)


# ---------------------------------------------------------------- labels


@dataclass
class Suffixes:
    """Feature rows and ratio labels of one run, and why the rest were not used."""

    x: np.ndarray
    ratio: np.ndarray
    censored: dict[str, int]
    run: str


def cap_at(t: np.ndarray, series: list[list[float]], default: float) -> np.ndarray:
    """The guidance speed cap in force at each time (a step function of (t, cap) pairs)."""
    if not series:
        return np.full(len(t), default)
    ts = np.array([p[0] for p in series], float)
    cs = np.array([p[1] for p in series], float)
    idx = np.searchsorted(ts, t, side="right") - 1
    return np.where(idx >= 0, cs[np.clip(idx, 0, len(cs) - 1)], cs[0])


def label_run(
    track: LoopTrack,
    odom: np.ndarray,
    result: dict[str, Any],
    run: str,
    stride: int = 1,
) -> Suffixes:
    """Elapsed-time labels of one run's odometry (t, x, y, yaw, v rows). A tick is used when the
    car is driving (after `driving_first_s`), reaches PREVIEW_M further on before the run ends,
    in under STALL_RATIO nominal times, with no safety event or wall contact in between."""
    t, px, py, v = odom[:, 0], odom[:, 1], odom[:, 2], odom[:, 4]
    s = track.project(px, py)
    # The station may only grow: a backwards blip of a few mm must not end a suffix early.
    s_mono = np.maximum.accumulate(s)
    caps = cap_at(t, result.get("guidance_cap_series") or [], float(result.get("v_lap1_mps", 0.9)))
    bad_t = sorted(
        [float(e["t_s"]) for e in result.get("safety_events", []) if float(e.get("t_s", -1)) >= 0]
        + [float(c["t_s"]) for c in result.get("contact_points", []) if "t_s" in c]
    )
    start = float(result.get("driving_first_s", 0.0))
    target = s_mono + PREVIEW_M
    j = np.searchsorted(s_mono, target, side="left")
    censored = {"not_driving": 0, "run_end": 0, "stall": 0, "event": 0}
    rows, labels = [], []
    for i in range(0, len(t), stride):
        if t[i] < start:
            censored["not_driving"] += 1
            continue
        if j[i] >= len(t):
            censored["run_end"] += 1
            continue
        k = j[i]
        # Linear interpolation of the crossing time between ticks k-1 and k.
        s0, s1 = s_mono[k - 1], s_mono[k]
        frac = (target[i] - s0) / (s1 - s0) if s1 > s0 else 1.0
        t_reach = t[k - 1] + frac * (t[k] - t[k - 1])
        elapsed = t_reach - t[i]
        ratio = elapsed * caps[i] / PREVIEW_M
        if not math.isfinite(ratio) or ratio > STALL_RATIO:
            censored["stall"] += 1
            continue
        lo = np.searchsorted(bad_t, t[i], side="left")
        if lo < len(bad_t) and bad_t[lo] <= t_reach:
            censored["event"] += 1
            continue
        rows.append(i)
        labels.append(ratio)
    idx = np.array(rows, int)
    x = features_at(track, s[idx], v[idx], caps[idx]) if len(idx) else np.zeros((0, len(FEATURES)))
    return Suffixes(x=x, ratio=np.array(labels, float), censored=censored, run=run)


# ---------------------------------------------------------------- model


@dataclass(frozen=True)
class TerminalModel:
    mean: np.ndarray
    scale: np.ndarray
    w1: np.ndarray  # (HIDDEN, n_in)
    b1: np.ndarray  # (HIDDEN,)
    w2: np.ndarray  # (HIDDEN,)
    b2: float
    support_lo: np.ndarray
    support_hi: np.ndarray

    def raw(self, x: np.ndarray) -> np.ndarray:
        z = (np.atleast_2d(x) - self.mean) / self.scale
        h = np.tanh(z @ self.w1.T + self.b1)
        return h @ self.w2 + self.b2

    def support_weight(self, x: np.ndarray) -> np.ndarray:
        x = np.atleast_2d(x)
        width = np.maximum(self.support_hi - self.support_lo, 1e-6)
        excess = np.maximum(self.support_lo - x, 0.0) + np.maximum(x - self.support_hi, 0.0)
        return np.prod(np.clip(1.0 - excess / (SUPPORT_MARGIN * width), 0.0, 1.0), axis=1)

    def correction(self, x: np.ndarray) -> np.ndarray:
        """g = ratio - 1, clamped and shrunk to zero outside the support (what the planner costs)."""
        return np.clip(self.raw(x), G_MIN, G_MAX) * self.support_weight(x)

    def to_dict(self) -> dict[str, Any]:
        return {
            "features": list(FEATURES),
            "hidden": HIDDEN,
            "preview_m": PREVIEW_M,
            "curvature_offsets_m": list(CURVATURE_OFFSETS_M),
            "g_min": G_MIN,
            "g_max": G_MAX,
            "support_margin": SUPPORT_MARGIN,
            "mean": [float(v) for v in self.mean],
            "scale": [float(v) for v in self.scale],
            "w1": [float(v) for v in self.w1.reshape(-1)],
            "b1": [float(v) for v in self.b1],
            "w2": [float(v) for v in self.w2],
            "b2": float(self.b2),
            "support_lo": [float(v) for v in self.support_lo],
            "support_hi": [float(v) for v in self.support_hi],
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> TerminalModel:
        if list(d.get("features", [])) != list(FEATURES) or int(d.get("hidden", -1)) != HIDDEN:
            raise ValueError("terminal model features or hidden size do not match this code")
        n = len(FEATURES)
        arr = {
            k: np.array(d[k], float)
            for k in ("mean", "scale", "w1", "b1", "w2", "support_lo", "support_hi")
        }
        shapes = {
            "mean": n,
            "scale": n,
            "w1": HIDDEN * n,
            "b1": HIDDEN,
            "w2": HIDDEN,
            "support_lo": n,
            "support_hi": n,
        }
        for k, size in shapes.items():
            if arr[k].size != size or not np.all(np.isfinite(arr[k])):
                raise ValueError(f"terminal model {k} has the wrong size or a non finite value")
        if np.any(arr["scale"] <= 0) or np.any(arr["support_hi"] < arr["support_lo"]):
            raise ValueError("terminal model scale must be positive and the support box ordered")
        return cls(
            mean=arr["mean"],
            scale=arr["scale"],
            w1=arr["w1"].reshape(HIDDEN, n),
            b1=arr["b1"],
            w2=arr["w2"],
            b2=float(d["b2"]),
            support_lo=arr["support_lo"],
            support_hi=arr["support_hi"],
        )


def fit(
    x: np.ndarray,
    ratio: np.ndarray,
    x_val: np.ndarray | None = None,
    ratio_val: np.ndarray | None = None,
    epochs: int = 400,
    lr: float = 0.01,
    weight_decay: float = 1e-4,
    seed: int = 0,
    batch: int = 512,
) -> TerminalModel:
    """MSE fit of g = ratio - 1 (clipped to [G_MIN, G_MAX]) with Adam, full numpy. Keeps the epoch
    with the lowest validation loss when a validation set is given."""
    rng = np.random.default_rng(seed)
    n_in = x.shape[1]
    y = np.clip(ratio - 1.0, G_MIN, G_MAX)
    mean = x.mean(axis=0)
    scale = np.maximum(x.std(axis=0), 1e-3)
    z = (x - mean) / scale
    params = {
        "w1": rng.normal(0.0, 1.0 / math.sqrt(n_in), (HIDDEN, n_in)),
        "b1": np.zeros(HIDDEN),
        "w2": rng.normal(0.0, 1.0 / math.sqrt(HIDDEN), HIDDEN),
        "b2": np.array(float(y.mean())),
    }
    m = {k: np.zeros_like(v) for k, v in params.items()}
    s2 = {k: np.zeros_like(v) for k, v in params.items()}
    lo, hi = np.percentile(x, SUPPORT_PERCENTILES, axis=0)

    def build(p: dict[str, np.ndarray]) -> TerminalModel:
        return TerminalModel(
            mean, scale, p["w1"].copy(), p["b1"].copy(), p["w2"].copy(), float(p["b2"]), lo, hi
        )

    best, best_loss, step = build(params), math.inf, 0
    for _ in range(epochs):
        order = rng.permutation(len(z))
        for start in range(0, len(z), batch):
            b = order[start : start + batch]
            zb, yb = z[b], y[b]
            h = np.tanh(zb @ params["w1"].T + params["b1"])
            err = h @ params["w2"] + params["b2"] - yb
            g_out = 2.0 * err / len(b)
            grads = {
                "w2": h.T @ g_out + weight_decay * params["w2"],
                "b2": np.array(g_out.sum()),
            }
            g_h = np.outer(g_out, params["w2"]) * (1.0 - h * h)
            grads["w1"] = g_h.T @ zb + weight_decay * params["w1"]
            grads["b1"] = g_h.sum(axis=0)
            step += 1
            for k, value in params.items():
                m[k] = 0.9 * m[k] + 0.1 * grads[k]
                s2[k] = 0.999 * s2[k] + 0.001 * grads[k] ** 2
                mh = m[k] / (1 - 0.9**step)
                sh = s2[k] / (1 - 0.999**step)
                params[k] = value - lr * mh / (np.sqrt(sh) + 1e-8)
        if x_val is not None and ratio_val is not None and len(x_val):
            cand = build(params)
            loss = float(np.mean((cand.raw(x_val) - np.clip(ratio_val - 1.0, G_MIN, G_MAX)) ** 2))
            if loss < best_loss:
                best, best_loss = cand, loss
    return best if x_val is not None and ratio_val is not None and len(x_val) else build(params)


def score(
    model: TerminalModel, x: np.ndarray, ratio: np.ndarray, train_mean_g: float
) -> dict[str, float]:
    """RMSE of the correction against the label, next to a constant (training mean) and the
    nominal (g = 0, the hand terminal) baselines, plus the share of rows inside the support."""
    y = np.clip(ratio - 1.0, G_MIN, G_MAX)
    pred = model.correction(x)
    return {
        "rows": len(y),
        "rmse": round(float(np.sqrt(np.mean((pred - y) ** 2))), 4),
        "rmse_constant": round(float(np.sqrt(np.mean((train_mean_g - y) ** 2))), 4),
        "rmse_nominal": round(float(np.sqrt(np.mean(y**2))), 4),
        "in_support": round(float(np.mean(model.support_weight(x) >= 1.0)), 4),
    }


# ---------------------------------------------------------------- export


def write_bundle(
    model: TerminalModel,
    out_dir: Path,
    model_id: str,
    git_sha: str,
    data: dict[str, Any],
    metrics: dict[str, Any],
) -> Path:
    """manifest.yaml plus the payload, its sha256 in the manifest (the planner refuses a
    mismatch, a wrong schema version, kind, feature list or size)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    payload = yaml.safe_dump(model.to_dict(), sort_keys=False).encode()
    (out_dir / PAYLOAD_FILE).write_bytes(payload)
    manifest = {
        "terminal_schema_version": TERMINAL_SCHEMA_VERSION,
        "kind": KIND,
        "model_id": model_id,
        "git_sha": git_sha,
        "payload": [{"file": PAYLOAD_FILE, "sha256": hashlib.sha256(payload).hexdigest()}],
        "data": data,
        "metrics": metrics,
    }
    (out_dir / "manifest.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False))
    return out_dir


def load_bundle(bundle_dir: Path) -> TerminalModel:
    """The Python side of the planner's loader (same refusals), for tests and the report."""
    manifest = yaml.safe_load((bundle_dir / "manifest.yaml").read_text())
    if (
        manifest.get("terminal_schema_version") != TERMINAL_SCHEMA_VERSION
        or manifest.get("kind") != KIND
    ):
        raise ValueError("terminal bundle schema version or kind mismatch")
    (entry,) = manifest["payload"]
    raw = (bundle_dir / entry["file"]).read_bytes()
    if hashlib.sha256(raw).hexdigest() != entry["sha256"]:
        raise ValueError("terminal bundle payload sha256 mismatch")
    return TerminalModel.from_dict(yaml.safe_load(raw))


# ---------------------------------------------------------------- cli


def load_runs(trace_dir: Path, track_builder) -> list[Suffixes]:
    """Every <label>-<track>-<dir>.npz with its result json in `trace_dir`. `track_builder(name,
    reverse)` returns the LoopTrack of the run (the sim's synthetic track in driving direction)."""
    out = []
    for npz in sorted(trace_dir.glob("*.npz")):
        result_path = npz.with_suffix(".json")
        if not result_path.is_file():
            continue
        result = json.loads(result_path.read_text())
        odom = np.load(npz)["odom"]
        if odom.ndim != 2 or len(odom) < 10:
            continue
        track = track_builder(result["track"], bool(result.get("reverse", False)))
        out.append(label_run(track, odom, result, run=npz.stem))
    return out


def stack(runs: list[Suffixes]) -> tuple[np.ndarray, np.ndarray]:
    xs = [r.x for r in runs if len(r.x)]
    ys = [r.ratio for r in runs if len(r.ratio)]
    if not xs:
        return np.zeros((0, len(FEATURES))), np.zeros(0)
    return np.concatenate(xs), np.concatenate(ys)


def sim_track_builder(name: str, reverse: bool) -> LoopTrack:  # pragma: no cover - needs the sim
    root = Path(__file__).resolve().parents[4]
    sys.path.insert(0, str(root / "sim" / "bridge" / "racer_gym_bridge"))
    from racer_gym_bridge import track_loader

    syn = track_loader.build_synthetic_track(name)
    x, y = np.asarray(syn.centreline_x, float), np.asarray(syn.centreline_y, float)
    if reverse:
        x, y = x[::-1], y[::-1]
    return LoopTrack(x, y, half_width_m=0.5 * float(syn.lane_width_m))


def split_runs(runs: list[Suffixes], test_tracks: set[str], val_runs: set[str]):
    def track_of(run: str) -> str:
        parts = run.split("-")
        return "-".join(parts[1:-1])

    test = [r for r in runs if track_of(r.run) in test_tracks]
    val = [r for r in runs if r.run in val_runs and track_of(r.run) not in test_tracks]
    used = {r.run for r in test} | {r.run for r in val}
    train = [r for r in runs if r.run not in used]
    return train, val, test


def main(argv: list[str] | None = None) -> int:  # pragma: no cover - thin wrapper, parts tested
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("trace_dir", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--model-id", required=True)
    ap.add_argument("--git-sha", default="unknown")
    ap.add_argument("--test-tracks", default="chicane,lane_open_side")
    ap.add_argument("--val-runs", default="k7-rounded_rect-cw,reg-rounded_rect-cw")
    ap.add_argument("--epochs", type=int, default=300)
    args = ap.parse_args(argv)
    runs = load_runs(args.trace_dir, sim_track_builder)
    train, val, test = split_runs(
        runs, set(args.test_tracks.split(",")), set(args.val_runs.split(","))
    )
    x, y = stack(train)
    xv, yv = stack(val)
    xt, yt = stack(test)
    model = fit(x, y, xv, yv, epochs=args.epochs)
    mean_g = float(np.mean(np.clip(y - 1.0, G_MIN, G_MAX)))
    metrics = {
        "train": score(model, x, y, mean_g),
        "val": score(model, xv, yv, mean_g),
        "test": score(model, xt, yt, mean_g),
    }
    data = {
        "train_runs": [r.run for r in train],
        "val_runs": [r.run for r in val],
        "test_runs": [r.run for r in test],
        "censored": {r.run: r.censored for r in runs},
    }
    write_bundle(model, args.out, args.model_id, args.git_sha, data, metrics)
    print(json.dumps(metrics, indent=2))
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
