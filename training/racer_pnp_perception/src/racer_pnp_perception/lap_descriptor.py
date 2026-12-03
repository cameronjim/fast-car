"""Train, calibrate and judge the learned lap place descriptor (PLAN_PNP2 P10).

    uv run --project training/racer_pnp_perception --group train \\
        python -m racer_pnp_perception.lap_descriptor data/lap_descriptor/ \\
        --out data/pnp/models/lapdesc-v1-YYYY-MM-DD

Input: the per-bag .npz files of tools/lap_descriptor_data.py (the counter's own signatures, the
car's confirmed crossings, odometry stations). The learning target is place identity, never
commands: frames at the same station of the loop (within POS_M, on another lap of the same bag and
direction) are positives, frames more than NEG_M away along the loop are negatives, the rest is
ignored. Frames of different bags or directions are never compared (the start line, and so the
station, is only known within a session's direction).

Splits are grouped by session (and with it start orientation, light, direction and layout):
VAL_BAGS calibrates the thresholds and stops training, TEST_BAGS is only scored. The judgement
(`score_bags`) emulates the counter on each run: the reference is the run's first frame (the
standing view of the line, as the launch's reset captures it); a crossing is seen when the best
similarity within CROSS_M of the line, on that lap, reaches the threshold; a false match is any
frame more than NEG_M from the line that reaches it. Both providers, the cosine signature and the
learned embedding, are scored the same way, each at its own threshold calibrated on VAL_BAGS to
the same rule (calibrate_thresholds), so the comparison is at an equal false-match threshold.

The network is racer_perception/lap_descriptor.py's, run there in numpy; `TorchDescriptor` is the
same network in torch for training, and the export is checked against the numpy forward pass.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

_PERCEPTION = Path(__file__).resolve().parents[4] / "ros_ws" / "src" / "racer_perception"
if str(_PERCEPTION) not in sys.path:
    sys.path.insert(0, str(_PERCEPTION))

from racer_perception import lap_descriptor as rt

#: Positives: same station within this (metres along the loop), on another lap.
POS_M = 0.15
#: Negatives: more than this from the station.
NEG_M = 1.0
#: A crossing is seen when the best similarity within this of the line reaches the threshold.
CROSS_M = 0.30
#: Session split (bag names, without .npz). Everything else trains.
VAL_BAGS = ("2026-12-02T19-21-16_car_teleop",)
TEST_BAGS = ("2026-12-01T05-50-01_car_teleop", "2026-12-02T19-34-57_car_teleop")
#: Threshold rule: the threshold sits this fraction of the way from the highest off-line
#: similarity to the lowest crossing peak on the calibration runs (when there is a gap; with no
#: gap it is the highest off-line similarity plus THRESHOLD_FLOOR_GAP, false matches first).
THRESHOLD_GAP_FRACTION = 0.25
THRESHOLD_FLOOR_GAP = 0.02
#: The rearm level: this quantile of the off-line similarities, kept REARM_BELOW under the
#: threshold.
REARM_QUANTILE = 0.90
REARM_BELOW = 0.10
WINDOW_FLOOR_BELOW = 0.10
TEMPERATURE = 0.1
#: Hard negatives are the best classical lookalike out of this many far frames.
HARD_POOL = 256


@dataclass
class BagSet:
    name: str
    sig: np.ndarray  # (N, 3072) float32, unit rows
    station_m: np.ndarray  # (N,) canonical metres along the loop, in [0, loop_m)
    lap: np.ndarray  # (N,) int
    run: np.ndarray  # (N,) int
    direction: np.ndarray  # (N,) int, +1 ccw, -1 cw, 0 unknown
    loop_m: float  # the bag's median lap length


def load_bag(path: Path) -> BagSet:
    """One extraction .npz, labelled frames only. A lap's stations are rescaled to the bag's
    median lap length (a lap driven wide is a little longer: the same places, more metres)."""
    with np.load(path, allow_pickle=False) as z:
        lap = z["lap"].astype(int)
        keep = lap >= 0
        lengths = z["lap_length_m"].astype(float)
        run = z["run"].astype(int)
        run_dir = z["run_dir"].astype(int)
        loop = float(np.median(lengths)) if len(lengths) else float("nan")
        st = z["station_m"].astype(float)[keep]
        lp = lap[keep]
        st = st / lengths[lp] * loop
        rn = run[keep]
        return BagSet(
            name=path.stem,
            sig=z["sig"].astype(np.float32)[keep],
            station_m=np.clip(st, 0.0, np.nextafter(loop, 0.0)),
            lap=lp,
            run=rn,
            direction=run_dir[rn] if len(run_dir) else np.zeros_like(rn),
            loop_m=loop,
        )


def load_dir(directory: Path) -> list[BagSet]:
    return [b for b in (load_bag(p) for p in sorted(directory.glob("*.npz"))) if len(b.lap)]


def split(bags: list[BagSet]) -> tuple[list[BagSet], list[BagSet], list[BagSet]]:
    val = [b for b in bags if b.name in VAL_BAGS]
    test = [b for b in bags if b.name in TEST_BAGS]
    train = [b for b in bags if b.name not in VAL_BAGS and b.name not in TEST_BAGS]
    return train, val, test


def circ_dist(a: np.ndarray, b: np.ndarray, loop: float) -> np.ndarray:
    d = np.abs(a - b) % loop
    return np.minimum(d, loop - d)


def pair_masks(
    station: np.ndarray, lap: np.ndarray, direction: np.ndarray, loop: float
) -> tuple[np.ndarray, np.ndarray]:
    """(positive, negative) boolean matrices for one bag's frames."""
    d = circ_dist(station[:, None], station[None, :], loop)
    same_dir = direction[:, None] == direction[None, :]
    pos = (d < POS_M) & (lap[:, None] != lap[None, :]) & same_dir
    neg = (d > NEG_M) & same_dir
    return pos, neg


def sample_batch(
    bag: BagSet, n_anchor: int, rng: np.random.Generator, hard: bool = True
) -> np.ndarray:
    """Indices: n_anchor anchors, each followed by one positive (a frame within POS_M on another
    lap of the same direction), so every anchor has a positive in the batch, and (hard) by its
    hard negative: of HARD_POOL random frames more than NEG_M away, the one whose classical
    signature is most like the anchor's (a same-room lookalike)."""
    out: list[int] = []
    idx = np.arange(len(bag.lap))
    for _ in range(n_anchor * 4):
        if len(out) >= (3 if hard else 2) * n_anchor:
            break
        a = int(rng.integers(len(idx)))
        cand = idx[(bag.lap != bag.lap[a]) & (bag.direction == bag.direction[a])]
        if not len(cand):
            continue
        d = circ_dist(bag.station_m[cand], bag.station_m[a], bag.loop_m)
        ok = cand[d < POS_M]
        if not len(ok):
            continue
        out += [a, int(rng.choice(ok))]
        if hard:
            far = idx[
                (bag.direction == bag.direction[a])
                & (circ_dist(bag.station_m, bag.station_m[a], bag.loop_m) > NEG_M)
            ]
            if len(far):
                pool = rng.choice(far, size=min(HARD_POOL, len(far)), replace=False)
                out.append(int(pool[np.argmax(bag.sig[pool] @ bag.sig[a])]))
    return np.asarray(out, dtype=int)


def augment(sig: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """Small shifts (up to 2 px), a gamma-like contrast warp and pixel noise, renormalised: the
    car never stops on exactly the same pixel and the light changes."""
    n = sig.shape[0]
    img = sig.reshape(n, rt.HEIGHT, rt.WIDTH).copy()
    for i in range(n):
        dy, dx = rng.integers(-2, 3, size=2)
        img[i] = np.roll(img[i], (int(dy), int(dx)), axis=(0, 1))
    g = rng.uniform(0.7, 1.4, size=(n, 1, 1)).astype(np.float32)
    img = np.sign(img) * np.abs(img * math.sqrt(rt.WIDTH * rt.HEIGHT)) ** g
    img += rng.normal(0.0, 0.1, size=img.shape).astype(np.float32)
    v = img.reshape(n, -1)
    v = v - v.mean(axis=1, keepdims=True)
    return (v / np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-9)).astype(np.float32)


def supcon_loss_np(emb: np.ndarray, pos: np.ndarray, neg: np.ndarray, temp: float) -> float:
    """The multi-positive contrastive loss (numpy reference of the torch loss, for the tests):
    for each anchor with a positive, -mean over its positives of log softmax over positives and
    negatives (ignored pairs left out)."""
    s = emb @ emb.T / temp
    total, count = 0.0, 0
    for i in range(len(emb)):
        p = np.flatnonzero(pos[i])
        if not len(p):
            continue
        k = np.flatnonzero(pos[i] | neg[i])
        lse = np.log(np.exp(s[i, k] - s[i, k].max()).sum()) + s[i, k].max()
        total += float(np.mean(lse - s[i, p]))
        count += 1
    return total / max(count, 1)


# ------------------------------------------------------------------------------------ judging


@dataclass
class RunScore:
    bag: str
    run: int
    crossing_peaks: list[float]  # best similarity near the line, one per lap after the first
    off_line_max: float  # the highest similarity more than NEG_M from the line
    off_line: np.ndarray  # every such similarity (for the rearm level)


def score_runs(bags: list[BagSet], vectors: list[np.ndarray]) -> list[RunScore]:
    """The counter's view of each run: the reference is the run's first frame; for each lap after
    the first, the best similarity within CROSS_M of the line; and the off-line similarities.
    `vectors[i]` holds bag i's unit vectors (signatures or embeddings), row per frame."""
    out: list[RunScore] = []
    for bag, vec in zip(bags, vectors, strict=True):
        for r in np.unique(bag.run):
            sel = np.flatnonzero(bag.run == r)
            ref = vec[sel[0]]
            sim = vec[sel] @ ref
            d = circ_dist(bag.station_m[sel], 0.0, bag.loop_m)
            laps = bag.lap[sel]
            peaks: list[float] = []
            for lp in np.unique(laps)[1:]:
                near = (laps == lp) & (d <= CROSS_M) | (laps == lp - 1) & (d <= CROSS_M) & (
                    bag.station_m[sel] > bag.loop_m / 2
                )
                # the frames just before the line on the lap before, and just after it on this lap
                if near.any():
                    peaks.append(float(sim[near].max()))
            off = sim[d > NEG_M]
            out.append(
                RunScore(bag.name, int(r), peaks, float(off.max()) if len(off) else -1.0, off)
            )
    return out


def calibrate_thresholds(scores: list[RunScore]) -> dict[str, float]:
    """The counter thresholds for one provider from calibration runs (module docstring)."""
    peaks = np.concatenate([np.asarray(s.crossing_peaks) for s in scores if s.crossing_peaks])
    off = np.concatenate([s.off_line for s in scores if len(s.off_line)])
    hi_off, lo_peak = float(off.max()), float(peaks.min())
    if lo_peak > hi_off:
        thr = hi_off + THRESHOLD_GAP_FRACTION * (lo_peak - hi_off)
    else:
        thr = hi_off + THRESHOLD_FLOOR_GAP
    thr = min(thr, 0.999)
    rearm = min(float(np.quantile(off, REARM_QUANTILE)), thr - REARM_BELOW)
    return {
        "similarity_threshold": thr,
        "rearm_threshold": rearm,
        "window_floor": thr - WINDOW_FLOOR_BELOW,
    }


def judge(scores: list[RunScore], threshold: float) -> dict[str, Any]:
    peaks = [p for s in scores for p in s.crossing_peaks]
    return {
        "runs": len(scores),
        "crossings": len(peaks),
        "misses": int(sum(p < threshold for p in peaks)),
        "false_matches": int(sum(s.off_line_max >= threshold for s in scores)),
        "min_peak": float(min(peaks)) if peaks else None,
        "max_off_line": float(max(s.off_line_max for s in scores)) if scores else None,
        "margin": (float(min(peaks)) - float(max(s.off_line_max for s in scores)))
        if peaks
        else None,
    }


# ------------------------------------------------------------------------------- torch parts


def torch_descriptor():  # pragma: no cover - needs torch (the train group)
    import torch
    from torch import nn

    class TorchDescriptor(nn.Module):
        def __init__(self) -> None:
            super().__init__()
            c1, c2, c3 = rt.CHANNELS
            self.conv1 = nn.Conv2d(1, c1, 3, 2, 1)
            self.conv2 = nn.Conv2d(c1, c2, 3, 2, 1)
            self.conv3 = nn.Conv2d(c2, c3, 3, 2, 1)
            self.fc = nn.Linear(c3 * (rt.HEIGHT // 8) * (rt.WIDTH // 8), rt.EMBEDDING)

        def forward(self, sig):  # (B, 3072) unit signatures
            x = sig.view(-1, 1, rt.HEIGHT, rt.WIDTH) * math.sqrt(rt.WIDTH * rt.HEIGHT)
            x = torch.relu(self.conv1(x))
            x = torch.relu(self.conv2(x))
            x = torch.relu(self.conv3(x))
            e = self.fc(x.flatten(1))
            return nn.functional.normalize(e, dim=1)

    return TorchDescriptor()


def weights_of(model) -> dict[str, np.ndarray]:  # pragma: no cover - needs torch
    sd = {k: v.detach().cpu().numpy().astype(np.float32) for k, v in model.state_dict().items()}
    return {
        "conv1_w": sd["conv1.weight"],
        "conv1_b": sd["conv1.bias"],
        "conv2_w": sd["conv2.weight"],
        "conv2_b": sd["conv2.bias"],
        "conv3_w": sd["conv3.weight"],
        "conv3_b": sd["conv3.bias"],
        "fc_w": sd["fc.weight"],
        "fc_b": sd["fc.bias"],
    }


def embed_all(desc: rt.LapDescriptor, sig: np.ndarray, batch: int = 4096) -> np.ndarray:
    """Batched numpy embedding (the runtime's per-frame network, vectorised over frames)."""
    return np.stack([desc.embed(s) for s in sig]) if len(sig) else np.zeros((0, rt.EMBEDDING))


def train(
    train_bags: list[BagSet],
    val_bags: list[BagSet],
    steps: int,
    seed: int,
    log=print,
) -> dict[str, np.ndarray]:  # pragma: no cover - needs torch
    import torch

    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)
    model = torch_descriptor()
    opt = torch.optim.Adam(model.parameters(), lr=2e-3, weight_decay=1e-4)
    sizes = np.asarray([len(b.lap) for b in train_bags], float)
    prob = np.sqrt(sizes) / np.sqrt(sizes).sum()
    best, best_w = -math.inf, None
    for step in range(1, steps + 1):
        bag = train_bags[int(rng.choice(len(train_bags), p=prob))]
        idx = sample_batch(bag, 96, rng)
        if len(idx) < 8:
            continue
        x = torch.from_numpy(augment(bag.sig[idx], rng))
        pos, neg = pair_masks(bag.station_m[idx], bag.lap[idx], bag.direction[idx], bag.loop_m)
        e = model(x)
        s = e @ e.T / TEMPERATURE
        posm, negm = torch.from_numpy(pos), torch.from_numpy(neg)
        valid = posm | negm
        s_masked = s.masked_fill(~valid, -1e9)
        lse = torch.logsumexp(s_masked, dim=1)
        has = posm.any(dim=1)
        lp = (lse[:, None] - s) * posm
        loss = (lp.sum(1)[has] / posm.sum(1)[has]).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
        if step % 250 == 0 or step == steps:
            w = weights_of(model)
            desc = rt.LapDescriptor("train", w, {})
            vs = score_runs(val_bags, [embed_all(desc, b.sig) for b in val_bags])
            j = judge(vs, calibrate_thresholds(vs)["similarity_threshold"])
            log(f"step {step} loss {float(loss.detach()):.3f} val margin {j['margin']:.3f} {j}")
            if j["margin"] is not None and j["margin"] > best:
                best, best_w = j["margin"], w
    assert best_w is not None
    return best_w


def git_sha() -> str:  # pragma: no cover - environment
    import subprocess

    try:
        return subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def write_bundle(
    out: Path,
    weights: dict[str, np.ndarray],
    thresholds: dict[str, float],
    model_id: str,
    metrics: dict[str, Any],
    data: dict[str, Any],
) -> Path:
    out.mkdir(parents=True, exist_ok=True)
    wpath = out / "weights.npz"
    np.savez(wpath, **{k: np.asarray(weights[k], np.float32) for k in rt.SHAPES})
    manifest = {
        "descriptor_schema_version": rt.SCHEMA_VERSION,
        "kind": rt.KIND,
        "model_id": model_id,
        "git_sha": git_sha(),
        "input": {"width": rt.WIDTH, "height": rt.HEIGHT, "blur": True},
        "channels": list(rt.CHANNELS),
        "embedding": rt.EMBEDDING,
        "thresholds": {k: float(thresholds[k]) for k in rt.THRESHOLD_KEYS},
        "payload": [{"file": wpath.name, "sha256": hashlib.sha256(wpath.read_bytes()).hexdigest()}],
        "data": data,
        "metrics": metrics,
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
    return out


def main(argv: list[str] | None = None) -> int:  # pragma: no cover - thin wrapper, parts tested
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("data", type=Path, help="the folder of tools/lap_descriptor_data.py .npz files")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument(
        "--model-id", default=f"lapdesc-v1-{dt.datetime.now(tz=dt.UTC).date().isoformat()}"
    )
    ap.add_argument("--steps", type=int, default=4000)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args(argv)
    bags = load_dir(args.data)
    tr, va, te = split(bags)
    print(f"train {[b.name for b in tr]}\nval {[b.name for b in va]}\ntest {[b.name for b in te]}")
    w = train(tr, va, args.steps, args.seed)
    desc = rt.LapDescriptor(args.model_id, w, {})
    metrics: dict[str, Any] = {}
    for provider in ("cosine", "learned"):

        def vecs(bs, provider=provider):
            return [b.sig if provider == "cosine" else embed_all(desc, b.sig) for b in bs]

        th = calibrate_thresholds(score_runs(va, vecs(va)))
        metrics[provider] = {
            "thresholds": th,
            "val": judge(score_runs(va, vecs(va)), th["similarity_threshold"]),
            "test": judge(score_runs(te, vecs(te)), th["similarity_threshold"]),
        }
        if provider == "cosine":
            metrics["cosine_registered_0.80"] = judge(score_runs(te, vecs(te)), 0.80)
    print(json.dumps(metrics, indent=2))
    write_bundle(
        args.out,
        w,
        metrics["learned"]["thresholds"],
        args.model_id,
        metrics,
        {
            "train": [b.name for b in tr],
            "val": [b.name for b in va],
            "test": [b.name for b in te],
        },
    )
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
