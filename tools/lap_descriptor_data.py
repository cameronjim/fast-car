#!/usr/bin/env python3
"""Cut place-labelled lap counter frames out of camera bags, for the learned lap descriptor
(PLAN_PNP2 P10, training/racer_pnp_perception lap_descriptor.py).

    uv run --project tools --extra vision python tools/lap_descriptor_data.py \\
        data/bags/<run> [<run> ...] --out data/lap_descriptor/

Each bag is replayed through the registered camera counter exactly as tools/lap_replay.py does
(the same frame decoding, the same 15 Hz limit, the same signature). Every processed frame keeps
its signature (the zero-mean unit-norm 64 x 48 thumbnail the counter compares), its time and its
wheel odometry path length. The crossings are the replay's counted laps; the live /lap/event
count is printed next to them, so a bag whose replay disagrees with the car is seen.

The place label of a frame is its station: metres of odometry path since the last crossing. Only
laps whose length is within LAP_TOLERANCE of the bag's median lap are kept (a reset, a stop or a
repositioning between runs makes a long "lap"; its frames are dropped). The reference frame (the
start view) is the first crossing; frames before it are dropped. The learning target is place
identity only, never commands.

One .npz per bag: sig (N, 3072) float16, t (N,), station_m (N,), lap (N,) int (the lap index in
the bag), run (N,) int, lap_length_m (per kept lap), run_dir (per run: +1 ccw, -1 cw, from the
sign of the mean /drive steering, 0 unknown), plus the bag name and the camera topic.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import lap_replay as lr

#: A lap within this fraction of the bag's median lap length is kept.
LAP_TOLERANCE = 0.10


def base_lap_length(lengths: np.ndarray) -> float:
    """The single lap length: the median of the intervals within 1.5 x the shortest (an interval
    of about k laps is a crossing the counter missed)."""
    lengths = np.asarray(lengths, float)
    return float(np.median(lengths[lengths < 1.5 * lengths.min()]))


def station_labels(
    frame_t: np.ndarray,
    frame_d: np.ndarray,
    crossing_t: list[float],
    crossing_d: list[float],
    base_m: float | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(lap index or -1, station metres, the kept laps' lengths) for every frame.

    Each interval between crossings is k = round(length / base) laps (k > 1: the counter missed
    k - 1 crossings; odometry splits it into k equal laps). It is kept when its length is within
    LAP_TOLERANCE of k x base; otherwise (a reset, a stop, a repositioning), and before the first
    crossing and after the last, frames get lap -1. Laps are numbered in order."""
    n = len(frame_t)
    lap = np.full(n, -1, dtype=np.int32)
    station = np.full(n, np.nan)
    if len(crossing_t) < 2:
        return lap, station, np.zeros(0)
    lengths = np.diff(np.asarray(crossing_d, float))
    if base_m is None:
        base_m = base_lap_length(lengths)
    kept_lengths: list[float] = []
    for i, length in enumerate(lengths):
        k = max(1, round(length / base_m))
        if abs(length - k * base_m) > LAP_TOLERANCE * k * base_m:
            continue
        one = length / k
        sel = (frame_t >= crossing_t[i]) & (frame_t < crossing_t[i + 1])
        rel = np.clip(frame_d[sel] - crossing_d[i], 0.0, length - 1e-6)
        sub = np.minimum((rel // one).astype(np.int32), k - 1)
        lap[sel] = len(kept_lengths) + sub
        station[sel] = rel - sub * one
        kept_lengths.extend([one] * k)
    return lap, station, np.asarray(kept_lengths)


def live_runs(events: list[tuple[float, dict]]) -> list[list[float]]:
    """Crossing times of each run the live counter logged (/lap/event): a run starts at the
    reference capture of its lap 1 event (crossing_time_s - lap_time_s) and holds that event and
    the ones after it until the next lap 1."""
    runs: list[list[float]] = []
    for _t, e in events:
        try:
            lap, ct, lt = int(e["lap"]), float(e["crossing_time_s"]), float(e["lap_time_s"])
        except (KeyError, TypeError, ValueError):
            continue
        if e.get("anchor") == "odometry":  # a missed crossing placed by odometry: not a view
            continue
        if lap == 1 or not runs:
            runs.append([ct - lt] if lap == 1 else [])
        runs[-1].append(ct)
    return [r for r in runs if len(r) >= 2]


def read_steering(bag: Path) -> tuple[np.ndarray, np.ndarray]:
    """(log times, steering angles) of /drive: the run direction is the sign of its mean
    (positive is left, so a ccw loop)."""
    from mcap.records import Channel, Message, Schema
    from mcap_ros2.decoder import DecoderFactory

    b = lr._bag_files_and_records()
    data = b.BagData()
    factory = DecoderFactory()
    ts: list[float] = []
    st: list[float] = []
    for file in b.bag_files(bag):
        schemas: dict = {}
        channels: dict = {}
        dec = None
        with file.open("rb") as stream:
            for record in b._records(stream, data, file.name):
                if isinstance(record, Schema):
                    schemas[record.id] = record
                elif isinstance(record, Channel):
                    channels[record.id] = record
                elif isinstance(record, Message):
                    ch = channels.get(record.channel_id)
                    if ch is None or ch.topic != "/drive":
                        continue
                    if dec is None:
                        dec = factory.decoder_for(ch.message_encoding, schemas.get(ch.schema_id))
                    try:
                        st.append(float(dec(record.data).drive.steering_angle))
                    except Exception:  # noqa: BLE001, S112 - a bad message is left out
                        continue
                    ts.append(record.log_time / 1e9)
    return np.asarray(ts), np.asarray(st)


def run_direction(steer_t: np.ndarray, steer: np.ndarray, t0: float, t1: float) -> int:
    """+1 (ccw, mostly left), -1 (cw) or 0 (no /drive in the window)."""
    sel = (steer_t >= t0) & (steer_t < t1)
    if not sel.any():
        return 0
    return 1 if float(steer[sel].mean()) > 0 else -1


def extract(bag: Path, image_topic: str | None) -> dict:
    counts = lr.list_bag_topics(bag)
    topic = lr.pick_image_topic(counts, image_topic)
    msgs = lr.iter_bag_messages(bag, topic, "/odom/wheel", "/odom")
    result = lr.replay(msgs, lr.LapConfig(), keep_frames=True)
    frames = [f for f in result.frames if f.signature is not None]
    t = np.asarray([f.t for f in frames])
    d = np.asarray([f.distance_m for f in frames])
    live = lr.scan_counter_log(bag).events if counts.get(lr.EVENT_TOPIC, 0) else []
    if live:
        # The car's own crossings (confirmed against the operator's count, GP3-R1).
        runs, source = live_runs(live), "live"
    else:
        # No live counter: the replay's crossings (approximate on a 5 to 10 Hz record stream).
        events = [e for e in result.events if not e.missed]
        start = [result.reference_time_s] if result.reference_time_s is not None else []
        runs, source = [start + [e.crossing_time_s for e in events]], "replay"
    lap = np.full(len(t), -1, dtype=np.int32)
    station = np.full(len(t), np.nan)
    run_id = np.full(len(t), -1, dtype=np.int32)
    run_dir: list[int] = []
    lengths: list[float] = []
    runs = [r for r in runs if len(r) >= 2]
    steer_t, steer = read_steering(bag)
    if len(t) and runs:
        all_d = np.concatenate([np.diff([np.interp(x, t, d) for x in ct]) for ct in runs])
        base = base_lap_length(all_d[all_d > 0]) if (all_d > 0).any() else None
        for ct in runs:
            cd = [float(np.interp(x, t, d)) for x in ct]
            sel = (t >= ct[0]) & (t < ct[-1])
            lp, st, ln = station_labels(t[sel], d[sel], ct, cd, base)
            lap[sel] = np.where(lp >= 0, lp + len(lengths), -1)
            run_id[sel] = np.where(lp >= 0, len(run_dir), -1)
            run_dir.append(run_direction(steer_t, steer, ct[0], ct[-1]))
            station[sel] = st
            lengths.extend(ln.tolist())
    sig = np.stack([f.signature for f in frames]).astype(np.float16) if frames else np.zeros((0, 0))
    return {
        "bag": bag.name,
        "topic": topic,
        "source": source,
        "sig": sig,
        "t": t,
        "station_m": station,
        "lap": lap,
        "lap_length_m": np.asarray(lengths),
        "run": run_id,
        "run_dir": np.asarray(run_dir, dtype=np.int32),
        "crossings": int(sum(len(r) - 1 for r in runs)),
        "live_laps": counts.get(lr.EVENT_TOPIC, 0),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bags", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--image-topic", help="default: the counter's own camera, as lap_replay picks")
    args = ap.parse_args(argv)
    args.out.mkdir(parents=True, exist_ok=True)
    for bag in args.bags:
        try:
            r = extract(bag, args.image_topic)
        except SystemExit as exc:  # no camera in this bag
            print(f"{bag.name}: skipped ({exc})")
            continue
        kept = int((r["lap"] >= 0).sum())
        print(
            f"{bag.name}: {len(r['t'])} frames, {r['crossings']} {r['source']} crossings "
            f"(live events {r['live_laps']}), {len(r['lap_length_m'])} kept laps, "
            f"{kept} labelled frames, run dirs {r['run_dir'].tolist()}, median lap "
            f"{float(np.median(r['lap_length_m'])) if len(r['lap_length_m']) else float('nan'):.2f} m"
        )
        np.savez_compressed(
            args.out / f"{bag.name}.npz", **{k: np.asarray(v) for k, v in r.items()}
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
