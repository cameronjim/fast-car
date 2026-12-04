# Learned lap descriptor, first fit (PLAN_PNP2 P10, 2026-12-03)

The descriptor is a tiny CNN, about 31k parameters. It maps the counter's own signature (the 64 x 48 zero-mean, unit-norm thumbnail) to a unit 16-D embedding. The counter, its window, its gates and its odometry semantics stay as they are; only the vector it compares changes.

It runs in shadow in `lap_counter_node` (`descriptor_bundle`, `/lap/shadow/event`, a `shadow` block in `/lap/status`). It is also an A/B selector in `tools/lap_replay.py` (`--similarity learned --descriptor-bundle DIR`).

**Verdict: not promoted.** On the held-out sessions the registered cosine counter is clearly better, so the live counter stays cosine.

## Data

`tools/lap_descriptor_data.py` replays each camera bag through the registered counter and keeps, per frame, the signature, the time and the wheel odometry path length.

The place label is the station: metres since the car's own logged crossing (`/lap/event`). The old counter missed some crossings, so an interval of about k laps is split into k equal laps by odometry. An interval that is not a whole number of laps within 10% is dropped (a stop or a reset).

Each run's direction comes from the sign of the mean `/drive` steering.

Bags whose crossings came only from a replay of the 5 Hz record stream gave inconsistent lap lengths (3.3 to 6.9 m), so they were left out.

| split | sessions | labelled frames |
|---|---|---|
| train | 11-14 (2 bags), 11-16 (4 bags), 11-22, 11-23 | about 17.7k |
| val (thresholds, checkpoint) | 12-02 cw | 3.2k |
| test | 11-30 night (4 runs), 12-02 ccw | 15.8k |

## Training

- **Positives:** the same station within 0.15 m, on another lap of the same bag and direction.
- **Negatives:** more than 1 m away.
- **Hard negatives:** for each anchor, of 256 random far frames, the one most like it to the cosine signature.
- **Loss:** multi-positive contrastive, temperature 0.1.
- **Augmentation:** 2 px shifts, a gamma warp, pixel noise.
- **Run:** 3000 steps of Adam on CPU, about 5 min.

The thresholds are calibrated on the val session, a quarter of the way from the highest off-line similarity to the lowest crossing peak.

## Result (exact replays of the counter's own thumbnails, `--peak-table`)

12-02 ccw (20 laps):

| | true peaks min | off-mark highest | margin | grid check |
|---|---|---|---|---|
| cosine (0.80) | 0.860 | 0.348 | **+0.513** | 20/20 counted |
| learned (0.838) | 0.946 | 0.886 | +0.059 | 14/20, 5 doubled, 6 split |

On 11-30 night the learned replay also counts the right total per run, but the cosine margins there are already +0.15 to +0.30.

The learned similarity has a high floor: its off-mark p99 of 0.838 equals its threshold, so windows open away from the line and the crossing lands on the wrong frame.

The training-time judgement, which uses a coarser off-line definition, showed the same: on test the learned margin was +0.072 against cosine's +0.066, with 2 false matches at the val threshold.

## What would have to change

- **Calibration:** more than one val run. One run cannot set a threshold that transfers.
- **Embedding:** a wider spread (a margin or uniformity term), so unrelated places sit near 0, not 0.85.
- **Promotion rule (unchanged):** fewer misses at an equal false-match threshold on replay, then one car session with a changed start view and lighting. A tie on an already perfect count does not promote.

Bundle: `car-data/pnp/models/lapdesc-v1h-2026-12-03` (dev only, not deployed). Model card in its manifest.
