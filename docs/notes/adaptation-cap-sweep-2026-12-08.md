# Adaptation gain cap sweep (2026-12-08)

The question was whether widening the speed adaptation's gain cap (`adaptation_gain_max`, default
0.05, PLAN_PNP2 P7) from 0.05 to 0.10 or 0.15 makes the car faster.

**Answer: no. Keep 0.05.** A wider cap buys at most 0.3% (within the spread of repeat runs), and
the gain swings further. On the home track (layout 1), adaptation itself is worth about 0.2%, which
is noise.

## A correction first: the car's gain was not pinned

`/pnp/dynamics/adaptation` is `[enabled, bias_mps2, gain, updates, skipped, resets, at_limit,
last_error_mps2]` (mppi_planner_node.cpp). Read with that layout, car drive 4 on 2026-12-07
(layout 1, K7, dyn-v0.11, speed mode, 65 s, 125 updates) gives:

- **Gain** swung between −0.05 and +0.05 and changed sign several times. After the first 20 s it
  averaged +0.012, and it was at the limit 26% of the time, in both directions.
- **Bias** settled at about +0.05 m/s² (range 0.005 to 0.073), far inside its 0.5 limit.

So the car's estimator was not asking for a bigger correction in one direction. It wandered inside
the box. Earlier summaries that said "the gain hit +0.05 and stayed" read the bias field.

## Setup

- **Code:** branch `exp/adaptation-cap` widens only the declared range of `adaptation_gain_max` to
  [0, 0.15]. The default stays 0.05, so nothing changes unless the parameter is set.
- **Runner:** `tests/l5_reactive_bench/track_family_runner.py`, `--driver pnp --pnp-profile
  prototype`, the smoke battery's settings (PLAN_PNP2), plus:
  - planner model dyn-v0.11 (fast float32), D v1 K7, lap source truth, sim time;
  - plant `config/pnp/fixtures/dyn-car-2026-11-12` with mirror reverse;
  - 14 laps, seeds 11, 12 and 13.
- **Settings compared:** adaptation off, then speed mode with a cap of 0.05, 0.10 or 0.15, set via
  `--planner-params-json`.
- **Tracks:**
  - **L1:** `tests/l5_track_family/maps/layout1-2026-12-07`, clockwise like the car.
  - **ST:** `stadium`.
  - **ST09:** `stadium` with `--plant-speed-gain 0.9`, the P7 acceptance plant. One seed only.
- **Gain logging:** a side subscriber logged `/pnp/dynamics/adaptation` at 10 Hz. The "late" gain
  statistics use the data after the first 30 s.
- **Override in every run:** `--lap-params-json '{"limit_steering_fraction": 0.0}'`. Merged #301
  made `limit_steering_fraction` 0.9 the default. Layout 1 is driven at or past 0.9 × max steering
  85% of the time (on the car, and the same in sim), so every station became a limit station and
  K7's cap never rose above 0.9. The first validation run caught this. #303 sets the default to 0,
  so the override now matches main.

## Results

Lap 6+ median is the median of laps 6 to 14 per run, then the median over seeds. "Spread" is the
range of per-run medians.

| track | cap | runs | laps | lap 6+ median (s) | spread of medians | best | contacts | min clear (m) | brakes | gain mean (late) | gain sd | at limit | sign flips |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| L1 | off | 3 | 14 | 4.160 | 4.150-4.170 | 4.12 | 0 | 0.220 | 0 | – | – | – | – |
| L1 | 0.05 | 3 | 14 | 4.150 | 4.130-4.150 | 4.10 | 0 | 0.218 | 0 | +0.0048 | 0.0232 | 0.21 | 1 |
| L1 | 0.10 | 3 | 14 | 4.150 | 4.130-4.150 | 4.08 | 0 | 0.220 | 0 | -0.0068 | 0.0370 | 0.02 | 1 |
| L1 | 0.15 | 3 | 14 | 4.140 | 4.140-4.150 | 4.09 | 0 | 0.218 | 0 | +0.0101 | 0.0491 | 0.02 | 1 |
| ST | off | 3 | 14 | 10.150 | 10.100-10.190 | 10.02 | 0 | 0.223 | 0 | – | – | – | – |
| ST | 0.05 | 3 | 14 | 9.880 | 9.850-9.900 | 9.75 | 0 | 0.224 | 0 | +0.0459 | 0.0121 | 0.72 | 4 |
| ST | 0.10 | 3 | 14 | 9.900 | 9.860-9.900 | 9.76 | 0 | 0.227 | 0 | +0.0948 | 0.0152 | 0.71 | 2 |
| ST | 0.15 | 3 | 14 | 9.880 | 9.880-9.900 | 9.78 | 0 | 0.226 | 0 | +0.1401 | 0.0248 | 0.61 | 1 |
| ST09 | off | 1 | 14 | 11.020 | 11.020-11.020 | 10.87 | 0 | 0.230 | 0 | – | – | – | – |
| ST09 | 0.05 | 1 | 14 | 10.650 | 10.650-10.650 | 10.50 | 0 | 0.221 | 0 | +0.0160 | 0.0349 | 0.44 | 50 |
| ST09 | 0.10 | 1 | 14 | 10.620 | 10.620-10.620 | 10.49 | 0 | 0.222 | 0 | +0.0211 | 0.0635 | 0.41 | 19 |
| ST09 | 0.15 | 1 | 14 | 10.620 | 10.620-10.620 | 10.56 | 0 | 0.221 | 0 | +0.0244 | 0.1042 | 0.40 | 13 |

Every run completed 14 laps with 0 wall contacts and 0 safety brakes.

## Reading

- **Layout 1 (car-matched): no effect.**
  - Off 4.16 s against 4.15 / 4.15 / 4.14 s: 0.2 to 0.5%, overlapping the spread of repeats.
  - The gain has no direction. Its mean is near 0 at every cap, and its standard deviation grows
    with the cap (0.023, 0.037, 0.049): it fills whatever box it is given.
  - That matches the car, where drive 4 (adaptation) and drive 1 (none) both had a 4.65 s median.
- **Stadium: real gain at 0.05, nothing more from a wider cap.**
  - Adaptation takes 2.7% off (10.15 → 9.88 s).
  - The gain runs to each cap (means 0.046, 0.095, 0.140, at the limit 60 to 70% of the time) with
    no further lap-time change. The extra gain is model drift that buys nothing.
- **Plant gain 0.9 (P7 acceptance): 3.4% at 0.05, the same at 0.10 and 0.15.**
  - The gain oscillates hard: 50 sign flips at 0.05, and its standard deviation doubles and
    triples with the wider caps.
  - The P7 target (within 2% of the unscaled plant by lap 6) is still missed at every cap. ST09 at
    0.05 is 10.65 s against 10.15 s for the unscaled plant with adaptation off, about 5% slow.
    Widening does not fix it.
- **Safety:** clearance and brakes are unchanged across caps. Nothing here is dangerous; it is just
  not useful.

## Recommendation

- **Keep `adaptation_gain_max` at 0.05.** Do not merge the range change; `exp/adaptation-cap` is
  an experiment branch.
- **For prototype v1, keep adaptation off by default** (as it is). On the home track it is worth
  nothing measurable, in sim or on the car. It helps a few percent only where the model and the
  plant disagree consistently (stadium, a 0.9 plant), and there 0.05 already captures it.
- **If adaptation is pursued:** the estimator's noise-chasing (sign flips, gain wandering inside
  the box on the car) is the thing to fix, not the cap. Longer windows or stronger forgetting are
  the levers.

## Reproduce

These scripts were run from `/Users/cameronjim/code/car-ci/adcap-out/` and are not in the repo:

- `sim.sh`: the container script, which builds and runs the 28 cases;
- `go.sh`: one container, waiting for a free slot;
- `adapt_log.py`: the gain logger;
- `analyse.py`: produces the table above.

The container mounts car-data/pnp at /pnp.
