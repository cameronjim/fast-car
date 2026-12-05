# P8: learned perception confidence, second fit (2026-12-05)

PLAN_PNP2 P8, second fit. It follows the first note's "next fit" list (corners, tracer
disagreement, December labels). The targets are unchanged: ECE < 0.05 per direction on held-out
data, at least 10% Brier gain per direction, head cost at most 0.3 ms per scan.
**Not met.** No bundle was made, the switch stays `learned_confidence:=false` and nothing went
to the car.

## What changed from the first fit

- **Labels.** The December bags were self-labelled with the selflabels-v5-arc settings
  (`selflabel --moving-mps 0.2 --rms-gate-fast 0.025 --rms-fast-speed 0.8
  --arc-length-stations --corner-smooth-m 0.1`). There was no `--split`: these bags are not in
  the pre-registered split. Output: `car-data/pnp/labels/selflabels-v5-arc-2026-12` (log next to it).
  - 2026-12-02T19-21-16: 873 of 1051 moving scans kept.
  - 2026-12-02T19-34-57: 981 of 1191 kept.
  - 2026-12-05T20-45-25: 900 of 1906 kept. 920 were dropped for ICP failures, mostly at 1.0 m/s
    and above.
- **2026-12-05 split by drive, never by frame.** The drive windows come from the
  `/pnp/perception/status` launches (stamps in epoch seconds):
  - d1, net cw: before 1796504634, 332 labels.
  - d2, net ccw: 1796504634 to 1796504877, 91 labels.
  - d3, geometric cw: from 1796504877, 477 labels.

  `confidence_fit` takes `<bag>@<t0>:<t1>` for this.
- **Splits.** Stated before any fit was scored. The net (trackperc-v2) never trained on any of
  these bags.
  - fit: every labelled November bag v2 never trained on: 2026-11-12T03-04-56, the four
    2026-11-16 bags and 2026-11-24T04-36-54. That is 7475 scans, cw 4366 and ccw 3109.
  - primary: temperature on 2026-12-05 (d1, d2, d3); test on 2026-12-02 (cw 873, ccw 981).
    This is the first ccw bag held out of the fit set.
  - swap (robustness): temperature on 2026-12-02; test on 2026-12-05 (cw 809, ccw 91).
- **Cells.** A scan is in the corner cell when the net's own centreline turns by at least 0.6 rad
  between two stations (0.2 m apart) within the 8-station horizon. Every other scan is "arc".
  This track has almost no straights: the median total turn over 1.6 m is 1.4 rad.
- **Variants.** Same label (0.10 m at every one of the first 8 stations) and the same monotone
  logistic plus temperature:
  - `base`: the four runtime features;
  - `curv`: plus the curvature;
  - `base-cell`: one model and temperature per cell;
  - `dis`: plus the largest net-vs-tracer centreline distance on the same scan;
  - `curvdis-cell`: all of the above.

  Every run also scores a two-parameter (Platt) recalibration fitted on the temperature split.
  It is a diagnostic only: the runtime table has one temperature and no offset.
- Reports: `car-data/pnp/runs/conf-v3-2026-12-05/<arrangement>-<variant>/report.json`.

## Result, primary arrangement, `base` (the only form a bundle can carry)

| split | n | pass share | ECE learned | ECE ramps | Brier learned | Brier ramps | Brier gain |
|---|---|---|---|---|---|---|---|
| fit cw | 4366 | 0.46 | 0.07 | 0.51 | 0.239 | 0.498 | 52% |
| fit ccw | 3109 | 0.31 | 0.28 | 0.67 | 0.228 | 0.666 | 66% |
| temperature cw (12-05 d1, d3) | 809 | 0.85 | 0.35 | 0.15 | 0.251 | 0.150 | -68% |
| temperature ccw (12-05 d2) | 91 | 0.77 | 0.27 | 0.23 | 0.247 | 0.230 | -8% |
| **test cw (12-02)** | 873 | 0.79 | **0.30** | 0.21 | 0.254 | 0.208 | **-22%** |
| test cw, corner | 156 | 0.76 | 0.27 | 0.24 | 0.256 | 0.236 | -8% |
| test cw, arc | 717 | 0.80 | 0.30 | 0.20 | 0.254 | 0.202 | -25% |
| **test ccw (12-02)** | 981 | 0.65 | **0.17** | 0.34 | 0.250 | 0.338 | **26%** |
| test ccw, corner | 137 | 0.69 | 0.20 | 0.32 | 0.253 | 0.316 | 20% |
| test ccw, arc | 844 | 0.65 | 0.16 | 0.34 | 0.249 | 0.342 | 27% |

Fitted weights: valid count 0, residual -0.69, intrusion -0.05, log sigma -0.45. The
temperature is 5.26, at the top of the fitter's range: the output sits near 0.49 on every scan,
while the December pass rate is 0.65 to 0.85.

## All variants, held-out test (ECE / Brier gain; Platt diagnostic in brackets)

| arrangement, variant | cw ECE | cw gain | ccw ECE | ccw gain | head on car (est.) |
|---|---|---|---|---|---|
| primary, base | 0.30 (0.05) | -22% (20%) | 0.17 (0.18) | 26% (24%) | 0.34 ms |
| primary, curv | same as base (curvature weight 0) | | | | |
| primary, base-cell | 0.31 (0.05) | -24% (20%) | 0.20 (0.17) | 26% (27%) | 0.38 ms |
| primary, dis | 0.31 (0.05) | -21% (23%) | 0.20 (0.19) | 39% (35%) | about 25 ms |
| primary, curvdis-cell | 0.30 (0.08) | -21% (21%) | 0.20 (0.21) | 39% (32%) | about 25 ms |
| swap, base | 0.35 (0.08) | -68% (5%) | 0.27 (0.06) | -8% (29%) | 0.34 ms |
| swap, base-cell | 0.35 (0.08) | -67% (7%) | 0.27 (0.07) | -8% (27%) | 0.38 ms |
| swap, dis | 0.31 (0.10) | -53% (4%) | 0.22 (0.13) | 20% (37%) | about 25 ms |
| swap, curvdis-cell | 0.31 (0.10) | -54% (2%) | 0.22 (0.11) | 18% (36%) | about 25 ms |

No variant meets ECE < 0.05 in both directions, even with the Platt offset the runtime cannot
carry. The best is primary base with Platt: cw 0.047 and 20%, but ccw 0.18. In the swap
arrangement Platt gives cw only a 5% gain.

## The three items on the list

1. **Corners vs arcs.**
   - Splitting changes nothing. ECE is as bad in both cells: test ccw corner 0.20, arc 0.16.
   - The curvature feature gets weight 0 under the monotone sign. Scans where the net's track
     bends more pass slightly *more* often, not less, so "keep the ramps in corners" has no
     support in these labels.
   - The square-corner problem (decision 38) lives in the 2026-11-24 layout. There, every
     feature, the disagreement included, ranks passes below failures (AUC 0.41 to 0.45).
2. **Tracer disagreement.**
   - The strongest single feature: AUC 0.62 to 0.92 on every bag except 2026-11-24 (0.43),
     against 0.52 to 0.86 for sigma. It lifts the ccw Brier gain from 26% to 39%. It does not
     fix calibration.
   - **It cannot run within the head cost.** On the car, the tracer is the geometric backend:
     27.7 ms p50 on 2026-12-05 drive 3, against the net's 12.3 ms on drive 1, both from
     `/pnp/perception/status`. On the Mac it is 1.07 ms against the net's 0.56. That is about
     100 times the 0.3 ms budget.
3. **More labels.** 2754 new labels, the first held-out ccw bags (981 and 91 scans). They show
   the real problem (below).

## Head cost

- The four-feature head (features plus table) costs 0.015 ms p50 on the Mac. Scaled by the
  measured car/Mac ratio of the net (12.3 / 0.56 = 22), that is **about 0.34 ms on the car**:
  at or just over the 0.3 ms budget.
- This estimate is crude. The on-car latency includes the node's own overhead, so the true head
  cost is probably lower. It has not been measured on the car.
- The curvature adds 0.008 ms on the Mac (about 0.17 ms on the car).

## Why it fails

Pass share moves by bag and by direction, and no feature moves with it:

| bag | dir | n | pass share | net vs label error p90 (m) |
|---|---|---|---|---|
| 2026-11-16 (3 ccw bags) | ccw | 3109 | 0.20 to 0.40 | 0.25 to 0.31 |
| 2026-11-24 (session 2) | cw | 2138 | 0.28 | 0.28 |
| 2026-11-12, 2026-11-16T23-04 | cw | 2228 | 0.61, 0.65 | 0.31, 0.20 |
| 2026-12-02T19-21 | cw | 873 | 0.79 | 0.13 |
| 2026-12-02T19-34 | ccw | 981 | 0.65 | 0.15 |
| 2026-12-05 d1 / d3 | cw | 332 / 477 | 0.91 / 0.81 | 0.10 / 0.12 |
| 2026-12-05 d2 | ccw | 91 | 0.77 | 0.15 |

- A one-temperature logistic cannot follow a base rate that moves from 0.2 to 0.9 between
  sessions. An offset fitted on one December session does not carry to the other: ccw 0.65 on
  12-02 against 0.77 on 12-05, on the same layout three days apart.
- The 0.10 m label sits at the self-labels' own error. The 2026-11-25 map check measured a mean
  wall-distance error of about 0.12 m for these labels (on the 2026-11-13 layout). Much of pass
  versus fail is then label noise, which nothing the net outputs can predict.

## What would fix it (not done; each needs an owner call)

1. **Less noisy truth.** A map-localised run on the December layout (AMCL or tracker laps, as on
   2026-11-13), then label against the map. Until the label error is well under 0.10 m, the
   0.10 m event cannot be calibrated to 0.05 ECE.
2. **More December-like data across sessions.** At least two more sessions per direction, so
   the temperature and offset are fitted across sessions and not on one. That also needs a
   table with an offset (runtime format v2), which is small.
3. **A cheap disagreement signal.** The tracer is too slow, but its ranking value is real. A
   second net output trained to predict the label error directly would cost almost nothing at
   run time. That is a net retrain (A), so it needs the owner.

## Commands

```bash
cd training/racer_pnp_perception
uv run --group bags python -m racer_pnp_perception.selflabel --bags <12-05 bag> <12-02 bags> \
  --out car-data/pnp/labels/selflabels-v5-arc-2026-12 --moving-mps 0.2 \
  --rms-gate-fast 0.025 --rms-fast-speed 0.8 --arc-length-stations --corner-smooth-m 0.1
uv run --group bags python -m racer_pnp_perception.confidence_fit \
  --bundle car-data/pnp/models/trackperc-v2-2026-11-14 \
  --labels car-data/pnp/labels/selflabels-v5-arc car-data/pnp/labels/selflabels-v5-arc-2026-12 \
  --bags-root car-data/bags car-data/session-2026-11-23 car-data/session-2026-12-02 car-data/session-2026-12-05 \
  --fit <the six November bags> \
  --cal 2026-12-05T20-45-25_car_teleop@:1796504634 2026-12-05T20-45-25_car_teleop@1796504634:1796504877 \
        2026-12-05T20-45-25_car_teleop@1796504877: \
  --test 2026-12-02T19-21-16_car_teleop 2026-12-02T19-34-57_car_teleop \
  --car-net-p50-ms 12.3 [--extra-features curvature disagreement] [--per-cell] --out-dir <dir>
```

`--new-bundle` is now refused unless the report's verdict meets every target. Extra features
and per-cell models are always refused: the runtime table cannot carry them.
