# P8: learned perception confidence, first fit (2026-12-03)

PLAN_PNP2 P8. Code merged behind `learned_confidence:=false` (default). The first fit does not
meet the calibration target, so no bundle with a table was made for the car.

## What was fitted

- Net: `trackperc-v2-2026-11-14` (the prototype default), run per self-labelled scan.
- Labels: `selflabels-v5-arc`. A scan is a pass when the centreline error is under 0.10 m at every
  one of the first 8 stations (1.6 m) valid in both the net's track and the label.
- Features (`racer_track_perception.confidence`): valid count, boundary residual, intrusion
  fraction, mean log sigma over the 8 stations. Logistic, weight signs held monotone.
- Splits by bag, only bags v2 never trained on:
  - fit: 2026-11-16T02-18-54, 22-38-47, 22-45-39 (ccw), 23-04-09 (cw); 4135 scans
  - temperature: 2026-11-24T04-36-54 (cw); 2138 scans
  - test: 2026-11-12T03-04-56 (cw, the held-out layout); 1202 scans
- Command: `python -m racer_pnp_perception.confidence_fit` (see its docstring). Report:
  `car-data/pnp/runs/conf-v2c-2026-12-03/report.json`.

## Result

| split | n | pass share | ECE learned | ECE ramps | Brier learned | Brier ramps | Brier gain |
|---|---|---|---|---|---|---|---|
| fit cw | 1026 | 0.65 | 0.18 | 0.34 | 0.240 | 0.339 | 29% |
| fit ccw | 3109 | 0.31 | 0.22 | 0.67 | 0.213 | 0.666 | 68% |
| temperature (cw) | 2138 | 0.28 | 0.16 | 0.68 | 0.239 | 0.663 | 64% |
| test, layout held out (cw) | 1202 | 0.61 | 0.17 | 0.35 | 0.219 | 0.340 | 35% |

- Brier improvement over the ramps (target at least 10% per direction): met everywhere.
- ECE under 0.05 per direction (target): **not met** (0.16 to 0.22).
- The fitted temperature is 5.1: the features barely separate passes from failures, so the
  calibrated output sits near 0.45 whatever the scan. The pass rate moves from 0.28 to 0.65
  between bags with no matching move in the features. The ramps beat nothing: they read about 1
  on most scans, which a strict 0.10 m label calls overconfident.

## What this means

- Turning it on today would hold the confidence near 0.45 on every tick, which scales the speed
  cap down toward the free space fraction: slower, with no gain in knowing when perception is wrong.
- Not shipped. The switch stays off; the code, the table format, the bundle check and the
  planner minimum are in place for the next fit.
- Next fit, in order: label error that also covers corners separately (the plan's risk); a
  feature from the geometric tracer's disagreement with the net; labels from the 2026-12 car
  sessions (none labelled yet), which also give the first ccw bag outside the fit set.
