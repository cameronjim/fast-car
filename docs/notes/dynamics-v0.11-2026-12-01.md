# Dynamics v0.11: accuracy against solve cost (2026-12-01)

Owner decision 45 asks for a learned dynamics bundle at least as accurate as dyn-v0.7p and cheap
enough for 512 MPPI samples on the Jetson. The bar set for this round: no worse than dyn-v0.7p on
P1 and Y1 on new held-out data, and a planner solve time at most 0.6 times dyn-v0.7p's with
fast_mlp and float32.

## Data and held-out

- New held-out H3: the last 40 percent (after a 2 s guard) of runs 2 to 4 of the 2026-11-30 bag
  (`2026-12-01T05-50-01_car_teleop`, cap 1.3 m/s, driven by dyn-v0.1). Run 1 (dyn-v0.7p, cap 0.6,
  the overloaded run) is train and validation only. Split file
  `evaluation/prereg/dyn-iter/split-2026-11-30.yaml`, committed before any fit.
- Train and validation: dyn-v0.7p's 2026-11-15 and 2026-11-22 train and validation parts, every part
  of the 2026-11-23 session (it was kept out of the first iteration; dyn-v0.7p already trained on
  its train parts), and the first 60 percent of each 2026-11-30 run.
- Rule `evaluation/prereg/dyn-iter/dyn-v0.11-2026-12-01.yaml`, committed before the fit and the
  pass. Code: `training/racer_pnp_dynamics` `iter2_roles.py`, `iter2_rule.py`, `stages_iter2.py`.

Held-out scoring counts after this round: H3 1, H1 4 (unchanged), H2 6 (unchanged).

## Cost

`mppi_bench`, track c=1.0 solve p50, 512 samples, `--fast-mlp --float32-mlp`, ros-dev:ci arm64 on
the Mac, 5 interleaved rounds of 1000 solves (host load 3.6 to 9; rounds 4 and 5 loaded):

| bundle | residual | p50 ms (median) | ratio to dyn-v0.7p | unloaded floor ratio |
|---|---|---|---|---|
| dyn-v0.7p | 4-32-32-2 | 1.85 | 1.00 | 1.00 |
| width 16 (v0.11 frontier) | 4-16-16-2 | 1.42 | 0.77 | 0.77 |
| width 8 (v0.11, v0.10) | 4-8-8-2 | 1.16 | 0.63 | 0.63 |
| dyn-v0.1 | off | 0.58 | 0.31 | 0.29 |

The planner implements widths 8, 16, 24 and 32 only. Width 8 is the cheapest learned bundle the
planner can load today and it misses 0.60 by about 0.03. About 0.53 ms of every solve is the
planner without the residual, so 0.60 needs the residual MLP itself under about 0.58 ms. That
probably means width 4, or a residual evaluated less often than every rollout step, and both are
planner changes. They are not built here.

## Accuracy on H3 (one pass, 397 windows, ccw 114, cw 283)

Macro at 1.0 s, ratios to dyn-v0.7p. Shipping is the width 8 config chosen on validation. The other
rows were scored in the same pass and are reported only.

| model | P1 | Y1 | C1 | S1 | solve | rule |
|---|---|---|---|---|---|---|
| dyn-v0.7p | 1.000 | 1.000 | 1.000 | 1.000 | 1.00 | reference |
| v0.11 shipping: width 8, yaw weight 3 | 0.747 | 0.943 | 0.755 | 0.951 | 0.63 | P1, Y1 met; solve not met; 397 < 400 windows |
| width 8, yaw weight 2 | 0.747 | 0.946 | 0.756 | 0.951 | 0.63 | frontier |
| width 8, yaw weight 1 | 0.747 | 0.952 | 0.758 | 0.951 | 0.63 | frontier |
| width 16, yaw weight 1 | 0.744 | 0.974 | 0.772 | 0.965 | 0.77 | frontier |
| width 16, yaw weight 2 | 0.747 | 0.973 | 0.767 | 0.961 | 0.77 | frontier |
| dyn-v0.1 | 1.244 | 1.654 | 1.164 | 1.098 | 0.31 | information |

Bootstrap for the shipping model: P1 0.716 to 0.775, Y1 0.905 to 0.995. The model is better than
dyn-v0.7p in both directions (ccw P1 0.072 against 0.082 m, cw 0.064 against 0.096 m). Width 16
buys nothing over width 8. The yaw weighted loss helps Y1 by about 1 percent, and adding the
2026-11-23 session is what fixed v0.10's yaw item.

Formal outcome: INSUFFICIENT. The rule asked for 400 H3 windows; that count was estimated before
the split existed, and H3 has 397. Item 3 (solve 0.63 against 0.60) fails as well, so the outcome
would be FAIL even with enough windows.

## For the owner

- The accuracy target is met with margin by a bundle 37 percent cheaper than dyn-v0.7p:
  `/Users/cameronjim/code/car-data/pnp/models-candidate/dyn-v0.11-2026-12-01`. It loads in the
  planner on main with no code change.
- The 0.60 cost target cannot be met by any width the planner implements. Choose between:
  accepting 0.63 (width 8), or a planner change for a width 4 residual followed by one more round.
- The 2026-11-30 overload was 51 ms p99 with rt_sched off. That is a scheduling failure, not a
  25 percent cost difference. The P1 Jetson load bench is the real test of whether width 8 fits.
- The prototype default is unchanged (dyn-v0.7p).
