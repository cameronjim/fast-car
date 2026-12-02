candidate (its rule not met: H3 window count 397 < 400, solve 0.63 > 0.60; accuracy items met)

# dyn-v0.11-2026-12-01

First version of the second dynamics iteration (owner decision 45). Unregistered development
model, scored once on H3 against its rule (`evaluation/prereg/dyn-iter/dyn-v0.11-2026-12-01.yaml`,
committed before the fit and the pass; split `evaluation/prereg/dyn-iter/split-2026-11-30.yaml`).

Change: dyn-v0.10's recipe (multi step residual, learned ground scale, bundle 1.2.0) on more data:
the 2026-11-15 and 2026-11-22 train and validation parts, every part of the 2026-11-23 session, and
the train and validation parts of the 2026-11-30 bag. Shipping config chosen on validation among
the width 8 configs: `multi_step_from_one_capped_wd1e-2_gs_yaw3_h8` seed 0 (4-8-8-2, yaw loss weight
3, ground scale 0.897). Validity 1.3 m/s.

Result on H3 (last 40 percent of 2026-11-30 runs 2 to 4, 397 windows, never scored before):
INSUFFICIENT by item 0 (397 windows against the 400 the rule asked for; the count was estimated
before the split existed). P1 0.747 x dyn-v0.7p (bootstrap 0.716 to 0.775), Y1 0.943 (0.905 to
0.995), C1 0.755, S1 0.951, both directions better on P1 and Y1. Solve p50 with fast_mlp and
float32 (mppi_bench, 512 samples, ros-dev:ci arm64): 0.63 x dyn-v0.7p (1.16 against 1.85 ms):
item 3 not met. No width the planner implements (8, 16, 24, 32) meets 0.60; width 8 is the
cheapest. See `pass-report.md` and `docs/notes/dynamics-v0.11-2026-12-01.md`.

H3 scoring count: 1 (this pass). H1 stays at 4, H2 at 6 (neither read).

Bundle: `/Users/cameronjim/code/car-data/pnp/models-candidate/dyn-v0.11-2026-12-01`. Loads in the
planner on main with no code change (golden rollouts 4.5e-08).
