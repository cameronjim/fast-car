# dyn-v0.11-2026-12-01 pass on H3: INSUFFICIENT

Freeze commit `07a472fb1c6576b206b22c870711d4f57c781316`; rule SHA-256 2339e918c3dc5a8ff0d20b38326a0c57a7544235c132ce4afa28aae6eb217b48.

H3: the last 40 percent of 2026-11-30 runs 2 to 4, 397 windows (per direction {'ccw': 114, 'cw': 283}; strata {'ccw:0.25-0.85': 35, 'ccw:0.85-1.25': 79, 'cw:0.25-0.6': 137, 'cw:0.6-0.85': 58, 'cw:0.85+': 88}).

Shipping (decides): multi_step_from_one_capped_wd1e-2_gs_yaw3_h8 seed 0 (hidden 8).

| item | value | limit | pass |
|---|---|---|---|
| 0 H3 windows | 397.0000 | 400 | False |
| 1 P1 ratio / dyn-v0.7p | 0.7468 | 1 | True |
| 2 Y1 ratio / dyn-v0.7p | 0.9434 | 1 | True |
| 3 solve p50 ratio / dyn-v0.7p (fast_mlp, float32) | 0.6263 | 0.6 | False |
| 4 validity sweep finite and bounded | 100000.0000 | 100000 | True |

All models at 1.0 s (macro over strata); ratios to dyn-v0.7p. Frontier rows are reported only (one pass, chosen on validation; a pick among them after this table is post hoc).

| model | P1 m | P1 ratio | Y1 rad | Y1 ratio | C1 m | C1 ratio | S1 ratio | solve ratio | P1 boot | Y1 boot |
|---|---|---|---|---|---|---|---|---|---|---|
| dyn-v0.1 | 0.1118 | 1.244 | 0.0964 | 1.654 | 0.0763 | 1.164 | 1.098 | 0.315 |  |  |
| dyn-v0.7p | 0.0899 | 1.000 | 0.0582 | 1.000 | 0.0656 | 1.000 | 1.000 | 1.000 |  |  |
| multi_step_from_one_capped_wd1e-2_gs_h8 | 0.0672 | 0.747 | 0.0554 | 0.952 | 0.0497 | 0.758 | 0.951 | 0.626 | 0.715-0.776 | 0.913-1.006 |
| multi_step_from_one_capped_wd1e-2_gs_h16 | 0.0669 | 0.744 | 0.0567 | 0.974 | 0.0506 | 0.772 | 0.965 | 0.768 | 0.714-0.772 | 0.945-1.025 |
| multi_step_from_one_capped_wd1e-2_gs_yaw2_h8 | 0.0671 | 0.747 | 0.0551 | 0.946 | 0.0495 | 0.756 | 0.951 | 0.626 | 0.715-0.776 | 0.908-0.997 |
| multi_step_from_one_capped_wd1e-2_gs_yaw2_h16 | 0.0671 | 0.747 | 0.0567 | 0.973 | 0.0503 | 0.767 | 0.961 | 0.947 | 0.717-0.773 | 0.947-1.017 |
| multi_step_from_one_capped_wd1e-2_gs_yaw3_h8 | 0.0671 | 0.747 | 0.0549 | 0.943 | 0.0495 | 0.755 | 0.951 | 0.626 | 0.716-0.775 | 0.905-0.995 |

Per direction (P1 m / Y1 rad):

- dyn-v0.1: ccw 0.0933 / 0.0907; cw 0.1242 / 0.1001
- dyn-v0.7p: ccw 0.0815 / 0.0577; cw 0.0955 / 0.0586
- multi_step_from_one_capped_wd1e-2_gs_h8: ccw 0.0717 / 0.0548; cw 0.0641 / 0.0558
- multi_step_from_one_capped_wd1e-2_gs_h16: ccw 0.0716 / 0.0564; cw 0.0638 / 0.0570
- multi_step_from_one_capped_wd1e-2_gs_yaw2_h8: ccw 0.0720 / 0.0547; cw 0.0639 / 0.0553
- multi_step_from_one_capped_wd1e-2_gs_yaw2_h16: ccw 0.0718 / 0.0566; cw 0.0640 / 0.0567
- multi_step_from_one_capped_wd1e-2_gs_yaw3_h8: ccw 0.0722 / 0.0547; cw 0.0638 / 0.0551
