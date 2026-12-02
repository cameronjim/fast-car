# dyn-v0.11-2026-12-01 fit, frozen before its H3 pass

Validation numbers only; no H3 number of any model exists when this is written.

- Train segments: 58 (iter2_roles: dyn-v0.7p's 2026-11-15 and 2026-11-22 train and validation parts, every part of session 2, session 3's train and validation parts; no H3, H1 or H2 window).
- Validation windows: 573.
- Configs: ['multi_step_from_one_capped_wd1e-2_gs_h8', 'multi_step_from_one_capped_wd1e-2_gs_h16', 'multi_step_from_one_capped_wd1e-2_gs_yaw2_h8', 'multi_step_from_one_capped_wd1e-2_gs_yaw2_h16', 'multi_step_from_one_capped_wd1e-2_gs_yaw3_h8']; seeds [0, 1]; device cpu, float64, 4 threads.
- Solve-eligible configs (width bench before the fit): ['multi_step_from_one_capped_wd1e-2_gs_h8', 'multi_step_from_one_capped_wd1e-2_gs_yaw2_h8', 'multi_step_from_one_capped_wd1e-2_gs_yaw3_h8'].
- Fit pickle SHA-256: 97a09a494030e3d46497ed42caf90de58d5b4af1d95c77e9cf624a06286e4a0d.

Shipping: multi_step_from_one_capped_wd1e-2_gs_yaw3_h8 seed 0 (hidden 8), by `iter2_rule.select`: the eligible config with the lowest mean over seeds of max(P1 ratio, Y1 ratio) to dyn-v0.7p on validation, then its seed with the lowest such ratio. Frontier: that seed of every config.

Validation (macro at 1.0 s): dyn-v0.7p P1 0.0894 m, Y1 0.0565 rad, C1 0.0519 m; dyn-v0.1 P1 0.1187, Y1 0.0988. dyn-v0.7p trained on session 2's train parts, so its validation numbers on session 2 flatter it.

| config s seed | P1 (m) | P1 ratio | Y1 (rad) | Y1 ratio | C1 ratio | S1 ratio | worst |
|---|---|---|---|---|---|---|---|
| multi_step_from_one_capped_wd1e-2_gs_h16 s0 | 0.0616 | 0.689 | 0.0573 | 1.014 | 0.779 | 0.890 | 1.014 |
| multi_step_from_one_capped_wd1e-2_gs_h16 s1 | 0.0617 | 0.690 | 0.0578 | 1.023 | 0.790 | 0.892 | 1.023 |
| multi_step_from_one_capped_wd1e-2_gs_h8 s0 | 0.0613 | 0.686 | 0.0569 | 1.007 | 0.777 | 0.894 | 1.007 |
| multi_step_from_one_capped_wd1e-2_gs_h8 s1 | 0.0624 | 0.698 | 0.0585 | 1.036 | 0.812 | 0.876 | 1.036 |
| multi_step_from_one_capped_wd1e-2_gs_yaw2_h16 s0 | 0.0616 | 0.689 | 0.0567 | 1.003 | 0.775 | 0.891 | 1.003 |
| multi_step_from_one_capped_wd1e-2_gs_yaw2_h16 s1 | 0.0614 | 0.687 | 0.0572 | 1.013 | 0.782 | 0.898 | 1.013 |
| multi_step_from_one_capped_wd1e-2_gs_yaw2_h8 s0 | 0.0609 | 0.681 | 0.0563 | 0.997 | 0.767 | 0.902 | 0.997 |
| multi_step_from_one_capped_wd1e-2_gs_yaw2_h8 s1 | 0.0621 | 0.694 | 0.0577 | 1.021 | 0.804 | 0.881 | 1.021 |
| multi_step_from_one_capped_wd1e-2_gs_yaw3_h8 s0 | 0.0606 | 0.678 | 0.0562 | 0.994 | 0.762 | 0.907 | 0.994 |
| multi_step_from_one_capped_wd1e-2_gs_yaw3_h8 s1 | 0.0618 | 0.691 | 0.0573 | 1.015 | 0.800 | 0.884 | 1.015 |

| config | mean worst ratio | frontier seed |
|---|---|---|
| multi_step_from_one_capped_wd1e-2_gs_h8 | 1.0215 | 0 |
| multi_step_from_one_capped_wd1e-2_gs_h16 | 1.0183 | 0 |
| multi_step_from_one_capped_wd1e-2_gs_yaw2_h8 | 1.0092 | 0 |
| multi_step_from_one_capped_wd1e-2_gs_yaw2_h16 | 1.0081 | 0 |
| multi_step_from_one_capped_wd1e-2_gs_yaw3_h8 | 1.0044 | 0 |
