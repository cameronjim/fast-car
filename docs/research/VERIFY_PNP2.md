# VERIFY_PNP2: checks of the round 2 reports

Checked by Claude Opus 5.5 on 2026-12-02. Two reports were checked, [REPORT_PNP2_fable.md](REPORT_PNP2_fable.md) (F) and [REPORT_PNP2_gpt-6.md](REPORT_PNP2_gpt-6.md) (G), against `main` at `a21e599`, the two 2026-12-02 bags and the compute sweeps in `/Users/cameronjim/code/car-data/session-2026-12-02/`.

Bags: cw = `2026-12-02T19-21-16_car_teleop`, ccw = `2026-12-02T19-34-57_car_teleop`. They were read with `tools/pnp_session/streamread.read_topics`. The cw MCAP has an incomplete tail at byte 142016594 of 142020608, after the last driving event; it affects nothing below.

GPT-6's earlier self-check (written before the Fable report existed) is kept as `VERIFY_PNP2_gpt-6_provisional.md`. Where this file relies on an analysis I did not re-run myself, the row says so.

Verdicts:
- **CONFIRMED**: I checked it in the named file and line or data.
- **CONFIRMED (2 reports)**: both reports reproduced it independently with different methods, and I re-checked the part named.
- **WRONG**.
- **UNVERIFIABLE**: no data that can settle it.

## 1. Claims about our code, data and compute

### Lap memory (open problem 5.1)

| # | Claim (source) | Verdict | Evidence |
|---|---|---|---|
| 1 | D v1 stored 3 laps cw and 2 ccw, then stopped, while all 20 laps per run were clean (F, G) | CONFIRMED | `/pnp/lap/status` `safe_set_laps`: cw 0,0,1,2,3 then 3 through lap 21; ccw 0,0,1,2 then 2 through lap 21 (my script). |
| 2 | The recorder is closed at event arrival (F: engine.py:519; G: engine.py:517-546) | CONFIRMED | engine.py:517-525: `_close_station_lap` calls `self._recorder.finish(...)` when the crossing is handled. |
| 3 | The station origin moves to the odometry at the crossing time, not at arrival (F: external_gate.py:552, :604) | CONFIRMED | external_gate.py:552 `at, covered = self._at(t_cross_s)`; :604 `self._origin_m = at.total_m`. |
| 4 | A lap whose samples span < 0.8 of the reference length is rejected silently (F: station_set.py:43, :109) | CONFIRMED | station_set.py:43 `MIN_COVERAGE = 0.8`; :109 returns `None`; the engine sets `stored = False` (engine.py:536-561). No log line on that path. |
| 5 | The P5 counter publishes about 1.25 × L after the line, stamped at the peak (F: lap_counter.py:37-43, :503-506) | CONFIRMED | lap_counter.py:38-42 (docstring, "1.4 m on the 5.5 m"), :126 `window_close_ratio: float = 1.25`, :503. |
| 6 | Event latency max 1.62 s cw and 1.77 s ccw (F 1.62/1.77; G 1.618/1.769) | CONFIRMED (2 reports) | Two independent reads agree to 2 ms. Not re-run by me. |
| 7 | Coverage 0.70 to 0.80 on every lap from lap 4 (F); a crossing-time partition stores 20/20 each way offline (G) | CONFIRMED (2 reports) | F rebuilt coverage from `/odom/wheel` (39 of 40 laps predicted). G ran the repo resampler over trapezoid-integrated wheel speed: 3/20 and 2/20 with arrival partitions, 20/20 with crossing partitions. Different methods, same answer. I confirmed only the stored counts (row 1). |
| 8 | The ccw bound froze a 0.72 m/s dip near the start line from lap 3 (F) | CONFIRMED | `/pnp/lap/guidance` `v_ref_mps` minimum is 0.718 on the last message of laps 3, 4, 10 and 20; cap 1.171 throughout. |
| 9 | That dip came from a rolling lap 1 start of 0.43 m/s that missed the standing-start patch by 0.01 (F: station_set.py:127-133) | CONFIRMED for the code; data UNVERIFIABLE by me | station_set.py:128 tests one sample, `speed_mps[0] < 0.5 * v_end`. The 0.43 and 0.85 values are F's replay; not re-run. |
| 10 | Clockwise half the lap was bounded at 1.12 to 1.14 m/s from lap 4, so "it cannot go faster because the cap is at v_max" (handover) is wrong (F, G) | CONFIRMED | cw guidance: cap 1.300 from lap 4; minimum `v_ref` 1.120 to 1.127; 54 to 57% of each guidance window under 1.15 m/s, laps 4 to 20. |
| 11 | The cap is the maximum station bound (F: engine.py:687-694) | CONFIRMED | engine.py:687-694 `_schedule_cap` returns `station_set.max_bound(...)` clipped to the ceiling. |
| 12 | K6 freezes the value Q after the first clean lap (F, G) | CONFIRMED | pnp.launch.py:658 `"value_profile_mode": "freeze_after_first_clean_lap"` in K6; station_set.py:299-302 copies lap 0's `ctg_s`. |
| 13 | 0 caution zones were created in either run, so the handover's candidate (b) is wrong (F, G) | CONFIRMED (2 reports) | Both read `zones_created` 0 from status. Not re-run by me. |
| 14 | The ccw limiter was `lap_bound` on 99.7% of ticks; 1,913 of 1,922 slow ticks ccw (G) | CONFIRMED (2 reports) | Matches my own earlier `lim.py` tally (99.7%) and F's 1,740 of 1,749 from lap 4. |
| 15 | The sim lap source has no delay fault, so no test caught the latency coupling (F) | CONFIRMED | truth_lap_source.py:48-63 has drop, false and duplicate faults. Its `duplicate_delay_s` delays only the duplicate copy, not the event. |
| 16 | The trust cost is a one-sided hinge, `w_trust` 2500, and sampled speeds are clipped at the cap (F: mppi.cpp:287-292, :428) | CONFIRMED | mppi.cpp:287-291 `if (over > 0.0) j_trust += over*over*dt`; mppi.hpp:75 `w_trust = 2500.0`; mppi.cpp:381/428 `snap_speed(v, floor, v_cap)`. The clip is at the global cap; the local bound is only the soft hinge. |

### Profile, models and compute

| # | Claim (source) | Verdict | Evidence |
|---|---|---|---|
| 17 | `PROFILES["prototype"]` still names dyn-v0.7p; dyn-v0.11 drove only because the app selected it (F, G) | CONFIRMED | pnp.launch.py:178 `/workspace/data/pnp/models/dyn-v0.7p-2026-11-24`. The comments at :56, :74, :1304 also describe v0.7p. |
| 18 | dyn-v0.11's own rule returned INSUFFICIENT (397 < 400 windows; solve ratio 0.63 > 0.60); P1 0.747x dyn-v0.7p (F, G) | CONFIRMED | `training/pnp_models/dyn-v0.11-2026-12-01/README.md`, header and result paragraph. |
| 19 | The 0.63 ratio is from the ARM container; the Jetson sweep ratio is 6.787 / 12.901 = 0.526 (G) | CONFIRMED | The README says "ros-dev:ci arm64"; the sweep gives 6.787 and 12.901. |
| 20 | `rt_sched` is a launch argument, not part of the profile; a bare prototype launch does not imply RT (G) | CONFIRMED | pnp.launch.py:80, :169, :1164 `LaunchConfiguration("rt_sched", default="off")`. |
| 21 | The report could not show RT was on during the drives: "no host facts" (F) | CONFIRMED (F ran the report) | Consistent with G (L02). RT during the drives rests on the app's launch, not on the bag. |
| 22 | The bench scene "track +gate +lap" leaves the K6 gate barrier off (G) | CONFIRMED | mppi_bench.cpp:234-238 builds a default `MppiParams` with only horizon, samples, seed and floor set; mppi.hpp:107 `w_gate_barrier = 0.0`; K6 sets 10.0 (pnp.launch.py:578, :665). |
| 23 | The on-car solve time encloses only `solver_.solve` (G) | CONFIRMED | planner.cpp:390-393. So the 1.5 ms bench-to-car gap is the live scene, the barrier and contention, not callbacks run inside the timer. The handover's "callbacks" wording is WRONG in detail. |
| 24 | The rollout loop is serial and `evaluate()` is const (F, G) | CONFIRMED | mppi.cpp:182-183 `MppiSolver::evaluate(...) const`; :489-505 a single `for (int k = 0; k < N; ++k)`; no thread or OpenMP in mppi.cpp. |
| 25 | Sweep cells: physics 4.145/8.331/12.504/16.671, width 8 6.787/13.634/20.521/27.324, width 32 12.901/25.833/38.770/51.633 ms p50 at 512/1024/1536/2048 (F, G) | CONFIRMED | `compute-sweep-rt.txt`, "track +gate +lap" lines. |
| 26 | Width 8 at 1536: p99 69.941 (G §6) | WRONG (minor) | The file gives p99 69.534; 69.941 is the max. No effect on the plan. |
| 27 | CSI on changes nothing at the 4 points measured (F, G) | CONFIRMED | `compute-sweep-rt-csi.txt`: 4.147, 8.291, 6.801, 13.588 ms p50. As both say, only 4 points: CSI's effect on width 32 or ≥ 1536 is UNVERIFIABLE. |
| 28 | The 50 to 100 ms tails are RT throttling (handover); F "supported", G "unverified" | UNVERIFIABLE, plausible | In every row the max is p50 + 48 to 53 ms, which fits a 50 ms/s RT throttle on a never-sleeping FIFO loop. No scheduler trace. P2's duty-cycled bench settles it. |
| 29 | On-car 512 solve p50/p99/max 8.26/9.30/10.36 cw, 8.31/9.19/10.24 ccw; 512 samples on all 11,176 driving ticks (G) | CONFIRMED (2 reports) | Matches the session report numbers in the handover and F (8.3 / 9.3 / 10.4). |
| 30 | Halving is windowed: 3 of 25 solves over 15 ms (G) | CONFIRMED | planner_logic.hpp:403-408 `window = 25`, `halve_count = 3`; mppi_planner_node.cpp:439-452. |
| 31 | Safety FIFO 50, planner FIFO 40 (F, G) | CONFIRMED | config/scheduling.yaml:8-9. |
| 32 | The TSan build option exists (F: CMakeLists.txt:22) | CONFIRMED (line 20, not 22) | racer_planner/CMakeLists.txt:20 `option(RACER_PLANNER_TSAN ...)`. |
| 33 | `speed_adaptation` RLS forgetting default 0.98 (F) | CONFIRMED | speed_adaptation.hpp:36. |
| 34 | The `LapGuidance.msg` comment says 2 Hz; the measured rate is 10 Hz (F) | CONFIRMED for the comment | LapGuidance.msg:1. The 10 Hz rate is F's measurement; G's report also uses about 10 Hz. |
| 35 | Net v2 mirrors each real sample with probability 0.5 (F) | CONFIRMED | training/racer_pnp_perception/src/racer_pnp_perception/real.py:325-334. |
| 36 | The v2 train and held-out roles contain both directions (G); direction balance of the label bags is unverified (F) | Not checked by me | G cites evaluation/prereg/pnp-v0.2-split.yaml:23-42. Post-filter counts by direction are UNVERIFIABLE in both reports. |

### Click, timing and safety

| # | Claim (source) | Verdict | Evidence |
|---|---|---|---|
| 37 | Ccw has far more active braking (motor current < -1 A): 20 against 5 episodes, laps 4 to 20 (F) | CONFIRMED (direction and size) | My whole-run count: 26 ccw against 8 cw episodes; ccw current p1 -9.0 A. F's lap 4 to 20 window gives smaller counts, consistent. |
| 38 | Steering step p99 0.0288 rad in both directions; it does not explain the ccw difference (F, G) | CONFIRMED (2 reports) | Both independently report 0.0288 rad (the slew limit). Not re-run by me. |
| 39 | Safety latch repeated/skipped on 719 cw and 1,120 ccw cycles; safety cycle p99 27.7 ms (F), max 44.7/40.0 ms (G) | CONFIRMED (2 reports) on the counts | Same counts in both. G rightly notes this is a phase effect of two free 50 Hz timers, not a brake count. |
| 40 | The click is regen braking into the dip (F) | UNVERIFIABLE | No audio or synchronized marks. Rows 8 and 37 make it the best lead; the P1 mark button tests it. |
| 41 | P3's slowing path activated 0 times; 0 BLOCKED, wheel locks, reverse or resets (F, G) | CONFIRMED (2 reports) | Same in both, and in the handover's session report. |

### History and other

| # | Claim (source) | Verdict | Evidence |
|---|---|---|---|
| 42 | "Learned stack too heavy" (round 1) was a measurement problem: one over-size model, one core, no RT (F, G) | CONFIRMED | Width 8 drove at 512 with p99 9.3 ms on one core (rows 25, 29). Width 32 at 12.9 ms bench p50 really is over a single core's budget. |
| 43 | The 4.69 s comparison lap was 2026-11-30 with K6, not D v0, and the fixed-cap reference is 2026-11-23 (G) | Not re-checked | G cites its round 1 bag review and VERIFY_PNP. Accepted as a correction to the handover's wording, not used in the plan. |
| 44 | 1.4 and 1.5 m/s excitation data from 2026-11-16 exists (F, for P12) | Partly CONFIRMED | `car-data/pnp/exc-2026-11-16/` has `F_cw_1.4.launch.log`, `F_ccw_1.5.launch.log` and so on. Whether usable bags exist is UNVERIFIABLE (logs only). |
| 45 | The sim commands in both reports use real runner flags (F, G) | CONFIRMED, with 2 exceptions | All flags exist in track_family_runner.py, including `--lap-truth-faults-json`, `--lap-params-json`, `--lap-memory`, `--backend`, `--dv1-variant`, `--plant-command-delay` and `--no-dynamics-fast-mlp` (BooleanOptionalAction, :1927-1941). F's `--plant-speed-gain` does not exist (marked NEW in PLAN_PNP2 P7). The parameters `solve_threads`, `learned_terminal`, `sector_probe_enabled` and `d_profile_only_ablation` are all new. |
| 46 | Lean uses net v2, dyn-v0.1 and D v0, so prototype against lean changes B and D together (G) | CONFIRMED | pnp.launch.py:198-205 and :82. |

## 2. External sources the reports lean on most

A research sub-agent opened each item below (arXiv abstract and PDF, raw GitHub files, the X syndication API). I did not open them myself.

| Source (used by) | Report claim | Verdict |
|---|---|---|
| Rosolia and Borrelli, arXiv 1901.08184 (F, G) | BARC 1/10 car; stored laps form the safe set and terminal cost from K nearest states; lap time does not increase | CONFIRMED |
| Lambertini et al., arXiv 2609.12292 (F; basis of P4) | Per-sector increase/hold/reduce from safety metrics; A2RL full-scale car; hold band 90 to 100%; halved step after a reduction | CONFIRMED |
| Bergerhoff et al., arXiv 2606.10733 (F) | Continuous stability-aware speed scaling; real Formula Student car; 35% over ten laps | CONFIRMED |
| Kicki, LP-MPPI, arXiv 2503.11717 (F) | Low-pass noise reduces chatter; real F1TENTH; H 30, dt 0.05 s; N 10 and 50 on one CPU core | CONFIRMED |
| Dikici et al., arXiv 2411.17508 (F) | Residual MLP from about 30 s of F1TENTH driving, mirrored data, Pacejka refit | PARTLY: the network is **4-8-2** (one hidden layer of 8), not 4-8-8-2 as F wrote. The method claim stands. |
| Vlahov et al., MPPI-Generic, arXiv 2409.07563 (F) | Orin Nano table: Nav2 CPU about 10 ms at 512 samples; CUDA 0.73 ms | CONFIRMED (10.05 ms against 0.728 ms; Nav2 there uses a differential-drive model) |
| ethz-asl `sampling_based_control` solver.cpp (F; basis of P3) | Persistent thread pool, contiguous rollout ranges, per-thread dynamics and cost clones | CONFIRMED |
| Honda et al., SVG-MPPI, arXiv 2309.11040 (F) | OpenMP CPU rollouts on a 1/10 car | CONFIRMED (F1TENTH ICRA 2023) |
| Forrest-Z/smppi MPPIController.cpp (G) | OpenMP parallel-for over samples | CONFIRMED (pendulum demo, not racing) |
| Fröhlich et al., arXiv 2110.02710 (F) | Bayesian linear regression residual; 1:28 cars; more than 3,000 laps | CONFIRMED |
| Xue et al., arXiv 2309.10716 (F, §8 argument for the physics base) | A fully regressed model failed 5 of 10 hardware trials against 1 of 10 for nominal plus learned error | CONFIRMED, at the low-bandwidth setting only |
| Sacks and Boots, arXiv 2212.02587 (G, stretch S2) | Normalising-flow sampling distribution for MPC | CONFIRMED (simulation only) |
| Evans et al., Local Maps PDF (G) | Local centreline and width extraction for unmapped racing | CONFIRMED (simulation only) |
| cedrichld/opp_aware_mppi_f1tenth (G) | JAX MPPI on an Orin Nano, real car | CONFIRMED, and it runs on the GPU (CUDA), as G warns. No CPU number to import. |
| Kress-Gazit et al., arXiv 2409.09491 (F) | Robot learning as an empirical science | CONFIRMED (ID correct) |
| Kalaria et al., arXiv 2410.06565 (F, P7 ensemble) | Ensemble uncertainty for racing MPC | PARTLY: meta-learning with ensemble uncertainty in MPPI, on a medium-scale wheeled robot, not a racing MPC paper |
| COAt-MPC, arXiv 2503.07127 (F, stretch S1) | Safe BO of MPC cost weights on a 1:28 car | CONFIRMED |
| X: OpenMind MPPI post (G) | MPPI parameter tweak improved corner behaviour on a Go2 | UNREACHABLE: the post has been deleted. It was X-only and low trust in G, and nothing in the plan depends on it. |
| X: Indy Autonomous Challenge and Toyota Research posts (G); fxtwitter-mirror posts (F) | Event and demo context | Not re-opened. Both reports mark them as context only; no decision rests on X content. |

Not re-opened in this merge: Racing-LMPC-ROS2's `max_lap_stored: 3` (the source of P6's `value_laps` 3, read by a Fable sub-agent), and ForzaETH's sector scaler code. P6 marks its value as "sourced, not re-opened".

## 3. What this changes in the handover

1. 5.1's root cause is lap storage (rows 1 to 7), not the fixed point. The fixed point is real but second in line.
2. 5.1 candidate (b), caution zones re-triggering, is wrong (row 13).
3. "Clockwise cannot go faster because the cap is at v_max" is wrong (row 10).
4. "Q(s) built from driven laps" is misleading for K6: Q is the lap 1 profile (row 12).
5. The bench-to-car gap is not callback work inside the timer (row 23); the bench also lacks the K6 barrier (row 22).
6. 5.2's "net v2 sees ccw worse" is not supported: F found the ccw dips at one place (stations 4.0 to 5.2 m). Not re-run by me.
7. The handover omits dyn-v0.11's INSUFFICIENT verdict (row 18) and the profile-default trap (row 17).
8. Both reports, and the plan, keep the handover's measured compute table: every cell matches the files (row 25).
