# REPORT_PNP2_fable

Model: **Fable 5.2** (claude-fable-5-2). Date: 2026-12-02. Repo state reviewed: `main` at `a21e599`.

Scope: research and planning only. No code, config, test or existing doc was changed. Nothing was run on the car.
Bag analysis used throwaway scripts outside the repo (the stream reader in `tools/pnp_session/streamread.py`), plus
one run of `tools/pnp_session_report.py session` on the counter-clockwise bag.

Evidence tags used below:

- **[code]** I read the file and line myself.
- **[bag]** I measured it from the two 2026-12-02 bags (`19-21-16` clockwise, `19-34-57` counter-clockwise).
- **[sweep]** from `compute-sweep-rt.txt` / `compute-sweep-rt-csi.txt` in the session folder.
- **[S-me]** external source I opened myself in this session.
- **[S-agent]** external source opened by a research sub-agent I ran for this report (I did not re-open it).
- **[S-snippet]** seen in a search result only, not opened.
- **[est]** my estimate, to be replaced by a measurement. **[unverified]** I could not confirm it.

---

## 1. Executive summary (max 10 sentences)

1. The counter-clockwise slowdown is not a direction problem and not the fixed point the handover suspected: D v1 **silently stopped storing laps after lap 3 (cw) and lap 2 (ccw)**, so the speed bound and the cap were frozen for the remaining 17 to 18 laps in both runs.
2. The cause is an interaction between two round 1 fixes: the P5 lap counter publishes each crossing about 1.4 m late by design, the lap recorder is cut at event arrival while the station origin is reset at the crossing time, and the station set rejects any lap whose samples cover less than 80 percent of the lap (`station_set.py:109`); measured coverage was 0.70 to 0.78 on every lap from lap 4 on.
3. Counter-clockwise was hit harder by luck: its lap 1 started with the car already rolling at about 0.43 m/s, which narrowly missed the standing-start patch (`station_set.py:127-133`), pinned the bound to 0.63 then 0.72 m/s around the start line, and the freeze kept it there; the car braked into that dip once per lap, which matches where the active braking (and very likely the click) is.
4. Clockwise is frozen too: half of its lap ran under a bound of 1.12 to 1.14 m/s from lap 3, so "it cannot go faster because the cap is at `v_max`" is wrong, and the learned stack has more lap time available at 1.3 m/s in both directions.
5. The learned value in K6 is also not learning: `value_profile_mode` is `freeze_after_first_clean_lap`, so the cost-to-go is the lap 1 profile for the whole run; today D learns for two or three laps and then nothing.
6. The compute conclusion of round 1 was a measurement problem: one over-size model, one core, no RT; the 8-wide residual fits at 512 samples with 3 ms spare on one core, and a three-thread rollout loop should buy about 1024 samples or a three-member model ensemble (estimated, to be measured first).
7. The plan: P1 fixes lap storage and makes the tools show it, P2 builds the truthful load bench, P3 threads the solve, P4 replaces "best driven speed + 0.2" with a margin-driven bound that cannot lock, P5 is the second layout, then the learned gaps in order: value and memory proposals in MPPI (P6), online dynamics adaptation (P7), calibrated perception confidence (P8), speed above 1.3 (P9), learned cost weights and a learned lap signature as stretches.
8. Every phase keeps `profile:=prototype` as the default, drives both directions, and is judged by one scorecard against the `lean` baseline driven the same day (which session 4 did not do).
9. Safety, the physics base of the dynamics, and for now the camera lap counter stay classical; I argue each in section 8.
10. The biggest risk is not compute: it is that more than one "learning" result so far was an artefact of plumbing, so P1 adds the four numbers that would have exposed this in one line (laps stored, event latency, coverage, bound against driven speed by station).

---

## 2. Core principles (ranked, each with sources)

**1. A learning layer must report what it learned, every lap, or it is not learning.**
The 2026-12-02 runs looked like learning (cap rose, laps got faster) while storage had stopped. `safe_set_laps` sat at 3 and 2 in `/pnp/lap/status` for 100+ seconds and nothing flagged it [bag].
- Source: Kress-Gazit et al., "Robot Learning as an Empirical Science" (arXiv 2409.09491) [S-agent]. Says: define success before the run, re-run a fixed reference each session to catch drift, report counts and failure modes.
- Inference: for this project the per-lap learning state (laps stored, bound by station, value age) belongs in the post-run report and the monitor line, next to lap time.

**2. Raise speed on evidence of margin, not on achieved speed.**
- Lambertini et al., "Mission Performance: Automatic and Adaptive Race Pace Progression" (arXiv 2609.12292) [S-me abstract, S-agent full text]. Says: per-sector performance levels are raised, held or reduced from monitored safety and dynamics metrics; shown on a full-scale car (A2RL EAV-25). The sub-agent read thresholds with a hold band and a halved step after a reduction.
- Bergerhoff et al., "Continuous Stability-Aware Adaptive Velocity Planning in Formula Student Driverless" (arXiv 2606.10733) [S-me abstract]. Says: a continuous scaling map along the track is inferred from vehicle stability and feeds the speed planner; real Formula Student car; 35 percent lap time improvement over ten laps.
- ForzaETH race stack (arXiv 2403.11784, repo `ForzaETH/race_stack`) [S-agent]. Says: per-sector speed scalers with interpolation; Bayesian optimisation of the scalers on a real F1TENTH car.
- Inference: none of the systems that learn speed on a real car ratchet on "speed reached + step". They adapt a limit from a margin signal. Our rule stalls wherever the planner, not the bound, is the active limit (section 4.3).

**3. Improvement comes from a value over visited states; the bound is only a trust region.**
- Rosolia and Borrelli, "Learning How to Autonomously Race a Car: a Predictive Control Approach" (arXiv 1901.08184) [S-me abstract, S-agent full text]. Says: BARC 1/10 car; each lap's trajectory is stored; the terminal set and cost come from stored states; lap time does not get worse. The sub-agent read: K = 20 nearest stored states from the last two laps, horizon 12 at 10 Hz, convergence after 29 laps.
- Xue et al., "Learning MPC with Error Dynamics Regression" (arXiv 2309.10716) [S-agent]. Says: BARC and a full-size car; a model that overpredicts the handling limit is dangerous; the learned correction shrinks to zero where data is sparse.
- Inference: our D v1 has the pieces (station set, Q, trust region) but K6 froze Q after lap 1 because the updating value drove the car into TTC warnings in sim. The fix is a bound that stays honest while Q updates, not a frozen Q.

**4. Measure compute on the car under the scheduler the car uses, then spend the measured spare.**
- Handover section 4 and the sweep files [sweep]: linear in samples, about 8 / 13 / 25 microseconds per rollout for physics / 8-wide / 32-wide.
- ethz-asl `sampling_based_control`, `mppi/src/core/solver.cpp` [S-me]. Says: a persistent thread pool, rollouts split into contiguous index ranges, one cloned dynamics and cost object per thread, join on futures.
- Honda et al., SVG-MPPI (arXiv 2309.11040, repo `kohonda/proj-svg_mppi`) [S-agent]. Says: OpenMP rollouts on a CPU, thousands of samples, on a 1/10 car (F1TENTH ICRA 2023).
- Vlahov et al., MPPI-Generic (arXiv 2409.07563) [S-me abstract, S-agent table]. The sub-agent read a Jetson Orin Nano table: Nav2 CPU MPPI about 10 ms at 512 samples for a simple model; the CUDA library 0.73 ms.
- Inference: our 6.8 ms at 512 with a learned residual is already a competitive single-core number. Threads are the cheap next step; nothing found gives a multi-threaded MPPI timing on an ARM CPU, so ours must be measured.

**5. Shape the samples before buying more of them.**
- Kicki, LP-MPPI (arXiv 2503.11717) [S-me abstract, S-agent full text]. Says: low-pass filtered perturbations reduce chatter and beat other MPPI variants, including real F1TENTH racing. The sub-agent read: horizon 30 at 0.05 s, 10 and 50 samples, one core.
- Trevisan and Alonso-Mora, Biased-MPPI (arXiv 2401.09241) [S-snippet]. Says: ancillary controller sequences are added to the sample set.
- Open Navigation blog, "Improving MPPI for High-Inertia Industrial Vehicles" [S-agent, not X]. Says: chatter came from clamping raw controls, a sampling std far above what the acceleration limit allows per step, and an unconstrained first control.
- Inference: the same horizon and step as ours works on a real F1TENTH car at 50 samples. More samples will help less than memory-seeded samples and a better terminal value.

**6. Online model adaptation should be closed-form, with a fallback to nominal.**
- Fröhlich et al., "Contextual Tuning of MPC for Autonomous Racing" (arXiv 2110.02710) [S-agent]. Says: Bayesian linear regression residual with two features per output, refit every two laps, 1:28 car, more than 3000 laps.
- Dikici et al., "Learning-Based On-Track System Identification ... in Under a Minute" (arXiv 2411.17508, repo `ForzaETH/On-Track-SysID`) [S-agent]. Says: a 4-8-8-2 residual MLP trained from 30 s of driving on an F1TENTH car, data mirrored left-right, steering delay shifted, Pacejka parameters refit from the corrected model.
- TUMFTM `mod_vehicle_dynamics_control` [S-agent]. Says: normalised LMS, recursive least squares and a recursive quantile tracker for disturbance learning, used on a full-size race car.
- Inference: this matches doc 13's D v2 ("recursive least squares on the last layer and the nominal gains ... No gradient training on board"), so it is inside the existing scope.

**7. One scorecard, paired and same-day, both directions, with the classical baseline as a canary.**
- Kress-Gazit et al. (above); Agarwal et al., "Deep RL at the Edge of the Statistical Precipice" (arXiv 2108.13264) [S-snippet]: interval estimates by bootstrap.
- Inference: session 4 drove no `lean` baseline, so "as fast as anything run before" compares across days. The cheapest honest process is A B B A blocks on one battery band.

**8. Safety layering is untouched.** CLAUDE.md invariant 1, `claude-docs/05-safety.md`. Nothing in this plan edits `racer_safety`. One finding (section 4.6) concerns the phase between the planner and the safety cycle; the fix proposed is on the planner side only.

---

## 3. Target architecture: a fully learned mapless 1/10 racer on an Orin Nano (what is learned, at what rate, on which cores, with what budget)

### 3.1 Layers

| Layer | Learned part (target) | Classical part that remains, and its role | Rate | Where it learns |
|---|---|---|---|---|
| A. Track perception | Net v2 successor: centreline, widths, per-point sigma; **calibrated confidence** from sigma and a small learned error model | Geometric backend as fallback and as auto-labeller; the hand ramps only as a lower floor | 10 Hz (LiDAR rate measured: 1735 scans in 176 s [bag]) | Offline, from self-labels; calibration table offline |
| B. Dynamics | 4-8-8-2 residual (dyn-v0.11 line), later a 3-member ensemble; **online last-layer RLS** between laps | Single-track physics base (kept, section 8) | Inside every rollout step; RLS update once per lap | Offline fit; on-board closed-form only (doc 13 D v2) |
| C. Planner | MPPI 1024 samples x 30 x 0.05 s; **learned terminal value Q(s, v)** from stored laps; **memory proposals** (the best stored lap's control sequence at this station as structured samples); later learned cost weights by safe Bayesian optimisation | MPPI itself, collision check, K6 gate barrier, speed floor | 50 Hz | On-board, lap over lap, closed-form (tables and nearest-neighbour lookups) |
| D. Lap memory | **Margin-driven speed capability map** b(s), value Q, per-station back-off | D v0 cap schedule as the baseline profile (`lean`) | 10 Hz guidance (measured 10.0 Hz [bag]; the message comment says 2 Hz, `LapGuidance.msg`, which is stale) | On-board, every lap |
| Lap counter | None now. A learned signature only if layout 2 breaks it (P11) | Camera cosine similarity with the P5 window | 28 to 30 frames/s | n/a |
| Safety | Nothing, ever | Safety node, TTC, watchdog, RC mux | 50 Hz | n/a |

### 3.2 Cores and budget

Measured today [sweep, bag, handover 4]: 6 cores; solve on one; `gscam` about 60 percent, `nvargus` about 35 percent (CSI only), `usb_cam` about 50 percent, `racer-agent` about 100 percent at nice 5, `polkitd` about 70 percent; perception 13 ms p50 per scan (about 13 percent of a core at 10 Hz); lap counter 8 to 9 ms per frame at 28 frames/s (about 25 percent of a core).

Target placement (all pinning values are **[est]** until P2 measures them):

| Core | Work | Scheduling |
|---|---|---|
| 0 | OS, interrupts, DDS, recorder, app agent (after its polling fix) | normal |
| 1 | LiDAR driver, track perception, lap memory node | normal |
| 2 | USB camera, lap counter (and CSI when on) | normal |
| 3, 4, 5 | MPPI: the solve thread plus 2 workers; safety node floats (it needs microseconds) | FIFO 40 planner threads, FIFO 50 safety, as `config/scheduling.yaml` today |

Solve budget, single core measured, three threads estimated at 2.5x (efficiency 0.85):

| Dynamics | Samples | 1 thread p50 (measured, bench) | 3 threads p50 [est] | On-car p50 [est], bench + 1.5 ms |
|---|---|---|---|---|
| dyn-v0.11 (8 wide) | 512 | 6.8 ms | 2.7 ms | 4.2 ms |
| dyn-v0.11 (8 wide) | 1024 | 13.6 ms | 5.4 ms | 6.9 ms |
| dyn-v0.11 (8 wide) | 1536 | 20.5 ms | 8.2 ms | 9.7 ms (too close to the 10 ms line) |
| 3 x 8-wide ensemble | 512 | about 12.1 ms [est: 8.1 + 3 x 5.2 microseconds per rollout] | 4.8 ms | 6.3 ms |
| dyn-v0.7p (32 wide) | 512 | 12.9 ms | 5.2 ms | 6.7 ms |

The on-car offset of 1.5 ms is the measured gap between the bench (6.8 ms) and session 4 (8.3 ms) for the same model [sweep, bag]. Rule kept: p99 under 12 ms on the bench, halve at 15 ms, on-car p50 under 10 ms.

**Choice: 1024 samples with the 8-wide residual on three threads** as the default after P3, with the ensemble at 512 as the alternative to test in P7. I do not plan for 2048: the literature in principle 5 says samples are not the scarce resource at this horizon.

Not planned: GPU MPPI. Plain CUDA is not named in the TensorRT ban, and MPPI-Generic reports sub-millisecond solves on this board [S-agent], but it would mean porting the distance field, track projection and gate predictor to CUDA and re-proving determinism. It is listed as an owner question in section 8, not a phase.

---

## 4. Review and diagnosis (P1 to P5 outcomes, each open problem with root cause and evidence, what round 1 got wrong)

### 4.1 What P1 to P5 fixed, and what they did not

| Phase | What it fixed (evidence) | What it did not fix or broke |
|---|---|---|
| P1 monitor, report, bench, lean | The report reproduces the lap table, samples, solve times, confidence dips [ran it on the ccw bag]. | The report prints "Scheduling check (rt_sched on): not recorded, no host facts" for this bag, so RT priority during the drive is **unverified from the bag**. The report does not show laps stored, event latency, or the bound against driven speed. The default bench mode failed every model (handover 4.6b). |
| P2 app | Not checked here. | `/rosout` in the cw bag holds 805 create/unsubscribe cycles of the camera preview subscription on `foxglove_bridge` [bag]. I did not separate pre-run from in-run lines, so whether the preview is really off while driving is **unverified**. |
| P3 planner stop logic | 0 BLOCKED ticks, 0 `slowing` episodes, 0 wheel locks, 0 reverse in 40 laps [bag, report]. Largest one-tick command change 0.083 to 0.090 m/s [bag]. | Nothing found. |
| P4 lap memory | 0 resets, cap never dropped mid lap [bag]. | Exposed nothing about storage because no P4 test uses a late lap event. |
| P5 lap counter | 40 of 40 crossings, lowest peaks 0.909 and 0.876 [bag]. | **Broke D v1 storage** (4.2). The event now arrives 1.0 to 1.8 s after the crossing [bag: `event_latency_s_max` 1.62 and 1.77], by design (`lap_counter.py:37-43`, `:503-506`). |
| dyn-v0.11 (PR 277) | On held-out H3 its 1 s position error is 0.747 x dyn-v0.7p, and dyn-v0.1 (physics) is 1.244 x dyn-v0.7p (`training/pnp_models/dyn-v0.11-2026-12-01/pass-report.md:21`), so the learned residual is about 0.60 x the physics error offline. | Its own rule returned INSUFFICIENT (397 windows against 400; solve ratio 0.63 against 0.60) (`README.md` in the bundle). No same-day car comparison against `lean` exists. `PROFILES["prototype"]` still names dyn-v0.7p (`pnp.launch.py:178`), the 12.9 ms model; only the app selection made session 4 fit. |

### 4.2 Open problem 5.1: the counter-clockwise slowdown. Root cause: laps are not stored

**Finding.** In both runs the station set stopped growing: `safe_set_laps` went 1, 2, 3 and stayed 3 from lap 4 to lap 20 clockwise; 1, 2 and stayed 2 from lap 3 to lap 20 counter-clockwise. `best_lap_time_s` stayed at the lap 1 time (6.44 s and 5.97 s) to the end. `zones_created` was 0 and `caution_zones` 0 in both runs, every lap was `clean: True`, `resets` empty [bag: `/pnp/lap/status`, `/pnp/lap/event`].

**Mechanism** [code]:
1. From lap 2 the P5 counter publishes the crossing when its window closes at `window_close_ratio` (1.25) x lap length, stamped at the peak frame (`lap_counter.py:37-43`, `:503-506`). On a 5.4 m lap that is about 1.35 m after the line.
2. `ExternalLapGate._close` places the crossing at its true time: the station origin moves to the odometry at `t_cross_s` (`external_gate.py:552`, `:604`).
3. `LapEngine._close_station_lap` closes the lap **recorder** at event arrival (`engine.py:519`), and the next recorder starts there. So the samples of lap k start at station "distance driven during the event latency" (1.3 to 1.7 m), not at 0.
4. `resample_station_lap` rejects a lap whose samples span less than `MIN_COVERAGE` (0.8) of the reference length (`station_set.py:43`, `:109`). `add_lap` returns False, the engine sets `stored = False`, and nothing warns.

**Bag check.** I recomputed the coverage from `/odom/wheel` and the event stamps:

| | Laps with coverage at or above 0.80 | Laps below | `safe_set_laps` at the end |
|---|---|---|---|
| Clockwise | laps 1, 2, 3 (1.00, 0.90, 0.82) | laps 4 to 20 (0.70 to 0.80) | 3 |
| Counter-clockwise | laps 1, 2 (1.00, 0.98); lap 3 at 0.803 by my estimate | laps 4 to 20 (0.72 to 0.78) | 2 |

The prediction matches the stored count on 39 of 40 laps; the one miss (ccw lap 3, 0.803 against the 0.80 line) is inside the error of my reconstruction (20 Hz samples, clock offset).

**Why the cap stopped at 1.17 counter-clockwise.** The cap is the largest station bound (`engine.py:687-694`). With two stored laps (caps 0.90 and 1.06) the largest min-filtered speed was about 0.97 m/s, so the cap is 0.97 + 0.2 = 1.17. Clockwise got a third lap in (cap 1.18), which lifted its largest bound past the 1.3 ceiling. That one extra stored lap is the whole "direction" difference in the cap.

**Why counter-clockwise also slows "randomly".** It is not random; it is at the start line, every lap [bag]:
- The bound published on lap 2 was 0.63 m/s for stations 4.7 to 5.5 m and 0.1 to 0.3 m, and 0.72 m/s there from lap 3 to lap 20.
- 0.63 = 0.43 + 0.2. Replaying the bag's odometry through the repo's `StationSet` gives the same 0.63 minimum after lap 1.
- The lap 1 record began with the car already moving: `launch_dwell_s` 0.0 and `first_motion_stamp_s` equal to `lap1_start_stamp_s` in the ccw status (clockwise: dwell 0.24 s, start from rest).
- The standing-start patch only fires when the first sample is under half the end speed (`station_set.py:127-133`). End speed was about 0.85 m/s, so the line is 0.42; a first sample of 0.43 misses it by 0.01. The min filter then spreads 0.43 over 0.4 m each side of the line.
- From lap 4 on, 1,749 of 5,011 driving ticks had the command under 0.8 x cap, **all of them in stations 4.4 to 5.6 m and 0 to 1.2 m**, limiter `lap_bound` on 1,740 [bag]. Driven speed there: 0.56 m/s at 5.0 m, 0.75 at 0.2 to 0.4 m.

**The handover's three candidates.**
- (a) fixed point: not the cause of the freeze, but real once storage works (4.3).
- (b) caution zones re-triggered every lap: **wrong**, zero zones were created.
- (c) the min filter: a contributor (it spread the 0.43 over 0.8 m), not the cause.

**Clockwise is affected too.** The cw bound from lap 4 to lap 20 was the lap 3 profile plus 0.2: 1.12 to 1.14 m/s for stations 4.4 to 1.6 m (about half the lap) and 1.3 to 1.35 elsewhere. Driven speed sat 0.01 to 0.12 m/s under it everywhere (median 1.05 to 1.11 in the low half, 1.25 in the fast half), limiter `lap_bound` on 4,344 ticks [bag]. So the handover's sentence "It cannot go faster because the cap is at `v_max`" is wrong: the cap was 1.3 but the per-station bound was not.

**Why no test caught it.** The sim lap source is a truth oracle that publishes at the crossing (`tests/l5_reactive_bench/truth_lap_source.py`; it has drop, false and duplicate faults but no delay). No unit test feeds `LapEngine` an external event with a latency of a quarter lap.

### 4.3 The fixed point is real, but second in line

With storage working, the rule `v_bound = max over laps of minfilter(v driven) + 0.2` (`station_set.py:296-298`, `:397`) still under-delivers:
- Where the bound is the limiter, the planner drives 0.01 to 0.12 m/s under it [bag, cw], because the trust cost is a one-sided hinge on predicted wheel speed with weight 2500 (`mppi.cpp:287-292`, `mppi.hpp` `w_trust`), samples are clipped at the cap (`mppi.cpp:428`), and the weighted mean of a clipped cloud sits below the clip.
- The min filter takes the slowest speed within 0.4 m each side. Measured growth where the bound binds: ccw dip 0.63 to 0.72 from lap 2 to lap 3 (+0.09 per lap, not +0.2); cw low half 0.97, 1.04 to 1.08, 1.13 over laps 2, 3, 4 (+0.05 to +0.10 per lap) [bag].
- A dip sustains itself: the bound steps down 0.3 m/s within 0.2 m of station (ccw 1.03 to 0.72), the car overshoots the braking (0.56 m/s at the bottom against a bound of 0.72), and the min filter records the overshoot. Net growth there would be a few hundredths per lap.
- Where the planner is limited by something else (corner, clearance, acceleration out of a dip: ccw stations 0 to 0.4 m ran 0.23 to 0.28 under the bound), the shortfall exceeds 0.2 and the bound stops for good. That is the true fixed point.

So: architectural problem = the update signal (achieved speed); tuning problem = none of `explore_dv`, the filter width or `w_trust` fixes it without creating a different failure.

### 4.4 Open problem 5.2: perception confidence counter-clockwise

- Counter-clockwise, 448 driving ticks in laps 2 to 20 had confidence under 1; **442 of them were in stations 4.0 to 5.2 m**, every lap (11 to 40 ticks per lap), binding `rise` 227 and `residual` 213 [bag]. Clockwise: 73 ticks, spread over four places, absent on most laps.
- So this is one place seen from one direction (the approach to the start line), not a general ccw weakness. The mean boundary residual over the run was lower ccw (0.047 m) than cw (0.055 m) [bag: `/pnp/perception/status`].
- It coincides with the frozen 0.72 dip. The car is at 0.55 to 0.75 m/s there, closer to the inside wall (clearance 0.19 to 0.22 m). Whether the dip causes the residual (different pose and speed than any training lap) or only shares the place is **unverified**.
- Training balance: net v2 mirrors each real sample with probability 0.5 (`training/racer_pnp_perception/src/racer_pnp_perception/real.py:329-334`), so left and right are balanced by construction. The eight label bags in `recipes/v2.yaml` name a direction on one bag only (`..._cw`); the direction split of the rest and of the held-out H-run is **unverified**.
- Conclusion: tuning-level today (fix the dip first and re-measure). The architectural gap is the hand-set ramps; P8 replaces them with a calibrated confidence and a held-out set split by direction and layout.

### 4.5 Open problem 5.3: the speed ceiling

- At 1.3 m/s the car has unused lap time in both directions (4.2), so the ceiling is not yet the binding limit. Fix D first, then look.
- Session 4 had 0 TTC events at up to 1.28 m/s wheel speed with the K6 barrier [bag]; on 2026-11-30 TTC read 0.59 to 0.69 s at 1.2 m/s (VERIFY_PNP N7). The barrier works; room above 1.3 exists only where the per-station bound finds it, which is an argument for letting D raise speed by station instead of raising one number.
- The dynamics bundle states validity 1.3 m/s (dyn-v0.11 README). Launch logs for mapped excitation runs at 1.4 and 1.5 m/s exist in `car-data/pnp/exc-2026-11-16/` (`F_cw_1.4.launch.log` and so on); whether their bags are usable training data is **unverified**.

### 4.6 Open problem 5.4: the residual click

No audio is logged, so this is inference from three measurements [bag]:

| | Clockwise | Counter-clockwise |
|---|---|---|
| Active braking episodes (motor current under -1 A), laps 4 to 20 | 5 (0.3 per lap), all at stations 4.0 to 4.8 m | 20 (1.2 per lap), all at stations 4.4 to 5.2 m |
| Motor current 1st percentile | +1.6 A | -9.9 A |
| Ticks with command more than 0.10 m/s under wheel speed | 198 | 418 |
| Steering: sign changes of the tick-to-tick change | 14.0 per s | 15.1 per s |
| Steering change p99 = max | 0.0288 rad per tick (the slew limit) | 0.0288 rad per tick |
| Safety latch repeated / cycles | 719 (about 14 percent) | 1120 of 5956 (19 percent) |

- **Most likely cause of the ccw excess: regenerative braking into the frozen bound dip**, once per lap at the same place. The owner's "ccw is definitely worse, cw little to none" matches 1.2 against 0.3 braking episodes per lap. P1 removes the dip; P4 limits the slope of the bound so the car can coast into a slower section.
- Steering chatter is the same in both directions (the command hits its slew limit on 1 percent of ticks and reverses its increment 14 to 15 times a second). It cannot explain the difference; it may be a background tick. LP-MPPI is the literature fix if it survives P1 (principle 5).
- "Latch repeated / skipped": the planner and the safety node are two free-running 50 Hz timers. Command age at the safety tick is 3.1 ms p50 and the safety cycle period is 20.0 ms p50 but 27.7 ms p99, 40 ms max [report on the ccw bag]. When the two phases cross, the safety node latches the same command twice and then skips one. Effect: on 14 to 19 percent of cycles the actuator gets one command for 40 ms and then a double step. Benign for safety; it does double the largest command step (0.045 to 0.09 m/s). The safety cycle jitter itself (p99 27.7 ms under FIFO 50) deserves a look in P2. Any fix proposed here is on the planner side (publish phase), not in `racer_safety`.

### 4.7 Open problem 5.5 and the handover: where it is wrong or generous

| Handover statement | Verdict |
|---|---|
| 5.1 "the cause is the D v1 speed bound" | Right about the limiter (99.7 percent `lap_bound` ccw, reproduced). Wrong about why: all three candidates miss the storage failure. |
| 3 "It cannot go faster because the cap is at `v_max`" | Wrong (4.2). |
| 2 "D v1: ... cost-to-go Q(s) built from driven laps" | Misleading for K6: `value_profile_mode` is `freeze_after_first_clean_lap` (`pnp.launch.py:655-661`, `station_set.py:299-302`). Q is the lap 1 profile; `best_lap_time_s` never moved [bag]. |
| 3 "as clean as anything run before and about as fast" | Clean: confirmed. Fast: 4.73 s best against 4.69 s for the lean-like stack on another day; no same-day baseline was driven, so the learned stack has **not** yet beaten its classical baseline. |
| 4 compute table | Confirmed against the sweep file, every cell. |
| 4.5 "CSI made no difference" | Confirmed for the 4 points measured (two models, 512 and 1024). The CSI sweep is 4 points, not the full table. |
| 4.6a "50 to 100 ms p99 values are RT throttling" | Supported: the max is p50 + 48 to 50 ms at every sample count, which is the 50 ms per second that `sched_rt_runtime_us` 950000 takes from a FIFO thread that never sleeps [sweep]. |
| 4.2 "The gap is the live scene and the scan, track and odometry callbacks" | Plausible, **unverified**. |
| 1 PR 277 "25% lower position error ... solve 0.63x" | Numbers confirmed; the verdict of its own rule (INSUFFICIENT) is omitted. |
| 1 "prototype ... dyn-v0.11 was picked in the app" | Confirmed, and a trap: launching the profile without the app gives dyn-v0.7p. |
| 5.2 "a sign that net v2 sees counter-clockwise worse" | Not supported: the dips are one place (4.4). |

### 4.8 What round 1 got wrong (mine included)

1. **"The learned stack is too heavy."** A measurement problem: one run of the 32-wide model (12.9 ms, over budget by itself), on one core, with the solve never profiled per model. The 8-wide model fits with margin. My round 1 summary sentence 3 was wrong to generalise.
2. **"The literature gives no reason to expect a benefit from learned dynamics at 1.3 m/s."** Offline the learned residual has about 0.60 x the physics model's 1 s position error on held-out data. Whether that buys lap time is still unproven, but the prior was too dismissive.
3. **The P5 window design (my numbers: close at 1.25, fall 0.15).** It fixed counting and, through a coupling nobody checked, stopped D v1 from learning. I own that. The lesson is principle 1: every fix to one layer needs a check on what the next layer does with it.
4. **"Limited by the 1.3 ceiling."** Half of each lap was under a bound well below 1.3.
5. **P10 "no gain expected from a station profile at 1.3."** The ccw run shows a per-station effect of 18 percent, in the wrong direction, from a per-station bug. Per-station speed matters in this room.
6. **Pursuit driver and freeze (P6, P7, decision 42).** Reversed by the owner; the data now also says the learned stack was never the problem on 2026-12-02.

### 4.9 Architectural against tuning

| Problem | Kind | Why |
|---|---|---|
| Laps not stored | Architectural (interface) | Recorder cut and station origin use two different times; a silent rejection path. |
| Bound ratchets on achieved speed | Architectural | Section 4.3. |
| Q frozen after lap 1 | Architectural | A switch that turns the learned value off to stay safe. |
| Rolling-start dip | Tuning / small bug | A 0.5 threshold on one sample. |
| Confidence dips at one place | Tuning today, architectural gap (hand ramps) later | Section 4.4. |
| Single-core solve | Architectural, easy | `evaluate()` is `const` and per-sample independent (`mppi.cpp:182`, `:489-505`); the noise is a frozen table. |
| Latch repeat / skip | Architectural (two free timers) | Section 4.6. |
| Click | Mostly a consequence of the dip; rest tuning | Section 4.6. |
| Default bundle in the profile | Config | `pnp.launch.py:178`. |

---

## 5. Phased plan (as specified above)

Rules for every phase (unchanged from PLAN_PNP unless said): one branch, one PR, at most one car session; local green on macOS and in the Linux ros-dev image before merge; `racer_safety` untouched; constants from `config/vehicle_params.yaml` bindings; SI; every run logged; `profile:=prototype` with `rt_sched:=on` is what drives first.

**Scorecard S (every car session, new this round).** Same day, same battery band, order A B B A where A is `prototype` and B is `lean`: 12 laps per block, each direction, so 8 blocks (4 if time is short: A cw, B cw, B ccw, A ccw). From the report, per block: lap 1; sum of laps 1 to 5; median and best of laps 6 to 12; laps stored / laps driven; event latency max; bound minus driven speed by station (median of laps 6 to 12); braking episodes per lap; confidence-under-1 ticks by station; safety events by source; hand count against counter. A phase "wins" on a metric only if both directions agree.

**Sim commands used below.** Container setup as in PLAN_PNP section 1 (unchanged). The smoke run for this round uses the profile, so the sim drives what the car drives:

```bash
# inside the ros-dev container, after ./.github/scripts/l5_pnp_test.sh has built /tmp/racer_l5_pnp_ws
python3 tests/l5_reactive_bench/track_family_runner.py --track stadium \
  --track-params-json '{"lane_width_m": 1.0, "straight_length_m": 2.0, "island_radius_m": 0.4}' \
  --driver pnp --pnp-profile prototype --pnp-models-dir /models \
  --dynamics-bundle /models/dyn-v0.11-2026-12-01 \
  --plant-bundle config/pnp/fixtures/dyn-car-2026-11-12 \
  --plant-speed-deadband 0.22 --plant-steer-tau 0.02787697420940658 \
  --plant-command-delay 0.0 --plant-mirror-reverse \
  --lap-source truth --sim-time \
  --planner-params-json '{"sim_guidance_clock_skew_s": 0.05}' \
  --car params --seed 11 --stop-after-laps 22 --duration 240 --stall-s 30 \
  --out /out/<phase>-stadium-ccw.json
```

"Smoke battery" = this on `stadium` and `rounded_rect` (drop `--track-params-json`), with and without `--reverse` (4 runs). Flags were read from `build_parser()` in `track_family_runner.py`; I did not run them. Anything a phase adds is marked NEW.

### P1. Make D v1 actually store laps, and make the tools show it

**Goal and position.** Restore lap-over-lap learning in both directions and make its state visible. First because it is small, it is the largest lap-time lever found, and every later phase is judged through the numbers it adds.

**Files.**
- Touch `ros_ws/src/racer_laps/src/racer_laps/engine.py`: in `_close_station_lap` (`:517`), split the recorder at the crossing: rows with `t_s <= crossing.t_cross_s` close lap k (with their stations re-based to the old origin), rows after it seed lap k+1's recorder with stations on the new origin. Planner-state and brake notes after the crossing move with them. Log a WARN when a clean lap is not stored, with the reason.
- Touch `lap_record.py`: `LapRecorder.finish(..., t_split_s)` NEW argument returning the carried rows.
- Touch `station_set.py`: `add_lap` returns a reason (stored, low coverage, not finite); the standing-start patch uses the first 0.5 m of station instead of one sample (`:127-133`), and applies to lap 1 whenever the lap began within `start_patch_window_s` of the first DRIVING report.
- Touch `lap_memory_node.py`: the status JSON gains `laps_stored` and `last_not_stored_reason` (`event_latency_s_last` already exists); no message change.
- Touch `tests/l5_reactive_bench/truth_lap_source.py`: NEW fault `event_delay_m` (publish each crossing after that much path, stamped at the crossing), and `--lap-truth-faults-json '{"event_delay_m": 1.4}'`.
- Touch `tools/pnp_session/session_checks.py` and tests: per run, laps stored against laps driven, event latency p50 and max, per-lap coverage, the published bound against driven speed by 0.2 m station bin (median of the last 10 laps), braking episodes per lap from `/telemetry/vesc/current_motor_a`, confidence-under-1 ticks by station. Fail line when a clean lap is not stored.
- Touch `ros_ws/src/racer_tools/racer_tools/pnp_monitor.py`: `stored n/m` in the laps field.
- Touch `ros_ws/src/racer_bringup/launch/pnp.launch.py:178`: `PROFILES["prototype"]["dynamics_bundle"]` to dyn-v0.11 (needs the bundle promoted from `models-candidate` to `models`, and the fixture under `tests/l5_pnp/fixtures/prototype/`; owner decision 1 in section 8).
- Touch `tools/racer_app/agent/`: stop the per-poll systemd queries (cache at 1 Hz) so `racer-agent` and `polkitd` stop burning about 1.7 cores (handover 4.7).
- Fix the stale "2 Hz" comment in `LapGuidance.msg` (comment only).

**Target numbers.**

| Item | Value | Basis |
|---|---|---|
| Clean laps stored | 20 of 20 per run | sourced: follows from the split; today 3 and 2 |
| Bound minimum after lap 3, both directions | at or above 0.9 m/s | estimated; lap 1 runs at 0.9 |
| ccw median of laps 6 to 12 | within 5 percent of cw | estimated; no physical asymmetry found |
| cw median of laps 6 to 12 | under 4.80 s | estimated; today 4.85 with half the lap under 1.14 |
| Braking episodes per lap | at most 0.5 in both directions | estimated; cw today 0.3 |
| `racer-agent` + `polkitd` CPU | under 20 percent of a core together | estimated |

**Sim acceptance.** `./.github/scripts/ros_build_test.sh`, `./.github/scripts/l5_pnp_test.sh`, `./.github/scripts/l5_pnp_laps_test.sh`, `./.github/scripts/run_python_tests.sh laps`. New unit tests: (a) an external event arriving 1.4 m after the crossing: the lap is stored, coverage 1.0, the next lap's first station is under 0.1 m; (b) lap 1 beginning at 0.43 m/s with end speed 0.85: no bound under 0.9 near the line; (c) a clean lap that is not stored raises the WARN. Smoke battery plus the same four runs with `--lap-truth-faults-json '{"event_delay_m": 1.4}'` NEW: `safe_set_laps` must reach at least 20 by lap 21 in all eight. Replay check on the Mac: the new report on both 2026-12-02 bags must print "stored 3 of 20" and "2 of 20" and the 0.72 dip at stations 4.7 to 5.5 m.

**Car acceptance.** Scorecard S. Watch: the monitor shows `stored` counting up every lap; no slow patch at the start line counter-clockwise. Report: stored 20/20 in every `prototype` block; bound by station without a dip under 0.9; ccw within 5 percent of cw.

**Risks.** With storage on, the bound now moves every lap, so the K6 stack is in a regime it has only seen in sim: watch TTC warnings. If warnings exceed 2 in a 12-lap block, set `explore_dv_mps` to 0.1 for the rest of the session and carry on; P4 is the real fix. If ccw is still more than 5 percent slower, the residual cause is perception at stations 4.0 to 5.2 (4.4): record it and go on.

### P2. A load bench that measures what the car does

**Goal and position.** One command that predicts on-car solve time within 1 ms, under the real scheduler, so P3 and every later model choice is decided on the stand. Before P3 because P3's acceptance needs it. No floor driving; it can share P1's session.

**Files.**
- Touch `ros_ws/src/racer_planner/src/mppi_bench.cpp`: NEW `--period-ms 20` (sleep to the next period with `clock_nanosleep(TIMER_ABSTIME)`, so the loop is duty-cycled like the planner), NEW `--threads N` (after P3), NEW `--pin a,b,c`, NEW `--report-json`. Report p50, p90, p99, max, and the count of solves over 12 and 15 ms out of the total.
- Touch `tools/jetson_load_bench.sh`: default mode becomes `chrt -f 40`, `--period-ms 20`, 3000 solves (60 s), real sensors, no synthetic load; `--stress N` keeps the old busy threads as an option; checks that both cameras, LiDAR and the recorder are in the graph; records `top -b -n 1` and `/proc/sys/kernel/sched_rt_runtime_us` next to the result; runs the scene "track +gate +lap".
- Touch `tools/pnp_session/hostfacts.py` and the launch path that should have written host facts for the session report (it printed "not recorded" on 2026-12-02).
- Touch `tools/pnp_session/session_checks.py`: safety cycle period p99 and max as a line with a threshold; command age distribution at the safety tick.

**Target numbers.**

| Item | Value | Basis |
|---|---|---|
| Bench against drive, same model and samples | within 1.0 ms at p50 after adding a fixed offset | sourced: 6.8 against 8.3 ms today, offset 1.5 ms |
| Bench pass line | p99 under 12 ms, 0 solves over 15 ms in 3000 | sourced: existing budget |
| Safety cycle period p99 | under 22 ms | estimated; today 27.7 ms p99, 40 ms max [report] |

**Sim acceptance.** `./.github/scripts/ros_build_test.sh`; on the Mac in the ros-dev image `ros2 run racer_planner mppi_bench --bundle /models/dyn-v0.11-2026-12-01 --samples 512 --solves 500 --period-ms 20 --fast-mlp --float32-mlp` exits 0 and prints the over-budget counts. Unit test for the period loop (no drift over 500 periods).

**Car acceptance (stand).** `tools/jetson_load_bench.sh --bundle /workspace/data/pnp/models/dyn-v0.11-2026-12-01 --fast-mlp --float32-mlp` prints PASS with max under 12 ms (no 50 ms throttling artefact). Then the same with CSI on. The session report of the next drive prints real host facts.

**Risks.** If the duty-cycled bench still shows multi-millisecond outliers, they are real preemption (interrupts, DDS threads at FIFO): record which core, and try pinning before anything else.

### P3. Multi-core MPPI solve with a measured budget

**Goal and position.** Split the rollout loop over three threads with bit-identical results, measure it with P2, and raise the default to 1024 samples if the budget holds. Third, because P4 to P7 spend the headroom.

**Files.**
- Touch `ros_ws/src/racer_planner/src/mppi.cpp`, `include/racer_planner/mppi.hpp`: a small persistent worker pool owned by `MppiSolver` (condition variable, no spinning: a spinning FIFO pool would hit RT throttling). The loop at `mppi.cpp:489-505` becomes: workers fill `cost_[k]` and `hit_[k]` for contiguous index ranges; the reductions (`hits`, `clean`, `j_min`, `best`, `scratch_`) run serially afterwards in index order. `evaluate()` is already `const` and takes its track hint by value. Result: identical output for any thread count, so every golden test stays valid.
- Create `ros_ws/src/racer_planner/src/worker_pool.cpp`, `include/racer_planner/worker_pool.hpp`, `test/test_worker_pool.cpp`.
- Touch `mppi_planner_node.cpp`: parameters `solve_threads` (default 1) and `solve_thread_cpus` (empty); `planner.cpp` passes them on. Workers are created by the FIFO process and inherit its policy, which is what `rt_sched.py`'s per-thread check requires.
- Touch `pnp.launch.py`: `PROFILES["prototype"]` gets `solve_threads` 3 and, after the stand measurement, `samples` 1024.
- Touch `config/scheduling.yaml` and `config/scheduling.py`: optional CPU list for the planner (NEW key), read by `rt_sched.py`.
- Use the existing ThreadSanitizer build option (`racer_planner/CMakeLists.txt:22`) in a new test target.

No OpenMP: its default wait policy spins, and it adds a runtime dependency to the car image. The pattern follows `ethz-asl/sampling_based_control` (contiguous chunks, per-thread objects) [S-me].

**Target numbers.**

| Item | Value | Basis |
|---|---|---|
| Output against 1 thread | bit-identical command and costs on the golden rollouts | sourced: design property |
| Speed-up at 3 threads | at least 2.3x on the P2 bench | estimated (2.5x expected) |
| Default after the phase | 1024 samples, dyn-v0.11, on-car p50 under 8 ms, p99 under 10 ms, 0 halvings | estimated from section 3.2 |
| Fallback | 512 samples on 3 threads (about 4.2 ms) | estimated |

**Sim acceptance.** `./.github/scripts/ros_build_test.sh` (includes the new pool tests and a test that `solve()` with 1, 2, 3 and 4 threads returns equal `SolveOutput` on 200 recorded inputs); the ThreadSanitizer target clean; `./.github/scripts/l5_pnp_test.sh`; smoke battery with `--planner-params-json '{"sim_guidance_clock_skew_s": 0.05, "solve_threads": 3, "samples": 1024}'` (NEW values): 22 laps, 0 contacts, same lap times as 1 thread at 1024 within 0.5 percent.

**Car acceptance.** Stand first: P2 bench at `--threads 1,2,3,4` x samples 512, 1024, 1536, with USB only and with CSI; write the table into `docs/notes/`. Choose the largest sample count with p99 under 10 ms on the bench. Then Scorecard S with A = prototype at the new setting; the report must show 100 percent of driving ticks at the chosen count, solve p99 under 10 ms, safety cycle period unchanged or better.

**Risks.** (1) Speed-up under 2x because camera processes share the cores: pin as in section 3.2, turn CSI off, re-measure. (2) Safety node jitter gets worse with three FIFO planner threads: its priority is higher (50 against 40), so it should not; if it does, drop to 2 worker threads. (3) If threads buy less than 1.5x, stay at 512 on one thread; nothing later strictly needs 1024.

### P4. D v2 speed learning: a margin-driven bound that cannot lock

**Goal and position.** Replace "largest driven speed + 0.2" with a per-station capability bound that rises when the evidence at that station is healthy, whether or not the car reached the bound, and backs off locally. Fourth, because it needs P1's visibility and benefits from P3's samples.

**Design (one approach).** Keep the station grid (0.10 m), the stored laps and the zones. Change how the bound is built:
- State per station: `b(s)`, the speed bound. Start after lap 1 at the lap 1 cap everywhere (no dips from the launch).
- After each stored lap, per station window of 0.5 m, compute a margin score `g(s)` = the largest of four normalised usages on that lap: (1) `clearance_ref / min plan clearance` with `clearance_ref` 0.15 m; (2) `ttc_warning_s / min predicted TTC` from the planner's gate predictor (already computed for the barrier); (3) dynamics innovation: mean absolute one-step speed prediction error over `innov_ref` 0.08 m/s; (4) lateral usage `|v * yaw_rate| / a_lat_max` using the model's yaw rate.
- Update, following the increase / hold / reduce pattern of Lambertini et al. [S-agent]: `g < 0.9`: `b += step_up`; `0.9 <= g <= 1.0`: hold; `g > 1.0` or any caution event: `b -= step_down` and halve `step_up` at that station for the next 3 laps.
- Then make the profile drivable: a backward pass limits the fall of `b` along the lap to what `a_coast` allows (`b(s)^2 <= b(s+ds)^2 + 2 a_coast ds`), so the planner never meets a step-down it must brake hard for. This replaces the min filter for the braking side; station drift is handled by the existing `station_uncertainty` half width.
- Ceiling: `v_max`. Floor: `v_bound_floor_mps` 0.40.
- The published message is unchanged (`LapGuidance`), so the planner needs no change in this phase.

The old rule stays selectable (`bound_mode: achieved` against NEW `margin`) for A/B.

**Files.** Touch `station_set.py` (bound state, update, backward pass, persistence format version 2), `engine.py` (collect the four margins per station from planner status and timing; `bound_mode`), `lap_memory_node.py` (parameters), `pnp.launch.py` (NEW `dv1_variant` `K7` = K6 with `bound_mode: margin`), `ros_ws/src/racer_pnp_msgs/msg/PlannerTiming.msg` (append `min_gate_ttc_s`, `speed_innovation_mps`), `mppi_planner_node.cpp` (fill them), runner (`--dv1-variant K7`), report (margin score by station, steps up and down per lap).

**Target numbers.**

| Item | Value | Basis |
|---|---|---|
| `step_up` | 0.10 m/s per clean lap | estimated; measured effective growth today was 0.05 to 0.10 per lap |
| `step_down` | 0.15 m/s over the 1.0 m before an event | estimated (PLAN_PNP P10 value) |
| Hold band | 0.9 to 1.0 | sourced: Lambertini et al. as read by the sub-agent |
| `a_coast` | 1.0 m/s^2 | estimated; replace with the coast-down measured from `/odom/wheel` in the existing bags |
| Laps to reach the ceiling everywhere it is safe, from 0.9 | at most 5 | estimated: (1.3 - 0.9) / 0.1 + 1 |
| Stations still more than 0.25 m/s under the ceiling after lap 8 | only where `g >= 0.9` (the report lists why) | design property |

**Sim acceptance.** `./.github/scripts/l5_pnp_laps_test.sh`, `./.github/scripts/run_python_tests.sh laps`. Unit tests: a station the car never reaches the bound at still rises while its margins are healthy; a brake lowers only its window and recovers after two clean passes; the backward pass removes any step that needs more than `a_coast`. Smoke battery with `--dv1-variant K7` NEW, with and without `event_delay_m`: 22 laps, 0 contacts, TTC warnings no higher than K6, median of laps 8 to 22 at least 3 percent better than K6.

**Car acceptance.** Scorecard S with a third block type: A = K7, A' = K6 (after P1), B = lean. Then the box test from PLAN_PNP P10: step a box toward the track edge on lap 6; the report must show a local dip and the lap after next within 0.3 s of the lap before the box. Keep K7 as default if its median is at least as good as K6 in both directions with no more safety events.

**Risks.** The margins are proxies; if TTC warnings rise, raise the weight of margin 2 (hold band from 0.8) before touching step sizes. If the innovation margin is noisy (no IMU, speed channel only), drop it from the score and keep it in the report until P7.

### P5. Second layout: the plug-and-play test

**Goal and position.** The first evidence on an unseen track, both directions, cold start, with the fixed D. No code. Here because everything after it (value learning, adaptation, calibration) needs a second layout as held-out data and as a guard against tuning to this room.

**Files.** One page in `docs/notes/` written before the session with the rule below. Bags go to a new session folder and are tagged held-out for A and B in their split files before anyone looks at them.

**Rule.** The second person rearranges the walls with what is in the room, including one blind bend and one section narrower than today's narrowest. No retraining, no retuning, empty lap memory. Blocks: prototype cw, prototype ccw, lean cw, lean ccw, then prototype with `backend:=geometric` each direction (the A baseline). Pass per prototype block: lap 1 without contact or takeover, 12 laps, 12 of 12 stored, median of laps 6 to 12 faster than lap 1 by at least 15 percent [est], hand count equals counter, 0 resets.

**Sim acceptance.** Smoke command on `--track chicane` and `--track lane_open_side`, both directions, `--backend net` and `--backend geometric`. Reported, not gated.

**Car acceptance.** The rule above from the report. The learned perception "beats its baseline" here if net v2 passes at least as many blocks as geometric and its lap 1 is no slower.

**Risks.** If the lap counter misses on the new layout, run the remaining blocks anyway (lap memory holds on a doubtful lap) and take P11 forward. If net v2 fails lap 1 where geometric passes, that is the result; P8 moves ahead of P6.

### P6. A learned value and memory proposals inside MPPI

**Goal and position.** Make the planner's terminal cost and part of its sampling come from the car's own laps, updated every lap. After P4, because a value that keeps updating needs a bound that stays honest (K3 to K6 froze Q because it did not).

**Design.**
- **Value.** `value_profile_mode: update` again (Q = best time-to-go over the stored laps), but over the last `value_laps` stored laps only, and as Q(s, v): time-to-go interpolated between the stored laps bracketing the rollout's end speed, with an extra cost for ending faster than any stored lap was at that station (the LMPC terminal-set idea reduced to station and speed) [Rosolia and Borrelli; `MPC-Berkeley/Racing-LMPC-ROS2` keeps 3 laps, S-agent].
- **Memory proposals.** `build_samples` (`mppi.cpp:377-433`) gains structured samples taken from the best stored lap: its recorded command sequence starting at the current station, and two speed-scaled copies (0.9x, 1.1x clipped to the bound). The lap recorder already stores `cmd_speed_mps` and `cmd_steering_rad` per sample (`lap_record.py`). This is the car's own experience, not a demonstration, so it does not touch the behaviour-cloning ban; I flag it for the owner anyway (section 8).
- **Noise.** If steering sign changes are still above 10 per second after P1, add the LP-MPPI low-pass on the noise table (one-time filter of the frozen table, zero runtime cost).

**Files.** Touch `station_set.py` (Q(s, v), `value_laps`), `LapGuidance.msg` (append `v_lap_mps[]` and a compact command memory: `u_speed_mps[]`, `u_steering_rad[]` on the same stations), `lap_profile.cpp/.hpp`, `mppi.cpp/.hpp` (`kStructuredSamples` grows by 3; terminal term), `pnp.launch.py` (NEW variant `K8` = K7 + value update + memory proposals), runner, report (share of ticks where a memory sample was the best sample; value age in laps).

**Target numbers.**

| Item | Value | Basis |
|---|---|---|
| `value_laps` | 3 | sourced: Racing-LMPC-ROS2 `max_lap_stored: 3` as read by the sub-agent |
| Memory samples | 3 of 1024 | estimated |
| Median of laps 8 to 12 against K7 | at least 2 percent better, both directions | estimated |
| TTC warnings | no more than K7 | requirement |

**Sim acceptance.** `./.github/scripts/ros_build_test.sh` (new L1 tests: Q(s, v) monotone in s; a memory sample reproduces the stored lap's speeds within 0.05 m/s in a rollout), `./.github/scripts/l5_pnp_laps_test.sh`, smoke battery with `--dv1-variant K8` NEW including `event_delay_m`. B12 failed as "unsafe in sim" with an updating value; the gate here is the same three S2 items B12 failed, re-run for K8, plus 0 contacts.

**Car acceptance.** Scorecard S with A = K8, A' = K7, B = lean. Report: value age 1 lap; memory sample best on some ticks; no new safety events.

**Risks.** The value pulls the car into the TTC band (the K3 failure). Mitigation in order: the K6 barrier stays; the end-speed extra cost; `lap_value_gain` 0.5. If it still warns, ship memory proposals alone and leave Q frozen; that still makes part of C learned.

### P7. Online dynamics adaptation (doc 13 D v2) and model sizing

**Goal and position.** Turn on adaptation that is closed-form, bounded and measured, and settle the model size on the measured budget. After P5 so that layout 2 bags are the held-out set.

**Design.**
- **Between laps:** recursive least squares on the residual's last layer (the 8 hidden activations are the features; 2 x 9 weights) with forgetting, from that lap's speed channel only (yaw is not observable without an IMU, as `speed_adaptation.hpp` already says). The update is clamped to a box around the bundle's weights and falls back to the bundle when the lap was not clean. This is the Fröhlich / ALPaCA pattern [S-agent] and doc 13's wording.
- **Within a lap:** the existing `speed_adaptation` (bias and gain RLS, `speed_adaptation.hpp`), switched on, as the fast loop.
- **Uncertainty:** train a 3-member ensemble of the 8-wide residual offline (different seeds, same recipe); the planner adds `w_model_unc * variance` to the stage cost and the D margin 3 uses it [Kalaria et al., arXiv 2410.06565, S-agent]. Only if the P3 table shows the ensemble at 512 fits.
- **Training recipe additions:** left-right mirroring and the steering-delay shift used by ForzaETH On-Track-SysID [S-agent], if `training/racer_pnp_dynamics` does not already do them (**unverified**, check first).

**Files.** Touch `dynamics_model.cpp/.hpp` (last-layer override with bounds; ensemble forward), `speed_adaptation.cpp`, `planner.cpp`, `mppi_planner_node.cpp` (`dynamics_adaptation` modes `off | speed | last_layer`), `training/racer_pnp_dynamics/` (ensemble export, RLS reference implementation and its test against the C++), `pnp.launch.py`, report (adaptation state per lap; one-step innovation before and after).

**Target numbers.**

| Item | Value | Basis |
|---|---|---|
| RLS forgetting | 0.98 per window | sourced: existing `SpeedAdaptationParams` default |
| Weight box | 20 percent of each weight's magnitude or 0.05 absolute | estimated |
| 1 s speed prediction error on layout 2 bags, adapted against frozen | at least 10 percent lower | estimated |
| Perturbation test | with 200 g added over the rear axle, innovation returns to within 20 percent of baseline inside 3 laps | estimated |
| Solve p99 with the chosen model | under 10 ms on the car | requirement |

**Sim acceptance.** `./.github/scripts/ros_build_test.sh`, `./.github/scripts/run_python_tests.sh` for the dynamics package; C++ against Python RLS equality to 1e-9; smoke battery with `--dynamics-adaptation` set to the new mode and a plant whose speed gain is scaled by 0.9 (existing plant options or NEW `--plant-speed-gain`): lap time recovers to within 2 percent of the unscaled plant by lap 6.

**Car acceptance.** Scorecard S with A = adaptation on, A' = off. Then the payload test (the weight is something already in the room; no purchase). Report: innovation by lap, weight drift inside the box, no refusal. The learned dynamics "beats its baseline" when A beats B (`lean`, physics) on median lap in both directions on two layouts.

**Risks.** Adaptation chases noise: the box and the clean-lap gate bound it; if the innovation does not fall, leave last-layer adaptation off and keep the speed bias loop. The deploy contract: an adapted last layer is a runtime override inside a declared box, logged every lap; the bundle hash and the refuse-on-mismatch rule are unchanged (owner decision 4 in section 8).

### P8. Calibrated perception confidence

**Goal and position.** Replace the hand-set confidence ramps with a number learned from data, checked across directions and layouts. After P5 and P7 because it needs layout 2 labels.

**Design.** Offline: from self-labelled scans, fit a monotone map from the net's own outputs (per-point sigma, valid count, boundary residual, intrusion) to the probability that the centreline error within the planner's horizon is under 0.10 m (isotonic regression or a 4-input logistic; Kuleshov et al. calibrated regression, arXiv 1807.00263 [S-snippet]). Ship it as a small table in the perception bundle. Runtime: confidence = min(learned confidence, the existing ramps); the ramps stay as the floor and the fallback, and the `rise` limiter stays. Evaluation split by direction and by layout, never by frame.

**Files.** Touch `training/racer_pnp_perception/` (calibration fit, reliability table, split by direction and layout), `ros_ws/src/racer_track_perception/src/racer_track_perception/bundle.py`, `core.py`, `status.py` (publish the learned confidence), `ros_ws/src/racer_pnp_msgs/msg/LocalTrack.msg` (append `confidence`), `planner_logic.cpp` (`:48-56`, `:190-209`: take the minimum; NEW binding `CONFIDENCE_BINDING_LEARNED`), report (confidence by station, reliability diagram from the session's labels when available).

**Target numbers.**

| Item | Value | Basis |
|---|---|---|
| Expected calibration error on held-out layout 2, each direction | under 0.05 | estimated |
| Confidence-under-1 ticks per lap, ccw, at stations 4.0 to 5.2 m | under 5, or explained by a real centreline error in the labels | estimated; today 11 to 40 |
| Lap 1 time on layout 2 | no slower than with the ramps | requirement |

**Sim acceptance.** `./.github/scripts/run_python_tests.sh` for perception (new tests: monotone map, round trip through the bundle, numpy against torch), `./.github/scripts/pnp_replay_test.sh`, `./.github/scripts/l5_pnp_test.sh`; replay `tools/pnp_replay.py` over the 2026-12-02 ccw bag: the dips at 4.0 to 5.2 m either vanish or coincide with label error over 0.10 m.

**Car acceptance.** Scorecard S on both layouts if the room allows, A = learned confidence, A' = ramps only. Report: binding `learned` on most dip ticks; no new contact.

**Risks.** Self-labels are wrong at corners (decision 38 says so). If the reliability diagram cannot be trusted there, calibrate on straights and arcs separately and keep the ramps in corners.

### P9. Speed above 1.3 m/s, by station

**Goal and position.** Let D find where this room allows more, with a model valid there. Late on purpose: section 4.5 says the ceiling is not the binding limit until P1 and P4 land. Needs owner decision 5.

**Files.** Create a dynamics bundle with validity 1.5 m/s from the existing recipe (check `car-data/pnp/exc-2026-11-16` 1.4 and 1.5 m/s runs first; add laps from P4 to P7 sessions near 1.3). Touch `pnp.launch.py` (`v_max_mps` argument only; the profile default stays 1.3 until the session passes).

**Target numbers.** `v_max` 1.45 for one session, then 1.6 [est]. TTC thresholds unchanged. Stop rule: back to 1.3 if any obstacle brake, or more than 2 TTC warnings in 12 laps, or the median does not improve by 2 percent.

**Sim acceptance.** Smoke battery with `--v-max-mps 1.45` and the new bundle; it shows only that nothing breaks.

**Car acceptance.** Scorecard S at 1.3 and 1.45. Report: bound by station shows which stations rose above 1.3 and which held, with the margin that held them.

**Risks.** A small room may give nothing. Then the learning evidence is the lap-time curve from a cold start on a new layout and the payload test from P7, which is what I would show in any case (section 8.4, answer 6).

### P10 (stretch). Learned cost weights by safe Bayesian optimisation

Three planner weights (`w_trust`, `t_headway_s`, `lambda`) tuned across 12-lap blocks with a lap-time constraint, following COAt-MPC (arXiv 2503.07127, 1:28 car) [S-agent] and ForzaETH's sector tuner. First in sim with the smoke battery as the objective, then on the car only if the sim finds a setting at least 3 percent better. Files: `tools/` only plus launch arguments. Not before P6.

### P11 (only if P5 shows a need). Lap signature

If the camera counter misses on layout 2: first a classical second vote from the LiDAR (a ring-key style range signature with circular-shift matching, after Scan Context [S-agent]), fused with the camera window. A learned embedding (a tiny CNN trained on the project's own bags with odometry-distance positives) only if both classical signals fail. Argued in section 8.

### Learned-gap roadmap in one table

| Gap (handover section 2) | Phase | From | To |
|---|---|---|---|
| D speed profile stuck | P1, P4 | best driven + 0.2, frozen | margin-driven capability map |
| C terminal cost | P6 | lap 1 time-to-go, frozen | Q(s, v) from the last 3 laps |
| C proposal distribution | P6 | AR(1) noise + 27 arcs | plus memory samples from the best lap |
| B online adaptation | P7 | off | speed RLS in-lap, last-layer RLS between laps |
| B size for the budget | P3, P7 | 8-wide, 512, one core | 8-wide at 1024 or 3-member ensemble at 512 |
| A confidence | P8 | hand ramps | calibrated, ramps as floor |
| D above 1.3 | P9 | ceiling | by-station rise |
| C cost weights | P10 | hand-tuned | safe BO, stretch |
| Lap counter | P11 | classical | classical + LiDAR vote; learned only on need |
| Safety | never | classical | classical |

---

## 6. Tuning and compute reference table (parameter, starting value, sourced or estimated)

| Parameter | Starting value | Basis |
|---|---|---|
| Planner rate, horizon | 50 Hz, 30 x 0.05 s | sourced: unchanged; LP-MPPI ran the same horizon on a real F1TENTH car [S-agent] |
| Samples | 512 (P1, P2), 1024 after P3 if bench p99 under 10 ms | 512 sourced (8.3 ms p50 on the car); 1024 estimated |
| `solve_threads` | 3 | estimated; measure 1 to 4 in P3 |
| `solve_halve_over_ms` / bench budget | 15 / 12 ms p99 | sourced: `mppi_planner_node.cpp:439-441`, `mppi_bench` default |
| On-car solve target | p50 under 8 ms, p99 under 10 ms | sourced: handover 4.4 rule (p99 about p50 + 1 ms) |
| Per-rollout cost | 8.1 / 13.3 / 25.2 microseconds (physics / 8-wide / 32-wide) | sourced: sweep, track +gate +lap at 512 |
| Bench mode | `chrt -f 40`, 20 ms period, 3000 solves, real sensors | sourced for RT class (`config/scheduling.yaml`); period new |
| Default dynamics bundle | dyn-v0.11-2026-12-01 with `fast_mlp`, float32 | sourced: session 4 drove it; profile still says v0.7p |
| `sigma_speed_mps`, `sigma_steering_rad`, `beta`, `lambda` | 0.15, 0.12, 0.8, 0.15 | sourced: `mppi.hpp`; unchanged |
| `w_trust` | 2500 | sourced: `mppi.hpp`; revisit only in P10 |
| `explore_dv_mps` (achieved mode, P1) | 0.2; 0.1 if TTC warnings exceed 2 per 12 laps | sourced default; fallback estimated |
| `MIN_COVERAGE` | 0.8, unchanged; the recorder split makes coverage 1.0 | sourced: `station_set.py:43` |
| Standing-start patch | first 0.5 m of station under half the end speed | estimated |
| D v2 `step_up` / `step_down` / hold band | 0.10 m/s / 0.15 m/s / 0.9 to 1.0 | estimated / estimated / sourced (Lambertini et al.) |
| `a_coast` for the backward pass | 1.0 m/s^2 | estimated; measure from coast-down in existing bags |
| Margin references | clearance 0.15 m; TTC `ttc_warning_s` (0.71 s); innovation 0.08 m/s; lateral 2.0 m/s^2 | clearance = `d_soft_base_m`, TTC and lateral sourced from code and `/safety/events`; innovation estimated |
| `value_laps` | 3 | sourced: Racing-LMPC-ROS2 config as read by the sub-agent |
| Memory samples | 3 structured samples | estimated |
| RLS forgetting / weight box | 0.98 / 20 percent | sourced (`speed_adaptation.hpp`) / estimated |
| Ensemble size | 3 x 8-wide at 512 samples | estimated cost 12.1 ms on 1 thread, 4.8 ms on 3 |
| Lap counter window | closes 1.25, floor 0.70, fall 0.15 | sourced: `lap_counter.py`; unchanged, its latency is made harmless in P1 |
| Lap 1 cap, ceiling | 0.9 m/s, 1.3 m/s (1.45 in P9) | sourced: profile; P9 estimated |
| Guidance rate | 10 Hz | sourced: measured |
| LiDAR / perception | 10 Hz; 13 ms p50, 39 to 66 ms p99, 136 to 182 ms max | sourced: bag |
| Track age on driving ticks | p50 0.17 s, p99 0.23 s | sourced: bag |
| Scorecard block | 12 laps, A B B A, both directions | estimated |
| Safety cycle period target | p99 under 22 ms | estimated; today 27.7 ms |

---

## 7. What to remove or simplify

1. **The silent "not stored" path.** After P1 a clean lap that is not stored is a WARN and a report failure.
2. **`dv1_variant` K1 to K5 and `registered`.** Keep K6 (baseline), then K7, K8. Delete the others from `pnp.launch.py:584-652` and the app drop-down once K7 has driven. Seven variants that differ by one switch each are how a frozen Q went unnoticed.
3. **`value_profile_mode: freeze_after_first_clean_lap`** after P6 passes on the car.
4. **The min filter** (`station_set.py:77-83`, `:296-298`) after P4: the backward pass and station uncertainty do its job.
5. **`reset_on_change` length resets and `bound_hold_after_doubtful`**: re-examine after P4; with a local back-off they may only add states. Do not delete before layout 2.
6. **The default synthetic-load mode of `jetson_load_bench.sh`**: becomes `--stress`, off by default.
7. **The dynamics bundle zoo** (`training/pnp_models/dyn-v0.2` to `v0.9`, 20 directories): keep v0.1 (baseline), v0.7p (previous default), v0.11 and successors; move the rest to an archive folder in `car-data`. Same for `trackperc` candidates v3 to v8, which never drove.
8. **The LiDAR lap sources** (`gate.py`, 1,576 lines, `scan_match.py`, the shadow lap node): CLAUDE.md says the LiDAR lap gate is stopped. Delete after P5 passes with the camera on two layouts, unless P11 wants the scan signature (it would be new, smaller code).
9. **Recovery (`recovery.cpp`)**: off in both profiles since P3 with no regret in 40 laps. Leave the code, remove it from the app.
10. **Untracked `evaluation/prereg/pnp-v0.6-*.yaml`**: either commit them as historical or delete them; they describe plans that decisions 44 and 45 replaced.
11. **The "2 Hz" comment in `LapGuidance.msg`** and the profile comment that still describes dyn-v0.7p as the default.
12. **Per-phase preregistration**: stays replaced by Scorecard S (decision 44). One registered run is worth its cost, see section 8.4, answer 7.

---

## 8. Open questions, unverified assumptions, and any part you argue should stay classical

### 8.1 Decisions the owner must make

1. **Default dynamics bundle.** Promote dyn-v0.11 to `car-data/pnp/models` and make it the `prototype` default, although its own rule said INSUFFICIENT by 3 windows and 0.03 on the solve ratio? My recommendation: yes; it is what drove 40 clean laps, and v0.7p does not fit one core.
2. **`racer_safety` timing.** The safety cycle period has a p99 of 27.7 ms and the planner / safety phases cross on 14 to 19 percent of cycles. Do you want a brief on it (decision 26 already asks for one), or planner-side phase alignment only? My recommendation: measure in P2 first; planner side only.
3. **Memory proposals** (P6): replaying the car's own best-lap commands as MPPI samples. I read the behaviour-cloning ban as being about demonstrations from a human or another controller. Confirm.
4. **Last-layer adaptation and the deploy contract** (P7): an override inside a declared box, logged, with the bundle hash unchanged. Accept, or must an adapted model be a new bundle?
5. **Above 1.3 m/s** (P9): allowed at 1.45 for one session with the stop rule?
6. **CUDA** (not TensorRT) for MPPI: in or out of scope? My recommendation: out for now; revisit only if P3 gives under 1.5x.
7. **Core pinning** needs `taskset` or cpusets from the launch files, and possibly `isolcpus` on the kernel command line of the car. The first is launch-level; the second is a system change on the car. Accept the first now, the second only if P2 shows preemption outliers.
8. **Second layout** (P5): can the room be rearranged with one blind bend and one narrower section?

### 8.2 Unverified assumptions

- That the click is the regenerative braking at the bound dip (4.6). No audio. P1 tests it for free: if ccw braking episodes fall to 0.3 per lap and the owner still hears it, look at steering next.
- That three threads give 2.5x. No source reports a multi-threaded MPPI timing on an ARM CPU [S-agent sweep found none].
- That `rt_sched` was on during the 2026-12-02 drives: the report says host facts were not recorded.
- That the ccw confidence dips will shrink once the dip is gone (4.4).
- That K6 remains free of TTC warnings once the bound moves every lap (P1 risk).
- That ccw lap 3 was rejected for coverage (my estimate was 0.803, just above the line).
- The direction mix of net v2's training and held-out bags.
- That the 1.4 and 1.5 m/s excitation bags of 2026-11-16 exist and are usable.
- That the camera preview is really off during a run (4.1).
- The sim commands in section 5 were not run.
- External numbers tagged [S-agent] were read by a sub-agent, not by me; the two 2026 speed-progression papers I opened only at abstract level.

### 8.3 Parts I argue should stay classical

**Safety (node, TTC, watchdog, mux).** Required by CLAUDE.md invariant 1 and by the owner. No argument needed.

**The physics base of the dynamics.** Keep the single-track base with a learned residual, not a fully learned model.
- Evidence: Xue et al. report a fully regressed model failing 5 of 10 hardware trials against 1 of 10 for a nominal model plus learned error [S-agent]. Dikici et al. (the F1TENTH system closest to ours) use the same 4-8-8-2 residual on physics and refit physics from it [S-agent]. Spielberg et al. report a learned vehicle model doing poorly outside the conditions it saw [S-snippet].
- Own data: the residual on physics is 0.60 x the physics error offline; nothing suggests the base is the limit.
- It costs 8 of the 13 microseconds per rollout, but most of that is the cost terms (clearance, projection), not the physics.

**The camera lap counter, for now.** 40 of 40 crossings, 0 missed, lowest peak 0.876 on 2026-12-02. Its one real fault (latency) is an interface problem that P1 fixes downstream. The learned alternatives found (MixVPR, CosPlace) are ResNet-class models [S-agent]: too heavy for a spare core at frame rate and unnecessary for one room. No published method for lap counting without localisation was found. A learned signature is on the roadmap only behind a measured failure on layout 2 (P11). This is the one place I recommend against learning by default.

**MPPI's collision check and the K6 barrier.** These are constraints, not the driver. Learned parts go into the value, the proposals and the weights (P6, P10).

### 8.4 Answers to the handover's questions, in one line each

1. Order: D (P1, P4), compute (P2, P3), layout 2 (P5), C (P6), B (P7), A confidence (P8), speed (P9).
2. Threads first, three of them, bit-identical; SIMD across samples only if a profile after P3 shows the MLP dominating; 1024 samples with the 8-wide model, or a 3-member ensemble at 512.
3. A margin-driven capability map with increase / hold / reduce and a backward pass (P4), then an updating Q(s, v) with a terminal-set cost (P6).
4. Now: D bound, C value and proposals. Later: B adaptation, A confidence. Stretch: cost weights. Only on need: lap counter. Never: safety.
5. P5, with the rule written before the session; both directions are part of every scorecard from P1.
6. Not until P1 and P4 land; then by station (P9). What shows learning best otherwise: the cold-start lap-time curve on a new layout against `lean`, and the payload adaptation test.
7. Scorecard S every session; one registered evaluation in total, for the headline claim (unseen layout, both directions, prototype against lean and gap follow), run once after P6. Everything else is development data.

---

## 9. Sources: literature reviews and papers

Format: source, what it says, then my inference. Verification level in brackets.

**Surveys and reviews**

| # | Source | What it says | Inference for us |
|---|---|---|---|
| L1 | Betz et al., "Autonomous Vehicles on the Edge: A Survey on Autonomous Vehicle Racing", IEEE OJ-ITS 2022, https://arxiv.org/abs/2202.07008 [S-snippet] | Survey of perception, planning, control and learning for racecars across scales. | Index for the families below. |
| L2 | Evans et al., "Unifying F1TENTH Autonomous Racing: Survey, Methods and Benchmarks", https://arxiv.org/abs/2402.18558 [S-agent] | Simulator benchmark; ranking is optimisation-and-tracking, MPCC, follow-the-gap, end-to-end RL; lists mapless solutions as open. | A mapless learned stack between gap follow and the mapped tracker is the expected position; that is our headline comparison. |
| L3 | Honda, "Model Predictive Control via Probabilistic Inference: A Tutorial and Survey", https://arxiv.org/abs/2511.08019 [S-agent] | Organises MPPI variants by prior, constraints, dimensionality and computation. | The map for P6 choices. |
| L4 | Hewing et al., "Learning-Based Model Predictive Control: Toward Safe Learning in Control", Annual Review 2020, DOI 10.1146/annurev-control-090419-075625 [S-snippet] | Survey of learning in MPC. | Background for P6, P7. |
| L5 | Brunke et al., "Safe Learning in Robotics", https://arxiv.org/abs/2108.06266 [S-snippet] | Survey from learning-based control to safe RL. | Background for P4 exploration. |
| L6 | Baumann et al., "ForzaETH Race Stack", J. Field Robotics, https://arxiv.org/abs/2403.11784 [S-agent] | Full F1TENTH stack on a NUC; per-sector speed scalers; Bayesian optimisation of scalers in 30 laps reaching 6.35 s against 6.31 s hand-tuned. Real F1TENTH car. | Sector scaling is the hand-tuned form of our bound; BO of a few knobs is P10. |

**MPPI and sampling MPC**

| # | Source | What it says | Inference |
|---|---|---|---|
| M1 | Williams et al., "Information Theoretic MPC for Model-Based Reinforcement Learning", ICRA 2017, https://arxiv.org/abs/1707.02342 [S-agent] | AutoRally 1/5 car; NN dynamics with two hidden layers of 32; 1200 samples at 40 Hz on a GPU. | Our residual is smaller than the canonical MPPI model. |
| M2 | Kicki, "LP-MPPI: Low-Pass Filtering for Efficient MPPI", https://arxiv.org/abs/2503.11717 [S-me abstract; S-agent details] | Low-pass filtered perturbations; real F1TENTH racing; sub-agent read horizon 30 x 0.05 s, 10 and 50 samples on one core. | Same horizon as ours; noise shaping before sample count (P6). |
| M3 | Kim et al., "Smooth MPPI without Smoothing", https://arxiv.org/abs/2112.09988 [S-snippet] | Samples action derivatives with an action-rate cost. | Alternative to M2 if chatter remains. |
| M4 | Vlahov et al., "Low Frequency Sampling in MPPI", https://arxiv.org/abs/2404.03094 [S-snippet] | Coloured noise sampling. | Same family as M2. |
| M5 | Yin et al., "Shield-MPPI", https://arxiv.org/abs/2302.11719 [S-agent] | Control-barrier penalty in the rollout cost; AutoRally with 20 samples on a CPU. | Our K6 barrier plays this role; no change planned. |
| M6 | Trevisan and Alonso-Mora, "Biased-MPPI", https://arxiv.org/abs/2401.09241 [S-snippet] | Ancillary controller sequences added to the samples. | Basis for memory proposals (P6). Real-car use not confirmed. |
| M7 | Honda et al., "Stein Variational Guided MPPI", ICRA 2024, https://arxiv.org/abs/2309.11040 [S-agent] | OpenMP on a CPU; thousands of samples; 1/10 car. | Multi-threaded CPU MPPI on our scale exists (x86, not ARM). |
| M8 | Vlahov et al., "MPPI-Generic", https://arxiv.org/abs/2409.07563 [S-me abstract; S-agent table] | CUDA library; sub-agent read Orin Nano timings: 0.73 ms at 512 samples (GPU) against about 10 ms for Nav2 on the CPU, simple model. | Our CPU number is competitive; GPU is an owner question. |
| M9 | Gandhi et al., "Robust MPPI", https://arxiv.org/abs/2102.09027 [S-snippet] | Tube-style MPPI on AutoRally. | Needs a second tracking controller; not planned. |

**Learned value and proposals**

| # | Source | What it says | Inference |
|---|---|---|---|
| V1 | Rosolia and Borrelli, "Learning How to Autonomously Race a Car", https://arxiv.org/abs/1901.08184 [S-me abstract; S-agent details] | LMPC on BARC 1/10; stored laps give the terminal set and cost. | The real-small-car evidence for P6. |
| V2 | Rosolia and Borrelli, "Learning MPC for Iterative Tasks", https://arxiv.org/abs/1609.01387 [S-snippet] | Sampled safe set; non-increasing iteration cost under assumptions. | Our station-and-speed set does not inherit the proof. |
| V3 | Hansen et al., "TD-MPC2", https://arxiv.org/abs/2310.16828 [S-snippet] | MPPI with a learned terminal value and policy-prior samples; simulation tasks. | Template only; no real small car found. |
| V4 | Lowrey et al., "Plan Online, Learn Offline", https://arxiv.org/abs/1811.01848 [S-snippet] | Short-horizon optimisation plus a learned value. | Same. |
| V5 | Power and Berenson (FlowMPPI), https://arxiv.org/abs/2205.04667; Sacks and Boots, https://arxiv.org/abs/2212.02587 [S-snippet] | Learned sampling distributions; simulation. | Too heavy for one core; not planned. |

No learned-value or learned-sampler MPPI was found on a real small car. The claim that P6 will work on ours rests on LMPC (V1) plus our own sim, not on those.

**Learned dynamics and adaptation**

| # | Source | What it says | Inference |
|---|---|---|---|
| D1 | Dikici et al., "Learning-Based On-Track System Identification for Scaled Autonomous Racing in Under a Minute", https://arxiv.org/abs/2411.17508 [S-agent] | 4-8-8-2 residual on a single-track model from 30 s of driving; mirroring; real F1TENTH car. | Our B, almost exactly. Mirroring and delay shift for P7. |
| D2 | Xue et al., "Learning MPC with Error Dynamics Regression", https://arxiv.org/abs/2309.10716 [S-agent] | Nominal model plus locally weighted error regression; BARC and a full-size car. | Keep the physics base; shrink the correction where data is sparse. |
| D3 | Fröhlich et al., "Contextual Tuning of MPC for Autonomous Racing", https://arxiv.org/abs/2110.02710 [S-agent] | Bayesian linear regression residual refit every two laps; 1:28 car. | Closed-form adaptation (P7). |
| D4 | Harrison et al., "ALPaCA", https://arxiv.org/abs/1807.08912 [S-snippet] | Bayesian last-layer regression on learned features. | Last-layer RLS. |
| D5 | Kalaria et al., "Agile Mobility with Rapid Online Adaptation via Meta-learning and Uncertainty-aware MPPI", https://arxiv.org/abs/2410.06565 [S-agent] | Ensemble variance added to the MPPI cost; real RC car. | Ensemble cost term (P7). |
| D6 | Kabzan et al., "Learning-Based MPC for Autonomous Racing", https://arxiv.org/abs/1705.10702 [S-snippet] | GP residual on a full-size Formula Student car. | Residual-on-physics at full scale. |
| D7 | Chrosniak et al., "Deep Dynamics", https://arxiv.org/abs/2312.04374 [S-snippet] | Network outputs bounded physical coefficients. | Alternative residual form; not planned. |
| D8 | Spielberg et al., Science Robotics 2019, DOI 10.1126/scirobotics.aaw1975 [S-snippet] | Learned vehicle model on a full-size car; poor outside experience. | Argument for the physics base. |

**Speed-profile learning and safe exploration**

| # | Source | What it says | Inference |
|---|---|---|---|
| E1 | Lambertini et al., "Mission Performance", https://arxiv.org/abs/2609.12292 [S-me abstract; S-agent details] | Per-sector levels reduced, held or increased from monitored metrics; full-scale car. | The update rule of P4. |
| E2 | Bergerhoff et al., https://arxiv.org/abs/2606.10733 [S-me abstract] | Continuous scaling map from stability; Formula Student car; 35 percent over ten laps. | Margin-driven, continuous along the track. |
| E3 | Wischnewski et al., "A Model-Free Algorithm to Safely Approach the Handling Limit of an Autonomous Racecar", DOI 10.1109/ICCVE45908.2019.8965218 [S-agent, abstract only] | Online scale factor on acceleration limits; full-size car. | Same family; step sizes not verified. |
| E4 | Gassol Puigjaner et al., "COAt-MPC", https://arxiv.org/abs/2503.07127 [S-agent] | Safe BO of MPC parameters with a lap-time constraint; 1:28 car. | P10. |
| E5 | Kapania and Gerdes, "Path Tracking ... via Iterative Learning Control", https://arxiv.org/abs/1902.00611 [S-snippet] | ILC for repeatable tracking error on a full-size car. | A possible later use of lap memory for steering feed-forward. |
| E6 | Stachowicz et al., "FastRLAP", https://arxiv.org/abs/2304.09831 [S-agent] | RL on a 1/10 car in under 20 minutes; needs a demonstration lap and off-board training. | Conflicts with our constraints; not planned. |
| E7 | Hildisch et al., "Drive Fast, Learn Faster: On-Board RL for High Performance Autonomous Racing", https://arxiv.org/abs/2505.07321 [S-agent, abstract] | Residual RL trained on an F1TENTH car; up to 11.5 percent lap time in 20 minutes. | Gradient training on board is outside doc 13; watch, do not plan. |

**Perception, calibration, lap detection**

| # | Source | What it says | Inference |
|---|---|---|---|
| P1s | Evans et al., "High-performance Racing on Unmapped Tracks using Local Maps", https://arxiv.org/abs/2401.17732 [S-agent] | Geometric local map from one scan; simulation; within 3.3 percent of a global planner. | The classical counterpart of net A; our geometric backend is the same idea. |
| P2s | Zarrar et al., "TinyLidarNet", https://arxiv.org/abs/2410.07447 [S-agent] | 1D CNN on scans by behaviour cloning; real F1TENTH. | Method banned; supports a 1D CNN for scan input. |
| P3s | Kuleshov et al., "Accurate Uncertainties for Deep Learning Using Calibrated Regression", https://arxiv.org/abs/1807.00263 [S-snippet] | Post-hoc recalibration of regression intervals. | P8. |
| P4s | Lindemann et al., "Safe Planning in Dynamic Environments using Conformal Prediction", https://arxiv.org/abs/2210.10254 [S-snippet] | Distribution-free prediction regions used in MPC. | Alternative for P8 margins. |
| P5s | Kim and Kim, "Scan Context", IROS 2018, https://ieeexplore.ieee.org/document/8593953 [S-snippet] | Polar descriptor for 3D LiDAR place recognition. | A 2D ring signature is my inference, untested in what was found (P11). |
| P6s | Milford and Wyeth, "SeqSLAM", DOI 10.1109/ICRA.2012.6224623 [S-snippet] | Sequence matching for place recognition. | The P5 window is already a sequence rule. |

No paper was found on lap counting without localisation, and none on a learned 2D-LiDAR-to-centreline net other than end-to-end control nets.

**Real time and evaluation**

| # | Source | What it says | Inference |
|---|---|---|---|
| R1 | Linux `sched-rt-group` documentation, https://www.kernel.org/doc/Documentation/scheduler/sched-rt-group.rst [S-snippet] | Default RT runtime 950000 of 1000000 microseconds. | Explains the 50 ms bench maxima; never spin a FIFO pool. |
| R2 | ROS 2 real-time tutorial, https://docs.ros.org/en/humble/Tutorials/Demos/Real-Time-Programming.html [S-snippet] | Avoid page faults and allocation in the loop; lock memory. | P3 pool: no allocation after construction. |
| R3 | Nav2 Discourse, "Nav2 speedups in MPPI and Smac Planner", https://discourse.openrobotics.org/t/nav2-speedups-in-mppi-smac-planner/41667 [S-agent] | Eigen rewrite 45 to 50 percent faster; a user report of 55 to 60 Hz on Jetson Orin with about half a core. | Batch-inner float layout is the SIMD route if needed. |
| R4 | Kress-Gazit et al., "Robot Learning as an Empirical Science", https://arxiv.org/abs/2409.09491 [S-agent] | Same-session interleaved comparisons, counts, drift checks. | Scorecard S. |
| R5 | Agarwal et al., https://arxiv.org/abs/2108.13264 [S-snippet] | Bootstrap intervals and robust aggregates. | Medians with bootstrap intervals over laps. |

---

## 10. Sources: GitHub repositories (table: link, what, learned parts, compute, real car, licence, what to adopt)

All rows were read by a research sub-agent through the GitHub API and raw files unless marked [S-me]. Licences are the GitHub licence field as the sub-agent reported it.

| Link | What | Learned parts | Compute | Real car | Licence | What to adopt (my inference) |
|---|---|---|---|---|---|---|
| https://github.com/ethz-asl/sampling_based_control [S-me: `mppi/src/core/solver.cpp`] | MPPI library | none | CPU thread pool; rollouts in contiguous chunks; one dynamics and cost object per thread | Panda manipulator | BSD-3 | The P3 pool pattern |
| https://github.com/kohonda/proj-svg_mppi | SVG-MPPI and baselines | none | OpenMP `parallel for` over samples, default 12 threads, 8000 x 15 | 1/10 F1TENTH | MIT | Per-thread state; the sub-agent flagged two unprotected shared accumulations, do not copy those |
| https://github.com/ros-navigation/navigation2/tree/main/nav2_mppi_controller | Nav2 MPPI | none | Eigen float32 arrays, batch as the inner dimension; single-threaded rollouts; noise on a separate thread; 1000 x 56 default | many robots | not asserted by GitHub (Apache-style headers) | The layout to copy if SIMD across samples is ever needed |
| https://github.com/MizuhoAOKI/mppi_swerve_drive_ros | MPPI for a swerve robot | none | OpenMP over 3000 x 30 at 20 Hz | simulation | MIT | Nothing new; confirms the pattern |
| https://github.com/ACDSLab/MPPI-Generic | CUDA MPPI library | none (hosts NN dynamics) | CUDA, no TensorRT dependency | AutoRally lineage | BSD-2 | GPU fallback, owner question |
| https://github.com/AutoRally/autorally | AutoRally stack | 6-32-32-4 tanh dynamics net | CUDA, 1920 rollouts x 100 steps at 50 Hz | AutoRally 1/5 | BSD header in sources | One-step then multi-step training recipe |
| https://github.com/UM-ARM-Lab/pytorch_mppi | PyTorch MPPI | optional | CPU or GPU | n/a | MIT | Offline prototyping of P6 terms |
| https://github.com/vaithak/f1tenth_shield_mppi | JAX Shield-MPPI | none | Python | F1TENTH (video) | none found | Nothing |
| https://github.com/F1Tenth-INI/f1tenth_development_gym | F1TENTH MPPI with NN predictors | dense predictors; an online-learning config that ships off | TensorFlow batch, 178 x 30 | yes | MIT | Evidence that small-buffer online updates were tried in an MPPI loop |
| https://github.com/ForzaETH/race_stack | Full mapped F1TENTH stack | tyre model via sysid | NUC CPU | yes | MIT | `sector_tuner` structure; lap analyser needs pose so not usable |
| https://github.com/ForzaETH/On-Track-SysID | On-track sysid | 4-8-8-2 residual MLP | CPU, seconds | yes | none found | Mirroring, steering delay shift, refit physics from the net (ideas only, no licence) |
| https://github.com/ETH-PBL/TC-Driver | Trajectory-conditioned RL | policy | sim training | F1TENTH zero-shot | Unlicense | Not planned |
| https://github.com/BDEvan5/f1tenth_benchmarks | F1TENTH benchmarks, local-map racing | none | Python | simulation | Apache-2.0 | `LocalMapGenerator.py` as a second auto-labeller for A |
| https://github.com/f1tenth/f1tenth_gym | Simulator | none | CPU | n/a | MIT | Already our sim base |
| https://github.com/f1tenth/f1tenth_racetracks | Track collection | none | n/a | n/a | GPL-3.0 | Extra sim layouts for P5 (data only; mind the licence) |
| https://github.com/TUMFTM/mod_vehicle_dynamics_control | TUM race controller | NLMS, RLS and quantile disturbance learners | Simulink / MATLAB | full-size race car | none found | The RLS and quantile-margin patterns for P7 and P4 (ideas only) |
| https://github.com/TUMFTM/trajectory_planning_helpers | Planning helpers | none | Python | used on TUM cars | LGPL-3.0 | `calc_vel_profile` forward-backward pass with a per-point limit: the reference for P4's backward pass |
| https://github.com/TUMFTM/velocity_optimization | Speed optimiser with variable friction | none | QP | TUM cars | LGPL-3.0 | Not needed at our scale |
| https://github.com/linklab-uva/deep-dynamics | Physics-informed dynamics net | large GRU + dense net | GPU training | IAC data offline | GPL-3.0 | Bounded-parameter head idea only |
| https://github.com/jainachin/bayesrace | GP residual + BO raceline | GP | CPU, not real time | simulation | MIT | Not planned |
| https://github.com/TomJZ/Online-KNODE-MPC | Online neural-ODE residual | residual nets | trains off the control thread, swaps in | quadrotor | GPL-3.0 | The train-aside, swap-in pattern for P7 |
| https://github.com/alexliniger/MPCC | MPCC | none | hpipm | ORCA lineage | Apache-2.0 | Out of scope (MPCC is stretch-only) |
| https://github.com/urosolia/RacingLMPC | Reference LMPC | local linear regression model | Python, cvxopt | simulation (BARC in papers) | none found | Safe-set bookkeeping: last 4 laps, points near the current station |
| https://github.com/MPC-Berkeley/Racing-LMPC-ROS2 | C++ LMPC | LMPC value and safe set | CasADi + IPOPT, `max_cpu_time` 0.085 s | parameter sets for BARC, go-kart, IAC car | LGPL-2.1 | `max_lap_stored: 3` and the terminal-set idea |
| https://github.com/befelix/SafeOpt | Safe Bayesian optimisation | GP | CPU | n/a | MIT | P10 |
| https://github.com/kylestach/fastrlap-release | FastRLAP | RL policy, pretrained encoder | Xavier NX inference, workstation training | 1/10 car | MIT | Not planned (needs prior data) |
| https://github.com/raphajaner/raceMOP | Mapless residual RL | policy | sim | no | GPL-3.0 | Not planned |
| https://github.com/gisbi-kim/scancontext | Scan Context | none | CPU | n/a | CC BY-NC-SA 4.0 | Ring-key idea and the exclusion window for P11 (idea only; non-commercial licence) |
| https://github.com/gmberton/CosPlace , https://github.com/amaralibey/MixVPR | Visual place recognition | ResNet backbones | GPU-class | n/a | MIT / none found | Too heavy; argument for keeping the counter classical |
| https://github.com/cactusdynamics/cactus-rt | RT app framework | none | `mlockall`, malloc tuning, FIFO cyclic thread | n/a | MPL-2.0 | The memory-locking calls for the planner process (check what the node already does) |
| https://github.com/ros-realtime/reference-system | Executor benchmark | none | n/a | n/a | Apache-2.0 | Method for P2 |

Not found by the sweep: any open Indy Autonomous Challenge stack other than TUM's, a UPenn JAX MPPI repo, Kapania-style ILC code, a camera lap counter for F1TENTH, any multi-threaded MPPI timing on an ARM CPU, and small-MLP inference numbers for Cortex-A78.

---

## 11. Sources: X findings (link, author, claim, backed by what, trust level)

**How this was reached, plainly.** I did not open x.com directly. The research sub-agent found that WebFetch on x.com returned HTTP 402, the nitter and xcancel mirrors were down or blocked, and web search with `site:x.com` returned nothing. It then found posts through a search engine's HTML results and read each post's text through a third-party mirror API (`api.fxtwitter.com`). So "confirmed" below means text read through that mirror, thread heads only, no replies. Coverage of the people the prompt names is thin: **no posts were found from Steve Macenski, Kyle Stachowicz, Ugo Rosolia, Francesco Borrelli, or any F1TENTH or Indy Autonomous Challenge team member on MPPI tuning, learned dynamics on small cars, or lap-over-lap learning.** Nothing below is load-bearing for the plan; every recommendation in sections 2 to 6 rests on papers, repos or our own bags.

| Link | Author | Claim (paraphrased) | Backed by | Trust |
|---|---|---|---|---|
| https://x.com/svlevine/status/1649089994584375303 | Sergey Levine | FastRLAP learns image-based racing on a small car in well under an hour using RLPD and offline pretraining | arXiv 2304.09831, project site | High; method needs prior data, so not applicable |
| https://x.com/GuanyaShi/status/1839017343021944859 | Guanya Shi | DIAL-MPC: training-free sampling MPC with annealing, 50 Hz legged control | project page, open source | High; legged robots, adjacent |
| https://x.com/HaoruXue/status/1839011782603714775 | Haoru Xue | Thread head for DIAL-MPC | same | High; adjacent |
| https://x.com/HaoruXue/status/2075304665869439447 | Haoru Xue | Prefer methods that scale with compute; real-time MPPI for hard dynamics became feasible | opinion, quotes another post | Medium |
| https://x.com/kevin_zakka/status/2097893666019070357 | Kevin Zakka | Predictive-sampling MPC demo: roll out 1,024 sequences, keep the best | linked example code | High; toy system |
| https://x.com/davsca1/status/1808490739145302173 | Davide Scaramuzza | Summary of a thesis: RL beats optimal control in racing because it optimises the task objective directly; also policy search for MPC | thesis defence video, publications | High; drones, not cars |
| https://x.com/davsca1/status/1696938013421429111 | Davide Scaramuzza | Swift: RL in simulation plus real-world data beat human drone-racing champions | Nature paper | High; drones |
| https://x.com/zhuokaiz/status/2033061315707654255 | Zhuokai Zhao | Why TD-MPC2-style world models plan with CEM or MPPI instead of gradients | arXiv 2603.12231 | High; simulation |
| https://x.com/IshanShahh/status/2125061862412665130 | Ishan Shah | Study notes on TD-MPC2: Q ensemble, MPPI seeded partly from the policy prior, warm start | restates the paper | Medium |
| https://x.com/minoue4pr/status/2123306589465751601 | Masaki Inoue lab | "Laguerre-MPPI" preprint with a stability and sample-efficiency analysis | arXiv 2611.24106 (not opened) | Existence only |
| https://x.com/SystemsAndCtrl/status/2122727951057744008 | Systems and Control papers bot | Announces "Exploration as Feedback in Model Predictive Path Integral Control" | arXiv 2611.19252 (not opened) | Existence only |
| https://x.com/OWW/status/2040046459584643268 | Robotics papers bot | Announces "MPPI PID Control for Learning-Based Path Following" | arXiv 2603.29499 (not opened) | Existence only |
| https://x.com/mizuhoaoki1998/status/1956304040591249580 | Mizuho Aoki | Nullspace MPC on a swerve robot; the repo includes an MPPI baseline | GitHub repo | High; different robot |
| https://x.com/neel_mvss/status/2122054009016271293 | neel/m (hobbyist) | F1TENTH simulation with a randomised-MPC solver in CUDA and ROS 2 | repo, not reviewed | Low to medium; the only F1TENTH sampling-MPC post found |
| https://x.com/NVIDIARobotics/status/2092267694565249127 | NVIDIA Robotics | Announces a Jetson Orin Nano successor with twice the inference performance | vendor press release | Vendor claim; irrelevant under "no new hardware" |
| https://x.com/OpenRoboticsOrg/status/2026377501761843440 | Open Robotics | Zero-copy IPC and a callback-isolated executor offered as rclcpp replacements | linked project | High; not needed at our message rates |

Seen in search snippets only, not opened: posts by TheHumanoidHub (DIAL-MPC), ncklashansen (two unrelated announcements), IEEECDC2026 and GRASPlab (F1TENTH event notes). Not used.

**Practitioner sources that are not X**, and that did carry useful detail (also listed in sections 9 and 10): the Open Navigation blog post on MPPI for high-inertia vehicles (https://opennav.org/news/mppi-low-acceleration/), which traces acceleration chatter to clamped raw controls, an over-wide sampling std and an unconstrained first control; and the Nav2 Discourse threads on the Eigen rewrite (https://discourse.openrobotics.org/t/nav2-speedups-in-mppi-smac-planner/41667). Inference from the first: before blaming the model for any remaining click, check that our speed sampling std (0.15 m/s) against the per-tick reachable speed change (0.04 m/s at 2.0 m/s^2) is not doing the same thing; `beta` 0.8 and the weighted mean hide most of it today.
