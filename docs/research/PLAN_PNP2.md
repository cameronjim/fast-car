# PLAN_PNP2: the round 2 solution roadmap

Merged by Claude Opus 5.5 on 2026-12-02 from the two independent round 2 reports, [REPORT_PNP2_fable.md](REPORT_PNP2_fable.md) and [REPORT_PNP2_gpt-6.md](REPORT_PNP2_gpt-6.md). Repo state: `main` at `a21e599`. Every claim the plan rests on was checked against the code, the 2026-12-02 bags and the compute sweeps: see [VERIFY_PNP2.md](VERIFY_PNP2.md). GPT-6 wrote an earlier merge from its own report alone, before the Fable report existed. It is kept as `PLAN_PNP2_gpt-6_provisional.md` and `VERIFY_PNP2_gpt-6_provisional.md`. This file replaces it.

Owner direction (binding): **the driver is learned**. The full learned stack (`profile:=prototype`, `rt_sched:=on`) is the default in every phase. MPPI with 512 or more samples is the planner. A classical method is a baseline, a fallback or a teacher, never the answer.

---

## One-page roadmap

**The headline finding both reports reached independently.** Lap memory silently stopped learning on 2026-12-02: 3 laps stored clockwise and 2 counter-clockwise, out of 20 clean laps each. The cause is in how lap memory records laps (engine.py:519 against external_gate.py:604, station_set.py:109). The P5 camera event arrives 1.0 to 1.8 s after the line, the recorder is cut at arrival, and every later lap covers less than 80% of the lap, so it is rejected without a warning. Counter-clockwise also froze a 0.72 m/s slow spot near the start line, left from a rolling start. Both directions have lap time left at the current 1.3 m/s ceiling. P1 fixes this before anything else.

### Which layer becomes learned, or better learned, in which phase

| Phase | Layer | From | To | Car session |
|---|---|---|---|---|
| P0 | all | profile names dyn-v0.7p, RT unrecorded, app burns ~1.7 cores | defaults match what drove; host facts recorded | no (checked in P1's session) |
| P1 | D | learns 2 to 3 laps, then frozen | stores every clean lap, says what it stored | yes |
| P2 | (compute) | synthetic bench that does not match the car | duty-cycled RT bench with real sensors and the real K6 settings | stand only |
| P3 | C + B | one core | 3-thread bit-identical solve; headroom measured | yes |
| P4 | D | bound = best driven speed + 0.2 (can lock) | margin-driven speed capability map (K7) | yes |
| P5 | all | one room | layout 2, cold start, both directions (development) | yes |
| P6 | C | terminal value frozen after lap 1 | Q(s, v) updated every lap (K8), optional memory proposals | yes |
| P7 | B | learned residual never beaten against physics on the car; no adaptation | proven against dyn-v0.1, then online adaptation in a box | yes |
| P8 | A | hand-set confidence ramps | calibrated learned confidence | yes |
| P9 | C | hand terminal cost on lap 1 | learned first-lap terminal value | yes |
| P10 | lap event | camera cosine | learned place descriptor (shadow first, promote on a win) | yes |
| P11 | all | development numbers | frozen qualification on unseen layout 3, per-layer ablations | yes |
| P12 | D + B | 1.3 m/s ceiling | per-station rise above 1.3 (owner opt-in) | yes |
| S1, S2 | C | hand weights, hand proposals | safe BO of weights; learned proposal distribution | stretch |

Stays classical (argued in the comparison below): safety node, TTC, watchdog, RC mux; MPPI's collision check and the K6 gate barrier (constraints, not the driver); the physics base under the learned residual; time and distance plausibility checks on lap events.

### Compute budget per layer after the multi-core solve (P3)

Cores are trial placements until P2 measures them. "Measured" = 2026-12-02 bag or sweep. "Est." = to be replaced by P2/P3 numbers.

| Work | Core(s) | Rate | Budget | Basis |
|---|---|---|---|---|
| C: MPPI incl. B (dyn-v0.11 residual inside every rollout step) | 3, 4, 5 (caller + 2 workers, FIFO 40) | 50 Hz | on-car p50 ≤ 8 ms, p99 < 10 ms, 0 solves > 15 ms | 1 thread today: 8.3 / 9.3 ms p50/p99 at 512 (measured); 3 threads est. 2.3 to 2.5x |
| B's share of C | inside C | per rollout step | ~5.2 µs of ~13.3 µs per rollout (width 8) | sweep: 8.1 µs physics vs 13.3 µs width 8 per rollout (measured) |
| C: learned value lookup (P6, P9) | inside C | per solve | ≤ 0.5 ms | est. |
| A: net v2 + calibration head | 1 | 10 Hz | 13 ms p50 today (~13% of a core); head ≤ 0.3 ms extra | measured / est. |
| D: lap memory | 1 | 10 Hz guidance | ≤ 1 ms per publish; ≤ 5 ms at lap closure, off the command path | est. |
| Lap event: camera counter (+ descriptor in P10) | 2 | 28 to 30 fps | 8 to 9 ms/frame today (~25% of a core); descriptor ≤ 1 ms extra | measured (handover) / est. |
| Cameras: usb_cam, gscam + nvargus (CSI) | 2 (+ 0) | camera rate | ~50% + ~95% of a core | measured (handover top) |
| Safety node | floats, FIFO 50 | 50 Hz | microseconds | config/scheduling.yaml |
| OS, DDS, recorder, app agent | 0 | n/a | app agent + polkitd < 20% of a core after P0 (today ~170%) | est. / measured |

Spending order for the headroom P3 buys (each step only after a paired car win): (1) keep 512 and absorb the K6 barrier, the value lookups and jitter; (2) 1024 samples if the bench p99 holds with sensors **and** a paired drive is not worse; (3) a 3-member width-8 ensemble at 512 for model uncertainty (P7) if (2) bought nothing.

### Lap-time and robustness targets per phase

Today (2026-12-02, laps 5 to 20 median): **cw 4.85 s, ccw 5.73 s**. Best 4.73 / 5.63. First lap 6.44 / 5.97. Each phase has a **gate**, the minimum to keep the change, and a **goal**. All future lap times are estimates. Gates are judged on same-day paired blocks.

| Phase | cw gate / goal (median) | ccw gate / goal (median) | Robustness gate (every phase also needs: 0 contacts, 0 takeovers, 0 wheel locks, 0 in-motion watchdog, ≥ 512 samples on 100% of driving ticks, p99 < 12 ms) |
|---|---|---|---|
| P1 | ≤ 5.00 / ≤ 4.80 | ≤ 5.45 / within 5% of cw | 20/20 clean laps stored both ways; no bound under 0.9 m/s near the line; ccw braking ≤ 0.5 episodes/lap |
| P2 | no drive | no drive | bench p50 within 1 ms of the live solve after a fixed offset; 0 > 15 ms in 3000 |
| P3 | within 3% of P1 | within 3% of P1 | p99 < 10 ms on car; safety cycle p99 not worse |
| P4 | ≥ 3% better than K6 / ≤ 4.65 | ≥ 3% better than K6 / ≤ 4.90 | TTC warnings no more than K6; box test: dip local, recovered within 2 laps |
| P5 (layout 2) | lap 1 clean; laps 6-12 ≥ 10% faster than lap 1 / ≥ 15% | same | 12/12 stored; hand count = counter; net v2 passes ≥ as many blocks as geometric |
| P6 | ≥ 2% better than K7 | ≥ 2% better than K7 | TTC warnings no more than K7 |
| P7 | learned B ≥ 2% better than dyn-v0.1 | same | payload test: innovation back within 20% in ≤ 3 laps |
| P8 | first five laps no slower | first five laps no slower; ccw dip ticks < 5/lap or explained | held-out ECE < 0.05 each direction |
| P9 | lap 1 on layout 2 cold ≥ 3% faster than hand terminal | same | no first-lap contact |
| P10 | no pace change | no pace change | 0 false confirmations; misses ≤ cosine on hard replays |
| P11 (layout 3) | every promoted layer beats its baseline in the worst direction | same | frozen hashes; all stopped trials reported |
| P12 | ≥ 2% better where the cap binds | same | stop on any obstacle brake or > 2 TTC warnings in 12 laps |

---

## How every phase is run

**Contract.** One branch, one PR, at most one car session. Local green on macOS and in the Linux ros-dev image (CLAUDE.md, merge on local green). `racer_safety`, `racer_drivers`, firmware and `vehicle_params.yaml` untouched. SI units, generated vehicle constants, every run logged with rail voltage. No behaviour cloning, no purchases, no TensorRT, no ESC firmware, no MPCC. The halving safeguard stays. A run that falls below 512 samples fails qualification.

**Scorecard (every car session).** This merges Fable's Scorecard S with GPT-6's isolated-ablation rule.
- **Blocks.** A = the full learned stack with the phase's change. A' = the same stack with only that change turned off: the isolated baseline for the layer under test. Order A A' A' A, 12 laps per block, each direction. If time is short: A cw, A' cw, A' ccw, A ccw.
- **Lean canary.** One short `lean` block (6 laps, one direction, alternating cw and ccw across sessions). It catches drift across days. It is never evidence that one layer is better, because lean changes B and D together.
- **Report, per block:**
  - lap 1, sum of laps 1 to 5, median and best of laps 6 to 12;
  - laps stored against laps driven, event latency p50 and max, coverage per lap;
  - bound minus driven speed by 0.2 m station bin;
  - braking episodes per lap (motor current < -1 A);
  - confidence-under-1 ticks by station;
  - safety events by source, safety cycle p99;
  - unique-solve p50/p99/max, samples histogram;
  - hand count against counter, operator click marks.
- **Rules.** A change wins only if both directions agree. A faster best lap alone wins nothing. Failed starts are results.

**Sim smoke battery.** Run it inside the ros-dev container after `./.github/scripts/l5_pnp_test.sh` has built `/tmp/racer_l5_pnp_ws`, with the checkout at `/workspace` and `car-data/pnp` mounted read-only at `/pnp`. Every flag below exists in `track_family_runner.py` today; flags added by a phase are marked NEW. A later `--planner-params-json` replaces the earlier one, so repeat `sim_guidance_clock_skew_s` in it.

```bash
source /tmp/racer_l5_pnp_ws/install/setup.bash
smoke() {
  local label="$1"; shift
  for track in stadium rounded_rect; do
    for dir in ccw cw; do
      local -a rev=(); [[ "$dir" == cw ]] && rev=(--reverse)
      python3 tests/l5_reactive_bench/track_family_runner.py --track "$track" "${rev[@]}" \
        --driver pnp --pnp-profile prototype --pnp-models-dir /pnp/models \
        --dynamics-bundle /pnp/models/dyn-v0.11-2026-12-01 --dynamics-fast-mlp --dynamics-mlp-float32 \
        --plant-bundle config/pnp/fixtures/dyn-car-2026-11-12 --plant-mirror-reverse \
        --lap-source truth --sim-time --car params --seed 11 --duration 240 --stop-after-laps 22 --stall-s 30 \
        --planner-params-json '{"sim_guidance_clock_skew_s":0.05}' "$@" \
        --out "/tmp/${label}-${track}-${dir}.json" || return
    done
  done
}
```

Until P0 promotes the bundle, use `/pnp/models-candidate/dyn-v0.11-2026-12-01`.

**Bag report on the Mac:**

```bash
uv run --project tools --extra session python tools/pnp_session_report.py session --bag "$BAG" --rt-sched on
```

---

## Phases

### P0. Make the default honest

**Goal.** What launches by default must be what drove on 2026-12-02, and the report must be able to prove it. P0 comes first because it is small, and because a bare `profile:=prototype` launch today loads dyn-v0.7p (12.9 ms per solve), which only works because the app overrides it.

**Files.**
- Promote dyn-v0.11 from `car-data/pnp/models-candidate/` to `car-data/pnp/models/`.
- `ros_ws/src/racer_bringup/launch/pnp.launch.py:178`: set `PROFILES["prototype"]["dynamics_bundle"]` to dyn-v0.11. Fix the profile comments that still call dyn-v0.7p the default (lines 56, 74, 1304).
- `tests/l5_pnp/fixtures/prototype/`: update the fixture.
- The launch path and `tools/pnp_session/hostfacts.py`: write host facts at launch (the actual scheduling policy of the planner and safety threads, `sched_rt_runtime_us`, the CPU list). On 2026-12-02 the report printed "not recorded".
- `tools/racer_app/agent/`: cache the systemd queries at 1 Hz, so `racer-agent` and `polkitd` stop using about 1.7 cores.
- `ros_ws/src/racer_pnp_msgs/msg/LapGuidance.msg:1`: change the stale "2 Hz" comment to 10 Hz (comment only).

**Tuning.** No driving parameter changes.

**Sim acceptance.**
- `./.github/scripts/ros_build_test.sh`, `./.github/scripts/l5_pnp_test.sh` and `./.github/scripts/run_python_tests.sh` pass.
- `smoke p0` gives 22 laps and 0 contacts on all four runs.
- A launch test asserts the resolved prototype bundle is dyn-v0.11.

**Car acceptance.** Checked at the start of P1's session.
- The report prints real host facts: planner FIFO 40, safety FIFO 50.
- `top` shows `racer-agent` + `polkitd` under 20% of a core.

**Risk.** None for driving. If the host-facts capture needs root, record it from the app agent, which already runs privileged checks.

### P1. Make D store every clean lap, and make the tools show it

**Goal.** Restore lap-over-lap learning in both directions and make its state visible every lap. Both reports put this first. It is the largest lap-time lever found, and every later phase is judged through the numbers it adds.

**Design (merged).** Fable's split-at-the-crossing, with GPT-6's timestamp hygiene.
- Keep a bounded, time-ordered history of recorder rows (wheel travel, speed, commands, planner state, clearance, brake notes). Size it at 4 s, to cover the 2.5 s latency allowance plus jitter.
- When a confirmed event arrives, split at the crossing time `crossing.t_cross_s`, not at arrival:
  - rows at or before the crossing close lap k, on the old origin;
  - rows after it seed lap k+1, re-based on the new origin;
  - brake, unclean and clearance notes go with their rows.
- Deduplicate events by epoch and crossing index. Reject stale or ambiguous histories, with a reason.
- Fix the standing-start patch. Today it tests one sample against half the end speed (station_set.py:127-133), and a 0.43 m/s rolling start missed it by 0.01. Instead, test the first 0.5 m of station, and apply the patch to lap 1 whenever the lap began within a short window of the first DRIVING report.
- `add_lap` returns a reason (`stored`, `low_coverage`, `not_finite`, `stale`). The engine logs a WARN when a clean lap is not stored.
- Keep `MIN_COVERAGE` 0.8. After the split, coverage should be 1.0.

**Files.**
- `ros_ws/src/racer_laps/src/racer_laps/engine.py`: `_close_station_lap` at :517, plus the history.
- `lap_record.py`: `finish(..., t_split_s)` returns the carried rows (NEW argument).
- `station_set.py`: the reason return and the start patch.
- `external_gate.py`: expose the crossing wheel distance.
- `lap_memory_node.py`: status JSON gains `laps_stored`, `last_not_stored_reason`, `coverage_last`.
- `tests/l5_reactive_bench/truth_lap_source.py` and the runner: NEW fault `event_delay_m`, which publishes each crossing that much path later, stamped at the crossing.
- `tools/pnp_session/session_checks.py` and tests: the scorecard lines above, and a FAIL line when a clean lap is not stored.
- `ros_ws/src/racer_tools/racer_tools/pnp_monitor.py`: `stored n/m`.
- `tools/racer_app/`: an operator "mark" button that publishes a stamped marker topic, recorded in the bag. This gives the click synchronized ground truth (GPT-6). It is a new topic only; nothing in the safety path changes.

**Tuning (unchanged unless stated).**
- `explore_dv_mps` 0.2 (sourced: code).
- `min_filter_half_m` 0.4 (sourced).
- History 4 s (est.).
- Start patch: the first 0.5 m (est.).
- Fallback if TTC warnings exceed 2 in a 12-lap block: `explore_dv_mps` 0.1 for the rest of the session (est.).

**Sim acceptance.**
- `./.github/scripts/ros_build_test.sh`, `./.github/scripts/l5_pnp_laps_test.sh`, `./.github/scripts/run_python_tests.sh laps`.
- New unit tests:
  - an external event arriving 1.4 m and 2.5 s after the line is stored, with coverage 1.0 and lap k+1's first station under 0.1 m;
  - duplicate, out-of-order, doubtful and wraparound events;
  - a brake just after the true line goes to lap k+1;
  - a lap 1 beginning at 0.43 m/s with end speed 0.85 leaves no bound under 0.9 near the line;
  - a clean lap that is not stored raises the WARN.
- Battery: `smoke p1`, then `smoke p1delay --lap-truth-faults-json '{"event_delay_m": 1.4}'` (NEW key), then `smoke p1miss --lap-truth-faults-json '{"drop_truth_crossings":[4,7]}'`. `safe_set_laps` must be at least 20 by lap 21 on all no-drop runs.
- Replay on the Mac:
  - the new report on both 2026-12-02 bags prints "stored 3 of 20" and "stored 2 of 20", plus the frozen 0.72 m/s dip ccw;
  - a replay of the engine over the bags' odometry and events stores 20 of 20 each way (GPT-6 and Fable both reproduced this offline).

**Car acceptance.**
- Blocks: A = P1 build; A' = the 2026-12-02 build (`main` at `a21e599`); both on prototype K6, both directions.
- Watch: the monitor counts `stored` up every lap, and there is no slow patch at the start line ccw.
- Report: stored 20/20 in every A block; no bound under 0.9; braking episodes per lap ccw ≤ 0.5; operator marks against braking episodes and steering steps.
- Lap targets: the P1 row in the table above.

**Risks.**
- With storage working, the bound moves every lap, a regime K6 has only seen in sim. Watch TTC warnings and use the `explore_dv` fallback.
- If ccw stays more than 5% slower, the next suspect is perception at the approach to the line (P8). Record it and continue.
- If the click survives without braking episodes, the marks decide between steering ripple and latch phase. In that case, try a planner-side publish-phase alignment.

### P2. A load bench that measures what the car does

**Goal.** One stand command that predicts on-car solve time within 1 ms, under the real scheduler with real sensors. P3 and every later model-size choice is decided with it. Both reports require this.

**Design.**
- `mppi_bench.cpp`:
  - NEW `--period-ms 20`: absolute `clock_nanosleep` releases, so the bench is duty-cycled like the planner and not throttled by RT;
  - NEW `--k6`: build `MppiParams` from the same resolver the launch uses, so the gate barrier (`w_gate_barrier` 10, steps 4) is on. Today the bench's "track +gate +lap" scene leaves `w_gate_barrier` at 0 (mppi.hpp:107, mppi_bench.cpp:234);
  - NEW `--threads N`, `--pin`, `--report-json`;
  - report p50/p90/p99/max, counts over 12 and 15 ms, missed releases.
- `tools/jetson_load_bench.sh`. Its default becomes `chrt -f 40`, `--period-ms 20`, 3000 solves after warm-up, real sensors and recorder, no synthetic load. It refuses to run if a live planner is up. It records `top`, `sched_rt_runtime_us`, thermal state and model hashes. `--stress N` keeps the old busy threads as a labelled overload diagnostic. It runs once with USB only and once with USB + CSI, three repeats each.
- `tools/pnp_session/session_checks.py` gains new report lines:
  - unique-solve timestamps, so repeated status messages are not counted twice;
  - safety cycle period p99/max;
  - command age at the safety tick;
  - recorder drops.

**Tuning.**
- Bench pass: p99 < 12 ms and 0 solves over 15 ms in 3000 (sourced: existing budget).
- Bench against live: within 1.0 ms at p50 after a fixed offset (sourced: 6.8 against 8.3 ms today).
- Safety cycle p99 target: < 22 ms (est.; 27.7 ms today per Fable's report).

**Sim acceptance.**
- `./.github/scripts/ros_build_test.sh`.
- `ros2 run racer_planner mppi_bench --bundle /pnp/models/dyn-v0.11-2026-12-01 --samples 512 --solves 500 --period-ms 20 --k6 --fast-mlp --float32-mlp` exits 0 and prints the over-budget counts.
- A unit test checks the paced loop does not drift over 500 periods.

**Car acceptance (stand, no floor driving; can share P1's session).**
- `tools/jetson_load_bench.sh --bundle /workspace/data/pnp/models/dyn-v0.11-2026-12-01 --fast-mlp --float32-mlp` prints PASS, with no 50 ms throttling artefact.
- The same run with CSI on also passes.
- Write the table to `docs/notes/`.

**Risk.** If multi-millisecond outliers remain once the bench is duty-cycled, they are real preemption (IRQs, DDS threads). Record the core, try launch-level pinning (decision 9) and re-measure.

### P3. Multi-core MPPI solve with a measured budget

**Goal.** Split the rollout loop across threads with bit-identical output, measure it with P2, and only then decide what to spend the headroom on.

**Design (both reports agree).**
- A persistent worker pool owned by `MppiSolver`, waiting on a condition variable. No spinning, because a spinning FIFO pool hits RT throttling. No OpenMP, no per-cycle thread creation.
- The caller participates in the work.
- `build_samples` stays serial (same seed, same order).
- Workers fill `cost_[k]` and `hit_[k]` for fixed contiguous index ranges, over an immutable per-solve snapshot. `evaluate()` is already `const` (mppi.cpp:182).
- After the join, `hits`, `clean`, `j_min`, `best` and `scratch_` are reduced serially in index order (today mppi.cpp:489-505). The output is then identical for any thread count, so every golden test stays valid.
- Adaptation coefficients are snapshotted once per solve.
- Workers are created by the FIFO process and inherit its policy, which `rt_sched.py` checks per thread.
- Shutdown joins the workers before the field and model snapshots expire.

**Files.**
- `ros_ws/src/racer_planner/src/mppi.cpp`, `include/racer_planner/mppi.hpp`.
- New `src/worker_pool.cpp`, `include/racer_planner/worker_pool.hpp`, `test/test_worker_pool.cpp`.
- `mppi_planner_node.cpp`, `planner.cpp`: parameters `solve_threads` (default 1) and `solve_thread_cpus`.
- `pnp.launch.py`: prototype gets `solve_threads` 3 after the stand table.
- `config/scheduling.yaml` + `config/scheduling.py`: optional planner CPU list.
- A TSan test target via the existing `RACER_PLANNER_TSAN` option (racer_planner/CMakeLists.txt:20).
- After P3, inspect the ARM vectorization report and assembly. Try SIMD across samples only if profiling shows the MLP dominates.

**Tuning.**
- `solve_threads` 3 (est.).
- Speed-up gate ≥ 2.0x at 3 threads, expected 2.3 to 2.5x (est.; no published multi-threaded MPPI timing on an ARM CPU was found by either report).
- Samples:
  - 512 stays unless all three hold: bench p99 < 10 ms at 1024 with sensors and CSI, 100% of car ticks at 1024, and a paired drive no worse than 512 (decision 2);
  - 1536 only after 1024 passes;
  - never below 512.

**Sim acceptance.**
- `./.github/scripts/ros_build_test.sh` includes the pool tests, plus a test that `solve()` with 1, 2, 3 and 4 threads returns equal `SolveOutput` on 200 recorded inputs.
- The TSan target is clean.
- `./.github/scripts/l5_pnp_test.sh`.
- Run `smoke p3t1 --planner-params-json '{"sim_guidance_clock_skew_s":0.05,"solve_threads":1}'`, then the same with 3 (NEW parameter). Lap times must be identical within 0.5%.

**Car acceptance.**
- Stand first: the P2 bench at threads 1/2/3/4 × samples 512/1024/1536, width 8, with and without CSI, then width 32 at 512 (dyn-v0.7p) for the record.
- Then drive: A = 3 threads at the chosen sample count; A' = 1 thread at 512.
- Report: 100% of ticks at the chosen count, on-car p99 < 10 ms, safety cycle p99 unchanged or better.

**Risks.**
- If the speed-up is under 2x because cameras share cores: pin as in the budget table and re-measure.
- If safety jitter worsens with three FIFO 40 threads (it should not; safety runs at FIFO 50): drop to 2 workers.
- If the speed-up is under 1.5x: stay at 512 on one thread. Nothing later strictly needs 1024.

### P4. D v2: a margin-driven speed bound that cannot lock (K7)

**Goal.** Replace "largest driven speed + 0.2" with a per-station capability bound that rises when the evidence at a station is healthy, whether or not the car reached the bound, and backs off only locally. The current rule locks wherever the planner, not the bound, is the active limit. Fable's report §4.3 measured the effect: the bound grows 0.05 to 0.10 m/s per lap where it binds, not 0.2, and it stops for good where the shortfall exceeds 0.2.

**Adjudication.** Fable proposed a margin-driven increase, hold or reduce map with a coasting backward pass. GPT-6 proposed one +0.05 m/s probe per 0.4 m sector per lap, judged by paired passage times. **Pick Fable's design, with GPT-6's guards.**
- The single-probe design needs about 13 sectors × 8 steps, which is over 100 laps to cover a 5.4 m lap from 0.9 to 1.3. Fable's reaches the ceiling where it is safe in about 5 laps.
- Fable's design follows the two real-car speed-progression systems both reports found (Lambertini et al., A2RL; Bergerhoff et al., Formula Student), plus ForzaETH's sector scalers.
- GPT-6's guards make it safer: no step up across a doubtful closure, a TTC warning, low clearance or exhausted stopping distance; store the reason for every step; never train from rejected or uncertain laps.

**Design.**
- State per station: the bound `b(s)`. It starts after lap 1 at the lap 1 cap everywhere.
- After each stored lap, compute a margin score `g(s)` over a 0.5 m window. It is the largest of four normalised usages:
  - clearance: 0.15 m / min plan clearance;
  - TTC: `ttc_warning_s` / min predicted TTC;
  - speed innovation: mean |one-step speed prediction error| / 0.08 m/s;
  - lateral usage: |v · yaw rate| / a_lat_max.
- Update the bound:
  - `g < 0.9`: `b += step_up`;
  - `0.9 ≤ g ≤ 1.0`: hold;
  - `g > 1.0` or any caution event: `b -= step_down`, and halve `step_up` at that station for 3 laps.
- Backward pass: `b(s)^2 ≤ b(s+ds)^2 + 2·a_coast·ds`, so the planner never meets a step-down it must brake hard for. This replaces the min filter on the braking side, and it targets the braking-into-the-dip click.
- Limits: ceiling `v_max`, floor 0.40 m/s.
- `LapGuidance` is unchanged, so the planner is unchanged.
- The old rule stays selectable as `bound_mode: achieved` against NEW `margin`.

**Files.**
- `station_set.py`: bound state, update, backward pass, persistence format 2.
- `engine.py`: collect the margins.
- `lap_memory_node.py`.
- `pnp.launch.py`: NEW `dv1_variant` K7 = K6 + `bound_mode: margin`.
- `racer_pnp_msgs/msg/PlannerTiming.msg`: append `min_gate_ttc_s`, `speed_innovation_mps`.
- `mppi_planner_node.cpp`: fill them.
- The runner: `--dv1-variant K7` works through the existing flag.
- The report: margin score by station, steps up and down per lap.

**Tuning.**
- `step_up` 0.10 m/s per clean lap (est.).
- `step_down` 0.15 m/s over the 1.0 m before an event (est., PLAN_PNP P10).
- Hold band 0.9 to 1.0 (sourced: Lambertini et al.).
- `a_coast` 1.0 m/s² to start; replace it with the coast-down measured from `/odom/wheel` in existing bags before the car session (est.).
- Margin references: clearance 0.15 m (`d_soft_base_m`), TTC `ttc_warning_s` (0.71 s), lateral 2.0 m/s², innovation 0.08 m/s (est.).

**Sim acceptance.**
- `./.github/scripts/l5_pnp_laps_test.sh`, `./.github/scripts/run_python_tests.sh laps`.
- Unit tests:
  - a station where the car never reaches the bound still rises while its margins are healthy;
  - a brake lowers only its window and recovers after two clean passes;
  - the backward pass removes any step that needs more than `a_coast`.
- Battery: `smoke p4k7 --dv1-variant K7` and `smoke p4k6 --dv1-variant K6`, each also with `--lap-truth-faults-json '{"event_delay_m":1.4}'`.
  - K7 must give 22 laps, 0 contacts, TTC warnings no higher than K6, and a median of laps 8 to 22 at least 3% better than K6.

**Car acceptance.**
- Blocks: A = K7; A' = K6 (after P1). Isolated D baseline in sim only: D v0 through the same interface (NEW `d_profile_only_ablation`, GPT-6). The plain `--lap-memory v0` switch also drops the K6 planner settings, so it is not isolated.
- Then the box test: step a box toward the track edge on lap 6. The report must show a local dip, with the lap after next within 0.3 s of the lap before the box.
- Keep K7 as the default if its median is at least as good as K6 in both directions with no more safety events.

**Risks.**
- If TTC warnings rise, raise the weight of the TTC margin (hold band from 0.8) before touching step sizes.
- If the innovation margin is noisy (no IMU), drop it from the score and keep it in the report.

### P5. Layout 2: the first plug-and-play test (development)

**Goal.** First evidence on an unseen track, cold start, both directions, with the fixed D. It comes this early (Fable) because later learning phases need layout 2 as held-out data and as a guard against tuning to one room. GPT-6's blind, frozen test is kept separately as P11 on a layout 3. Rearranging the room is free.

**Files.** No code.
- One page in `docs/notes/` written before the session, with the rule below.
- The bags go to a new session folder and are tagged held-out in the A and B split files before anyone looks at them.

**Rule.**
- The second person rearranges the walls with what is in the room, including one blind bend and one section narrower than today's narrowest.
- No retraining, no retuning, empty lap memory.
- Blocks: prototype cw and ccw, then prototype with `backend:=geometric` cw and ccw (the A baseline), then one lean canary.

**Sim acceptance.** Reported, not gated: `smoke`-style runs with `--track chicane` and `--track lane_open_side`, both directions, `--backend net` against `--backend geometric`.

**Car acceptance.**
- Lap 1 without contact or takeover, 12 laps, 12/12 stored, hand count = counter, 0 resets.
- The laps 6 to 12 median beats lap 1 by the gate in the table.
- Net v2 passes at least as many blocks as geometric, with a lap 1 no slower.

**Risks.**
- If the counter misses on the new layout, run the remaining blocks anyway (lap memory holds on a doubtful lap) and move P10 forward.
- If net v2 fails lap 1 where geometric passes, that is the result: move P8 ahead of P6.

### P6. C learns its value every lap (K8), with optional memory proposals

**Goal.** The planner's terminal cost comes from the car's own laps and updates every lap. Today K6 freezes it after lap 1 (pnp.launch.py:658, station_set.py:299-302), because earlier updating variants drove into TTC warnings in sim. It comes after P4 because an updating value needs a bound that stays honest.

**Design.**
- `value_profile_mode: update` over the last `value_laps` stored laps. The value is Q(s, v): time-to-go interpolated between the stored laps bracketing the rollout's end speed, plus a cost for ending faster than any stored lap was at that station. This is the LMPC terminal-set idea reduced to station and speed (Rosolia and Borrelli, BARC).
- Memory proposals (owner decision 4) are behind a switch. `build_samples` (mppi.cpp:377-433) gains 3 structured samples: the best stored lap's recorded command sequence from the current station, and 0.9x and 1.1x speed-scaled copies clipped to the bound.
- If steering sign changes stay above 10 per second after P1, add the LP-MPPI low-pass to the frozen noise table. It is a one-time filter, with zero runtime cost.

**Files.**
- `station_set.py`: Q(s, v), `value_laps`.
- `LapGuidance.msg`: append `v_lap_mps[]`, plus `u_speed_mps[]` and `u_steering_rad[]` only if decision 4 says yes.
- `lap_profile.cpp/.hpp`, `mppi.cpp/.hpp`.
- `pnp.launch.py`: NEW K8 = K7 + value update (+ proposals).
- The runner and the report: value age in laps, share of ticks won by a memory sample.

**Tuning.**
- `value_laps` 3 (sourced: Racing-LMPC-ROS2 config, as read by a Fable sub-agent; not re-opened in this merge).
- Memory samples 3 (est.).
- `lap_value_gain` 0.5 as the fallback (est.).

**Sim acceptance.**
- `./.github/scripts/ros_build_test.sh` with new L1 tests: Q(s, v) is monotone in s, and a memory sample reproduces the stored lap's speeds within 0.05 m/s.
- `./.github/scripts/l5_pnp_laps_test.sh`.
- `smoke p6k8 --dv1-variant K8` (NEW value), with and without `event_delay_m`.
- K8 must pass the three S2 items B12 failed as "unsafe in sim", plus 0 contacts.

**Car acceptance.**
- Blocks: A = K8; A' = K7.
- Report: value age 1 lap, the memory-sample share, no new safety events.

**Risk.** The value may pull the car into the TTC band (the K3 failure). Mitigations, in order: the K6 barrier stays; the end-speed cost; `lap_value_gain` 0.5. If it still warns, ship memory proposals alone and keep Q frozen.

### P7. B: prove the learned residual against physics, then adapt it online

**Goal.** The owner requires each learned layer to beat its classical baseline on the car. B has never had a same-day isolated comparison. Its own rule returned INSUFFICIENT (397 < 400 windows; solve ratio 0.63 > 0.60), even though its 1 s position error is 0.747x dyn-v0.7p and about 0.60x physics offline. So P7 first runs the isolated A/B (GPT-6), then adds closed-form adaptation inside doc 13's existing D v2 scope (both reports).

**Design.**
- **Step 1: isolated comparison.** A = dyn-v0.11; A' = dyn-v0.1 (physics). A/C/D are identical, K7 or K8, at the same samples.
- **Step 2: within-lap adaptation.** Turn on the existing `speed_adaptation` (bias and gain RLS, forgetting 0.98, speed channel only; yaw is not observable without an IMU). Bound the gain to ±5% (GPT-6), with 2 s decay toward nominal outside its support.
- **Step 3: between laps.** Recursive least squares on the residual's last layer: 2 × 9 weights, with the 8 hidden activations as features.
  - The update is clamped to a box around the bundle weights.
  - It falls back to the bundle after an unclean lap.
  - The override is logged every lap; the bundle hash and refuse-on-mismatch are unchanged (decision 5).
- **Ensemble (optional).** A 3-member width-8 ensemble for model uncertainty, only if P3's table shows it fits at 512.
- Training recipe: add left-right mirroring and steering-delay shift (ForzaETH On-Track-SysID) if `training/racer_pnp_dynamics` lacks them. Check this first.

**Files.**
- `dynamics_model.cpp/.hpp`: last-layer override with bounds; ensemble forward.
- `speed_adaptation.cpp`, `planner.cpp`, `mppi_planner_node.cpp`: `dynamics_adaptation` modes `off | speed | last_layer`.
- `training/racer_pnp_dynamics/`: ensemble export, plus the reference RLS and its test against the C++.
- `pnp.launch.py`; the report (innovation per lap, weight drift).

**Tuning.**
- RLS forgetting 0.98 (sourced: speed_adaptation.hpp:36).
- Weight box: 20% of each weight's magnitude or 0.05 absolute (est.).
- Gain bound ±5% (est.).

**Sim acceptance.**
- `./.github/scripts/ros_build_test.sh`, plus the dynamics package's Python tests.
- C++ against Python RLS equal to 1e-9.
- `smoke p7phys --dynamics-bundle /pnp/models/dyn-v0.1-2026-11-12 --no-dynamics-fast-mlp --no-dynamics-mlp-float32` against `smoke p7`.
- `smoke p7adapt --dynamics-adaptation`, plus a plant with a 0.9 speed gain (NEW `--plant-speed-gain`): lap time recovers to within 2% of the unscaled plant by lap 6.

**Car acceptance.**
- Step 1: A = dyn-v0.11, A' = dyn-v0.1, gate as in the table.
- Step 2/3: A = adaptation on, A' = off.
- Payload test, using a weight already in the room (about 200 g over the rear axle).
- Report: innovation by lap, weight drift inside the box, no refusal.

**Risks.**
- If dyn-v0.11 does not beat physics, that is a result. Keep the learned residual as the default (owner direction), make the next dynamics iteration the top item, and record it.
- If adaptation chases noise, leave last-layer RLS off and keep the speed loop.

### P8. A: calibrated learned perception confidence

**Goal.** Replace the hand-set confidence ramps with a learned, calibrated confidence. The reports agree on the method. Ccw's dips sit at one place (stations 4.0 to 5.2 m on the approach to the line), not across the whole lap, so P8 must be judged after P1 removes the dip.

**Design (merged).**
- Offline, from self-labelled scans and future scans aligned back:
  - fit a small model (a 4 to 6 input logistic, or isotonic) from the net's own outputs (per-point sigma, valid count, boundary residual, intrusion, freshness);
  - it predicts the probability that the centreline error within the planner horizon is under 0.10 m;
  - fit the temperature on held-out calibration runs;
  - split by direction and layout, never by frame;
  - report label counts per direction × speed × layout cell.
- Ship it as a small table in the perception bundle.
- Runtime: confidence = min(learned, existing ramps). The ramps stay as the floor, the `rise` limiter stays, and the invalid/stale veto stays.

**Files.**
- `training/racer_pnp_perception/`: the calibration fit and reliability table.
- `ros_ws/src/racer_track_perception/src/racer_track_perception/{bundle,core,status}.py`.
- `racer_pnp_msgs/msg/LocalTrack.msg`: append `confidence`.
- `planner_logic.cpp`: take the minimum; NEW binding `CONFIDENCE_BINDING_LEARNED`.
- The report: confidence by station, and a reliability diagram when labels exist.

**Tuning.**
- Target: ECE < 0.05 per direction on held-out layout 2 (est.).
- ≥ 10% relative Brier improvement over the ramps in each direction (est., GPT-6).
- Head cost ≤ 0.3 ms per scan (est.).

**Sim acceptance.**
- `./.github/scripts/run_python_tests.sh` for perception: monotone map, bundle round trip, numpy against torch.
- `./.github/scripts/pnp_replay_test.sh`, `./.github/scripts/l5_pnp_test.sh`.
- `tools/pnp_replay.py` over the 2026-12-02 ccw bag and the P1 ccw bag: the dips either vanish or coincide with label error over 0.10 m.

**Car acceptance.**
- Blocks: A = learned confidence; A' = ramps only, on both layouts if the room allows.
- Report: binding `learned` on most dip ticks; no new contact; first five laps no slower.

**Risk.** Self-labels are wrong at corners (decision 38). If so, calibrate straights and arcs separately and keep the ramps in corners.

### P9. C: a learned first-lap terminal value

**Goal.** The first lap on an unseen track is where Plug-and-Play is judged, and lap memory has nothing to give there. A small offline value model gives MPPI a learned terminal cost from the first tick (GPT-6 P6).

**Design.**
- Predict the remaining local traversal time relative to a nominal progress reference. Condition it on local preview curvature, width and confidence, plus speed and steering.
- Train it on elapsed-time outcomes of safe completed suffixes, from sim rollouts and car bags. Handle intervention-censored trajectories separately. Split by run and layout.
- Never target driver actions.
- Constrain it to monotonic progress, with bounded corrections that shrink to zero outside the training support.
- At each new corridor, precompute a station × speed lookup; each sampled terminal state then costs one interpolation.
- On later laps, blend by support into P6's Q(s, v), replacing the overlapping terminal progress term once.

**Files.**
- `training/` (NEW terminal fitter and export).
- `racer_planner/src/{mppi,lap_profile,bundle_loader}.cpp`; the launch; timing diagnostics.

**Tuning.**
- 8 inputs, 16 hidden, 1 output; 16 × 8 lookup table; ≤ 0.5 ms per solve (est.).

**Sim acceptance.**
- `smoke p9 --planner-params-json '{"sim_guidance_clock_skew_s":0.05,"learned_terminal":true}'` (NEW) against `false`.
- Tests: terminal continuity at lap wrap, extrapolation, monotonicity, no reward for imminent collision, refusal on artifact mismatch.

**Car acceptance.**
- A = learned terminal; A' = hand terminal, both with empty memory for the first five laps.
- Judged on layout 2 cold laps (layout 1 is no longer unseen). Gate as in the table.

**Risk.** If the cost scale dominates safe progress, disable it and keep P6's Q while the fit is revised.

### P10. Lap event: a learned place descriptor, shadow first

**Goal.** Make the last perception component learned without risking the counter that is 40/40 today.

**Adjudication.**
- Fable argued the camera counter should stay classical until layout 2 breaks it: the learned VPR models it found are ResNet-class, the counter is 40/40, and its fault was downstream.
- GPT-6 proposed a tiny contrastive descriptor trained on the project's own thumbnails.
- **Pick GPT-6's descriptor, run in shadow, promoted only on a measured win.** This follows the owner's direction at near-zero risk. Fable's argument decides the promotion rule, not whether to build it.

**Design.**
- A tiny CNN from 64 × 48 thumbnails to a normalised 16-D embedding.
- Positives: independently confirmed crossings and near-pose neighbours. Hard negatives: same-room lookalikes.
- Splits grouped by session, start orientation, light, direction and layout. The learning target is place identity, never commands.
- Keep the window, the time/heading/distance plausibility checks and the doubtful-odometry semantics.
- Run it in shadow on every session after P5. Promote it as the similarity provider only after replay shows fewer misses at an equal false-match threshold. The cosine fallback remains only through an explicit profile selection.

**Files.**
- `racer_perception/lap_{frames,counter,counter_node}.py`; `training/` (NEW descriptor recipe).
- `tools/lap_replay.py`: an A/B selector.

**Tuning.** ≤ 1 ms extra per frame (est.).

**Sim acceptance.**
- `colcon test --packages-select racer_perception racer_laps`.
- `uv run --project tools --extra vision python tools/lap_replay.py "$BAG" --rate-hz 30 --peak-table` over historical ccw and night bags with independent crossing labels, plus the layout 2 bags.

**Car acceptance.** One session with a changed start view and lighting.
- 0 false confirmations, misses ≤ cosine, no worse timestamp error, no pace change.
- A tie on an already perfect count does not promote.

### P11. Frozen qualification on layout 3

**Goal.** The headline Plug-and-Play claim: one registered evaluation (Fable 8.4.7), with frozen hashes, on a blind layout 3 the second person builds (GPT-6 P9).

**Files.** `tests/l5_reactive_bench` and `tools/pnp_session`, only for a frozen comparison manifest and scorecard. One prereg file in `evaluation/prereg/`, written before the session.

**Sim acceptance.**
- `smoke p11`.
- `smoke p11lag --seed 94 --plant-command-delay 0.06`.

**Car acceptance.**
- Cold starts, both directions, empty memory.
- The full learned stack first. Then one single-layer ablation per promoted layer, everything else fixed (geometric A, physics B, D v0-profile D, hand terminal C). If battery or time runs out, split the ablations into P11a, P11b and so on.
- Plus one lean and one gap-follow block as context.
- Publish: run-level differences, worst direction, run counts and every stopped trial.

### P12. Speed above 1.3 m/s, by station (owner opt-in)

**Goal.** Let D find where the room allows more, with a model valid there. Late on purpose: both reports find the ceiling is not the binding limit until P1 and P4 land.

**Files.**
- A dynamics bundle with validity 1.5 m/s. Check first whether the 2026-11-16 F-block 1.4 and 1.5 m/s runs have usable bags (only launch logs were confirmed in `car-data/pnp/exc-2026-11-16/`).
- `pnp.launch.py`: `v_max_mps` argument only. The default stays 1.3 until a session passes.

**Tuning.**
- `v_max` 1.45 for one session (est.).
- TTC thresholds unchanged.
- Preview must exceed v · latency + v² / (2 · a_brake) + margin, with a_brake measured under load.

**Sim acceptance.** `smoke p12 --v-max-mps 1.45 --dynamics-bundle /pnp/models-candidate/<new bundle>`, plus a missing-visibility test.

**Car acceptance.**
- A at 1.45; A' at 1.3. The report shows which stations rose above 1.3 and the margin that held the others.
- Stop rule: back to 1.3 on any obstacle brake, more than 2 TTC warnings in 12 laps, or no 2% median gain.
- Finishing at 1.3 is an acceptable project result.

### Stretch

- **S1. Learned cost weights.** Safe Bayesian optimisation of `w_trust`, `t_headway_s` and `lambda` across 12-lap blocks (COAt-MPC; ForzaETH sector tuner). Sim first; on the car only if the sim finds ≥ 3% better. Not before P6.
- **S2. Learned proposal distribution** (normalising-flow sampling, arXiv 2212.02587). Only if P6's memory proposals or sample coverage prove to be the limiter. It must keep broad fallback support and account for the proposal density.

---

## Comparison of the reports, section by section

| Section | Agreement (adopted) | Conflict | Pick and why |
|---|---|---|---|
| 1 Summary | D stopped storing laps because the late event and the recorder cut leave coverage < 0.8. Fix it first. Keep the learned default. | Fable estimates large gains; GPT-6 refuses to predict lap time until driven. | Both: P1 targets are gates plus goals, all marked estimated. |
| 2 Principles | Learn from physical outcomes. Matched baselines. Measure compute in the real execution path. Safety independent. | Fable: "a layer must report what it learned"; GPT-6: "first-lap information on the first lap". | Adopt both. Fable's became the P1 report lines; GPT-6's became P9. |
| 3 Architecture | Width-8 residual, MPPI 50 Hz, calibrated A, outcome-trained C/D, bounded B adaptation, safety untouched. | Default samples after P3: Fable 1024, GPT-6 512 until a win. Cores: Fable 3-5, GPT-6 2-4. | 512 until bench + paired drive justify 1024 (decision 2). Core placement decided by P2 data. |
| 4 Diagnosis | Same root cause for 5.1, independently reproduced (Fable: coverage 0.70 to 0.78 from lap 4; GPT-6: 20/20 offline with crossing partition). Q frozen. 0 caution zones. "Cannot go faster because of the cap" is wrong. Bench scene ≠ K6. | Click: Fable says regen braking into the dip; GPT-6 says unknown, speed ripple first. Throttling tails: Fable "supported", GPT-6 "unverified". | Click: Fable's braking count (CCW about 3x CW, re-checked) is the best lead; GPT-6's synchronized marks decide it (P1 mark button). Tails: max ≈ p50 + 48 to 50 ms at every point fits the 50 ms/s RT throttle; plausible, proven only by P2's duty-cycled bench. |
| 5 Plan: D | Fix storage, then stop the bound locking. | Margin map (Fable) against one-sector probes (GPT-6). | Margin map with GPT-6's guards (P4 adjudication). |
| 5 Plan: compute | Duty-cycled RT bench, persistent pool, bit-identical reduction, measure before spending. | Fable bench-plus-offset; GPT-6 refuses constant offsets. | Bench must match live within 1 ms at p50 after a fixed offset; investigate if not (both conditions). |
| 5 Plan: C | Learned terminal value. | Fable: Q(s, v) lap-over-lap + memory proposals; GPT-6: offline first-lap value, no proposals until value wins. | Both, as separate phases: P6 (cheap, data in place, lap-over-lap) then P9 (first lap). Proposals behind decision 4. |
| 5 Plan: B | Closed-form bounded adaptation within doc 13 scope; physics base kept. | GPT-6 insists on a physics A/B first; Fable on ensemble/last-layer RLS. | A/B first (owner's "beat its baseline" rule), then adaptation, ensemble only if the budget allows. |
| 5 Plan: layout 2 | Needed. | Fable early (P5, development); GPT-6 late (P9, blind and frozen). | Both: layout 2 early, layout 3 blind for P11. |
| 5 Plan: lap event | Keep plausibility checks deterministic. | Fable keeps cosine unless layout 2 fails; GPT-6 learns a descriptor. | Learned descriptor in shadow, promoted on a win (P10). |
| 6 Tuning | Same measured numbers (sweep cells match the files; one GPT-6 cell quotes a max as a p99, see VERIFY). | Fable's on-car target p99 < 10 ms against GPT-6's < 12 ms. | p99 < 12 ms is the qualification gate (owner budget); < 10 ms is the target for spending headroom. |
| 7 Remove | Silent store failures; the synthetic stress mode as default; combined lean evidence. | Fable also deletes K1-K5, the bundle zoo and the LiDAR lap code. | Adopt Fable's deletions after K7 drives and layout 2 passes (decision 13). |
| 8 Classical | Safety, collision geometry, plausibility, physics prior stay classical. | Lap counter (above). | As P10. |
| 9-11 Sources | Both rely on BARC LMPC, ForzaETH, MPPI parallel sampling, ILC. X gave nothing decision-relevant in either report. | none | See VERIFY_PNP2 §2. No decision rests on X content. |

---

## Decisions for the owner before work starts

| # | Decision | Recommendation |
|---|---|---|
| 1 | Promote dyn-v0.11 as the prototype default although its own rule said INSUFFICIENT (397 of 400 windows, solve ratio 0.63 against 0.60). | **Yes.** It drove 40 clean laps; dyn-v0.7p does not fit one core. Record the miss in the bundle README (already there). |
| 2 | Samples after P3: 1024 by default, or keep 512 and spend the headroom on value, ensemble and margin. | **512 until** bench p99 < 10 ms at 1024 with sensors and a paired drive is no worse. Neither report found evidence that samples are the scarce resource at this horizon. |
| 3 | Evaluation process: per-layer isolated A A' A' A blocks every session, plus a short lean canary; one registered evaluation in total (P11). | **Yes.** It is the lightest process that still tells the truth. Lean alone cannot show any one layer wins. |
| 4 | Memory proposals (P6): MPPI samples seeded from the car's own best stored lap. Inside the behaviour-cloning ban or not? | **Allowed**, in my reading: it is the car's own outcome-selected experience, not a human or another controller's demonstration. It is a sample, not a target the policy is trained to copy. Your call. |
| 5 | Last-layer adaptation (P7) as a logged runtime override inside a declared box, bundle hash unchanged, or must every adapted model be a new bundle? | **Override in a box**, logged per lap, reset to the bundle on an unclean lap. Refuse-on-mismatch is unchanged. |
| 6 | Layout 2 early as development (P5), and a separate blind layout 3 for the frozen test (P11). | **Yes.** Rearranging the room is free; it gives held-out data early and a clean final claim. |
| 7 | Lap event: build the learned descriptor in shadow and promote only on a win, or keep cosine classical. | **Shadow, promote on a win** (P10). |
| 8 | Above 1.3 m/s (P12): allow 1.45 for one session with the stop rule, after P1 to P11. | **Defer the yes until P12**; finishing at 1.3 is acceptable. |
| 9 | Core pinning: launch-level `taskset` / CPU lists now; kernel `isolcpus` on the car only if P2 shows preemption outliers. | **Launch-level now**, kernel change only on evidence (it is a system change on the car). |
| 10 | CUDA (not TensorRT) MPPI. | **Out** for now; revisit only if P3 gives under 1.5x. |
| 11 | Safety-node timing: safety cycle p99 27.7 ms, plus repeated/skipped latches on 14 to 19% of cycles. Brief on `racer_safety`, or planner-side only? | **Measure in P2; planner-side phase alignment only.** Any `racer_safety` change needs its own approved brief. |
| 12 | Operator click-mark button in the app (P1), recorded in the bag. | **Yes.** It is the only way to give the click ground truth without touching the safety path. |
| 13 | Cleanup after K7 drives and layout 2 passes: delete `dv1_variant` K1 to K5 and `registered`, archive bundles dyn-v0.2 to v0.9 and trackperc v3 to v8, delete the LiDAR lap sources. | **Yes, at those points.** Seven variants differing by one switch is how a frozen Q went unnoticed. |
| 14 | The untracked `evaluation/prereg/pnp-v0.6-*.yaml` files. | **Commit them as historical**, marked superseded by decisions 44 and 45. |
| 15 | Which car session runs P1. | **The next one**, with P0 merged first. Stand-only P2 can share it. |
