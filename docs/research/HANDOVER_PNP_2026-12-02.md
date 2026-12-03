# Handover: Plug-and-Play racer after PLAN_PNP P1 to P5 and car session 4 (2026-12-02)

Written by Claude Opus 5.5, the agent that built and ran everything below, on 2026-12-02 against `main` at `a21e599`.
It follows `PLAN_PNP.md` and `VERIFY_PNP.md` (2026-12-01). Read those first. Like the earlier dossier, this was
written by the builder: check it against the code and the bags, and say where it is wrong or self-serving.

Evidence for this handover is in `/Users/cameronjim/code/car-data/session-2026-12-02/`:
- `2026-12-02T19-21-16_car_teleop/`: bag, clockwise run, 20 laps.
- `2026-12-02T19-34-57_car_teleop/`: bag, counter-clockwise run, 20 laps.
- `compute-sweep-rt.txt`: compute limit sweep, CSI off.
- `compute-sweep-rt-csi.txt`: compute limit sweep, CSI on.

Post-run report command:
`uv run --project tools --extra session python tools/pnp_session_report.py session --bag <bag> --rt-sched on`

## 0. The owner's direction (read this before anything else)

**The point of Plug-and-Play is that the driver is learned.** The owner said this plainly on 2026-12-01, after
finding that the previous plan (decision 42) had frozen the learned parts and moved toward a classical pursuit
driver: "the point of this pnp system was everything was supposed to be learned." Decision 45 reversed the freeze:

- The full learned stack is the default and is what every car test drives first.
- The classical stack (`lean`) is only the same-day baseline.
- The MPPI planner with 512 samples is the planner.
- P6 and P7 (the pursuit driver and the bake-off) are not being built.

What the owner wants from this round:
- Keep every learned layer learned, and make each one good enough to beat its classical baseline on the car.
- **Fill the gaps that are still classical with learning,** where it can be done within the constraints. The gaps
  are listed in section 2.
- Fit the learned stack inside the Jetson's real compute, now measured (section 4).
- Do not propose replacing a learned layer with a classical one as the answer. A classical method is welcome as a
  baseline, a safety fallback, or a teacher signal, but not as the driver.

Hard constraints still bind (CLAUDE.md):
- No new hardware.
- No behaviour cloning or imitation learning.
- The safety node and the RC mux are never bypassed.
- One source of truth for vehicle constants (`config/vehicle_params.yaml`).
- SI units.
- Every run logged.
- No TensorRT, no custom ESC firmware.
- MPCC only as a flagged stretch goal.
- On-board learning only as specified for lap-over-lap learning (doc 13). Raise it if you think this one should
  change.

## 1. What changed since PLAN_PNP

All of this is merged to `main`. Each PR passed local tests (macOS plus Linux ros-dev) before merge.

| PR | Plan ID | What |
|---|---|---|
| 274 | P1 | `pnp_monitor_node` (`/pnp/monitor`), session report checks schema v2, `tools/jetson_load_bench.sh`, `lean` profile |
| 275 | P2 | App: ML driver status strip, camera preview off while driving, D v1 variant drop-down (K6), Lean preset, battery detail |
| 276 | P3 | Planner: a plan under the speed floor while moving means slowing at 2.0 m/s² (collision-checked), not BLOCKED; `blocked_hold_s` 0.30; `recovery_enabled` (off in profiles); no ramp restart after one late tick; PlannerTiming diagnostics (`speed_limiter`, `confidence_binding`, `slowing`) |
| 277 | (B) | dyn-v0.11: learned 4-8-8-2 residual with ground scale 0.897; 25% lower position error than dyn-v0.7p on the new held-out H3 (P1 0.747, Y1 0.943), solve 0.63x |
| 278 | P4 | Lap memory: an uncertain gate holds the cap instead of dropping it to lap 1; `reset_on_brake` false; `v_bound_floor_mps` 0.40; cap step launch argument; `ttc_warning_zone_laps` 2; prototype profile updated |
| 279 | P5 | Lap counter: windowed peak (opens 0.85, closes 1.25, floor 0.70, fall 0.15); odometry anchor for missed laps; `driving_reference` |
| 280 | (P1) | Load bench `--fast-mlp` and `--float32-mlp` pass-through |

**The `prototype` profile (decision 45):**
- Perception: net v2.
- Dynamics: dyn-v0.7p by default; dyn-v0.11 was picked in the app for session 4. Both run with `fast_mlp` and
  float32.
- Lap memory: D v1 K6.
- Planner: MPPI, 512 samples, 50 Hz, 30 x 0.05 s horizon.
- `rt_sched` on, recovery off, `reset_on_brake` off.
- Lap 1 at 0.9 m/s, cap step 0.2, `v_max` 1.3.

**The `lean` profile (baseline):**
- Dynamics: dyn-v0.1 (physics only, residual disabled).
- Lap memory: D v0, the cap schedule.

## 2. What is learned and what is not (honest map)

| Layer | Learned part | Classical part | Gap the owner wants learned |
|---|---|---|---|
| A. Track perception | Net v2: LiDAR scan to centreline, widths, per-point uncertainty | Geometric backend and fallback; the confidence ramps (intrusion, residual, valid count, age, rise) are hand-set rules | Calibrated confidence from the net instead of hand ramps; a held-out test across directions (see 5.2) |
| B. Dynamics | dyn-v0.11 / v0.7p / v0.10: MLP residual on a physics base | Physics base (single track); online adaptation exists but is off | Online adaptation on the car; a model sized to the compute budget |
| C. Planner | Nothing in the planner itself is learned; it optimises over the learned dynamics | MPPI sampler, hand-tuned cost weights, speed floor, gate barrier (K6), terminal cost | Learned terminal cost or value (D v1's cost-to-go is a start), learned cost weights or a learned proposal distribution, all within budget |
| D. Lap memory | D v1: per-station speed bound `v_safe + explore_dv` and cost-to-go `Q(s)` built from driven laps | Cap schedule (D v0), caution zones, min filter, gate rules | Make the speed profile learn past its current fixed point (section 5.1), and past the 1.3 m/s ceiling (P9) |
| Lap counter | Nothing | Cosine similarity of small mean-removed camera frames against a reference, windowed peak (`racer_perception/lap_counter.py`) | Learned place recognition is possible; ask whether it is worth it, given 40/40 laps today |
| Safety | Nothing, and it stays that way | Safety node, TTC, RC mux | None (never learned) |

## 3. Car session 4 results (2026-12-02)

**Setup:**
- Car pulled to `a21e599`, rebuilt, app reinstalled.
- dyn-v0.11 copied to the car.
- Prototype preset, with dyn-v0.11 picked in the Dynamics select.
- USB camera at 30 fps, CSI off.
- Same room layout as sessions 2 and 3.
- The owner held the kill switch.

| | clockwise | counter-clockwise |
|---|---|---|
| Laps, camera count vs hand count | 20 / 20, 0 missed | 20 / 20, 0 missed |
| BLOCKED episodes, at-speed BLOCKED ticks | 0, 0 | 0, 0 |
| Wheel locks, reverse commands, lap memory resets | 0, 0, 0 | 0, 0, 0 |
| Safety brakes, watchdog, rate limit | 0 | 0 |
| Samples on DRIVING ticks | 512 on 100% | 512 on 100% |
| Solve ms p50 / p99 / max | 8.3 / 9.3 / 10.4 | 8.3 / 9.2 / 10.2 |
| Lap 1 time | 6.44 s | 5.97 s |
| Cap | 0.90, then 1.05, 1.18, then 1.30 (the `v_max` ceiling) from lap 4 | 0.90, then 1.06, then 1.17 from lap 3, stuck there |
| Laps 5 to 20 | 4.73 to 5.06 s, median about 4.85 s, best 4.73 s | 5.63 to 6.00 s, median about 5.73 s |
| Closest to the wall per lap | 0.20 to 0.27 m | 0.19 to 0.22 m |
| Ticks with track confidence under 1 | 107 | 474 |
| Lowest camera lap peak | 0.909 | 0.876 |

The owner's notes:
- "cw had little to no clicking, ccw is definitely worse. the clicking is still fairly minimal but the car does
  randomly slow down a decent amount."
- On 2026-11-30 the clicking and stopping were severe.

**Context: lap times from earlier sessions (all on this room layout)**

| Session | Configuration | Lap time |
|---|---|---|
| 2 | | 4.72 s best |
| 3 | `lean`-like stack | 4.69 s best |
| 3 | Fixed 1.3 cap, no lap learning | about 5.0 s |
| 4 | Full learned stack, clockwise | 4.73 s best, about 4.85 s median, at the 1.3 ceiling |

So clockwise, the learned stack is now as clean as anything run before and about as fast. It cannot go faster
because the cap is at `v_max`.

## 4. Compute: measured on the car

Method:
- `mppi_bench` run inside the stack container at `chrt -f 40`, the same RT class as the planner with `rt_sched`.
- Real sensors running (LiDAR, VESC, USB camera, recorder); no planner running, no synthetic load.
- 500 solves per point.
- The scene is "track +gate +lap": K6 gate barrier plus lap guidance, the driving case.

Solve time p50 in ms:

| Dynamics | 512 samples | 1024 | 1536 | 2048 |
|---|---|---|---|---|
| dyn-v0.1 (physics) | 4.15 | 8.33 | 12.50 | 16.67 |
| dyn-v0.11 (learned, 8 wide) | 6.79 | 13.63 | 20.52 | 27.32 |
| dyn-v0.7p (learned, 32 wide) | 12.90 | 25.83 | 38.77 | 51.63 |

Findings:
1. **Solve time is linear in samples.** Per sample at 512: about 8 µs for physics, 13 µs for dyn-v0.11, 25 µs for
   dyn-v0.7p.
2. **The car agrees with the bench:**
   - Session 4: dyn-v0.11 drove at 8.3 ms p50 and 10.4 ms max, against a bench p50 of 6.8 ms. The gap is the live
     scene and the scan, track and odometry callbacks.
   - Session 3: dyn-v0.7p at 12.9 ms was over budget and cut its samples, which matches what was seen then.
3. **The MPPI solve runs on one core.** `racer_planner/src/mppi.cpp` has no threading. The Orin Nano has 6 cores.
   - `top` with the stack and both cameras up: `gscam` about 60%, `nvargus-daemon` about 35% (CSI), `usb_cam`
     about 50%. The rest is mostly idle.
   - Splitting rollouts over 3 to 4 cores is the largest compute lever available.
   - Not built or measured. Treat the 3x estimate as unverified.
4. **The budget:**
   - The planner runs at 50 Hz (20 ms period).
   - Samples halve at 15 ms (`solve_halve_over_ms`).
   - The bench budget is 12 ms at p99.
   - On the car, p99 is about p50 + 1 ms, so a single-core solve should stay under about 10 ms p50.
   - Today: dyn-v0.11 at 512 has about 3 ms spare. A learned model about 1.5x the cost of dyn-v0.11 would still
     fit.
5. **CSI made no difference** to the RT-priority solve: identical numbers with it on. It costs about one core
   between `gscam` and `nvargus`, which matters once the solve uses several cores.
6. **Bench artifacts, not car behaviour:**
   - (a) **The 50 to 100 ms p99 and max values in the sweep.** These come from Linux RT throttling:
     `sched_rt_runtime_us` 950000 of 1000000 pauses a FIFO thread that never yields. The bench runs solves back to
     back; the planner does not.
   - (b) **The default `jetson_load_bench.sh` run.** It runs with no RT priority and 6 synthetic busy threads, and
     failed every model, physics included. It is too harsh to choose between models, and needs an RT mode and a
     duty-cycled loop.
7. **Waste found:**
   - `racer-agent` (the app server) sits at about 100% of a core while the Mac app polls it many times a second.
   - `polkitd` runs at about 70%, probably triggered by the agent's systemd queries.
   - Not yet fixed. It runs at nice 5, so it did not hurt the RT planner, but it is a core.

## 5. Open problems found today

### 5.1 Counter-clockwise is about 18% slower, and the cause is the D v1 speed bound

At first I assumed the counter-clockwise slowdowns came from perception confidence. **That was wrong.** Joining
`/pnp/planner/status` and `/pnp/planner/timing` by cycle, on DRIVING ticks after the first 8 s:

| | clockwise | counter-clockwise |
|---|---|---|
| Commanded speed median / cap median | 1.16 / 1.30 | 1.00 / 1.17 |
| Ticks with command under 0.8 x cap | 56 (1.2%) | 1922 (34.7%) |
| `speed_limiter` on all ticks | lap_bound 4344, cap 251, terminal 229 | lap_bound 5528 (99.7%) |
| `speed_limiter` on slow ticks | lap_bound 56 | lap_bound 1913, sample_choice 8, clearance 1 |
| Slow share when confidence < 0.95 / when confidence is fine | 0% / 1.2% | 20.9% / 35.7% |
| corr(confidence, cmd/cap) | 0.01 | -0.05 |

So the speed is limited by D v1's per-station speed bound, not by perception confidence and not by compute.
Code: `racer_laps/src/racer_laps/station_set.py:5-20`, `:373-402`.

How the bound works:
- `v_bound(s) = v_safe(s) + explore_dv` (0.2 m/s).
- `v_safe(s)` is the largest stored lap's speed after a MIN filter over plus or minus 0.4 m.
- In caution zones the bound is `min(v_safe, speed - 0.1)` with no exploration, for 2 laps.
- The cap the planner gets is the highest bound on the lap (`engine.py:687-694`). So in counter-clockwise the cap
  stopped at 1.17 because no station's bound rose further.

The bound stopped growing after lap 3. Candidate reasons, **all unverified**; please check them against the bags:
- (a) **A fixed point.** The planner does not reach the bound in some places, because of tracking lag on the
  learned dynamics, the corner geometry, or the K6 barrier. The driven speed then stays at or below
  `v_bound - explore_dv`, so `v_safe` never rises.
- (b) **Caution zones re-triggered every lap** by plan clearance under the clean threshold, or by K6 events, so
  those stations never get exploration.
- (c) **The 0.8 m MIN filter** pins `v_safe` to the slowest point in each window. Counter-clockwise has tighter
  clearance (0.19 to 0.22 m), so it may brake more in short spots.

Useful topics:
- `/pnp/lap/guidance`: `s_m`, `v_ref_mps`, `cost_to_go_s`.
- `/pnp/planner/timing`: `speed_limiter`, `cost_terms`.
- `/pnp/planner/status`: `cmd_speed_mps`, `est_speed_mps`, `v_cap_mps`, `track_confidence`.

### 5.2 Perception is less sure counter-clockwise

Confidence was under 1 on 474 ticks counter-clockwise, against 107 clockwise. The deepest dips were 0.57, 0.62 and
0.67, each lasting about 30 ticks. P3's `confidence_binding` shows the binding ramp counter-clockwise was "rise"
253, "residual" 213, "age" 8.

It did not drive the slowdowns (5.1), but it is a sign that net v2 sees counter-clockwise worse. Check:
- whether its training set is direction-balanced;
- whether its held-out set includes counter-clockwise.

### 5.3 Speed ceiling

Clockwise reached the `v_max` 1.3 cap by lap 4 and stopped improving there. PLAN_PNP P9 holds any rise behind owner
decision 6. VERIFY_PNP found time-to-collision readings of 0.59 to 0.69 s at 1.2 m/s in this room, against a 0.60 s
brake threshold. Learning lap over lap needs room above the cap to show anything.

### 5.4 Residual clicking (minor)

The owner hears a little clicking, more counter-clockwise. The report found 0 BLOCKED episodes, 0 wheel locks and 0
command drops over 40% in one message. The remaining click has no logged cause yet. Candidates:
- steering chatter;
- 50 Hz speed command ripple around the lap bound;
- the safety latch counters: "latch repeated" 719 and 1120 with "skipped" 720 and 1120. They may be benign and
  need explaining.

### 5.5 Unregistered results

Every result above is a development run, not a registered evaluation (doc 09). The owner has accepted development
runs for the learned stack (decision 29). Say whether and where a registered check is worth its cost for a
two-person project.

## 6. Where effort went wrong before (do not repeat)

Most of this is in `VERIFY_PNP.md` and the 2026-11-30 notes.
- Many learned versions were trained overnight and judged on proxies; few beat their baselines on the car.
- **The compute claims were never measured on the car until today.** The "too heavy" conclusion came from a single
  session 3 run at 12.9 ms. The single-core solve was not noticed.
- **I downplayed the learned thesis twice:**
  - I called dyn-v0.1 "learned" (it is not: the residual is disabled).
  - I recommended a freeze without flagging that it went against the project's purpose.
  - Plan around what the owner wants, and say so when the evidence argues otherwise.
- **Process weight:**
  - Preregistration, briefs and gates for every small change slowed iteration.
  - The owner now merges on local green and does not wait on CI.

## 7. Questions for this round

1. How do we keep every layer learned and make it beat its classical baseline on this car? What is the order?
2. How should the MPPI solve use the cores (threads, rollout batching, SIMD, float32 everywhere)? What does that
   buy in samples or model size? What is the right learned dynamics size for the measured budget?
3. How should D v1's speed profile learn, so it does not lock at a fixed point (5.1)? Should it be a learned value
   or speed function with real exploration? How do others do lap-over-lap learning safely (LMPC, ILC, safe RL,
   speed-profile learning)?
4. Which classical gaps (section 2) are worth learning now, which later, and which never? Candidates: perception
   confidence, planner cost or terminal value, the lap counter, online dynamics adaptation.
5. How do we test plug-and-play for real? A second layout (P8), and both directions as standard.
6. Is a speed rise above 1.3 m/s safe and useful in this room? If not, what shows learning best?
7. What is the smallest evaluation process that still tells the truth?

## 8. Files to read

**Plans and earlier reports:**
- `docs/research/PLAN_PNP.md`, `VERIFY_PNP.md`
- `REPORT_PNP_fable.md`, `REPORT_PNP_gpt-6.md`
- `CODEBASE_DOSSIER_PNP.md`, `CAR_NOTES_PNP.md`

**Project docs:**
- `CLAUDE.md`
- In `claude-docs/`: `00`, `01`, `04`, `05`, `13`, `owner-decisions-2026-11-16.md` (decisions 41 to 45 at the
  end), `session-4-checklist-2026-12-02.md`

**Code:**
- `ros_ws/src/racer_planner/src/mppi.cpp`, `mppi_planner_node.cpp`, `mppi_bench.cpp`, `dynamics_model.cpp`
- `ros_ws/src/racer_laps/src/racer_laps/engine.py`, `station_set.py`
- `ros_ws/src/racer_track_perception/`
- `ros_ws/src/racer_perception/racer_perception/lap_counter.py`
- `ros_ws/src/racer_bringup/` (profiles)
- `training/`
- `tools/pnp_session/`, `tools/jetson_load_bench.sh`

**Data:**
- `/Users/cameronjim/code/car-data/session-2026-12-02/` (above)
- `session-2026-11-30/`, `session-2026-11-22/`, `session-2026-11-23/`
- Model bundles in `car-data/pnp/models/` and `models-candidate/`
