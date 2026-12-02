# REPORT_PNP_fable

Model: **Fable 5.2** (claude-fable-5-2). Date: 2026-12-01. Repo state reviewed: `main` at `bd9c405`.

Scope: research and planning only. No code, config, test or existing doc was changed. Bag analysis was done with throwaway scripts outside the repo.

How to read the evidence tags:

- **[code]** I read the file and line myself.
- **[bag]** I measured it from `/Users/cameronjim/code/car-data/session-2026-11-30/2026-12-01T05-50-01_car_teleop` (planner status and timing, `/drive`, `/drive_raw`, `/odom/wheel`, `/pnp/local_track`, `/safety/events`, `/lap/*`, `/rosout`).
- **[docs]** taken from project docs or notes through a digest I cross-checked only in part.
- **[S…]** an external source, listed in section 9. "Says" is what the source states; "inference" is mine.
- **[est]** my estimate, to be replaced by a measurement.
- **[unverified]** I could not confirm it.

---

## 1. Executive summary (max 10 sentences)

1. The car is not limited by learning; it is limited by a 1.3 m/s speed ceiling, by a planner that turns small timing or cost hiccups into full throttle cuts, and by a lap memory that punishes harmless events.
2. Every car complaint on 2026-11-30 traces to a specific line of code, and most are coupling faults between layers, not weaknesses of any one layer (section 4.2).
3. The learned dynamics (B) and the retrained perception nets (A, v3 to v9) have never shown a benefit on the car, and the literature gives no reason to expect one at 1.3 m/s; freeze both and run the physics model (dyn-v0.1), which solved in 5.4 ms median on the Jetson with zero budget cuts.
4. Lap learning has not been shown to add speed on the car: the "5.0 s fixed cap versus 4.7 s learned" comparison mixes two perception backends, and at its ceiling D v0 is the same controller as the fixed cap.
5. The design I recommend is the one that real small cars race with: a geometric local centreline, a pursuit controller with a curvature and sight-distance speed law, and a per-station speed profile that rises on clean laps and backs off locally on events.
6. MPPI stays, but as a lean planner with a physics model, no "stand or move" class switch, and a pursuit sample injected so it can never return nothing; whichever of the two drivers is faster on the car becomes the default, with ties going to the simpler one.
7. Phase P1 is tooling and fixes only: a live per-layer monitor, a one-command bag report, a Jetson load benchmark before every session, and five targeted fixes (blocked debounce, no reverse on stale input, no global reset on a brake, windowed lap detection, RT scheduling on).
8. Later phases add the pursuit driver (P2), the station speed profile (P3), a higher speed envelope (P4) and a second track layout (P5); the car drives after each.
9. The evaluation process should shrink to one fixed car scorecard, a six-run sim smoke battery and a Jetson timing gate; 22 pre-registrations and nine sim batteries produced three car sessions.
10. The biggest open question is not technical: whether the owner will raise `v_max` above 1.3 m/s in this room, because below that nothing in layers B or D has room to matter.

---

## 2. Core principles (ranked, each with sources)

**1. Tracking a simple reference beats online optimisation on small cars with real delays.**
Says: ForzaETH races a 1/10 car above 10 m/s with a geometric pursuit controller (MAP) on a precomputed line and lists MPC as future work because of model mismatch and compute [S15, S27]. In the F1TENTH benchmark, optimise-and-track beat MPCC on all four maps in simulation [S7]. Inference: at 1.3 m/s the case for a sampling MPC as the primary driver is weak; it must earn its place against pursuit on the car.

**2. On an unknown track, a geometric centreline from the scan is the proven perception.**
Says: DTR (Delaunay triangulation on the raw 2D scan) ran a real 1/10 car at 5.79 s per lap against 9.45 s for follow-the-gap and 4.19 s for the mapped controller, at 8.95 ms latency [S3]. MCTR passed 95% of real-track trials against 45% for follow-the-gap [S4]. Fazekas et al. got within about 5% of the mapped winner at IROS 2023 with wall segmentation and a single-wall offset [S5]. AMZ drives its first lap with boundary estimation and pure pursuit, then upgrades [S12]. I found no real-car paper that learns a centreline from a 2D scan. Inference: a learned track net has no precedent to lean on; the geometric backend is the default and the net is the ablation.

**3. Use the simplest dynamics model the speed regime allows.**
Says: kinematic and dynamic bicycle models have comparable forecast error at low speed (Kong et al., abstract only) [S16]. Every published learned-residual gain I found (7 to 10% lap time) is at the handling limit or against a deliberately wrong nominal model [S20, S21, S22]. On a real 1/10 car, error-dynamics regression bought robustness, not lap time [S26]. Removing the actuator delay model cost about 1 s per lap on a 17 m track [S37]. Inference: model delay and steering lag well, keep tyres out of it, and adapt two or three scalars online.

**4. A sampling planner must never return "nothing".**
Says: Biased-MPPI shows the all-samples-collide failure on a real robot and fixes it by injecting ancillary controller samples (braking, go-to-goal) [S31]. Nav2's MPPI uses large finite collision costs with graded repulsion and soft retries before declaring failure [S28]. Smooth sampling matters more as sample counts fall: LP-MPPI raced a real F1TENTH car with 10 to 50 rollouts on one laptop core at the same 30 x 0.05 s horizon this project uses [S29]. Inference: 512 samples and a hard reject are not needed; a never-empty solve is.

**5. Lap-over-lap learning keeps what worked and backs off locally.**
Says: in Learning MPC only successful laps enter the safe set; a failed lap adds nothing and removes nothing [S38]. A position-dependent grip scale feeding a forward-backward speed profile took a real Formula Student car from 37.15 s on lap 1 to 24.32 s on lap 10, and beat a single lap-wide factor, which is held back by the worst corner [S44]. ForzaETH scales speed per sector [S15]. Inference: a global reset on one brake is the opposite of every published scheme.

**6. Latency and scheduling are part of the controller.**
Says: ForzaETH budgets a 0.25 s lookahead time for actuation and compute delay and keeps stack latency near 7.5 ms [S15]. Liniger's 50 Hz MPCC on an ARM board missed its deadline 4.4% of the time and still raced because the design tolerated it [S19]. ROS 2 composition halves CPU and latency on ARM [S34]. Inference: a missed deadline must degrade to "keep following the last plan", never to a throttle cut.

**7. A safety layer should switch to a simple controller, not to a stop, whenever stopping is not required.**
Says: the simplex architecture runs an unverified controller under a verified one with switching logic [S35]; run-time assurance treats the monitor as independent of the primary [S36]. Inference: the safety node stays as it is; the planner needs its own simple fallback so that the safety node is the last resort, not the first.

**8. Measure on the car with a small fixed protocol.**
Says: real-car F1TENTH papers report 5 to 20 laps per configuration with mean, spread and violations, and none uses statistical tests [S3, S15, S37]. ForzaETH calls its sim-to-real gap "considerable" and uses simulation mostly for debugging [S15]. Inference: one scorecard, same-day baselines, sim as a smoke test.

---

## 3. Reference architecture for a mapless 1/10 racer on an Orin Nano

One sentence: **see the lane, follow its middle at the speed the car can stop from, remember by distance where it was safe to go faster.**

```
LiDAR 10 Hz ──> A  local track (geometric centreline, widths, validity)        10 Hz
VESC 50 Hz  ──> odometry (wheel speed, arc length, yaw from steering model)    50 Hz
                     │
                     ├──> C1 pursuit driver  (steer: lookahead; speed: min of cap(s), curvature, sight)
                     ├──> C2 lean MPPI       (optional; pursuit injected as a sample and as its fallback)
                     │         └─> /drive_raw 50 Hz ──> safety_node (unchanged) ──> /drive ──> mux ──> car
                     │
camera 15 Hz ──> lap anchor (windowed best match near the expected distance) ──┐
                                                                               v
                 D  station speed profile: v_ref(s), s = odometry distance re-anchored each lap   ~10 Hz
```

| Part | What it is | Language, rate | CPU budget [est] |
|---|---|---|---|
| A track perception | Existing geometric corridor tracer as default; net v2 behind the existing switch | Python, per scan (10 Hz) | 15 ms p50, 40 ms p99 per scan |
| B dynamics | Kinematic bicycle + speed dead band + first-order steering lag + delay roll-forward (this is dyn-v0.1). Two online scalars: ground-speed scale, yaw gain | inside C | none extra |
| C1 pursuit driver | Pure pursuit on the local centreline, lookahead affine in speed; speed law below | C++, 50 Hz | under 0.5 ms |
| C2 lean MPPI | 256 samples, 30 x 0.05 s, 6 cost terms, never-empty | C++, 50 Hz | 5 ms p50, 8 ms p99 |
| D lap memory | Per-station speed scale and clean-speed record; forward-backward pass | Python, on lap close + 10 Hz publish | negligible |
| Lap anchor | Camera similarity peak inside an odometry window; dead-reckoned if absent | Python, 15 Hz | 10% of one core |
| Safety | `racer_safety` and the hardware mux, untouched | C++, 50 Hz, SCHED_FIFO | as today |
| Recorder | MCAP, lean camera topics only (as today) | separate process | one core |

Speed law used by C1 and as the cap inside C2 (all constants from `vehicle_params` bindings, none hand-written):

```
v_cmd = min( v_max,
             v_profile(s),                         # from D; lap 1: v_max
             sqrt(a_lat(s) / max|kappa| ahead),    # curvature of the visible centreline
             sqrt(2 * a_stop * (d_free - margin)) )# can stop inside what it can see
```

Lap 1 is therefore not a fixed 0.5 m/s crawl. It is as fast as the car can see and stop, which is how AMZ and the local-map racers drive unknown track [S12, S6, S3]. This project's own data agrees: a fixed 1.3 m/s from lap 1 ran six clean laps with zero brakes on 2026-11-23 (`CAR_NOTES_PNP.md`).

What the measured rates on the car already are [bag]: `/pnp/local_track` arrives every 100 ms (the LiDAR is 10 Hz); the scan the planner uses is 0.15 s old at the median and 0.20 s at p99; the planner solves 50 times a second, so five solves share each scan. The 50 Hz loop and the 15 ms budget are kept as required, but the design must assume **150 to 200 ms of perception delay**, which at 1.3 m/s is 0.20 to 0.26 m of travel. That delay, not tyre physics, is the dominant model term at this speed (inference, supported by [S37, S15]).

---

## 4. Review and diagnosis of the current system

### 4.1 Per layer

#### A. Track perception

| Version | Outcome | Evidence |
|---|---|---|
| geometric-v1 | Works on the car: 20 clean laps at cap 1.3, 5.10 to 5.35 s (2026-11-23) | [docs] session 2 logs |
| net v0 | Worse than geometric offline | [docs] `training/pnp_models/trackperc-v0-2026-11-11/README.md` |
| net v1, v2 | Better on the layout they trained on (centre error 0.064 vs 0.136 m), barely better on the held-out layout (0.139 vs 0.154 m); v2 failed gate GP1b | [docs] bundle READMEs, `docs/notes/trackperc-v3-2026-11-23.md` |
| net v3 to v9 | Seven retrains in three days, all failed their own screens | [docs] `claude-docs/overnight-2026-11-23.md` |
| Oracle test M-A2 | A perfect track fed to the same planner changed sim lap time by 0.1% (ratio 0.999) | [docs] `claude-docs/handover-2026-11-18.md` |

What worked: the geometric tracer, and net v2 as a drop-in on the one room. On the car, net v2 runs gave laps about 0.3 s faster than geometric (4.72 to 4.84 s against 5.04 to 5.10 s best), one run each.

What failed and what was wasted: v3 to v9. The oracle test had already said perception accuracy was not what limited lap time, and an outside review had said "freeze it". The 0.3 s that net v2 gains is most likely a different (tighter) path through the corners, not better perception (inference; the two backends were never compared on path length). The lap lengths support this: faster laps are shorter laps in every run [bag].

Verdict: **right structure, over-invested.** The interface (`LocalTrack`: stations, half widths, sigma) is good. The effort to beat the geometric tracer with a net trained on one room was not justified by any measured need. Runtime cost is fine: net v2 p50 12.6 ms, p99 52 ms, max 161 ms per scan in the node's own status [bag].

One real design fault sits at the A to C boundary: the planner converts track age into a confidence that scales the speed cap (`planner_logic.hpp:92-102`, `planner_logic.cpp:44-56`). Full confidence ends at 0.25 s of age, but the normal age on the car is 0.17 s median and 0.21 to 0.24 s at p90 to p99 [bag]. One late perception frame therefore dents the cap. That margin is a tuning fault with architectural consequences (see complaint 2).

#### B. Dynamics

| Version | Result against dyn-v0.1 (1.0 s position error, held-out) | Verdict |
|---|---|---|
| dyn-v0.1 (physics, dead band, lag) | baseline; 0.52 ms per solve in the container; 5.4 ms p50 on the Jetson at 512 samples | deployed, drives |
| v0.1r to v0.6r (ten variants) | between 0.63x and 1.09x on various items; each failed a registered gate | all FAIL |
| dyn-v0.7p (4-32-32-2 residual) | 0.88x on held-out (0.78x on its own dev split) | unregistered, made prototype default |
| v0.8, v0.9, v0.10 | v0.10: 0.75x, fails the yaw item | candidates |

Sources: [docs] `training/pnp_models/*/README.md`, `claude-docs/01-roadmap.md`, overnight log.

What worked: dyn-v0.1. What failed: every learned residual, against rules the project wrote itself. The one robust finding from all of it is physical, not learned: ground distance is about 0.91 of wheel distance under power. That is one scalar.

What it cost on the car [bag]: with dyn-v0.7p the sample count sat at the 128 floor for the whole of run 1, the solve was still 9.4 ms median, 52 ms p99 and 210 ms worst case, the track the planner used was up to 1.16 s old, and the planner was BLOCKED on 68% of ticks. The same car with dyn-v0.1 and RT scheduling solved in 5.4 ms median, 6.8 ms p99, 8.8 ms worst, at the full 512 samples.

Two process faults made this a car problem instead of a desk problem: the bundle's solve time was never measured on the Jetson before the session (the overnight log lists it as "Not done"), and the full prototype had not run end to end even in simulation until 2026-11-25, after its car checklist was written [docs].

Verdict: **wrong investment, not wrong structure.** The bundle format, golden rollouts and refuse-on-mismatch loading are good engineering and stay. The MLP residual is over-engineering for 1.3 m/s; nothing in the literature supports it in this regime [S16, S20, S26]. The held-out dynamics sets have been scored four to six times, so they are no longer held out.

#### C. Planner

The MPPI core works. With dyn-v0.1 it drove 20-lap runs with zero safety brakes and a best lap of 4.69 s. The problems are in what was built around the core:

1. **A two-class "stand or move" decision inside the solver** (`mppi.cpp:519-541`). Samples are split into those that move and those that stand; "standing still is the default" and the plan moves only if the best moving sample beats the best standing one by `move_margin` (0.3 cost units). The weighted mean is then taken inside one class. This was meant to stop creep and flicker at rest. At speed it means a small change in the cost landscape flips the whole plan to speed zero.
2. **BLOCKED is declared the same tick, with no hold** (`planner_logic.cpp:325-334`: `AllCollide` and `BelowSpeedFloor` return at once; only `WheelStalled` and `GateRefusing` have hold times). BLOCKED publishes speed 0 (`planner_logic.cpp:173-176`).
3. **Hard rejection of colliding samples** (`mppi.cpp:498-500`, `537`, `546`, `562`): a colliding sample gets no weight at all, and if all collide the output is speed 0 (`mppi.cpp:514-517`). This is the failure Biased-MPPI documents [S31]. In the 2026-11-30 bag it did not fire (collision fraction stayed at 2 to 7%); the blocks were all `BelowSpeedFloor`. It is still the cause of the known stall in a 0.67 m gap [docs].
4. **A stall of one tick restarts the speed ramp from zero** (`planner.cpp:652-672`, `gap_reset_s` 0.05 s, and the follow-the-gated-speed rule at `planner.cpp:806-814`). The intent is to stay inside the safety node's rate limiter after its watchdog braked. The effect is that a 73 ms scheduling gap becomes a 0.4 s throttle cut.
5. **Reverse recovery is reachable from a timing fault** (`planner.cpp:430-453`, `recovery.cpp`). In run 1 the car reversed four times and ended in `RecoveryExhausted` for 557 ticks because stale inputs looked like "nothing drivable" [bag].
6. **Size.** 9,733 lines in `racer_planner` including headers [code]; 107 declared node parameters (`mppi_planner_node.cpp`); 11 cost terms (`mppi.hpp`, `CostBreakdown`); six D v1 variants (K1 to K6) wired through the launch file as planner cost switches (`pnp.launch.py:503-603`). Each K variant was a patch for an interaction with the safety gate found in simulation.

What was tuned and why: the gate-aware cost and the gate barrier (K3s to K6) exist because the lap value term pushed the car into the safety node's TTC warning band; the confidence ramps exist because the track can be stale; the sample budget exists because the solve can be late. Each is a reasonable local answer. Together they are a planner whose behaviour nobody can predict from its parameters.

Verdict: **the core is sound; the shell around it is architectural debt.** Items 1, 2, 4 and 5 are structural (the wrong response to a degraded input). Sample count, horizon and weights are tuning and are roughly fine.

#### D. Lap memory

| Version | What it is | Car result |
|---|---|---|
| D v0 | Lap cap: start 0.5 m/s, +0.1 per clean lap, one step down on an unclean lap (`cap_schedule.py:83-95`) | Reaches 1.3 by lap 9 to 14; laps then match the fixed cap |
| D v1 registered | Per-station speed bound + cost-to-go from clean laps (`engine.py`, `station_set.py`) | Sim only |
| K1 to K6 | D v1 plus planner cost switches and reset rules | K6 drove on 2026-11-30: best 4.69 s; one reset; slow laps after TTC advisories |

`racer_laps` is 7,591 lines of source and about 13,000 lines of tests [code]. Nine sim batteries (B4 to B12, about 580 runs) were run for it [docs]; B11 and B12 both ended "unsafe in sim".

What worked: the station frame (odometry distance since the last crossing, rescaled to a reference lap length) is the right idea and matches the spatial grip maps in the literature [S44, S45]. The S5 "hold on a doubtful lap" rule is sensible.

What failed:

- The cap ramp costs 8 laps and roughly 35 s on a track where the ceiling was safe from lap 1.
- The D v1 value term had to be fenced in by K3s to K6 because it fights the safety gate.
- `reset_on_change` (below, complaint 3).
- TTC *advisories* (severity 0, "no command change") create caution zones that last 100 laps (`K3S_TTC_ZONE_LAPS = 100`, `pnp.launch.py:508`; `engine.py:306-315`). In run 2 the best lap (4.78 s, lap 9) is followed by advisories at 366 s and 376 s and then eight laps at 5.1 to 5.5 s [bag]. The memory is learning to slow down where nothing happened (inference from timing; I did not decode the zone positions).
- A BLOCKED blip marks the lap unclean (`cap_schedule.py:31`, `engine.py:296-297`), so planner twitch feeds straight into lap learning. Run 2 lap 15 is unclean for exactly that reason [bag].

Verdict: **architectural.** The station frame is right; the learning rule (a value function that changes the planner's objective, plus global resets) is wrong for this car. It should be a speed profile, nothing more.

#### Lap source (camera counter)

A 64 x 48 grey thumbnail of every frame is compared with a reference frame taken at the start, and a lap is counted when similarity crosses 0.80 (`racer_perception/lap_counter.py:65-66`, state machine at lines 14-27). About ten days and fourteen design revisions went into lap detection (camera counter, start-scan gate v1 to v3f, keyframe ring, camera source 51 to 51c, driving reference) [docs]. The LiDAR gates all failed their batteries.

Verdict: **right sensor, wrong decision rule** (complaint 4).

#### Safety and timing

The safety node is fine and I propose no change to it in the core plan. It did its job in run 1: thirteen watchdog brakes while the planner stalled [bag]. Two observations:

- The one obstacle brake of the session (run 4, 899.2 s) was a TTC of 0.588 s against a 0.600 s threshold, held for one 20 ms cycle, with 0.17 to 0.19 m of plan clearance and no contact [bag]. It is a correct brake by the node's rules and a marginal one in fact. The damage came from what the other layers did with it.
- RT scheduling works: run 4 (`rt_sched` on) had zero budget cuts and a worst solve of 8.8 ms, against 92 cuts and 37.6 ms in run 2 [bag].

### 4.2 Per car complaint

#### Complaint 1: the full learned stack is too heavy; stops, reverses, gets stuck

Chain, each link measured in run 1 [bag]:

1. dyn-v0.7p evaluates an MLP on every rollout step (512 x 30 = 15,360 evaluations per solve at full count). The budget cut samples to the 128 floor within seconds and they stayed there (4,757 of 4,788 ticks).
2. At 128 samples the solve was still 9.4 ms median with a 52 ms p99; 15% of solves exceeded 15 ms. Jetson load was about 7 on 6 cores.
3. Everything else starved: `/pnp/local_track` period reached 467 ms, track age 0.44 s at p90 and 1.16 s worst; the planner's own tick gap reached 406 ms; thirteen watchdog brakes fired.
4. Track age above 0.25 s lowers confidence, above 0.60 s zeroes it (`planner_logic.hpp:98-99`). Confidence was below 1 on 47% of ticks and zero on 7%.
5. With low confidence the solver's standing class won; the reason code is `BelowSpeedFloor` on all 26 BLOCKED episodes (longest 24 s). No episode was `AllCollide`.
6. BLOCKED with the wheels stopped starts reverse recovery (`planner.cpp:430-453`): four reverses, then `RecoveryExhausted` for 557 ticks. That is "stuck, not moving".

Classification: steps 1 to 3 are a **process** fault (no Jetson benchmark before the session) on top of an unnecessary model. Steps 4 to 6 are **architectural**: stale input is treated as an obstacle. The right response to "my inputs are late" is to slow down along the last good plan, never to reverse.

Also measured: `foxglove_bridge` created and destroyed a subscription to `/camera/usb/image_raw/compressed` several times a second throughout the runs (visible in `/rosout`) [bag]. That is the app's camera preview. It adds DDS discovery and image transport work on the car while it is racing. I could not measure its cost [unverified]; it should be off during runs.

#### Complaint 2: wheel twitch or clicking, with or without RT scheduling

The session notes blame BLOCKED blips. The bag shows three separate mechanisms, and BLOCKED is only one:

| Mechanism | Run 2 | Run 3 | Run 4 (RT on) | Code |
|---|---|---|---|---|
| (a) BLOCKED blip, speed command 0 for 0.04 to 0.3 s | 1 | 0 | 4 | `mppi.cpp:532-541`, `planner_logic.cpp:325-334`, `:173-176` |
| (b) Late tick or 1-cycle safety brake, then ramp restart from near 0 | 1 | 1 | 1 | `planner.cpp:652-672`, `:806-814` |
| (c) Gated steering steps larger than the planner's own rate limit | 61 | 33 | 1 | planner and safety timers are asynchronous |
| Hard speed dips seen on `/drive` | 2 | 3 | 5 | |
| Wheel-speed lock events (odometry reads under 0.1 m/s for a sample or two at speed) | 1 | 1 | 6 | |

All counts [bag]. Worked examples:

- **Run 2, 392.86 s** (mechanism a): track confidence dipped 1.0 to 0.8 to 0.6, the cap fell 1.30 to 1.14, the speed command went 1.17, 0.82, 0.70, then BLOCKED and 0 for 0.16 s at 0.84 m/s. This made lap 15 unclean.
- **Run 2, 386.0 s** (mechanism b): one planner tick was 73 ms late. No safety event fired. The command went from 1.16 to 0.08 m/s and climbed back over 0.4 s.
- **Run 4, 931.7 s and 950.5 s** (mechanism a): clearance 0.33 m, confidence 1.0, no collisions, cap 0.75 to 0.83. The only active cost terms were `lap_trust` and `lap_terminal`. The command decayed from 0.47 to 0.30 and the plan flipped to the standing class. The wheel speed then read 0.02 to 0.03 m/s: the wheels locked from 0.6 m/s. This is the lap profile's speed bound, after the reset, interacting with the stand-or-move switch. It is the "car randomly became super slow" complaint and the twitch complaint at once.

RT scheduling fixed (c) and the solve spikes, which is why the twitch changed character but did not go away: (a) is logic, not timing.

Classification: **architectural** (a class switch and an instant zero command in the middle of a continuous controller), plus a **tuning** fault (confidence age ramp set tighter than normal latency).

What I could not confirm: which of the three the owner hears as "clicking". Mechanism (a) locks the driven wheels, which is audible; (c) is a servo stutter. P1's tooling counts each separately so the next session settles it.

#### Complaint 3: one safety brake throws away all lap learning

Root cause [code]: `engine.py:320-323`. On an obstacle brake, if `reset_on_change` is set and the station bound here is above the lap-1 cap, `self.reset("brake_where_bound_above_lap1_cap")` runs. `reset()` (`engine.py:599-609`) clears every stored lap and rebuilds the cap schedule at 0.5 m/s. `reset_on_change` is `True` for every K variant (`pnp.launch.py:500`, `_DV1_COMMON_LAP`).

The trigger in run 4 was the 20 ms, 0.588 s TTC brake described above. The car then drove 13.1, 11.0, 10.0 and 10.9 s laps.

Correction to the dossier: it lists this reset under D v0. It is not in D v0. D v0 drops the cap one step (`cap_schedule.py:92-95`). The reset belongs to the D v1 K variants only.

Classification: **architectural.** A global reset on a local event contradicts the safe-set idea the layer is named after [S38] and the per-position practice in [S44, S15].

#### Complaint 4: the camera lap counter misses crossings

Root cause [code, bag]: a fixed similarity threshold of 0.80 on a single whole-frame match (`lap_counter.py:65-66`). The similarity trace is a spike about half a second wide. In run 3 the true peaks ranged from 0.83 to 0.95; the missed crossing (about 674.5 s) peaked at 0.763. Nothing else within that lap exceeded 0.53. The crossing was plainly there; the rule threw it away for missing a constant by 0.04.

Why peaks sag: the reference is one frame; the car's line and speed change as it learns (lap length moved from 6.2 m to 5.3 m on 2026-11-22), so the view at the line changes, and motion blur grows with speed. Counter-clockwise is worse because the reference was taken standing (decision 22, [docs]). The "driving reference" option improves this in replay and is off by default.

Secondary: the node processes 30 frames per second at about 7 ms each and still drops about 135 frames per 10 s (`/rosout`, [bag]); the camera publishes faster than the node consumes. `heading_turns` is `None` in every lap event of the session [bag], so the documented heading cross-check is not running.

Consequence when it misses: a 13.94 s "lap" of 10.6 m, a doubtful-lap hold, and slow laps after it.

Classification: **architectural in the decision rule** (threshold instead of "best match where I expect the line"), not in the sensor.

#### Complaint 5: lap learning barely beats a fixed cap

Three facts [code, bag, docs]:

1. At its ceiling, D v0 *is* the fixed cap. It only moves one number, and that number saturates at `v_max`.
2. The comparison in the notes is confounded. The fixed-cap run (5.04 to 5.55 s) used geometric perception. The 4.7 to 4.8 s runs used net v2. The like-for-like pair is geometric D v0 (best 5.10 s) against geometric fixed cap (best 5.04 s): no gain. A net v2 fixed-cap run was never driven.
3. D v1 K6 is not faster than D v0 on the same stack: best 4.69 s against 4.72 to 4.84 s, with typical laps of 5.0 to 5.3 s in both.

So the measured contribution of lap learning on the car is zero at best, and negative once the ramp laps are counted. The reason is the ceiling: a 5.4 m lap at a constant 1.3 m/s takes 4.15 s. The car already does 4.7 s. There is half a second left at this cap, and it is in the path through the corners, not in a speed profile.

`v_max` is 1.3 m/s because dyn-v0.1 states its data covers speeds up to 1.3 and the planner refuses a cap above a bundle's range. The VESC limit is higher: `throttle_full_scale_mps` is 3.12 (`config/vehicle_params.yaml`, 0.17.0 note). The ceiling is a data-coverage rule, not a hardware limit.

Classification: **the wrong thing was being learned.** With the cap binding, there is nothing for a speed learner to find. Raise the envelope (P4) or accept the lap time.

#### Complaint 6: learned versions that win offline rarely change what runs on the car

- The offline metrics are not the car's objective. A 25% lower 1 s position error (dyn-v0.10) or a 0.07 m lower centre error (net v2) does not map to lap time when lap time is cap-limited and the planner replans 50 times a second. The project's own oracle test showed this for perception.
- The sim plant is built from the same dynamics models, so simulation cannot rank them [docs, dossier].
- Car sessions are rare (three with D driving), so almost all selection happened on proxies.
- Gates were written per version, and when a version failed, a new version got a new gate. That is 22 pre-registrations in `evaluation/prereg/` and 44 briefs for one car on one track.

Classification: **process.** See 4.3.

#### Complaint 7: battery voltage reading and override prompt

Not investigated in code. The app reads at least 0.7 V below the charger on the same pack (issue 273). The bag has several rail topics (`/telemetry/rail_voltage_v`, `/telemetry/vesc/voltage_v`, `/telemetry/rail/vdd_in/...`) [bag]; which one the app's low-battery check uses, and whether it is measured after a diode or regulator drop, is [unverified]. Fix in P1: compare the VESC input voltage, the Jetson rail and a multimeter at rest, pick the VESC input voltage as the pack reading, and put any calibration in the driver config, not in the app.

### 4.3 Where the process slowed progress

- **Research acceptance machinery used as the debugging loop.** The 2026-11-18 outside review said this in those words, and decisions 17 to 20 fixed it for one milestone. Decision 27 then unfroze A, B and D v1 five days later, and the overnight of 2026-11-23 ran six parallel workstreams again [docs].
- **Sim batteries stood in for car laps.** About 580 battery runs for D, on a simulator whose plant is the model under test, against roughly 150 autonomous laps on the car in total.
- **Nothing gated on the Jetson.** The one check that would have caught the 2026-11-30 run 1 failure, a solve-time benchmark on the real board under real load, did not exist as a gate.
- **Defaults were set by exception.** K3s became prototype default on 12 dev runs with zero TTC engagements; other seeds then gave 34 warnings. K6 failed its own rule and B12 and became default by decision 40 [docs]. With `reset_on_change` and 100-lap advisory zones riding along, the prototype default carried two behaviours nobody had seen on the car.
- **Test weight.** About 3,050 colcon tests and a 100% branch-coverage gate on the safety node are right for the safety node. `racer_laps` carrying 13,000 lines of tests for logic that was replaced six times is cost with no matching benefit.

What the process got right and should keep: refuse-on-mismatch bundles, the safety layering, every run logged, classical switches for every learned part, and honest "FAIL" records.

### 4.4 Where the dossier and notes are wrong or generous

1. D v0 does not reset memory on a brake; the D v1 K variants do (4.2, complaint 3).
2. "Best laps about 4.7 s with ... D v0 or D v1 K6; a fixed cap gave 5.0 to 5.1 s" compares different perception backends (complaint 5). It reads as a learning gain; it is not evidence of one.
3. "Sample budget halves when a solve exceeds 15 ms": it halves when 3 of the last 25 solves do (`planner_logic.hpp:353-358`). Minor.
4. "Node logs were lost with the container": `/rosout` is in the bag with 8,881 records, including every planner state change and budget change. The post-run report in P1 reads it.
5. Session notes: "Clicking persists: planner state 1 -> 5 blips". True for run 4 (four blips) but run 3 had none and still clicked. Two other mechanisms exist (complaint 2).
6. The roadmap still says "GATE GP3 PASSED" in one place and "NOT MET" in another, and has no entry after 2026-11-18 [docs].
7. The overnight log blames session 2's timing brakes on "net CPU" and later measures the net as cheaper than the geometric tracer [docs].
8. The dossier's "mapped raceline tracker (classical ceiling) 5.6 s" is no longer a ceiling: it was measured on 2026-11-13 and the mapless stack now laps a second faster. It needs re-measuring at today's cap or it should stop being called a ceiling.

### 4.5 Assumptions I could not confirm

- I analysed only the 2026-11-30 bag. Session 1 and 2 numbers are from the notes and logs via a digest.
- I did not read the B11 and B12 notes (they are on unmerged branches).
- The corner radii and lane width of the track are not recorded anywhere I found; lateral acceleration figures below are estimates.
- Whether net v2's faster laps come from a tighter path is an inference from lap lengths.
- The CPU cost of the Foxglove camera preview churn is unmeasured.

---

## 5. Phased plan

Rules for every phase:

- One implementer, one branch at a time, on the critical path. The car drives at the end of each phase.
- "Car scorecard" below means: same track, same day, 10 laps clockwise and 10 counter-clockwise per configuration, reporting lap 1 time, median of laps 2 to 10, best lap, safety brakes by source, speed dips, lap-count errors against a hand count. One page. Baselines on the same day: fixed cap 1.3 with the same perception.
- Sim is a smoke test: six runs (stadium and one T-family track, both directions, one unseen variant), pass means 22 laps with no contact and no state other than DRIVING after lap 1.
- Safety node source is not touched except through an approved brief (two optional briefs are named in P1).

### P1. See it, then make it dependable

**Goal.** A live view of every layer, a one-command report from a bag, and removal of the five faults that made 2026-11-30 unreliable. It comes first because every later phase is tuned through this tooling, and because the fixes are small and local.

**Build: tooling**

1. `pnp_monitor_node` (new, Python, in `ros_ws/src/racer_tools/racer_tools/`). Subscribes to `/pnp/planner/status`, `/pnp/planner/timing`, `/pnp/perception/status`, `/pnp/lap/status`, `/pnp/lap/guidance`, `/lap/status`, `/safety/events`, `/safety/cycle`. Publishes one JSON string on `/pnp/monitor` at 5 Hz and prints one line per second:

   ```
   A net-v2 age 0.17s conf 1.00 valid 15 | C DRIVE solve 5.4/6.8ms n=512 lim=cap blk=0 dips=0 | D lap 7 cap 1.24 resets 0 zones 1 | LAP sim 0.12 win closed | SAFE wd 0 ttc 0 | load 3.1
   ```

   Fields: perception backend, track age, confidence, valid stations; planner state, solve p50 and p99 over the last second, samples, speed limiter, block reason with a running count per reason, count of command dips (speed command falling by more than 40% in one tick while moving); lap number, cap, reset count and last reset reason, zone count; lap similarity and whether the expected window is open; safety brakes by source; 1-minute load average. The Racer app shows `/pnp/monitor` as a status strip (one panel in `tools/racer_app/web`; rebuild the desktop bundle).
2. `tools/pnp_session_report.py run --bag <dir>` (new subcommand in `tools/pnp_session/`, reusing `bagread.py`). One command, one Markdown page per run segment: lap table (time, length, cap, clean, similarity peak), state histogram, BLOCKED episodes with reason, duration, speed before, confidence and the active cost terms, command dips with cause (blocked, tick gap, safety event), steering double-steps, solve time and sample histogram, track and scan age percentiles, safety events by source and duration, lap-memory resets and zones from `/pnp/lap/status`, and every WARN-or-higher `/rosout` line grouped by text. Everything in section 4.2 of this report came from exactly these fields, so the report is known to be sufficient.
3. `tools/jetson_load_bench.sh` (new): on the car, on a stand, with cameras, LiDAR and the recorder running, run `ros2 run racer_planner mppi_bench --bundle <dir> --samples 256 --solves 2000 --background-load` and print p50, p99 and worst. **A bundle or planner build whose p99 is above 8 ms at 256 samples does not go on the floor** [est; the planner's own restore threshold is 6 ms and its cut threshold 15 ms].

**Change: fixes**

| # | Fault | Change | Files |
|---|---|---|---|
| F1 | Heavy default | Car profile `lean`: dyn-v0.1, `dynamics_fast_mlp` false, `rt_sched` on, `lap_mode` v0. `prototype` stays selectable | `racer_bringup/launch/pnp.launch.py` (`PROFILES`) |
| F2 | Instant BLOCKED | `BelowSpeedFloor` and `AllCollide` must hold for 0.30 s [est] before the state is BLOCKED. Until then the state stays DRIVING and the command decelerates along the last valid plan at the vehicle's stop deceleration (from bindings) | `planner_logic.cpp:321-342`, `planner.cpp:429-454` |
| F3 | Stand-or-move at speed | The class preference applies only when measured speed is under the floor. Above it, the mean is taken over all clean samples | `mppi.cpp:519-552` |
| F4 | Reverse on stale input | Recovery may start only if the scan and track are fresh, the last three solves were on time and the wheel speed has been under 0.05 m/s for 1.0 s [est] | `planner.cpp:430-453`, `recovery.cpp` |
| F5 | Confidence too tight | `conf_age_full_s` 0.25 to 0.35, `conf_age_zero_s` 0.60 to 0.80 [est from bag: normal p99 age 0.24 s] | launch parameters only |
| F6 | Global reset | A brake never clears stored laps. In v0: one cap step down (as today). For v1 variants: `reset_on_change` false for the brake trigger; `ttc_warning_zone_laps` 100 to 2 | `pnp.launch.py:495-603`, `engine.py:320-323` |
| F7 | Slow ramp | `v_lap1_mps` 0.9, `v_cap_step_mps` 0.2 [est; a fixed 1.3 from lap 1 was clean on 2026-11-23] | launch parameters |
| F8 | Missed laps | Windowed peak rule (below) | `racer_perception/lap_counter.py` |
| F9 | Background load | Camera preview off while a run is active; lap counter at 15 Hz outside the window | `tools/racer_app`, `lap_counter_node.py` |
| F10 | App | Show all K variants; battery reading per complaint 7 | `tools/racer_app/web` |

F8 in detail. Keep the thumbnail similarity. Replace the decision:

- After lap 1, with reference length `L` (median of the last three laps, as the code already keeps), a crossing window opens when distance since the last crossing reaches `0.80 L` and closes at `1.25 L` [est].
- Inside the window, track the running maximum. When similarity has fallen 0.15 below the maximum, or the window closes, the maximum is the crossing if it is at least 0.60 [est from bag: true peaks 0.76 to 0.99, off-line maxima at most 0.59].
- If the window closes with no qualifying peak, declare a **dead-reckoned crossing** at distance `L`, flag the lap `anchor=odometry`, and keep the station frame running. Lap memory treats such a lap as "hold". Two in a row raise a warning in the monitor.
- Lap 1 keeps today's rule (threshold 0.80, minimum 3.0 m) because no length exists yet; turn on the existing `driving_reference` so that from lap 2 the reference is a frame taken at speed.

This is the AMZ pattern (travelled-away, returned-home, confidence) with distance in place of a SLAM pose [S13].

**Optional safety briefs (owner approval needed; not required for P1 to pass)**

- S-A: rate-limit reference after a brake shorter than 100 ms becomes the larger of the previous output and the measured wheel speed, so the planner need not restart its ramp from zero. Evidence to attach: the 386.0 s and 899.2 s events.
- S-B: a TTC brake requires two consecutive cycles under the threshold [est]. Evidence to attach: a replay of all session bags through `tools/replay_safety.py` showing which brakes it would have changed.

**Target numbers**

| Item | Target | Basis |
|---|---|---|
| Solve at 512 samples, dyn-v0.1, RT on | p50 6 ms, p99 8 ms | measured 5.4 / 6.8 ms, run 4 |
| Track age | p99 under 0.30 s | measured 0.23 s |
| BLOCKED episodes per 20 laps | 0 | est |
| Command dips per 20 laps | at most 1 | est |
| Lap-count errors per 20 laps, each direction | 0 | est |
| Memory resets | 0 | by construction |
| Lap 1 | under 8 s | est from 0.9 m/s over 5.4 m |
| Median lap 2 to 10 | at most 5.2 s | measured 5.0 to 5.3 s today |

**Acceptance: sim**

```
# unit and node tests for the touched packages (in the ros-dev image, ROS_LOCALHOST_ONLY=1)
.github/scripts/ros_build_test.sh
.github/scripts/l5_pnp_test.sh
# one smoke run per track and direction (add --reverse for clockwise)
python3 tests/l5_reactive_bench/track_family_runner.py --track stadium --driver pnp \
  --pnp-profile lean --pnp-models-dir <models> --plant-bundle <dyn-v0.1 dir> \
  --car params --seed 11 --stop-after-laps 22 --duration 240 --out result.json
# replay the 2026-11-30 bag through the planner: F2 and F3 must remove the 392.86, 931.7 and 950.5 s blocks
uv run --project tools python tools/pnp_replay.py <bag> --dynamics-bundle <dyn-v0.1 dir> --out replay.json
# replay the lap counter on the 2026-11-30 and 2026-11-22 bags: every hand-counted crossing found, none extra
uv run --project tools python tools/lap_replay.py <bag>
```

The runner's exact flag set is in `tests/l5_pnp/test_prototype_profile.py`; a `lean` profile name is new in this phase. New unit tests: debounce timing for F2, class rule for F3, recovery preconditions for F4, the window rule for F8 including the 0.763 case taken from the bag as a fixture.

**Acceptance: car**

1. On the stand: `jetson_load_bench.sh` passes; the monitor shows every field live.
2. Scorecard, `lean` profile, net v2 and then geometric. Watch the monitor line: `blk` stays 0, `dips` at most 1, `resets` 0, `n=512` constant.
3. `pnp_session_report.py run` on the bag shows: no state other than DRIVING after the start, lap count equal to the hand count in both directions, zero resets.
4. Then run `profile:=prototype` with dyn-v0.1 once, to confirm F2, F3 and F6 removed the run 4 behaviour.

**Risks and fallbacks**

- F3 could bring back creep at rest. It is limited to measured speed above the floor; if the car creeps at the start, raise the speed threshold.
- F2 delays a genuine stop by 0.3 s. The safety node's TTC gate is unchanged and is the real stop. If the report shows a safety brake that F2 delayed the planner from pre-empting, shorten the hold to 0.15 s.
- If lap counting still misses with the window rule, print a marker (see section 8, question 3). Do not start another LiDAR gate.

### P2. A simple driver, and a planner that cannot return nothing

**Goal.** Add the pursuit driver, use it three ways (baseline, MPPI fallback, MPPI sample), and cut the planner to a lean cost. It comes second because P3's speed profile needs a controller whose speed behaviour is predictable, and because it gives the first-lap behaviour the project is named for.

**Build**

1. `racer_planner/src/pursuit.cpp` and `include/racer_planner/pursuit.hpp` (about 250 lines, pure functions, no ROS). Input: the projected local track already built by `local_track.cpp`, measured speed, the cap.
   - Steering: pure pursuit to the centreline point at lookahead `L = clamp(0.35 + 0.30 v, 0.40, 0.90)` m [est; affine-in-speed lookahead is the MAP and adaptive pure pursuit practice, S27, S33], then the existing output low-pass and slew.
   - Speed: the law in section 3. Curvature from three-point fits over the visible stations; `a_lat` starts at the planner's existing `a_lat_max_mps2` 2.0; sight distance from the existing distance field along the pursuit arc; stop deceleration from the bindings.
   - Roll the car state forward by the measured delay before computing (the planner's existing delay ring).
2. Driver switch in `mppi_planner_node`: `driver:=mppi|pursuit` (default `mppi` until the gate below). Same node, same state machine, same status messages, so the monitor and report work for both.
3. In the solver: the pursuit command sequence becomes structured sample 2 (the structured block at `mppi.cpp:395-402` already holds constant arcs), and a pure braking sequence becomes sample 3. If the final mean fails its collision check, the fallback order is best clean sample, then pursuit, then brake [S31].
4. Lean cost: keep progress, clearance (graded), boundary, lateral acceleration, steering rate, terminal stop. Turn off `w_gate`, `w_gate_barrier`, `lap_terminal`. The lap bound stops being a cost and becomes the cap. Samples 256 [est; S29 raced with 50].
5. Perception default: run the scorecard with geometric and with net v2 under the pursuit driver; choose by median lap, ties to geometric.

**Target numbers**

| Item | Target | Basis |
|---|---|---|
| Pursuit compute | under 0.5 ms | est |
| MPPI solve at 256 samples | p99 under 6 ms | est from 6.8 ms at 512 |
| Lap 1, no cap schedule (`lap_mode:=observe`) | under 6.0 s | measured 5.55 s at fixed 1.3 on 2026-11-23 |
| Median lap, either driver | at most 5.0 s | measured 5.0 to 5.3 s |
| Safety brakes in 20 laps | 0 obstacle, 0 watchdog | measured in runs 2 and 3 |

**Decision rule, fixed now:** after the scorecard, `pursuit` becomes the default driver unless `mppi` is more than 3% faster on median lap with no more brakes. If pursuit wins, MPPI is frozen behind the switch.

**Acceptance: sim**

```
python3 tests/l5_reactive_bench/track_family_runner.py --track stadium --driver pnp --pnp-profile lean \
  --planner-params-json '{"driver": "pursuit"}' ... --stop-after-laps 22 --out pursuit.json
# and the same with "driver": "mppi"; plus the narrow-gap case OD that stalls today
```

Pass: 22 laps, no contact, all DRIVING; case OD completes with either driver (the injected samples are what fix it). New unit tests for `pursuit.cpp` (straight, constant arc, S-bend, one wall missing, sight-limited stop).

**Acceptance: car.** Scorecard for four configurations (driver x perception). Watch `lim=` in the monitor: it should read `cap` on straights and `curv` or `sight` into corners. The report must show the speed command as a smooth curve with no dips.

**Risks and fallbacks**

- Pursuit cuts the inside of a tight corner because the 10 Hz centreline is 0.15 s old. Fix in order: shorten the lookahead floor to 0.35 m, then offset the target by the delay roll-forward, then keep MPPI as default for that track.
- The speed law trips the safety node's TTC gate on corner entry. The sight term uses the same stop model as the gate, so add 0.1 s of headroom to it before touching anything else.
- If neither driver holds 5.0 s, the limit is the cap, as section 4 argues; go to P4 sooner.

### P3. Lap memory as a speed profile

**Goal.** Replace D v1's value function with a per-station speed scale that rises on clean ground and backs off only where something happened. It comes third because it needs P1's lap anchor and P2's predictable speed law.

**Build**

1. `racer_laps/src/racer_laps/speed_profile.py` (new, about 300 lines, numpy only) and a `lap_mode:=profile` branch in `lap_memory_node.py`. Reuse the existing station frame and `LapGuidance` message (per-station bound arrays at 0.10 m spacing already exist).
2. State per 0.10 m station bin over the reference length `L`: `mu[s]` (scale on lateral acceleration, start 1.0), `v_clean[s]` (highest speed driven through this bin on a clean lap), `kappa[s]` (curvature driven, from steering angle and the yaw gain table), `clear[s]` (lowest plan clearance seen).
3. On each clean lap close:
   - `mu[s] *= 1.08` where the lap's clearance at `s` was above 0.12 m and no event touched `s`, up to `mu_max` 2.5 [est; proportional increase per lap follows S44's lap-to-lap update, values mine].
   - `v_ref[s] = sqrt(mu[s] * a_lat0 / |kappa[s]|)`, capped at `v_max`, then a backward pass with the stop deceleration and a forward pass with the acceleration limit, wrapped over two laps [S43].
   - Never publish more than `v_clean[s] + 0.25` m/s [est]: a trust region on what has actually been driven, which is the safe-set idea in one line [S38].
4. On an event at station `s*` (obstacle brake, BLOCKED longer than 0.3 s, clearance under 0.08 m): `mu[s] *= 0.80` for `s` in `[s* - 1.0 m, s* + 0.3 m]` [est; the cause is entry speed upstream], hold those bins for 2 laps, change nothing else. TTC advisories lower nothing; they only stop the rise in that window for one lap.
5. A lap anchored by odometry, or outside 0.75 to 1.5 of `L`, updates nothing.
6. Lap 1 has no profile: the speed law's sight and curvature terms govern. The cap schedule is retired.
7. Persist the profile to the run directory each lap (the node already saves station sets), so a run can be studied and, later, resumed.

**Target numbers**

| Item | Target | Basis |
|---|---|---|
| Lap 2 | within 10% of the fixed-cap median | est |
| Median of laps 5 to 10 at `v_max` 1.3 | at most 4.9 s | est; honest expectation is a small gain at this cap |
| After one brake | next lap within 0.5 s of the lap before the brake | est |
| No lap after lap 1 slower than lap 1, absent a missed anchor | required | by construction |

**Acceptance: sim.** The six-run smoke battery with `lap_mode:=profile`, plus one run with a brake injected at a fixed station on lap 6 (the runner can place an obstacle; if not, a unit test drives the profile class with a scripted event). Pass: lap 7 slower than lap 5 only inside the backoff window, and lap 9 back within 2%.

**Acceptance: car.** Scorecard for `observe` (fixed cap), `v0` and `profile`, same perception and driver. The report plots `v_ref(s)` per lap. Then one deliberate test: a person steps a box toward the track edge on lap 6 to force one brake; the report must show the local dip and recovery.

**Risks and fallbacks**

- Station drift within a lap smears the profile. Bins are 0.10 m and odometry scale error is a few percent of 5.4 m, so smoothing over 0.3 m covers it; if not, anchor a second time mid-lap with a second reference frame.
- No gain at 1.3 m/s. That is the expected result if the cap binds. It is still the right structure for P4, and it removes the 8-lap ramp.

### P4. Raise the speed envelope

**Goal.** Make room for the profile to matter. It comes fourth because it is the first phase that raises risk, and it needs the monitor, a dependable stop behaviour and local backoff in place first.

**Build and change**

1. No new model class. Refit dyn-v0.1's handful of physical parameters with the existing fitting code in `training/racer_pnp_dynamics` on bags that include the higher speeds, and publish it as a new bundle with a wider stated validity. Add the ground-speed scale (0.91) as a bundle scalar, which format 1.2.0 already allows.
2. Coverage rule for validity: a session may raise `v_max` by at most 0.3 m/s above the highest speed already in a fitted bundle's data [est]. The planner's refusal above bundle validity stays as it is.
3. Before each step, replay the previous session's bags through `tools/replay_safety.py` at the new speed to see what the TTC gate would do. At 2.0 m/s a 0.60 s threshold is 1.2 m of clear path; in this room that may brake on every corner entry. If it does, that is an owner decision on `limits.ttc_*` through a safety brief, with the replay as evidence. Do not work around it in the planner.
4. `a_lat0` stays 2.0; `mu_max` does the exploring.

**Target numbers** [all est]

| Step | `v_max` | Median lap goal |
|---|---|---|
| 4a | 1.6 m/s | 4.5 s |
| 4b | 1.9 m/s | 4.2 s |
| 4c | 2.2 m/s | below 4.0 s, only if 4b was clean and the room allows |

**Acceptance: sim.** Smoke battery at each `v_max` with the refitted bundle as plant. Sim cannot validate the model here (the plant is the model); it only checks nothing breaks.

**Acceptance: car.** Scorecard at each step. Stop raising when the median stops improving, when obstacle brakes exceed 1 per 20 laps, or when the report shows the limiter is `curv` or `sight` everywhere and never `cap`.

**Risks and fallbacks.** Wheel slip grows and odometry distance drifts, which hurts the station frame and the lap window; widen the window to 0.75 to 1.35 `L`. Steering lag starts to matter; refit it from step responses. If the room is simply too small for more speed, stop here and say so; the result is still honest.

### P5. A second layout: the plug-and-play test

**Goal.** Show the same build drives a track it has never seen. It comes after the speed work because moving walls is the expensive experiment and should test the final design.

**Do.** Rearrange the room into a different shape (reverse direction is the cheap held-out case; a figure with a hairpin and a chicane is the real one). No retraining, no retuning. Run the scorecard with geometric and net v2. This is the one place a short pre-written rule is worth having: lap 1 completes without contact, median of laps 5 to 10 beats lap 1, zero resets, lap count correct.

**Acceptance: sim.** The existing unseen-variant tracks in the track family, both directions.

**Risks.** The net was trained on one room. If it fails here and geometric passes, the net is retired from the default and any future net must first win this test.

### P6. Stretch, ask first

Only after P5, and only if the owner wants more:

- **Path memory.** Store the driven line and widths per station and shift the pursuit target toward a minimum-curvature line inside the learned corridor [S46]. This is where the remaining corner time is.
- **MPCC.** Flagged as stretch in `CLAUDE.md`. On published evidence it is unlikely to beat tracking on this compute [S7, S19].
- **Unfreezing learned parts.** A learned part comes back only by beating its classical switch on the car scorecard on two layouts.

---

## 6. Tuning reference table

| Parameter | Starting value | Source or estimate |
|---|---|---|
| Control and solve rate | 50 Hz | owner constraint; ForzaETH runs control and estimation at 50 Hz [S15] |
| Solve budget | 15 ms hard, 8 ms p99 target | owner constraint; target est from measured 6.8 ms |
| MPPI horizon | 30 steps x 0.05 s | current; same as LP-MPPI on a real F1TENTH [S29] |
| MPPI samples | 256 (512 is affordable with dyn-v0.1) | est; S29 raced with 10 to 50; Nav2 uses 1000 to 2000 on x86 [S28] |
| Noise | AR(1), beta 0.8, sigma speed 0.15 m/s, steering 0.12 rad | current (`mppi.hpp`); smooth sampling per S29, S30 |
| Temperature | lambda 0.15 x (median - min) | current; keep |
| Collision cost | finite 1e4 with graded clearance; never an empty result | current weight; never-empty per S31, S28 |
| Structured samples | previous plan, zero noise, 27 arcs, pursuit, brake | current plus two; S31 |
| BLOCKED hold | 0.30 s | est |
| Recovery precondition | fresh inputs, on-time solves, wheel under 0.05 m/s for 1.0 s | est |
| `conf_age_full_s` / `conf_age_zero_s` | 0.35 / 0.80 s | est from measured p99 age 0.24 s |
| Pursuit lookahead | clamp(0.35 + 0.30 v, 0.40, 0.90) m | est; affine form per S27, S33 |
| Delay compensation | roll forward by measured command delay (existing ring) | S15 uses 0.25 s lookahead time for the same purpose |
| `a_lat0` | 2.0 m/s^2 | current `a_lat_max_mps2`; under the 0.5 mu g rule of thumb for kinematic validity [S17, secondary] |
| `mu` step up / down | x1.08 per clean lap / x0.80 on event | est; update form per S44 |
| `mu_max` | 2.5 | est |
| Backoff window | 1.0 m before to 0.3 m after the event | est |
| Trust region | `v_clean + 0.25` m/s | est; idea per S38 |
| Station bin | 0.10 m | current `GUIDANCE_SPACING_M` |
| Lap window | 0.80 to 1.25 of reference length | est; pattern per S13 |
| Lap peak floor inside window | 0.60, peak confirmed after a 0.15 fall | est from bag |
| Lap counter rate | 15 Hz outside the window, 30 Hz inside | est |
| Lap 1 speed | sight and curvature limited, up to `v_max` | S12, S3; fixed 1.3 was clean on 2026-11-23 |
| `v_max` | 1.3, then +0.3 per session | current; step est |
| TTC thresholds | 0.60 / 0.71 s, unchanged | `config/vehicle_params.yaml` |
| RT scheduling | on for safety and planner | measured: 0 budget cuts in run 4 |
| Scorecard size | 10 laps each direction per configuration | S15 uses 10; S3 uses 5 |

---

## 7. What to remove or simplify

Remove from the car default now (P1), keep in the repo behind switches:

- dyn-v0.7p and all residual bundles as defaults. Stop training dynamics residuals.
- D v1 K1 to K6 as the prototype default. `reset_on_change` on a brake. 100-lap advisory zones.
- The Foxglove camera preview during runs.

Stop doing:

- trackperc retrains (v10 and on) until P5 exists as a test.
- Lap batteries B13 and on. LiDAR lap gates of any kind.
- One pre-registration per model version. One short rule for P5 is enough.
- Parallel agents on the camera, lap, planner path.

Delete after the replacement has passed on the car:

- After P2: `gate_predictor.cpp`, `gate_binding.hpp` and the gate cost and barrier switches; the stand-or-move class code; `lap_terminal` and `lap_reward_mode`; the K variant table in the launch file. Target: planner parameters from 107 to about 40.
- After P3: `engine.py` value-profile paths, `safe_set.py`, most of `station_set.py`, `cap_schedule.py`, and their tests. Target: `racer_laps` source from 7,591 lines to under 2,000.
- After P1's lap rule holds for two sessions: `gate.py` (1,576 lines), `ring.py`, `scan_match.py`, `lap_detector.py` and the `start_scan` and `map_pose` lap sources, unless the mapped baseline still needs `map_pose`.
- `speed_adaptation.cpp` stays (it is the two-scalar adaptation); `dynamics_fast_mlp` and `dynamics_mlp_float32` go with the residuals.

Keep exactly as is: `racer_safety`, the mux, bundle loading with golden rollouts, `vehicle_params` bindings, the recorder, the geometric tracer, the planner's timing message and status message (they made this review possible).

---

## 8. Open questions and unverified assumptions

1. **Is 1.3 m/s the real problem?** I think the self-imposed ceiling is the binding constraint on lap time and on the whole "gets faster lap over lap" story. It is not one of the hard constraints in `CLAUDE.md`; it comes from bundle validity. P4 plans within the rule (extend validity with data). If the room cannot take 2 m/s, the honest headline is "clean first lap at 5.5 s, 4.6 s by lap 5", and that is a fine result.
2. **Is the TTC gate compatible with higher speed in this room?** Unknown until the replay in P4. This is the one place a constraint (safety thresholds) may cap the project. The plan asks for evidence first and an owner decision second.
3. **Would the owner accept a printed marker at the start line?** A sheet of paper with a fiducial costs nothing and makes lap detection trivial; Formula Student marks its line with cones [S12, unverified detail]. I have planned without it because "no map" reads as "no infrastructure", but it is the fallback if the window rule is not enough.
4. **Is "no behaviour cloning" hurting?** The only learned driver with a real unseen-track result on this class of car, TinyLidarNet, is behaviour cloning [S8]. I do not think the project needs it. I note it because the one learned-perception approach with real evidence is excluded and the one being attempted has none.
5. **Does the MLP-free plan conflict with the project's "ML thesis"?** The scope note in memory calls PnP a new ML thesis. This plan makes the learned parts ablations that must earn their place. If the point of the project is to exercise learned components, the owner should say so, and P5 becomes the test they must pass.
6. Which twitch mechanism the owner hears (4.2, complaint 2).
7. Track geometry (lane width, corner radii) is not recorded; all lateral-acceleration numbers are estimates.
8. Whether net v2's 0.3 s comes from path shape (4.1 A).
9. The battery reading path (complaint 7).
10. The 2026-11-22 and 2026-11-23 bags were not re-analysed; B11 and B12 notes were not read.
11. Sources marked "abstract only", "snippet" or "unverified" in section 9 were not read in full.
12. The exact `pnp_replay.py` and `lap_replay.py` invocations in P1 follow `docs/notes/pnp-replay.md` and the tool headers; I did not run them.

---

## 9. Sources

Mapless racing and perception

- [S1] Sezer, Gokasan. "A novel obstacle avoidance algorithm: Follow the Gap Method." Robotics and Autonomous Systems, 2012. https://dblp.org/rec/journals/ras/SezerG12 (details from snippets only)
- [S2] "The Disparity Extender Algorithm, and F1/Tenth." UNC team blog, 2019. https://www.nathanotterness.com/2019/04/the-disparity-extender-algorithm-and.html
- [S3] Tognoni et al. "DTR: Delaunay Triangulation-based Racing for Scaled Autonomous Racing." 2025. https://arxiv.org/abs/2505.24320
- [S4] Ye et al. "MCTR: Midpoint-Corrected Triangulation for Autonomous Racing via Digital Twin Simulation in CARLA." 2025. https://arxiv.org/abs/2508.12729
- [S5] Fazekas et al. "Evaluation of Local Planner-Based Stanley Control in Autonomous RC Car Racing Series." IEEE IV 2024. https://arxiv.org/abs/2408.15152
- [S6] Evans, Jordaan, Engelbrecht. "High-performance Racing on Unmapped Tracks using Local Maps." IEEE IV 2024. https://arxiv.org/abs/2401.17732 (simulation only)
- [S7] Evans et al. "Unifying F1TENTH Autonomous Racing: Survey, Methods and Benchmarks." 2024. https://arxiv.org/abs/2402.18558 ; code https://github.com/BDEvan5/f1tenth_benchmarks
- [S8] Zarrar et al. "TinyLidarNet: 2D LiDAR-based End-to-End Deep Learning Model for F1TENTH Autonomous Racing." IROS 2024. https://arxiv.org/abs/2410.07447
- [S9] Sun et al. "A Benchmark Comparison of Imitation Learning-based Control Policies for Autonomous Racing." https://arxiv.org/abs/2209.15073
- [S10] Brunnbauer et al. "Latent Imagination Facilitates Zero-Shot Transfer in Autonomous Racing." ICRA 2022. https://arxiv.org/abs/2103.04909
- [S11] Trumpp et al. "RaceMOP: Mapless Online Path Planning for Multi-Agent Autonomous Racing using Residual Policy Learning." https://arxiv.org/abs/2403.07129 (simulation only)
- [S12] Kabzan et al. "AMZ Driverless: The Full Autonomous Racing System." J. Field Robotics, 2020. https://arxiv.org/abs/1905.05150
- [S13] Valls et al. "Design of an Autonomous Racecar: Perception, State Estimation and System Integration." ICRA 2018. https://arxiv.org/abs/1804.03252
- [S14] Andresen et al. "Accurate Mapping and Planning for Autonomous Racing." IROS 2020. https://arxiv.org/abs/2003.05266
- [S15] Baumann et al. "ForzaETH Race Stack - Scaled Autonomous Head-to-Head Racing on Fully Commercial off-the-Shelf Hardware." J. Field Robotics, 2025. https://arxiv.org/abs/2403.11784 ; code https://github.com/ForzaETH/race_stack

Dynamics

- [S16] Kong, Pfeiffer, Schildbach, Borrelli. "Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design." IEEE IV 2015. https://nuhuo08.github.io/control/IV_KinematicMPC_jason.pdf (abstract only)
- [S17] Polack et al., the 0.5 mu g kinematic validity criterion, as cited in https://arxiv.org/pdf/1804.08290 (secondary; primary unverified)
- [S18] Dikici et al. "Learning-Based On-Track System Identification for Scaled Autonomous Racing in Under a Minute." RA-L 2025. https://arxiv.org/abs/2411.17508 ; code https://github.com/ForzaETH/On-Track-SysID
- [S19] Liniger, Domahidi, Morari. "Optimization-Based Autonomous Racing of 1:43 Scale RC Cars." 2015. https://arxiv.org/abs/1711.07300
- [S20] Hewing, Liniger, Zeilinger. "Cautious NMPC with Gaussian Process Dynamics for Autonomous Miniature Race Cars." ECC 2018. https://arxiv.org/abs/1711.06586 (simulation)
- [S21] Hewing, Kabzan, Zeilinger. "Cautious Model Predictive Control using Gaussian Process Regression." https://arxiv.org/abs/1705.10702
- [S22] Kabzan, Hewing, Liniger, Zeilinger. "Learning-Based Model Predictive Control for Autonomous Racing." RA-L 2019. https://research-collection.ethz.ch/handle/20.500.11850/389524 (snippet only)
- [S23] Jain et al. "BayesRace: Learning to race autonomously using prior experience." CoRL 2020. https://arxiv.org/abs/2005.04755 (simulation only)
- [S24] Williams et al. "Information Theoretic Model Predictive Control: Theory and Applications to Autonomous Driving." T-RO 2018. https://arxiv.org/abs/1707.02342
- [S25] Chrosniak, Ning, Behl. "Deep Dynamics: Vehicle Dynamics Modeling with a Physics-Constrained Neural Network for Autonomous Racing." RA-L 2024. https://arxiv.org/abs/2312.04374
- [S26] Xue, Zhu, Dolan, Borrelli. "Learning Model Predictive Control with Error Dynamics Regression for Autonomous Racing." ICRA 2024. https://arxiv.org/abs/2309.10716 ; code https://github.com/MPC-Berkeley/Racing-LMPC-ROS2

Planning and control

- [S27] Becker et al. "Model- and Acceleration-based Pursuit Controller for High-Performance Autonomous Racing." ICRA 2023. https://arxiv.org/abs/2209.04346
- [S28] Nav2 MPPI Controller README. https://github.com/ros-navigation/navigation2/blob/main/nav2_mppi_controller/README.md
- [S29] Kicki. "LP-MPPI: Low-Pass Filtering for Efficient Model Predictive Path Integral Control." 2025. https://arxiv.org/abs/2503.11717
- [S30] Kim et al. "Smooth Model Predictive Path Integral Control without Smoothing." RA-L 2022. https://arxiv.org/abs/2112.09988 ; Vlahov et al. "Low Frequency Sampling in Model Predictive Path Integral Control." RA-L 2024. https://arxiv.org/abs/2404.03094
- [S31] Trevisan, Alonso-Mora. "Biased-MPPI: Informing Sampling-Based Model Predictive Control by Fusing Ancillary Controllers." RA-L 2024. https://arxiv.org/abs/2401.09241
- [S32] Yin et al. "Shield Model Predictive Path Integral Control." RA-L 2023. https://arxiv.org/abs/2302.11719 ; Desai, Plancher, Bahar. "Real-Time, Energy-Efficient, Sampling-Based Optimal Control via FPGA Acceleration." https://arxiv.org/abs/2601.17231 (Orin Nano CPU MPPI at 17.37 ms per step; sample count not stated)
- [S33] Sukhil, Behl. "Adaptive Lookahead Pure-Pursuit for Autonomous Racing." https://arxiv.org/abs/2111.08873

Real time and safety

- [S34] Macenski et al. "Impact of ROS 2 Node Composition in Robotic Systems." RA-L 2023. https://arxiv.org/abs/2305.09933 ; Kronauer et al. "Latency Analysis of ROS2 Multi-Node Systems." MFI 2021. https://arxiv.org/abs/2101.02074
- [S35] Seto, Krogh, Sha, Chutinan. "The Simplex architecture for safe online control system upgrades." ACC 1998. https://experts.illinois.edu/en/publications/the-simplex-architecture-for-safe-on-line-control-system-upgrades/ (abstract)
- [S36] Hobbs et al. "Run Time Assurance for Safety-Critical Systems." IEEE Control Systems Magazine, 2023. https://arxiv.org/abs/2110.03506 ; Tearle et al. "A predictive safety filter for learning-based racing control." RA-L 2021. https://arxiv.org/abs/2102.11907

Evaluation

- [S37] Czechmanowski et al. "On learning racing policies with reinforcement learning." IROS 2025. https://arxiv.org/abs/2504.02420 ; Ghignone et al. "RLPP: A Residual Method for Zero-Shot Real-World Autonomous Racing on Scaled Platforms." https://arxiv.org/abs/2501.17311 ; Hildisch et al. "Drive Fast, Learn Faster: On-Board RL for High Performance Autonomous Racing." https://arxiv.org/abs/2505.07321

Lap-over-lap learning

- [S38] Rosolia, Borrelli. "Learning Model Predictive Control for Iterative Tasks. A Data-Driven Control Framework." https://arxiv.org/abs/1609.01387
- [S39] Rosolia, Borrelli. "Learning How to Autonomously Race a Car: a Predictive Control Approach." https://arxiv.org/abs/1901.08184 (1/10 BARC; converges after 29 laps; solver on a laptop)
- [S40] https://github.com/urosolia/RacingLMPC ; https://github.com/mlab-upenn/LearningMPC (README ambiguous on sim versus car)
- [S41] Kapania, Gerdes. "Path Tracking of Highly Dynamic Autonomous Vehicle Trajectories via Iterative Learning Control." ACC 2015. https://arxiv.org/abs/1902.00611
- [S42] Kapania, Subosits, Gerdes. "A Sequential Two-Step Algorithm for Fast Generation of Vehicle Racing Trajectories." 2015. https://arxiv.org/abs/1902.00606
- [S43] TUM FTM `trajectory_planning_helpers`, `calc_vel_profile.py` (forward-backward profile with a per-point friction array). https://github.com/TUMFTM/trajectory_planning_helpers
- [S44] Bergerhoff, Baader, Meissner, Deinzer. "Pushing the Performance Limits in Autonomous Racing: Continuous Stability-Aware Adaptive Velocity Planning in Formula Student Driverless." 2026. https://arxiv.org/abs/2606.10733
- [S45] Werner et al. "GripMap: An Efficient, Spatially Resolved Constraint Framework for Offline and Online Trajectory Planning in Autonomous Racing." 2025. https://arxiv.org/abs/2504.12115 (abstract) ; Wischnewski, Betz, Lohmann. "A Model-Free Algorithm to Safely Approach the Handling Limit of an Autonomous Racecar." ICCVE 2019. DOI 10.1109/ICCVE45908.2019.8965218 (abstract only)
- [S46] Heilmeier et al. "Minimum curvature trajectory planning and control for an autonomous race car." Vehicle System Dynamics, 2020. https://github.com/TUMFTM/global_racetrajectory_optimization
- [S47] Fröhlich et al. "Contextual Tuning of Model Predictive Control for Autonomous Racing." 2021. https://arxiv.org/abs/2110.02710 (1:28 cars with motion capture)

Claims for which I found no source and which are therefore my own: the increase and decrease factors for `mu`, the backoff window, the BLOCKED hold time, the lap window bounds, all lap-time goals, and the statement that no published F1TENTH work does mapless lap detection (an absence in the searches, not a proof).
