# VERIFY_PNP: claim check and report comparison

Written by Fable 5.2 on 2026-12-01 against `main` at `bd9c405`. Sources: the code, the docs, the three session folders in `/Users/cameronjim/code/car-data/`, and the 2026-11-30 bag re-read with throwaway scripts outside the repo. Times "t=" are seconds from the first planner status message in that bag. Runs 1 to 4 are split at planner cycle restarts.

Not re-read: the 2026-11-22 and 2026-11-23 bags (their node logs were used instead), the B12 note on its branch, most per-version training notes. Claims resting only on those are marked UNVERIFIABLE.

## Part 1. Claim verification

### 1.1 Findings that neither report had right

| # | Finding | Evidence |
|---|---|---|
| N1 | The slow patch in run 3 was a mid-lap cap drop to the lap 1 cap after the missed crossing | Planner `v_cap` 1.30 to 0.50 at t=677.77, held to t=683.3, speed 0.41 to 0.48 m/s. `engine.py:662-675` (`_uncertain()` returns `v_cap_start_mps`), `:872-875` ("a missed gate drops it to the lap-1 cap") |
| N2 | Confidence dips are mostly not caused by track age | Driving ticks with age over 0.25 s: 24, 5, 9 (runs 2, 3, 4). Ticks with confidence under 1: 167, 441, 219. At t=392.8 age was 0.13 to 0.22 s while confidence fell to 0.8 then 0.6 |
| N3 | "92 and 81 sample-count halvings" counts log lines in both directions | `/rosout`: 92 and 81 "sample count A -> B" lines; decreases are 23 and 20 |
| N4 | The planner has no limit on how fast the speed command falls, and a zero command locks the wheels | Command 0.70 to 0.00 (t=392.86) and 1.16 to 0.08 (t=386.00) in one tick. Wheel speed 0.60 to 0.03 m/s in 0.2 s at t=931.8 and 950.6 |
| N5 | The run 4 blips at 931.66 and 950.50 are a lap bound near the planner's speed floor | Limiter LAP_BOUND, cap 0.75 to 0.83, command decays 0.34 to 0.28, floor 0.25; `v_bound_floor_mps` 0.3 (`engine.py:88`) |
| N6 | The run 4 block at 899.28 is the reset itself | Cap 1.27 to 0.49 at t=899.26, 0.10 s after the TTC brake, at 1.18 m/s |
| N7 | TTC already reads 0.59 to 0.69 s at about 1.2 m/s | `/safety/events` at t=366.2, 376.3, 668.1, 899.1 |
| N8 | 10.8 V is amber, not red | 3.60 V per cell; `config.py` green 3.70, red 3.50 |

### 1.2 REPORT_PNP_gpt-6.md

| # | Claim | Verdict | Checked |
|---|---|---|---|
| G1 | Run 1: 3,243 of 4,788 ticks BLOCKED, 261 negative speed commands | CONFIRMED | bag: state 5 on 3,243 ticks, 261 commands under 0 |
| G2 | Run 1 ordinary blocks all reason 2; no ALL_COLLIDE anywhere | CONFIRMED | reasons: 2,686 x reason 2, 557 x reason 5, 0 x reason 1 in all runs |
| G3 | "The last sustained block was recovery exhaustion" | WRONG | exhaustion ran from t=34.0 for 557 ticks; the run ended in a 1,203-tick below-floor block from t=73.8 |
| G4 | Run table: ticks, episodes, solve and track-age percentiles for runs 1 to 4 | CONFIRMED | all 20 numbers reproduced (e.g. run 4 solve 5.36 / 6.79 / 8.79 ms, age 0.228 / 0.288 s) |
| G5 | 26 below-floor episodes and one exhausted in run 1; 263 RECOVERING ticks | CONFIRMED | bag |
| G6 | 128 samples on every DRIVING tick of run 1; 512 on all 6,654 of run 4 | CONFIRMED | bag |
| G7 | 13 watchdog engagements in run 1; one in run 2 | CONFIRMED | `/safety/events` |
| G8 | Lap events 2 / 21 / 15 / 16; bag holds 23,334 status, 23,335 timing, 8,881 rosout, 54 lap events | CONFIRMED | bag and `metadata.yaml` |
| G9 | Notes' 0.68 s is below the maximum track age | CONFIRMED | 1.011 s on driving ticks, 1.157 s on any tick |
| G10 | Median collision fraction on below-floor ticks 0.078 | CONFIRMED | 0.0781 |
| G11 | Run 3 (ccw) had no BLOCKED tick | CONFIRMED | 0 ticks in state 5 |
| G12 | BLOCKED sets speed 0 and keeps the solver's steering | CONFIRMED | `planner_logic.cpp:173-176` |
| G13 | Moving class must beat standing by `move_margin`; 0.5 s window; floor 0.25 | CONFIRMED | `mppi.cpp:519-541`, `mppi.hpp:47-54`, manifest dead band 0.22 |
| G14 | All 24 blocked ticks in run 4 had a mean final sequence | CONFIRMED | timing `final_sequence` 0 on all 24 |
| G15 | 14-tick episode entry: cap 0.495, speed 1.144, collisions 0, clearance 0.189 | CONFIRMED | t=899.28 |
| G16 | Raw steering steps reach about 0.0288 rad in ccw, like cw | CONFIRMED | `/drive_raw` p99 0.0288 rad in runs 2, 3, 4 |
| G17 | One obstacle brake erased the station laps; reference length, zones and count survive | CONFIRMED | `engine.py:320-323`, `:599-609`; rosout t=903.3 "lap memory reset after lap 11: brake_where_bound_above_lap1_cap" |
| G18 | The reset predicate is false outside D v1; dossier is wrong to put it under D v0 | CONFIRMED | `engine.py:611-618`; `pnp.launch.py:495-501` |
| G19 | Missed gate gave a 13.94 s, 10.58 m lap between 5.25 and 5.09 m laps | CONFIRMED | lap memory log lines |
| G20 | "Global speed cap still at 1.3" on that lap; "13.94 s cannot itself prove the vehicle slowed" | WRONG | see N1: the planner cap was 0.50 for the last 5.6 s of it |
| G21 | 2026-11-22 cw alias at 4.2 m of a 5.5 m lap | CONFIRMED | `fix-checklist-2026-11-22.md:122-131` |
| G22 | "Dropped" frames include intentional throttling | CONFIRMED | `lap_counter_node.py:37-38`; 29.5 frames/s processed, 142 dropped per 10 s |
| G23 | Fixed-cap first five laps 25.99 s; K6 first five 43.96 s | CONFIRMED | logs: 25.99; 43.95 |
| G24 | 2026-11-23: geometric D v0 first five 57.51 s, best 5.10; net v2 44.93 s, best 4.84 | CONFIRMED | session 2 logs: 57.51, 5.10; 44.91, 4.84 |
| G25 | Median clean lap from lap 8 on, run 2: 5.10 s | CONFIRMED | 5.10 with the final 4.93 event, 5.11 without |
| G26 | dyn-v0.1 manifest disables the residual though a payload is present | CONFIRMED | `manifest.yaml`: `residual.enabled: false`, `file: residual_mlp.f32` |
| G27 | dyn-v0.10: position ratio 0.851, yaw 0.983 against 0.90 | CONFIRMED | `dyn-v0.10-2026-11-25/pass-report.md` |
| G28 | Roadmap: 0.051 m against 0.136 m centre error | CONFIRMED | `01-roadmap.md:414` (net v1) |
| G29 | Prototype profile has adaptation off | CONFIRMED | `pnp.launch.py:146-164` |
| G30 | B12 failed three S2 items; ratio 0.921; no contacts | CONFIRMED | `overnight-2026-11-23.md` B12 entry; branch `feat/dv1-b12` exists; the note itself not opened |
| G31 | Sim replaces the camera lap source with an oracle | CONFIRMED | runner help at 1900-1905; `pnp_profile.py` docstring |
| G32 | A one-command session report already exists | CONFIRMED | `tools/pnp_session/cli.py:484-500` (`session`: laps, peaks, missed crossings, blips, samples, safety legs) |
| G33 | No master switch for recovery | CONFIRMED | 107 declared planner parameters, none enables it; `recover_max_attempts` minimum is 1 |
| G34 | Planner uses three callback groups on three threads; RT launch checks every thread | CONFIRMED | `mppi_planner_node.cpp:566-568`, `:1263`; `rt_sched.py:4-11` |
| G35 | App reads VESC input voltage per cell; run 4 read 10.8 V; rail 5.03 V | CONFIRMED | `rosstate.py:41`, `checks.py:87-103`; bag: 10.80 V flat, rail 5.03 V |
| G36 | K6 is in the app's variant list | CONFIRMED | `prefs.ts:87` |
| G37 | Button clipping after K4 is layout overflow | UNVERIFIABLE | not reproduced |
| G38 | 2026-11-22 log: lap 17 at 8.90 s, fastest 6.68 s | CONFIRMED | `pnp-dv0-cw-211016.log:151-157` |
| G39 | 2026-11-22 bag prefix: 17 events, best clean 8.06 s, footer read failure | UNVERIFIABLE | bag not re-read |
| G40 | 9,000 ERPM maps to about 3.12 m/s; fitted decel 0.673 m/s^2 | CONFIRMED | `vehicle_params.yaml:115`; manifest |
| G41 | ARM container: net 0.67 ms, geometric 1.4 ms | CONFIRMED | `trackperc-v4-2026-11-25.md:70`. On the car the node reports 12.6 ms p50 per scan, so this is kernel time only |
| G42 | P1 runner command flags exist; `drop_truth_crossings` key; `lap_replay.py` flags | CONFIRMED | `build_parser()`; `truth_lap_source.py:61`; `lap_replay.py` |
| G43 | `--pnp-controller` and `--lap-memory sector` | CONFIRMED absent | GPT-6 marks both as proposed |
| G44 | `pure_pursuit.cpp` works on a closed raceline; lookahead 0.35 to 0.70 exists | CONFIRMED | `pure_pursuit.hpp:59`; `track_family_runner.py:92-94` |
| G45 | Curvature reference 1.25 per metre | UNVERIFIABLE | not checked |
| G46 | Decision 40 chose K6 knowing B12 stayed "unsafe in sim" | CONFIRMED | `owner-decisions-2026-11-16.md:62` |
| G47 | Line references into `core.py`, `13-plug-and-play.md`, and the v3 to v9 and dyn v0.2 to v0.6 histories | UNVERIFIABLE | not rechecked line by line; nothing found that contradicts them |
| G48 | No experiment establishes unseen-track performance | CONFIRMED | all three sessions are one room |

### 1.3 REPORT_PNP_fable.md

| # | Claim | Verdict | Checked |
|---|---|---|---|
| F1 | dyn-v0.1 with RT: 5.4 ms median, 6.8 p99, 8.8 worst, no budget cuts | CONFIRMED | run 4: 5.36 / 6.79 / 8.79 ms, 0 sample-count lines |
| F2 | Run 1 samples at 128 on 4,757 of 4,788 ticks | WRONG (minor) | all 4,788 status ticks report 128 |
| F3 | Run 1: 9.4 ms median, 52 ms p99, 210 ms worst; track to 1.16 s; BLOCKED 68 percent; 15 percent of solves over 15 ms | CONFIRMED | 9.39 / 51.2 / 210.0; 1.157; 67.7; 15.1 |
| F4 | Confidence under 1 on 47 percent, zero on 7 percent; track period to 467 ms; tick gap 406 ms | CONFIRMED | 47.8, 7.4; 0.467 s; 0.406 s |
| F5 | 26 BLOCKED episodes, all below floor, longest 24 s | CONFIRMED | longest 1,203 ticks |
| F6 | Four reverses, and the run "ended in RecoveryExhausted" | PARTLY | 4 RECOVERING episodes confirmed; exhaustion was at t=34, not the end (same error as G3) |
| F7 | Reverse can start from a timing fault | CONFIRMED | `recovery.cpp:104-117`: starts after the reason is held 0.6 s, no input freshness check |
| F8 | Confidence age ramp 0.25 / 0.60 s | CONFIRMED | `planner_logic.hpp:98-99` |
| F9 | "One late perception frame dents the cap"; fix F5 widens the age ramp | WRONG | see N2 |
| F10 | Stand-or-move class switch; BLOCKED the same tick; colliding samples rejected | CONFIRMED | `mppi.cpp:493-541`; `planner_logic.cpp:321-342` |
| F11 | Collision fraction "stayed at 2 to 7 percent" | PARTLY | 2 to 4 percent at the run 2 and 4 blips; median 7.8 percent in run 1 blocks; bag maximum 0.87 |
| F12 | A late tick restarts the ramp from zero; t=386.0: 1.16 to 0.08, no safety event | CONFIRMED | `planner.cpp:652-672`, `gap_reset_s` 0.05; tick 71 ms late |
| F13 | 9,733 planner lines, 107 parameters, 11 cost terms | CONFIRMED | `wc`; `declare_*` count; `CostBreakdown` |
| F14 | K table, `reset_on_change` true for every K, 100-lap advisory zones | CONFIRMED | `pnp.launch.py:495-603`; `engine.py:306-315` |
| F15 | D v0: +0.1 per clean lap, one step down when unclean; reaches 1.3 by lap 9 to 14 | CONFIRMED | `cap_schedule.py:83-95`; laps 9, 10, 14 in session 2 |
| F16 | `racer_laps` 7,591 source lines, about 13,000 test lines | CONFIRMED | 7,591; 13,102 |
| F17 | Advisories at 366 s and 376 s exist | CONFIRMED | severity 0 at t=366.20, 376.29 |
| F18 | Those advisories caused the slower laps after lap 9 | UNVERIFIABLE | zone positions not decoded |
| F19 | A BLOCKED blip marks the lap unclean; run 2 lap 15 | CONFIRMED | `cap_schedule.py:16-35`; block at 392.86; also run 4 laps 14 and 16 |
| F20 | Counter threshold 0.80 on one whole-frame match | CONFIRMED | `lap_counter.py:68-70` |
| F21 | Run 3 missed crossing peaked 0.763; nothing else above 0.53; true peaks 0.83 to 0.95 | CONFIRMED | 0.763 at t=674.9; 0.527; 0.832 to 0.947 |
| F22 | Window rule 0.80 to 1.25 with floor 0.60 is safe | WRONG | see section 0 of the plan: the cw alias reads 0.61 at 0.80 of the lap |
| F23 | `heading_turns` is None in every lap event | CONFIRMED | 54 of 54; `/odom` is not in the bag |
| F24 | "The camera publishes faster than the node consumes", so run the counter at 15 Hz | WRONG | the drops are the 30 Hz throttle by design (G22) |
| F25 | The obstacle brake: TTC 0.588 against 0.600, one 20 ms cycle | CONFIRMED | t=899.16, released 899.18 |
| F26 | "92 cuts" in run 2 | WRONG | see N3 (repeats the notes) |
| F27 | Mechanism (a) blips 1 / 0 / 4; (b) ramp restarts 1 / 1 / 1 | CONFIRMED | t=392.86; 899.28, 931.66, 950.50 (two); 386.0, 613.8, 899.2 |
| F28 | Mechanism (c) steering double steps 61 / 33 / 1; dips 2 / 3 / 5; wheel locks 1 / 1 / 6 | PARTLY | my counts: steps over 0.03 rad 55 / 31 / 9; dips 2 / 2 / 2; locks 1 / 1 / 3. Same pattern, thresholds differ |
| F29 | Worked examples at 392.86, 931.7, 950.5 | CONFIRMED | tick by tick; see N4, N5 |
| F30 | Like-for-like, lap learning shows no gain; net v2 fixed cap never driven | CONFIRMED | session logs; no such run exists |
| F31 | Geometric: "20 clean laps at cap 1.3" | WRONG | 12 clean laps at 1.3 in the D v0 run (9 unclean from lap count aliases) plus 6 in observe |
| F32 | Net v2 is faster by a tighter path | UNVERIFIABLE | supported: median lap length 5.48 m against 5.63 m at cap 1.3; still an inference |
| F33 | 1.3 m/s comes from bundle validity; throttle full scale 3.12 | CONFIRMED | manifest `v_max_mps: 1.3`; `pnp.launch.py:19`; `vehicle_params.yaml:115` |
| F34 | Oracle test M-A2 ratio 0.999 | CONFIRMED | `handover-2026-11-18.md:34` |
| F35 | Centre error 0.064 against 0.136; 0.139 against 0.154 held out | CONFIRMED | v2 README:29; roadmap:414; `trackperc-v3-2026-11-23.md:38-39` |
| F36 | Net v2 on the car: 12.6 ms p50, 52 p99, 161 max | CONFIRMED | `/pnp/perception/status` |
| F37 | dyn-v0.7p 0.88x and v0.10 0.75x of v0.1 | UNVERIFIABLE | consistent with G27 (0.851 of 0.7p) |
| F38 | dyn-v0.1 solve 0.52 ms in the container | UNVERIFIABLE | dossier says 0.7 |
| F39 | Jetson bench listed "Not done" before the session | CONFIRMED | `overnight-2026-11-23.md:71` |
| F40 | The prototype carried "two behaviours nobody had seen" | WRONG in part | the brake reset to 0.5 was seen in sim that night (overnight log, run kd) and is cited in decision 40 |
| F41 | Foxglove camera preview subscribes and unsubscribes during runs | CONFIRMED | 2,033 creates and 2,032 clean-ups of `/camera/usb/image_raw/compressed`; about 2 cycles a second. CPU cost not measured |
| F42 | The post-run report is a new subcommand | WRONG | it exists (G32); extend it |
| F43 | `mppi_bench` flags | CONFIRMED | `mppi_bench.cpp` usage; installed under `lib/racer_planner` |
| F44 | `replay_safety.py` can replay bags "at the new speed" | WRONG | it is a rule what-if (`--set`, `--sweep`); no speed scaling |
| F45 | `pnp_replay.py` can reproduce the recorded blocks | UNVERIFIABLE | flags exist; no lap guidance input found, so the lap-bound cases may not reproduce |
| F46 | Roadmap says GP3 both PASSED and NOT MET | CONFIRMED | `01-roadmap.md:374`, `:460` |
| F47 | 22 preregistrations; 44 briefs | CONFIRMED / UNVERIFIABLE | 22 files; 39 brief files found, dossier says 55 |
| F48 | Decision 27 unfroze A, B, D v1; decision 22 standing reference | CONFIRMED | `owner-decisions-2026-11-16.md:46`, `:39` |

### 1.4 Dossier and car notes

| # | Claim | Verdict | Checked |
|---|---|---|---|
| D1 | The brake reset belongs to D v0 | WRONG | G18 |
| D2 | "Sample budget halves when a solve exceeds 15 ms" | WRONG (imprecise) | 3 of the last 25 solves: `planner_logic.hpp:348-358` |
| D3 | "Node logs were lost with the container" | WRONG in effect | `/rosout` is in the bag, 8,881 records |
| D4 | Run 1: "solve 10 to 11 ms at 128 samples, track up to 0.68 s" | WRONG (understated) | p99 51 ms, worst 210 ms; track to 1.16 s |
| D5 | 92 and 81 halvings | WRONG | N3 |
| D6 | Lap tables for all three sessions | CONFIRMED | node logs and bag |
| D7 | About 6,900 lines of C++ in `racer_planner/src` | CONFIRMED | 6,900 |
| D8 | "Speed ceiling 1.3 m/s (VESC ERPM cap 9000)" | WRONG (imprecise) | the ERPM cap is 3.12 m/s; 1.3 is bundle validity |
| D9 | Run 4: 0 halvings; BLOCKED blips 0.04 to 0.3 s | CONFIRMED | 0; 0.28, 0.10, 0.07, 0.04 s |

## Part 2. Section-by-section comparison

**1. Executive summary.** Both: keep net v2, dyn-v0.1 and the safety chain as the drivable base; a simpler pursuit driver should challenge MPPI; lap learning has shown no gain; one brake must not erase memory. Conflict: Fable says the 1.3 m/s ceiling is the main limit and plans to raise it; GPT-6 never raises it. Picked: neither fully. N7 shows the TTC gate already binds near 1.2 m/s in this room, so speed is one bounded experiment (P9), not the plan's spine.

**2. Core principles.** Agree: independent safety gate, corridor before learning, spend compute only where the car shows a gain, keep accepted experience, measure whole drives. Conflict: Fable wants a missed deadline to "keep following the last plan"; GPT-6 wants zero on hard-stale input. Picked: GPT-6 for stale scan, odometry or all-collide (the code does this and it is the safe side); Fable for a plan that is merely under the speed floor while moving (N4, N5), which is not a hazard.

**3. Reference architecture.** Agree on the shape: 10 Hz track, 50 Hz control, camera lap anchor, station-indexed memory, nominal bicycle model. Conflict on perception default: Fable geometric, GPT-6 net v2. Picked: net v2 for now (it has the faster car laps and the cheaper kernel), decided properly on the second layout in P8, ties to geometric. Conflict on stop deceleration: GPT-6 0.5 m/s^2, Fable "from bindings". At 0.5 the stop distance from 1.3 m/s is about 1.95 m, more than this loop's sight lines, so pursuit would be slower than the fixed cap that already ran clean. Picked: 1.0 as a start, replaced by a tape-measured brake test (P6).

**4. Diagnosis.** Agree on complaints 1, 3, 5, 6. Differences:
- Complaint 2 (twitch): Fable gives three mechanisms and a 0.30 s debounce; GPT-6 says no blind debounce, instrument class costs first. The bag supports Fable's mechanisms and adds the wheel lock (N4). Picked: a speed condition rather than a pure timer (slowing while the wheels turn, BLOCKED once stopped), with GPT-6's guard that all-collide and stale input still stop at once, and GPT-6's diagnostics added in the same PR.
- Complaint 4 (lap counter): Fable replaces the threshold with a window; GPT-6 keeps the dual reference with a distance gate and refuses to lower the global threshold. Picked: Fable's window, with GPT-6's gate value (0.85) and a 0.70 floor, because Fable's numbers fail the documented alias (F22).
- Reverse: Fable adds preconditions; GPT-6 switches it off in the reliability profile. Picked: GPT-6. On a loop it has never helped and one switch is simpler than three conditions.
- Confidence ramp: Fable only, and wrong (F9). Dropped.
- Doubtful lap: GPT-6 applies "the conservative first-lap envelope globally". That is what the code does today and it produced N1. Picked: hold the current cap.

**5. Phased plan.** Agree: tooling and reliability first, pursuit second, simple speed memory third, unseen layout last, learned parts frozen. Conflicts: GPT-6 extends the existing report and app; Fable adds a monitor node and a new report command. Picked: extend the report (it exists), and add the monitor node anyway because one 5 Hz string is cheaper on the car than the app subscribing to 50 Hz topics through the bridge. Phase size: both P1s are too big for one PR, so they are split into P1 to P5 here. Layout test: moved ahead of speed work, since it costs no code and decides the perception default.

**6. Tuning table.** Agree on 50 Hz, 15 ms, 512 x 30 x 0.05 s, 16 stations, 0.25 m/s floor, 30 Hz camera, TTC untouched. Conflicts: samples (Fable 256, GPT-6 512; picked 512, it fits under RT), lookahead (picked GPT-6's sourced range with Fable's affine form), lateral limit (Fable 2.0, the existing parameter; GPT-6 1.0; picked 2.0 since the car already drives with it), memory bins and steps (picked GPT-6's additive rule: fewer constants than Fable's grip scale).

**7. Remove or simplify.** Agree: residuals, adaptation, K1 to K6 and the value function leave the normal path; stop retraining A and B; keep the safety node, bundle checks, bindings, recorder, geometric tracer. Conflict: Fable deletes code on a schedule; GPT-6 preserves switches and records. Picked: delete only after the replacement has passed on the car, and only with owner approval (decision 10).

**8. Open questions.** Both raise the scope question (MPPI and the "ML thesis"), the unknown twitch source, and one-room evidence. Fable adds the start marker and the speed ceiling; GPT-6 adds timing transfer and voltage. All are in the plan's decision list.

**9. Sources.** Not re-fetched; out of scope for a code and data check. Both reports cite Evans (local maps), ForzaETH, Rosolia and Borrelli, Kapania, Tearle, Liniger, AutoRally. Fable's S44 (arXiv 2606.10733) and S4 are recent and I could not confirm them here.
