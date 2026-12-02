# PLAN_PNP: merged plan for the Plug-and-Play racer

Written by Fable 5.2 on 2026-12-01 against `main` at `bd9c405`. Merges `REPORT_PNP_fable.md` and `REPORT_PNP_gpt-6.md` after checking both against the code and the car bags (see `VERIFY_PNP.md`). Nothing in the repo was changed to write this.

## 0. What the check changed

Both reports agree on most of the diagnosis. Re-reading the 2026-11-30 bag changed five things that shape this plan:

1. **The slow patch in run 3 (ccw) has a specific cause neither report named.** After the missed crossing, the lap node went "uncertain" and handed out the lap 1 cap. The planner cap fell from 1.30 to 0.50 m/s at t=677.77 s, mid lap at 1.17 m/s, and stayed there for 5.6 s. Code: `racer_laps/engine.py:662-675` and `:872-875`.
2. **The confidence age ramp is not what dents the cap.** Fable's fix F5 widened it. Only 24, 5 and 9 driving ticks per run had a track older than 0.25 s, against 167, 441 and 219 ticks with confidence under 1. Another ramp (intrusion, residual or valid count) is doing it. F5 is dropped; P1 logs which ramp binds.
3. **A speed command of exactly 0 locks the wheels.** At t=931.8 and 950.6 s the wheel speed went from 0.60 to 0.03 m/s in 0.2 s. The planner has no limit on how fast the speed command may fall (0.70 to 0 and 1.16 to 0.08 in one tick). This is the best candidate for the click. Whether it is what the owner hears is not proven.
4. **Fable's lap window numbers would count a known false crossing.** The clockwise alias from 2026-11-22 reads 0.61 at 4.4 m of a 5.5 m lap, which is inside a window that opens at 0.80 of the lap with a 0.60 floor. The window here opens at 0.85 with a 0.70 floor and needs a real peak.
5. **There is little room above 1.3 m/s in this room.** The safety gate already read a time to collision of 0.59 to 0.69 s at 1.2 m/s in four places on 2026-11-30 (brake at 0.60 s). Raising `v_max` is kept as one cheap experiment with a stop rule, not as the centre of the plan.

## 1. Rules for every phase

- CLAUDE.md binds: safety node and RC mux untouched (no phase edits `racer_safety`), constants only from `config/vehicle_params.yaml` bindings, SI units, every run logged, refuse on mismatch, no purchases, no behaviour cloning, no TensorRT, MPCC not built.
- One branch, one PR, at most one car session per phase. The car drives after every phase. Each PR carries its tests (doc 12) and merges on local green including Linux.
- A, B and D v1 are frozen for training and tuning from P1 on (owner decision 2 below). They stay selectable.
- CLAUDE.md says to work from `claude-docs/01-roadmap.md`. These phases must be entered there before P1 starts (owner decision 11).
- **Scorecard** (used by every car test): same track, same day, 10 laps clockwise and 10 counter-clockwise per configuration. Report lap 1, first five laps total, median of laps 6 to 10, best clean lap, safety brakes by source, BLOCKED ticks while moving, speed dips, hand lap count against the counter. Baseline on the same day: `lap_mode:=observe` (fixed 1.3) with the same perception.
- **Post-run report** (exists today): `uv run --project tools --extra session python tools/pnp_session_report.py session --bag <bag dir> --rt-sched on --out <file.json>`

### Sim commands used below

Flags were checked against `build_parser()` in `tests/l5_reactive_bench/track_family_runner.py` and the scripts in `.github/scripts/`. I did not run them. Anything a phase adds is marked NEW.

```bash
# Mac, repo root, colima up, image ros-dev:ci built
docker run --rm -it --shm-size=1gb -e ROS_LOCALHOST_ONLY=1 \
  -v "$PWD:/workspace" \
  -v /Users/cameronjim/code/car-data/pnp/models:/models:ro \
  -v /Users/cameronjim/code/car-data/pnp/proto-sim:/out \
  -w /workspace --entrypoint bash ros-dev:ci

# inside the container
./.github/scripts/ros_build_test.sh          # colcon build + unit and node tests
./.github/scripts/l5_pnp_test.sh             # PnP canaries; builds /tmp/racer_l5_pnp_ws
./.github/scripts/l5_pnp_laps_test.sh        # lap memory canaries
source /tmp/racer_l5_pnp_ws/install/setup.bash
export PYTHONPATH="$(find /ros-dev/.venv/lib -maxdepth 1 -type d -name 'python3.*' | head -n1)/site-packages:${PYTHONPATH}"

# SMOKE: one run. Add --reverse for clockwise. Repeat with --track rounded_rect (drop --track-params-json).
python3 tests/l5_reactive_bench/track_family_runner.py --track stadium \
  --track-params-json '{"lane_width_m": 1.0, "straight_length_m": 2.0, "island_radius_m": 0.4}' \
  --driver pnp --backend net \
  --perception-bundle /models/trackperc-v2-2026-11-14 \
  --dynamics-bundle /models/dyn-v0.1-2026-11-12 \
  --plant-bundle config/pnp/fixtures/dyn-car-2026-11-12 \
  --plant-speed-deadband 0.22 --plant-steer-tau 0.02787697420940658 \
  --plant-command-delay 0.0 --plant-mirror-reverse \
  --v-max-mps 1.3 --lap-memory v0 --lap-source truth --sim-time --v-lap1-mps 0.5 \
  --lap-length-ratio 0.75 1.5 \
  --planner-params-json '{"sim_guidance_clock_skew_s": 0.05}' \
  --car params --seed 11 --stop-after-laps 22 --duration 240 --stall-s 30 \
  --out /out/<phase>-stadium-ccw.json
```

"Smoke battery" below means this command on stadium and rounded_rect, both directions (4 runs, the tracks the existing canary covers). Run it on `main` once before P1 and keep the four JSON files as the baseline. Pass for a phase: 22 laps, `wall_contacts` 0, `safety_brakes` no higher than baseline, no STATE_FAULT, plus the phase's own item.

## 2. Phases

### P1. See it: monitor, report, load bench, lean profile

**Goal.** A live one-line view of every layer, the existing bag report extended to cover what this review had to compute by hand, a Jetson load check, and a `lean` launch profile. No behaviour change in planner or lap code. First, because every later phase is judged through it.

**Files.**
- Create `ros_ws/src/racer_tools/racer_tools/pnp_monitor.py` (pure logic) and `pnp_monitor_node.py`: subscribes to `/pnp/planner/status`, `/pnp/planner/timing`, `/pnp/perception/status`, `/pnp/lap/status`, `/pnp/lap/guidance`, `/lap/status`, `/safety/events`; publishes one `std_msgs/String` JSON on `/pnp/monitor` at 5 Hz and logs one line per second. Not `required` in launch: if it dies the stack keeps driving. Tests in `ros_ws/src/racer_tools/test/`.
- Touch `ros_ws/src/racer_tools/setup.py` (entry point), `ros_ws/src/racer_bringup/launch/pnp.launch.py` (`PROFILES["lean"]`, `monitor` argument).
- Touch `tools/pnp_session/session_checks.py` and its tests: the `session` report gains run boundaries from planner cycle restarts, BLOCKED episodes by reason with speed, cap, clearance and limiter at entry, command drops over 40 percent in one message with cause (block, tick gap, safety event), wheel speed under 0.1 m/s within 0.25 s of a speed over 0.4 m/s ("wheel lock"), the planner cap against the lap log cap (shows a mid-lap cap drop), sample count decreases (not log lines), track age and confidence dips, lap memory resets, WARN lines from `/rosout` grouped.
- Create `tools/jetson_load_bench.sh`: with cameras, LiDAR and recorder running on the stand, runs `ros2 run racer_planner mppi_bench --bundle <dir> --samples 512 --solves 2000 --background-load` and prints the verdict.
- Create `tests/l5_pnp/test_lean_profile.py` and `tests/l5_pnp/fixtures/lean/dyn-v0.1-2026-11-12/` (the profile test needs committed bundles, as `test_prototype_profile.py` does).

**Starting values.**

| Item | Value | Basis |
|---|---|---|
| `lean` profile | net v2, dyn-v0.1, `dynamics_fast_mlp` false, adaptation false, `lap_mode` v0, camera source, `lap_rate_hz` 30, ratio 0.75 / 1.5, `v_lap1_mps` 0.5, `v_max_mps` 1.3 | sourced: the stack of run 4 on 2026-11-30 with D v0 from 2026-11-23 |
| `rt_sched` | on (launch argument, not in the profile) | sourced: run 4, solve p99 6.79 ms, 0 sample cuts |
| Monitor rate | 5 Hz topic, 1 Hz log line | estimated |
| Load bench pass | `mppi_bench` exit 0 at its default `--budget-ms 12` | sourced: the tool's own Jetson budget |
| Run target on the car | solve p99 at most 10 ms, 0 sample decreases, track age p99 under 0.30 s | sourced: measured 6.79 ms, 0, 0.23 s in run 4 |

**Sim acceptance.** `ros_build_test.sh`, `l5_pnp_test.sh` (now includes `test_lean_profile`). On the Mac: `uv run --project tools --extra session python tools/pnp_session_report.py session --bag /Users/cameronjim/code/car-data/session-2026-11-30/2026-12-01T05-50-01_car_teleop --out /tmp/s3.json` must show 4 runs of 4788, 6509, 5329 and 6708 planner ticks; BLOCKED episodes 27, 1, 0, 4; the cap drop to 0.50 at 677.8 s; the reset after lap 11; wheel locks at 931.8 and 950.6 s.

**Car acceptance.** On the stand: `tools/jetson_load_bench.sh` passes and the monitor line shows every field. On the floor: `ros2 launch racer_bringup pnp.launch.py profile:=lean rt_sched:=on`, scorecard for `lean` and for `lap_mode:=observe` (fixed 1.3 with net v2, which has never been driven). You watch the monitor line change with the car. The report prints every table above for the new bag. This session is the baseline; no pass line on lap time.

### P2. App: status strip, preview off, variant buttons, battery detail

**Goal.** Put the monitor in the app and remove three app annoyances. No car session of its own; checked at the start of the P3 session.

**Files.** Touch `tools/racer_app/web/src/LiveTab.tsx`, `live.ts` (strip from `/pnp/monitor`; camera preview unsubscribed while a run is active), `TuneTab.tsx` (variant selector wraps or becomes a select; selected variant shown in the run header), `prefs.ts` (`lean` preset), `tools/racer_app/agent/src/racer_agent/checks.py` (battery detail shows raw VESC volts, age, per-cell value and both thresholds). Rebuild `/Applications/Racer.app`.

**Starting values.** Battery thresholds unchanged (3.70 green, 3.50 red per cell; sourced `config.py`). 10.8 V on 3S is 3.60 V per cell, which is amber, not red.

**Sim acceptance.** `.github/scripts/run_python_tests.sh misc` and the web tests of `tools/racer_app/web` (the repo's existing web test command).

**Car acceptance.** Strip visible and live; K6 visible in the selector; `/rosout` in the next bag has no `foxglove_bridge` camera subscribe lines during a run (2,033 in the 2026-11-30 bag). Battery: with the pack at rest, read the charger and the app at the same moment and write both down; no calibration change until that pair exists for two charge levels.

### P3. Planner: stop cleanly, never reverse on a loop, no ramp restart

**Goal.** Remove the BLOCKED blips, the wheel lock and the reverse. Planner only.

**Files.** Touch `ros_ws/src/racer_planner/src/planner_logic.cpp`, `planner.cpp`, `recovery.cpp`, `mppi_planner_node.cpp`, their headers, `ros_ws/src/racer_pnp_msgs/msg/PlannerTiming.msg` (fields appended), tests under `ros_ws/src/racer_planner/test/`, `pnp.launch.py` (lean values).

Changes:
1. A plan under the speed floor while the wheel speed is above the floor is "slowing", not BLOCKED: state stays DRIVING and the speed command ramps down at `stop_ramp_mps2`. BLOCKED is declared once the wheel speed is under the floor or after `blocked_hold_s`. `AllCollide` stays immediate, exactly as today.
2. New `recovery_enabled` parameter (default true, false in `lean`).
3. After a late tick the ramp restarts from the last fresh gated speed, not from 0 (`planner.cpp:652-672`).
4. Appended diagnostics: best moving cost, best standing cost, clean sample count per class, the floor in use, which confidence ramp binds.
5. Only if the replay still shows the command falling under half its value within 0.2 s with no hazard: apply the stand-or-move preference only when the wheel speed is under the floor (`mppi.cpp:519-552`).

**Starting values.**

| Item | Value | Basis |
|---|---|---|
| `stop_ramp_mps2` | 2.0 | estimated; equals the bundle's `accel_max_mps2` |
| `blocked_hold_s` | 0.30 | estimated (Fable); longest blip in run 4 was 0.28 s |
| `recovery_enabled` in `lean` | false | sourced: 4 reverses and exhaustion in run 1, none useful |
| `move_margin`, `plan_window_s`, samples, horizon | 0.3, 0.5 s, 512, 30 x 0.05 s | unchanged |

**Sim acceptance.** `ros_build_test.sh`, `l5_pnp_test.sh`, smoke battery. New unit tests with inputs copied from the bag ticks at 392.86, 899.28, 931.66 and 950.50 s: no zero command while wheel speed is above the floor; and at 386.00 s: no ramp restart. Two tests that must still stop at once: all samples collide, and scan stale. Replay where it applies: `uv run --project tools python tools/pnp_replay.py <bag> --from <t0> --to <t1> --backend net --perception-bundle <dir> --dynamics-bundle <dyn-v0.1 dir> --v-max 1.3 --ticks recorded --out /tmp/replay.json`. That tool may not replay lap guidance, so the unit tests are the gate for the three lap-bound cases.

**Car acceptance.** Scorecard with `lean`. Listen for the click. The report must show 0 BLOCKED ticks with wheel speed above 0.3 m/s, 0 wheel locks, 0 reverse commands. Then one check at 0.5 m/s cap: put a box across the lane; the car must stop short of it (planner or TTC gate) and the report must name which.

### P4. Lap memory: keep what was learned

**Goal.** No event throws learning away, a missed gate no longer drops the cap mid lap, and the ramp is shorter. `racer_laps` and launch only.

**Files.** Touch `ros_ws/src/racer_laps/src/racer_laps/engine.py`, `lap_memory_node.py`, tests in `ros_ws/src/racer_laps/test/`, `pnp.launch.py`.

Changes:
1. Uncertain lap position holds the cap of the lap in progress and stops rises; it no longer returns the lap 1 cap (`engine.py:662-675`).
2. New `reset_on_brake` (default false). The brake trigger at `engine.py:320-323` is gated by it. The two closure-based resets stay (length out of band twice, crossing not matched twice).
3. `ttc_warning_zone_laps` 100 to 2 for the K variants (`pnp.launch.py:508`).
4. `v_cap_step_mps` becomes a launch argument.
5. `v_bound_floor_mps` raised so a station bound cannot sit at the planner's floor.

**Starting values.**

| Item | Value | Basis |
|---|---|---|
| `v_lap1_mps` in `lean` | 0.9 | estimated; fixed 1.3 from lap 1 was clean for 6 laps on 2026-11-23 (owner decision 3) |
| `v_cap_step_mps` | 0.2 | estimated; reaches 1.3 on lap 3 |
| `v_bound_floor_mps` | 0.40 | estimated; planner floor is 0.25 (0.22 dead band + 0.03), old value 0.30 |
| `ttc_warning_zone_laps` | 2 | estimated (Fable) |

**Sim acceptance.** `l5_pnp_laps_test.sh`, `run_python_tests.sh laps`, smoke battery, plus the smoke command with `--v-lap1-mps 0.9 --lap-truth-faults-json '{"drop_truth_crossings":[4,7]}'`: `guidance_caps_by_lap` must never fall back to the lap 1 cap after lap 3. Unit tests: brake at a station above the lap 1 cap leaves stored laps intact; uncertain gate holds the cap.

**Car acceptance.** Scorecard with `lean`. Lap 1 under 8 s (estimated from 0.9 m/s over 5.4 m), 1.3 reached by lap 3. Report: resets 0; planner cap never below the lap log cap; if a crossing is missed the cap line stays flat through it.

### P5. Lap counter: best match where the line is expected

**Goal.** Count every crossing in both directions without lowering the global threshold.

**Files.** Touch `ros_ws/src/racer_perception/racer_perception/lap_counter.py`, `lap_counter_node.py`, `ros_ws/src/racer_perception/test/test_lap_counter*.py`, `tools/lap_replay.py`, `pnp.launch.py` (`driving_reference` true in `lean`).

Rule from lap 2 on (lap 1 unchanged: threshold 0.80, 3.0 m): a window opens at `lap_gate_ratio` of the lap length and closes at `window_close_ratio`. The crossing is the highest similarity in the window if it is at least `window_floor`, is not the first sample of the window, and is followed by a fall of `peak_fall`. If the window closes with no such peak, the lap is flagged missed (the existing `missed` path) with `anchor: odometry` in `/lap/event`; lap memory holds. Two in a row show a warning in the monitor.

**Starting values.**

| Item | Value | Basis |
|---|---|---|
| `lap_gate_ratio` (window opens) | 0.85 | sourced: existing default from the session 2 replay; the cw alias sits at 0.77 of the lap |
| `window_close_ratio` | 1.25 | estimated (Fable) |
| `window_floor` | 0.70 | estimated from bags: missed true peak 0.763; highest non-crossing value inside a window 0.61 |
| `peak_fall` | 0.15 | estimated (Fable) |
| `driving_reference` | true | sourced: `docs/notes/lap-driving-reference-2026-11-23.md` |
| Counter rate | 30 Hz | unchanged; the "dropped frames" are the throttle working |

**Sim acceptance.** `ros_build_test.sh`. Replay, per bag: `uv run --project tools --extra vision python tools/lap_replay.py <bag> --peak-table --rate-hz 30 --param driving_reference=true --param lap_gate_ratio=0.85` on the 2026-11-22, 2026-11-23 (three bags) and 2026-11-30 bags. Pass: the 674.9 s crossing in run 3 is counted, the cw alias at 4.2 m is not, no lap in any bag is doubled or split. Fixtures for both cases in the unit tests.

**Car acceptance.** 20 laps each direction; you count laps by hand. Report: counter equals hand count, 0 laps flagged `anchor: odometry` in clockwise, at most 1 in counter-clockwise. If it still misses, see owner decision 12 (start marker).

### P6. Pursuit driver: build it and race it against MPPI

**Goal.** A second, much simpler driver behind a switch, and one same-day comparison. Needs owner decision 1 first.

**Files.** Create `ros_ws/src/racer_planner/src/pursuit.cpp`, `include/racer_planner/pursuit.hpp`, `test/test_pursuit.cpp` (pure functions, no ROS). Touch `planner.cpp`, `mppi_planner_node.cpp` (`driver` parameter: `mppi` default, `pursuit` NEW), `pnp.launch.py`. Steering reuses the pure pursuit curvature formula of `racer_control` if it can be called on an open polyline (its `compute_command` takes a closed `Raceline`); otherwise the formula is written once in `pursuit.cpp` and tested against it. Same node, same states, same status messages, same `/drive_raw` publisher, so the monitor and report work for both. Speed: `min(cap, sqrt(a_lat / |kappa|), speed that can stop inside the clear distance along the arc after the delay)`.

**Starting values.**

| Item | Value | Basis |
|---|---|---|
| Lookahead | clamp(0.35 + 0.27 v, 0.35, 0.70) m | range sourced from `LANE_TRACKER_DEFAULTS` (`track_family_runner.py:92-94`); affine form estimated |
| `a_lat` | 2.0 m/s^2 | sourced: existing `a_lat_max_mps2` (`mppi.hpp:42`) |
| Stop deceleration | 1.0 m/s^2 | estimated; wheel speed fell at about 1.4 m/s^2 under zero command at 899.2 s; ground value unmeasured. Replace with the brake test below |
| Delay in the stop distance | 0.20 s | sourced: scan age p99 0.20 to 0.24 s in the bag |
| Margin | 0.08 m beyond the footprint | estimated (GPT-6) |

**Sim acceptance.** `ros_build_test.sh`, `l5_pnp_test.sh`, smoke battery twice: as is, and with `--planner-params-json '{"sim_guidance_clock_skew_s": 0.05, "driver": "pursuit"}'` (NEW value). Pass for pursuit: same as baseline, lap times reported next to MPPI. Unit tests: straight, constant arc, S-bend, one wall missing, sight-limited stop, open polyline never wraps.

**Car acceptance.** First a brake test: straight line at 1.3 m/s, cut the command, measure the stop distance with a tape; put the deceleration in the table above. Then both drivers, `lap_mode:=observe`, order A B B A, 10 laps each, each direction. Watch for inside-corner clipping. Report per block: lap 1, first five, median, brakes, minimum clearance. No default changes in this phase.

### P7. Pick the driver and remove what lost

**Goal.** One default driver; the other frozen behind the switch; dead code out.

**Rule (proposed, owner decision 1).** Pursuit becomes default if its median lap is within 3 percent of MPPI or better, with no more brakes and no contact. Ties go to pursuit.

**Files.** If pursuit wins: touch `pnp.launch.py` (default), delete `ros_ws/src/racer_planner/src/gate_predictor.cpp`, `gate_binding.hpp`, the gate cost and barrier parameters, `lap_reward_mode`, `lap_terminal`, and the K1 to K6 table in `pnp.launch.py`; the D v1 variant buttons leave the app. If MPPI wins: touch `mppi.cpp` to add the pursuit sequence and a pure braking sequence as structured samples and as the fallback order (best clean sample, pursuit, brake); keep the K table until P10 is decided. Either way `prototype` stays launchable until the deletion is approved (owner decision 10).

**Starting values.** MPPI samples stay 512 (sourced: fits with dyn-v0.1 under RT). Target after cleanup: about 40 planner parameters (estimated; 107 today).

**Sim acceptance.** `ros_build_test.sh`, `l5_pnp_test.sh`, `l5_pnp_laps_test.sh`, smoke battery. If MPPI stays: the narrow gap case OD from `docs/notes/oracle-track-2026-11.md` is run and its result recorded (it stalls today).

**Car acceptance.** Scorecard with the new default. Report within the P6 numbers; nothing else changes.

### P8. Second layout: the plug-and-play test

**Goal.** The first evidence on a track the car has not seen. No code. It comes before any speed work because it decides the perception default and costs one session.

**Files.** None in the repo. One page in `docs/notes/` with the rule below, written before the session.

**Rule.** The second person rearranges the walls with the materials already in the room, including one blind bend. No retraining, no retuning, empty lap memory. Four cold starts: net v2 and geometric, each direction. Pass per start: lap 1 without contact or takeover, 10 laps, median of laps 6 to 10 faster than lap 1, lap count correct, 0 resets.

**Sim acceptance.** Smoke command on `--track chicane` and `--track lane_open_side`, both directions, both `--backend net` and `--backend geometric`. Reported, not gated (no baseline exists for these with PnP).

**Car acceptance.** The rule above, from the report. Perception default after this: the backend with more passes; ties to geometric. If net v2 fails where geometric passes, net leaves the default.

### P9. One speed experiment (only with owner decision 6)

**Goal.** Find out whether this room has anything above 1.3 m/s.

**Files.** Create `training/pnp_models/dyn-v0.1b-<date>/` (a refit of dyn-v0.1's physical parameters with the existing code in `training/racer_pnp_dynamics`, no new model class, wider stated validity). Touch `pnp.launch.py` (`lean` bundle). First check what speeds the existing bags hold (`car-data/pnp/exc-2026-11-16`); I did not verify that data above 1.3 m/s exists.

**Starting values.** `v_max` 1.6 m/s for one session (estimated). TTC thresholds unchanged at 0.60 / 0.71 s (sourced: `/safety/events`).

**Sim acceptance.** Smoke battery with `--v-max-mps 1.6` and the new bundle. It only shows nothing breaks; the sim plant is the model.

**Car acceptance.** Scorecard at 1.3 and at 1.6. Stop rule: if the median does not improve by 3 percent, or obstacle brakes exceed 1 in 20 laps, go back to 1.3 and close the question for this room.

### P10. Station speed profile (only if P9 or P8 shows a need)

**Goal.** Replace D v1 with a per-station speed table that backs off only where something happened. Build it only if the scorecards show events tied to one place costing whole-lap cap steps. At 1.3 m/s in this room both reports expect no gain from it.

**Files.** Create `ros_ws/src/racer_laps/src/racer_laps/speed_profile.py` and tests; touch `lap_memory_node.py` (`lap_mode:=profile` NEW), `pnp.launch.py`, runner (`--lap-memory profile` NEW). After it passes on the car: delete the value paths in `engine.py`, `safe_set.py`, and the K table if still present.

**Starting values.**

| Item | Value | Basis |
|---|---|---|
| Bin | 0.25 m | estimated (GPT-6); odometry drift is a few percent of 5.4 m |
| Rise | +0.05 m/s after two clean passes of a bin | estimated (GPT-6) |
| Back-off | 0.15 m/s lower from 1.0 m before to 0.3 m after the event, held 2 laps | estimated (both) |
| Never above | highest clean speed driven in the bin + 0.25 m/s, and `v_max` | estimated (Fable) |
| Missed or doubtful lap | no update | sourced: existing hold rule |

**Sim acceptance.** `l5_pnp_laps_test.sh`, smoke battery with the new mode, and one run with `--lap-truth-faults-json '{"drop_truth_crossings":[4,7]}'`. Unit test: scripted brake at one station lowers only that window; two clean passes restore it.

**Car acceptance.** Scorecard for `observe`, `v0`, `profile` on the same day. Then step a box toward the track edge on lap 6 to force one brake: the report must show a local dip and the next lap within 0.5 s of the lap before the brake. Keep `profile` only if the median of laps 6 to 10 is at least 3 percent better than `v0`.

### Not planned

MPCC, path memory (shifting the line), new perception or dynamics training, any LiDAR lap gate, more D v1 batteries. A learned part returns only by beating its classical switch on the scorecard on two layouts.

## 3. Decisions needed before work starts

1. **Driver scope.** CLAUDE.md names MPPI as the planner. Do you approve building the pursuit driver (P6) and letting it become the default under the 3 percent rule (P7)? If MPPI must stay for the thesis, P6 still runs as a baseline and P7 takes the MPPI branch.
2. **Freeze.** Do A, B and D v1 go back to frozen (reverses decision 27), with learned parts as ablations that must win on the car? This changes the "ML thesis" framing of 2026-11-12.
3. **Lap 1 speed.** 0.5 m/s as today, 0.9 with 0.2 steps (my proposal), or the fixed cap from lap 1 (GPT-6's `observe` default)? Evidence: one clean 6-lap run at fixed 1.3.
4. **Missed gate behaviour.** Hold the current cap (my proposal) or keep dropping to the lap 1 cap as the code does now? GPT-6's wording would keep the drop.
5. **Reverse.** Automatic reverse off in the `lean` profile?
6. **Above 1.3 m/s.** Is P9 allowed, with a bundle whose validity is stated wider than 1.3? TTC thresholds stay as they are.
7. **Second layout.** Can the room be rearranged for P8, and before the speed work as ordered here (both reports put it last)?
8. **Monitor node.** The app's own design note (`rosstate.py`) argues against adding a status node to the stack. P1 adds one, non-required. Accept?
9. **Battery.** 10.8 V is amber by the code's thresholds. Should amber still ask for an override every drive? Any calibration waits for the paired readings in P2.
10. **Deletion.** When may K1 to K6, the gate cost code and the LiDAR lap sources be deleted: at P7 as written, or kept behind switches?
11. **Roadmap and paperwork.** Enter P1 to P10 in `claude-docs/01-roadmap.md` (currently no entry after 2026-11-18)? Do these phases use the one-page scorecard instead of a preregistration each? What happens to the two untracked `evaluation/prereg/pnp-v0.6-*.yaml` files and the unmerged `feat/dv1-b12` branch?
12. **Start marker.** If P5 still misses crossings, is a printed marker at the start line acceptable, or does "no map" also mean no marker?

## Amendment (owner decision 45, 2026-12-01)

The full learned stack is the default, reversing the freeze in decision 42. `profile:=prototype` (net v2, learned
dynamics dyn-v0.7p with fast_mlp and float32, D v1 K6, MPPI 512 samples) runs with `rt_sched` on and is what every car
scorecard drives first; `lean` (dyn-v0.1, D v0) is the same-day baseline. The P1 load bench decides on the stand between
dyn-v0.7p and dyn-v0.10. P4's lap memory fixes target D v1 (they live in `engine.py` already); its launch changes also go
into `PROFILES["prototype"]` (`recovery_enabled` false, `v_lap1_mps` 0.9, cap step 0.2, `ttc_warning_zone_laps` 2,
`reset_on_brake` false, `dynamics_mlp_float32` true).
