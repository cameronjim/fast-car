# Codebase dossier: Plug-and-Play racer (as of main bd9c405, 2026-12-01)

Starting map for the external review. Written by the agent that built most of this, so verify everything against the
code and data; corrections are welcome. Facts only; no recommendations here.

## Hardware and runtime
- 1/10 car, Jetson Orin Nano (ARM CPU, GPU unused; no TensorRT by rule), 2D LiDAR (`sllidar_ros2`, on `/scan`), VESC ESC
  (wheel odometry from ERPM, no usable VESC IMU), steering servo via PWM, two cameras (USB used for the lap counter, CSI
  usually off), RC radio is kill-only through a hardware mux.
- Software: ROS 2 Humble in Docker on the car (`car-stack`, `car-camera` containers; Racer.app on the Mac drives them).
  Every run records a rosbag (MCAP) by rule.
- Vehicle constants: `config/vehicle_params.yaml` (gear ratio 8.32 and tyre radius 0.055 m set from a 3.00 m push test
  and a tape measure). Speed ceiling used in PnP runs: 1.3 m/s (VESC ERPM cap 9000).

## ROS graph for PnP (`ros_ws/src/racer_bringup/launch/pnp.launch.py`)
LiDAR + odometry -> **A** `racer_track_perception` (Python) -> `/pnp/local_track` -> **C** `racer_planner`
`mppi_planner_node` (C++, uses **B** dynamics bundle) -> `/drive_raw` -> `racer_safety` `safety_node` (C++, TTC and
watchdog brakes, rate limits) -> `/drive` -> drivers. **D** `racer_laps` `lap_memory_node` (Python) publishes
`/pnp/lap/guidance` (speed cap / profile) to the planner; lap events come from `racer_perception` `lap_counter_node`
(camera image similarity against a reference frame taken at the start mark).
Launch profile `profile:=prototype` sets all learned parts; explicit args override.

## A. Track perception (`ros_ws/src/racer_track_perception/`, training in `training/racer_pnp_perception/`)
- Backends: `geometric` (classical scan geometry) and `net` (small learned net run via a bundle; CPU). Output: local
  polyline of stations (0.20 m spacing, up to 16 stations), half widths, per-station sigma; validity V = stations until
  sigma reaches 0.25 m. A refinement step (`refine.py`) snaps the net output to the scan.
- Labels: self-labels from a scan tracer / ICP labeller on driven bags (`selflabel`); a fast-speed RMS gate flag and an
  arc-length / corner-smoothing flag were added late November.
- Versions: v0 to v2 published (v2 is in use). v3 to v9 trained Nov 23 to 25; all failed their pre-committed screens or
  held-out (H-layout, H-session) gates; v6 and v8 are candidates only. Notes: `docs/notes/trackperc-v*.md`,
  `docs/notes/label-map-check-2026-11-25.md` (old vs arc labels against a localised map: arc labels better on curvature,
  near-equal on position).
- Fused perception (brief 55, PR 239) not attempted on the car.

## B. Dynamics (`training/racer_pnp_dynamics/`, runtime in `racer_planner/src/dynamics_model.cpp`, `bundle_loader.cpp`)
- Model: physics base (kinematic / single-track step, "step contract" 1 or 2) plus a small MLP residual (for example
  4-32-32-2), optional online speed adaptation (`speed_adaptation.cpp`), optional ground scale (bundle format 1.2.0).
  Bundles carry golden rollouts checked at load; the planner refuses on mismatch.
- Versions: dyn-v0, dyn-v0.1 (2026-11-12, light; what drove well on 11-30), dyn-v0.7p (speed + yaw residual; prototype
  default), dyn-v0.6r (R6, failed), dyn-v0.8 / 0.9 / 0.10 (candidates; v0.10 halves solve time, fails only the yaw item).
  Finding: ground distance is about 0.91 of wheel distance under power (slip, not scale).
- The simulator's plant is built from these models, so dynamics is trained only on car bags. The 11-22 held-out parts
  have been scored about 4 times.
- Solve cost on the Mac (Linux container): dyn-v0.1 about 0.7 ms, dyn-v0.7p fast about 3.0 ms, float32 + fast about
  2.0 ms, v0.10 about 1.5 ms per scene. On the car (11-30) dyn-v0.7p could not keep 512 samples.

## C. Planner (`ros_ws/src/racer_planner/`, about 6,900 lines of C++ in `src/`)
- MPPI at 50 Hz, 512 samples, horizon 30 x 0.05 s, v_max 1.3 m/s. Sample budget halves when a solve exceeds 15 ms
  (`solve_halve_over_ms`) and grows back after fast solves.
- Pieces: `mppi.cpp`, `planner.cpp`, `planner_logic.cpp` (states: STARTING, DRIVING, NO_SCAN, NO_ODOM, BLOCKED, FAULT,
  RECOVERING), `distance_field.cpp`, `freespace_field.cpp`, `footprint.cpp`, `local_track.cpp`,
  `track_consistency.cpp` (bridges one bad track frame), `recovery.cpp` (reverse recovery), `gate_predictor.cpp` and
  `gate_binding.hpp` (TTC gate cost / barrier for D v1 K4 to K6), `lap_profile.cpp` (guidance), `ego_motion.cpp`.
- Known limit: stalls on a 0.67 m gap (sim case OD).
- Switches added in November: `dynamics_fast_mlp`, `dynamics_mlp_float32`, `gate_barrier_predicted`,
  `sim_guidance_clock_skew_s`, `rt_sched` (SCHED_FIFO via launch prefix, brief 52; passed its first car use 11-30).

## D. Lap memory (`ros_ws/src/racer_laps/`, about 7,600 lines of Python)
- D v0: cap schedule (`cap_schedule.py`): lap 1 at 0.5 m/s, cap raised each clean lap toward v_max; lap length ratio
  check 0.75 to 1.5; a brake where the bound is above the lap 1 cap resets memory to the lap 1 cap.
- D v1: learned value / speed profile over stations (`engine.py`, `station_set.py`, `safe_set.py`); variants
  registered, K1 to K6 (`dv1_variant`). K3 unsafe in sim (B11), K3s fixes TTC on dev seeds but not on harder cases,
  K6 (gate barrier on the first 4 plan steps) has 0 TTC warnings in the prototype sim harness; B12 registered "unsafe
  in sim" for K6 (one wide case slower, clearance 0.003 m short). K6 is the prototype default (owner decision 40).
- Lap source: camera (`racer_perception/lap_counter.py`, reference frame at the start, similarity threshold about 0.8)
  or map pose / start scan (`lap_detector.py`, `scan_match.py`, `gate.py`, `ring.py`).

## Safety (`ros_ws/src/racer_safety/`, `claude-docs/05-safety.md`)
Hardware RC mux (layer 1) is untouchable; `safety_node` gates `/drive_raw` -> `/drive` with TTC brakes, a 60 ms
watchdog and rate limits; 100 percent branch coverage gate; source changes need an approved brief.

## Simulation and tests
- Sim: extended `f1tenth_gym` (`sim/`, `racer_gym`), L5 harness `track_family_runner` with track families (T, S, N, P,
  room map, unseen variants), `--pnp-profile prototype` added 2026-11-26. Before that, D v1 sim batteries ran
  geometric perception with the dyn-car model, not the learned stack.
- Test layers L1 to L6 (`claude-docs/12-testing.md`); merge on local green (macOS suite + Linux colcon tests + L5 in
  the ros-dev image). About 3,050 colcon tests.

## Process facts (for the "where effort went" question)
- About 270 PRs; 55 numbered briefs (`claude-docs/briefs-v0.3` to `v0.5`); 22 preregistrations
  (`evaluation/prereg/`); about 40 owner decisions (`claude-docs/owner-decisions-2026-11-16.md`).
- Every learned version is judged by a rule committed before scoring, with held-out sets scored once per version.
- The residual-policy RL thesis before PnP ended as a null result (`claude-docs/08-learning.md`).
- Overnight log of November work: `claude-docs/overnight-2026-11-23.md`.

## Car results summary
See `docs/research/CAR_NOTES_PNP.md`. Short version: best laps of about 4.7 s on the one indoor track with net
perception, dyn-v0.1 and D v0 or D v1 K6; a fixed 1.3 m/s cap with no lap learning gave about 5.0 to 5.1 s; the full
learned stack (dyn-v0.7p) overloads the Jetson.
