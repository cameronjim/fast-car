# Planner stall fix (layout 2, car 2026-12-07)

Follows the layout 2 diagnosis (branch `diag/layout2`, `docs/notes/layout2-diagnosis-2026-12-07.md`):
on layout 2 the planner stopped (BLOCKED, BELOW_SPEED_FLOOR) on bends the car could make,
because the stand-or-move choice was a cost tie. The soft clearance cost of every moving sample
rose until standing tied with moving. Layout 2 leaves at most 0.18 m between the full-lock outer
corner and the outer wall; layout 1 leaves 0.35 to 0.75 m.

## What changed (racer_planner only)

Two solver switches, both off by default, so the planner behaves exactly as before unless they
are set:

- `creep_on_tie` (bool, default false), with `creep_min_clearance_m` (0.06),
  `creep_min_progress_m` (0.05) and `creep_candidates` (8, at most 16). When the stand-or-move
  choice picks standing although collision-free moving samples exist, the cheapest such samples
  are re-timed and rolled out again. Re-timing means the speed floor over `plan_window_s`, then
  the sample's own speed capped at the floor. The cheapest re-timed sample becomes the plan
  (`final_sequence` 3, CREEP) if it:
  - does not collide (hard margin `d_hard_m`, unchanged);
  - keeps `creep_min_clearance_m`;
  - makes `creep_min_progress_m` of progress;
  - and, given a gate table, has a first command the predicted safety gate would neither brake
    nor hold latched (in-path distance at or over `limits.min_forward_clearance_m`, and time to
    collision over `limits.ttc_warning_s` at the larger of the floor and the wheel speed).

  If no sample qualifies, or the cap is under the floor, the plan stands as before. When every
  sample collides, the result stays ALL_COLLIDE.
- `soft_room_fraction` (0 = off), with `soft_base_min_m` (0.05). The base of the soft clearance
  margin is capped at `max(soft_base_min_m, soft_room_fraction * room)`, where room is the largest
  minimum clearance any collision-free moving sample kept in the previous solve. The speed term
  `t_headway_s * v`, the footprint, `d_hard_m` and safety_node are unchanged.

`pnp.launch.py stall_fix:=true` sets `creep_on_tie=true` and `soft_room_fraction=0.8`. The default
is false in every profile, prototype included (see the evidence below). The L5 runner takes
`--stall-fix`, and the pnp_monitor shows final sequence 3 as `creep`.

Two details came out of the closed-loop sim:

1. **Re-timing.** Holding the floor to the end of the horizon runs a sample past the point where
   it stops and into a wall it never reaches, so no creep ever qualified. The fix is to hold the
   floor over the plan window only.
2. **The gate check.** Without it, the creep requested speeds that safety_node's TTC gate braked:
   13 brakes in one layout 2 run against 0 without the fix.

## Evidence

**Open-loop replay** of the 2026-12-07 bag through `planner_replay_cli`, with recorded tracks
and recorded ticks, dynamics v0.11, a 1.3 m/s cap and recovery off (the prototype setting).
Counts are BLOCKED ticks by reason, base → fix:

| segment | ticks | base | fix |
|---|---|---|---|
| R5 (run A) | 1000 | 729 BELOW_SPEED_FLOOR | 10 WHEEL_STALLED |
| R6 (run B) | 2209 | 1616 ALL_COLLIDE + 15 BELOW_SPEED_FLOOR | unchanged (a genuine block) |
| R7 (run C) | 2307 | 1132 BELOW_SPEED_FLOOR | 14 WHEEL_STALLED |
| R8 (run D) | 5385 | 1179 BELOW_SPEED_FLOOR + 23 WHEEL_STALLED | 193 + 33 |

WHEEL_STALLED is an artefact of open-loop replay: the recorded wheel stays still while the
replayed plan moves. The creep alone (`creep_on_tie` without the room cap) gives the same
counts, so in replay the creep does the work.

**Closed-loop sim** on the reconstructed maps (`tests/l5_track_family/maps/`, prototype profile,
plant dyn-v0.11, 6 laps or 300 s, stall at 20 s):

| case | laps | contacts | min body clearance | notes |
|---|---|---|---|---|
| layout 1 base | 6 | 0 | 0.219 m | 6.19 6.48 6.56 6.43 6.56 6.44 s (sum 38.66) |
| layout 1 stall_fix | 6 | 0 | 0.219 m | 6.15 6.50 6.58 6.45 6.59 6.44 s (sum 38.71, +0.13 %) |
| layout 1 stall_fix + recovery | 6 | 0 | 0.214 m | 6.17 6.46 6.55 6.43 6.56 6.42 s (sum 38.59, -0.18 %) |
| layout 2 base | 0 | 0 | 0.235 m | blocked at the first bend after 2.0 m |
| layout 2 stall_fix | 0 | 0 | 0.181 m | blocked at the first bend after 2.3 m |
| layout 2 recovery only | 0 | 0 | 0.006 m | stalled after 5.1 m |
| layout 2 stall_fix + recovery | 6 | 0 | 0.070 m | 18.35 17.25 18.23 17.01 17.33 16.56 s; 11 safety brakes |
| same, repeat | 6 | 0 | 0.078 m | 18.38 17.27 17.30 16.38 18.51 17.72 s; 15 safety brakes |

The open-loop replay table was produced by the final code. The sim rows for layout 1 base and
layout 2 base and stall_fix were run before the re-timing and gate changes; base is the same code
path (the switches are off). The layout 2 stall_fix row is from the final code.

## Why stall_fix alone does not lap layout 2 in sim

The pose the approach leaves at the first bend is inside the safety gate's envelope at the floor:

- at 0.25 m/s, safety_node brakes at an in-path distance of 0.60 × 0.25 = 0.15 m or less;
- it only releases its latch above 0.71 × 0.25 = 0.18 m;
- layout 2's bend leaves at most 0.18 m.

At that pose every forward command is one the gate would brake. With the gate check the creep
refuses them, and the planner stands rather than leaning on the brake. The only way out is
backwards, so it takes recovery. stall_fix + recovery laps layout 2 without contact; recovery
alone does not.

## Open

- The prototype profile runs with `recovery_enabled=0`. Turning on `stall_fix` plus recovery for
  layout 2 is an owner call, so `stall_fix` stays off by default.
- Lap times on layout 2 (about 17 s) include a recovery reverse on bends; the approach speed into
  tight bends is the next lever. That is outside this fix.
- Not yet driven on the car.
