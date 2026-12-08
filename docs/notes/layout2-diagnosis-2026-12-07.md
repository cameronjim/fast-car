# Layout 2 diagnosis (car session 2026-12-07)

Every stack stalled on layout 2: net prototype (three attempts), and geometric perception
with recovery on. Layout 1 runs clean on the same build. This note says why, with numbers.
It's diagnosis only: no planner or perception code was changed.

Data: `car-data/session-2026-12-07/2026-12-08T01-55-04_car_teleop` (one stack bag). The
layout 2 runs are R5 to R8 in `tools/pnp_replay.py --list-segments`:

| Run | Bag s | What | End |
|---|---|---|---|
| A (R5) | 2116 | first oval, tight end, net | BLOCKED below speed floor at 3 s, never moved again |
| B (R6) | 2281 | bent corner, net | 1 lap (clearance 0.10 m); lap 2 at 0.94 m/s, safety TTC brake, BLOCKED all collide |
| C (R7) | 2501 | corner widened, net | 3 laps (clearance 0.11, 0.07, 0.08 m), BLOCKED below speed floor twice, stuck on the second |
| D (R8) | 2781 | widened, geometric, recovery on | BLOCKED at 5 s, 3 reverse recoveries, exhausted |
| ref (R4) | 1149 | layout 1, K7 + adaptation | 12 clean laps, clearance 0.22 to 0.27 m |

## 1. The layout, reconstructed

The walls come from scan-to-map ICP on wheel odometry plus the commanded steering (bicycle
model). The fit is 1.00 median inlier share on every scan (0.94 min). The resulting maps are
`tests/l5_track_family/maps/layout{1,2}-2026-12-07.{yaml,pgm}` (0.05 m cells, origin at the
car's start pose). `tools/raceline/map_track.lane_report` was run on them as an independent
check.

![layouts](layout2-diagnosis-2026-12-07-map.png)

Both layouts are the same kind of track: a lane round a small island (about 0.5 x 0.4 m). The
car circles it at or near full lock the whole lap (|steer| > 0.40 rad on 86% of layout 1
driving ticks, 76 to 91% on layout 2). There are no straights. Layout 2 differs in its
outer wall: the bends the owner put in come much closer to the island.

| | Layout 1 | Layout 2 (widened) |
|---|---|---|
| Lane width median / p10 / min (lane_report) | 1.35 / 1.20 / 0.98 m | 1.12 / 0.93 / 0.85 m |
| Centreline length | 5.36 m | 4.61 m |
| Centreline radius, tightest | 0.43 m | 0.24 m |
| Outer wall, nearest to the island centre | 1.49 m | 1.13 m |
| Car's driven radius about the island (median, rear axle) | 0.80 m | 0.74 m |
| Driven path curvature radius p10 / median | 0.72 / 0.77 m | 0.68 / 0.77 m |

## 2. The car's limit against that wall

From `config/vehicle_params.yaml`:
- wheelbase 0.3302 m
- steering ±0.449 rad
- width 0.31 m
- front overhang 0.11 m

At full lock the rear axle turns on R = 0.685 m. The outer front corner sweeps
hypot(L + overhang, R + W/2) = 0.95 m about the turn centre, and the inner side 0.53 m.

So circling the island at full lock, perfectly centred, puts the outer front corner 0.95 m
from the island centre:

- **Layout 2:** with the nearest outer wall at 1.13 m, the most room any line can have
  there is 0.18 m. The car's actual line left 0.08 to 0.15 m. Per 20° sector of the measured
  table: +0.08 at -40°, +0.10 at -20°, +0.15 at -60° and 0°, about +0.24 on the left side
  (120 to 160°).
- **Layout 1:** the same number is 0.35 to 0.75 m all the way round.

The planner keeps:
- a hard clearance d_hard = 0.03 m, on a footprint with 6 cm corner circles;
- a soft clearance of d_soft = 0.15 + 0.25 v. That's 0.21 m at the 0.25 m/s speed floor,
  0.30 m at 0.6 m/s and 0.38 m at 0.9 m/s.

So on layout 2's bends the soft margin is bigger than the room that physically exists, at
every speed the car may drive (the floor included). Layout 1 never gets near it: plan min
clearance there has a median of 0.36 m and a p10 of 0.27 m.

## 3. What the planner saw at each stop

Measured at every BLOCKED onset, from `/pnp/planner/status`, `/pnp/local_track`, `/pnp/plan`
and `/scan`. "Footprint clearance" is the scan distance to the car's box.

| Stop | Reason | Footprint clearance now | Plan min clearance | Collision fraction | Track |
|---|---|---|---|---|---|
| A | below floor | 0.48 to 0.53 m | 0.18 to 0.24 m | 0.02 to 0.05 | net, conf 0 to 0.7, centre radius 0.45 m (wrong) |
| B | all collide (after TTC brake at 0.94 m/s) | 0.09, then 0.00 | 0.01 | 1.00 | net conf 1.0 |
| C1 | below floor | 0.23 to 0.29 m | 0.11 to 0.13 m | 0.04 to 0.12 | net conf 1.0, centre radius 1.55 m |
| C2 | below floor | 0.35 to 0.41 m | 0.11 to 0.15 m | 0.05 to 0.22 | net conf 1.0, centre radius 0.90 m |
| D | below floor, then recovery exhausted | 0.29 m | 0.15 to 0.21 m | 0.04 to 0.15 | geometric: zigzag centreline (radius 0.27 m), overlapping boundaries |

![stall snapshots](layout2-diagnosis-2026-12-07-stalls.png)

The snapshots plot, in base_link: the scan, the perceived track and its boundaries, the
1.5 s plan, the full-lock rear-axle arc and the full-lock outer-front-corner sweep.

What this shows:

- **The below-floor stops (A, C1, C2, D) are not a car boxed in.** The car stood 0.23 to
  0.53 m from everything. The plan stopped because every forward arc at the car's tightest
  turn brings the footprint to 0.11 to 0.15 m of the outer wall ahead. In C1 and C2 the
  magenta full-lock corner sweep lies on the wall.
- **It's a cost tie, not a collision.** An open-loop replay of R7 through the real planner
  (`tools/pnp_replay.py`, recorded tracks and ticks, prototype parameters) reproduces both
  C stops at the same moments. Approaching each stop, plan progress falls from 1.0 m to
  0.1 m per horizon while the soft-clearance cost stays. The best moving rollout's cost
  meets the best standing one: move -0.53 vs still -0.79, and -2.59 vs -2.56. The mean plan
  drops under the 0.25 m/s floor, and `DrivabilityMonitor` calls it BLOCKED.
- **Prototype has recovery off (`recovery_enabled:=false`),** so A to C then sit still.
  Every ~4.6 s `start_stop_hold_s` sends the planner through STARTING again ("start gate
  passed after 0.00 s"), and it lands straight back in BLOCKED.
- **B is the one real near-contact.** Lap memory had raised the cap to 1.05 after a clean
  lap 1 that left 0.10 m. The car entered the bend at 0.94 m/s at full lock and swept wide.
  safety_node braked at TTC 0.24 s; footprint clearance was then 0.00 to 0.01, so it probably
  touched.
- **A is a perception stop.** The replay of R5 shows the net's confidence at 0 for the
  second before the stop. The planner was on the free-space field alone, which offered only
  0.22 to 0.25 m of progress per horizon. Standing won (still -2.63 against move -2.40) with
  0.21 to 0.29 m of plan clearance, so geometry was not the problem there.
- **Perception on layout 2:**
  - The net's track confidence drops to 0 once per lap at the same place, the lower-left
    bend (orange crosses in the figure): 14% of C's driving ticks under 0.5, 61% of A's.
  - In A its centreline curves at 0.45 m, tighter than the car can follow.
  - The geometric tracer's track in D is unusable: a zigzag centreline, crossing boundaries,
    valid count 4 to 16. It blocked 5 s in.
  - Layout 1: the net's confidence is never under 0.5.

## 4. Root causes, ranked by evidence

1. **The layout is at the car's turning limit, and the planner's margins are bigger than the
   room left.** 0.18 m is the best any line can do (measured walls plus vehicle_params),
   against a soft margin of 0.21 to 0.38 m and the 3 cm hard margin on a corner-rounded
   footprint. Every bend of every lap pays the clearance cost; whenever progress also drops,
   the stop wins. Evidence: the measurements, the replay cost tie, and the same stop with
   both perception backends.
2. **The line into the bends is wide, and the planner can't fix that within its horizon.**
   The car runs 0.9 to 1.0 m from the island centre on the right side of the lap (sectors
   -140° to -60°), then has to turn at full lock into the bend where the wall closes in. The
   horizon is 30 x 0.05 s = 1.5 s, about 0.4 to 1.3 m. The track term rewards progress along
   a centreline that sits mid-lane, and its half widths are always symmetric. Nothing pulls
   the car to the inside early. Evidence: path radius per sector (measure table), plans in
   the snapshots.
3. **Lap memory raises speed into a bend that lap 1 only just made** (B: 0.10 m clearance on
   lap 1, then a 1.05 cap). D v1 has no rule tying the cap to low clearance or full steering
   lock at a station.
4. **Perception doesn't generalise to this layout.**
   - The net drops to confidence 0 at one bend every lap. With confidence 0 the planner
     follows free space only, and in A it then stopped.
   - The geometric tracer produces a broken track here.

   The net still gave correct walls at C's stops (confidence 1.0), so this isn't the cause
   of C's stops, but it is of A's (the replay shows the free-space fallback's weak progress
   losing to standing) and D's.
5. **No recovery in prototype.** A stop the car could back out of becomes a dead end. D shows
   recovery alone doesn't fix it: three reverses, each straight back into the same tie.

## 5. Sim reproduction

Two reproductions, both with the prototype stack.

**Open loop:** `tools/pnp_replay.py`, the real planner on the recorded scans and tracks
(above). It reproduces both C stops and A's stop at the recorded moments.

**Closed loop:** the reconstructed maps as the sim world (`--track map`), the whole
prototype stack (`--pnp-profile prototype`: net trackperc-v2, dyn-v0.11 fast float32, D v1
K6 on the lap oracle, recovery off), dyn-v0.11 plant, sim time, clockwise:

| Sim world | Result |
|---|---|
| layout 1 (control) | 4 laps, 6.19 / 5.29 / 4.92 / 4.48 s, min body clearance 0.22 m, 0 contacts. This matches the car on layout 1 (4.4 to 4.7 s, 0.22 to 0.28 m). |
| layout 2 | 0 laps. Drove 1.96 m, then BLOCKED below speed floor for the rest of the run (1080 of 1263 ticks, every one reason 2), stopped 21.5 s, 0 contacts, min body clearance 0.24 m. Net track confidence was 0.96 mean, min plan clearance 0.11 m. |

So the sim shows what the car did: confident perception, the car well clear of every wall,
and the planner choosing to stand at the first inward bend. It's a planner cost and geometry
problem that reproduces off the car, so fixes can be judged in sim before a car session.

To rerun (ros-dev image, one container; the bundles mounted at `/workspace/data/pnp/models`):

    python3 tests/l5_reactive_bench/track_family_runner.py --driver pnp --pnp-profile prototype \
        --plant-bundle /workspace/data/pnp/models/dyn-v0.11-2026-12-01 --car params --sim-time \
        --reverse --track map \
        --track-params-json '{"map_yaml": "tests/l5_track_family/maps/layout2-2026-12-07.yaml"}' \
        --stop-after-laps 4 --duration 300 --stall-s 20 --out result.json

Layout 1 is the control: same command with `layout1-2026-12-07.yaml`. The geometric backend
on layout 2 was not run in sim (the car run D already shows its broken track).

## 6. Candidate fixes and what they cost

| Fix | What it does | Cost / risk |
|---|---|---|
| Owner: open the bends so the outer wall is ≥ 1.35 m from the island centre (≥ 0.4 m of room at full lock) | Removes cause 1 on this layout at once | None in code; doesn't make the stack plug-and-play for tight layouts |
| Speed-scaled soft margin with a floor matched to the available room: e.g. d_soft = min(0.15 + 0.25 v, k x local free width), or a smaller t_headway below 0.5 m/s | The planner keeps moving at floor speed through a bend that physically fits | Small code change in mppi.cpp cost; must be re-checked on the L5 batteries (clearance acceptance) and a replay of the 12-05 / 12-07 layout 1 bags |
| Tie-break to creep: when best moving and best standing costs are within ε and the moving one is collision-free, command the floor | Ends the BLOCKED-while-clear stops (A, C1, C2) | Small, in planner_logic; risk of creeping into a real block, bounded by d_hard and safety_node |
| Inside-line bias: an asymmetric lateral term (prefer the inner half of the corridor where the centreline curvature is high), or a longer horizon (40 to 50 steps) at low speed | Fixes cause 2: enters bends on the inside | Medium; solve time scales with the horizon (now ~8 ms of a 20 ms tick on the Jetson at 512 samples) |
| Lap memory: no cap raise at stations where lap 1 had clearance under ~0.15 m or steering within 0.02 rad of lock | Stops B | Small, in racer_laps engine (bound per station); fits the fix already queued for the lap-1 bug |
| Recovery on in prototype (with the tie-break above) | Gets out of a dead end | Config only; 2026-11-30 showed 4 useless reverses, so only together with the cost fix |
| Perception: add layout 2 scans to the net's training set; check the geometric tracer on an island lane with an inward-bent outer wall | Fixes cause 4 | Training run plus labels; layout 2 becomes development data (decision 50), so a blind layout 3 is still needed for qualification |

My recommendation, in order: tie-break to creep plus a room-matched soft margin (one PR,
judged by replaying R5 to R7 and the L5 batteries), the lap memory station rule (with the
lap-1 fix), then the inside-line bias. Until then, the owner's quickest unblock is opening
the two inward bends.
