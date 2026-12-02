# Car notes: Plug-and-Play racer (owner observations + log facts)

Factual record for the external review. Owner observations are quoted or paraphrased as reported; log facts are from
the lap memory, lap counter and planner logs. Nothing here is a diagnosis. Track: one indoor loop, about 5.2 to 5.7 m
per lap (the logged lap length), narrow, same room every session. All runs below are on that one track.

## Reference points (same track)
- Mapped raceline tracker (classical ceiling, needs a map): about 5.6 s per lap (2026-11-13).
- Gap follow (mapless classical floor): race profile drove badly on the car (2026-11-16).
- Session 2 (2026-11-23), PnP with geometric perception, dyn-v0.1, NO lap learning (`lap_mode:=observe`, cap fixed at
  1.3 m/s from lap 1): laps 5.55, 5.11, 5.18, 5.11, 5.04, 5.49 s. 0 brakes.

## Session 1 (2026-11-22): D v0 first drive
- Geometric perception, dyn-v0.1, D v0 (cap schedule), cw: 17 laps, 15.2 s down to about 6.7 s, cap reached 0.9.
  3 laps with brakes, 5 unclean.
- Cap bounced 0.6 / 0.7 because the lap length check rejected the shorter, faster line (later fixed: ratio check).
- Counter-clockwise: the camera lap counter caught 7/10, 1/10 and 9/10 crossings; run failed.
- Car ignored 43.6 s of commands once because the RC mux was not in auto.
- One 65.7 ms safety cycle stall fired the 60 ms watchdog (CPU contention after cameras were added).

## Session 2 (2026-11-23)
| run | perception | lap mode | laps | lap 1 | best clean | unclean | laps with brakes |
|---|---|---|---|---|---|---|---|
| observe cw | geometric | observe (1.3 fixed) | 6 | 5.55 | 5.04 | 0 | 0 |
| D v0 cw | geometric | v0 | 30 | 16.93 | 5.10 | 10 (missed gates late in run) | 1 |
| D v0 ccw | net v2 | v0 | 20 | 12.27 | 4.72 | 2 | 3 |
| D v0 cw | net v2 | v0 | 21 | 12.62 | 4.84 | 0 | 0 |

## Session 3 (2026-11-30): prototype
Raw notes: `/Users/cameronjim/code/car-data/session-2026-11-30/NOTES.md`; bag `2026-12-01T05-50-01_car_teleop`
(one bag for all runs). Node logs were lost with the container; key lines are in NOTES.md.

1. **Full prototype** (net v2, dyn-v0.7p + fast MLP, D v1 K6), cw.
   Owner: "it stopped and reversed for absolutely no reason a bunch of times", "wheels were clicked randomly", then
   "reversed a bunch and is stuck, not moving".
   Logs: planner sample count cut 512 to 128, solve 10 to 11 ms at 128 samples, local track up to 0.68 s old, planner
   state BLOCKED (5) with speed command 0, Jetson load about 7.
2. **Prototype with dyn-v0.1** (fast MLP off), cw, 20 laps.
   Owner: "definitely saw improvements", "the wheels occasionally twitched".
   Laps: 12.43 9.70 8.39 7.23 6.20 5.95 5.39 5.10 4.78 5.29 4.83 5.09 5.12 5.30 5.37(unclean) 5.46 5.21 5.26 4.69 5.01.
   0 brakes. 92 sample-count halvings (single solves of 17 to 28 ms).
3. **Same, ccw**, 14 laps.
   Owner: "mostly looks good, just slight wheel clicking and at one point the car started to go really slow".
   Laps: 10.89 9.30 8.13 7.07 6.34 5.61 5.32 5.00(unclean) 13.94(missed gate: two laps counted as one) 5.86 6.35 5.16
   5.07 5.03. 1 timing brake on lap 1. 81 sample-count halvings.
4. **Same as run 2 with RT scheduling on** (SCHED_FIFO for safety and planner), cw, 15 laps.
   Owner: "wheels still clicked", "car randomly became super slow", "was performing well then out of nowhere the car
   did 2 slow laps then started being slow again".
   Laps: 12.21 9.99 8.44 7.18 6.48 5.79 5.40 5.13 4.72 4.73, then lap 11 7.04 with 1 obstacle brake, lap memory reset
   (`brake_where_bound_above_lap1_cap`) to the lap 1 cap, then 13.09 11.03 9.97(unclean) 10.86.
   0 sample-count halvings. Planner log shows several BLOCKED blips (state 1 -> 5 -> 1, 0.04 to 0.3 s each).

Other observations this session:
- Camera lap counter: 30 frames/s processed at 6.7 to 7.4 ms each, about 135 frames dropped per 10 s.
- Battery: the app shows 10.9 V, the charger reads at least 0.7 V higher on the same pack; the low-battery check makes
  the owner override every drive (issue 273).
- Racer.app: the D v1 variant buttons are cut off after K4 (K6 selected but not visible).

## Complaint list (for Part B)
1. Full learned stack too heavy for the Jetson: stops, reverses, gets stuck.
2. Wheel twitch / clicking at speed, with or without RT scheduling.
3. One safety brake throws away all lap learning (drop to the lap 1 cap, relearn from scratch).
4. Camera lap counter misses crossings (ccw especially; late in long runs).
5. Lap learning barely beats a fixed cap: fixed 1.3 m/s from lap 1 gave about 5.0 to 5.1 s; best learned laps are 4.7
   to 4.8 s, and the first learned laps are 10 to 17 s.
6. Learned versions that win in sim or offline rarely change what runs on the car (see the dossier).
7. Battery voltage reading and override prompt.
