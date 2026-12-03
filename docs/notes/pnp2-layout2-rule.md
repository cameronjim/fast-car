# Layout 2: the first plug-and-play test (PLAN_PNP2 P5, development)

Written before the session, before anyone has seen layout 2. Owner decision 50: layout 2 early
(development), a blind and frozen layout 3 later (P11).

## The layout

- The second person rearranges the walls with what is in the room. Nothing bought.
- It must have one blind bend (the far wall not in LiDAR view at the bend entry) and one section
  narrower than today's narrowest.
- The driver of the session does not help build it and does not walk it before the first block.
- Photo of the layout and a tape measure of the narrowest gap go into the session folder before the
  first block.

## What is frozen

- No retraining, no retuning, no code change between blocks.
- Lap memory empty at the start of every block (fresh launch).
- Stack: `main` at the commit named in the session note, prototype profile as shipped.

## Blocks (in this order)

1. prototype, cw, 12 laps
2. prototype, ccw, 12 laps
3. prototype with `backend:=geometric`, cw, 12 laps (the A baseline)
4. prototype with `backend:=geometric`, ccw, 12 laps
5. lean canary, one direction, 6 laps

A failed start or a takeover is a result and is reported; the block is not re-run to get a better one.

## Data

- Bags go to a new folder `car-data/session-<date>-layout2/`.
- Before anyone looks at them, every bag is tagged held-out in the A and B split files, so no later
  training or tuning can use layout 2 without saying so.

## What the report must show (car acceptance)

- Lap 1 without contact or takeover; 12 laps; 12/12 clean laps stored; hand count equals the counter;
  0 resets.
- Laps 6 to 12 median at least 10 percent faster than lap 1 (goal 15 percent), each direction.
- Net perception v2 passes at least as many blocks as geometric, with a lap 1 no slower.
- Every phase's robustness gate: 0 contacts, 0 takeovers, 0 wheel locks, 0 in-motion watchdog,
  at least 512 samples on all driving ticks, solve p99 under 12 ms.

## If it goes wrong

- The counter misses on the new layout: run the remaining blocks anyway (the lap memory holds on a
  doubtful lap) and move P10 (the learned lap descriptor) forward.
- Net v2 fails lap 1 where geometric passes: that is the result. Move P8 (calibrated confidence)
  ahead of P6.

## Sim (reported, not gated)

`smoke`-style runs with `--track chicane` and `--track lane_open_side`, both directions,
`--backend net` against `--backend geometric`, recorded in the session note.
