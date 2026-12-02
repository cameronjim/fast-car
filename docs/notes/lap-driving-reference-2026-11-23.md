# Lap counter: driving reference and alias guard (S4)

Launch arg (lap_counter.launch.py, node params): `driving_reference` (default false), `lap_gate_ratio` (default 0.85).
Off: counting, events and status are the registered 51c ones. On: the peak frame of lap 1 becomes a second reference, similarity is the max of both from lap 2, the distance gate is `lap_gate_ratio` x the median of the last 3 lap distances (lap 1 on the fixed 3 m gate), events carry `reference`.

Replay (exact /lap/thumb, tools/lap_replay.py; truth = crossings every L m from the standing-reference peak grid; false = event more than 0.6 m off the grid, missed = grid crossing with no event):

| run | before false/missed | ratio 0.75 | ratio 0.85 |
|---|---|---|---|
| 11-23 D v0 cw geometric (27 crossings) | 14 / 13 | 15 / 14 | 0 / 0 |
| 11-23 observe cw | 1 / 0 | 5 / 4 | 1 / 0 |
| 11-23 net ccw | 0 / 0 | 0 / 0 | 0 / 0 |
| 11-23 net cw | 0 / 0 | 3 / 3 | 0 / 0 |
| 11-22 D v0 cw (record stream, approx) | 0 / 0 | 12 / 12 | 0 / 0 |
| 11-22 observe 210414 (approx) | 0 / 2 | 0 / 6 | 0 / 6 |
| 11-22 cw-check (approx) | 3 / 4 | 2 / 3 | 3 / 4 |

Findings: the cw alias sits at 0.77 to 0.78 of the lap, so decision 21's 0.75 does not stop it, and the driving reference adds its own early alias that 0.75 lets through. 0.85 clears tonight's data. It loses crossings when lap 1 swallowed a missed crossing (11-22 observe 210414: lap 1 = 2 laps raises the gate). Hence default off.

## P5 (2026-12-02): expected-line window from lap 2

`driving_reference` now also switches on the window rule of PLAN_PNP P5 and is on in `profile:=prototype` and `profile:=lean`. Lap 1 is unchanged (0.80, 3.0 m). From lap 2, with L the median odometry distance of the last three laps the camera counted: the window opens at `lap_gate_ratio` x L (0.85) and closes at `window_close_ratio` x L (1.25). At the close the crossing is the highest similarity in the window if it is at least `window_floor` (0.70), is not the window's first sample and a later sample fell `peak_fall` (0.15) below it. The event is published at the close, stamped at the peak (median latency 1.4 s on the 2026-11-23 and 11-30 bags). Otherwise the lap is missed: `anchor: "odometry"`, placed at the window's best sample if that reached the floor, else at L; it is doubtful in the lap memory (reason `anchor`, a camera fact, so the cap holds) and stays out of L. `/lap/status` carries `missed_streak`; the monitor warns at 2. A car standing past L after a fallen peak closes the window at once.

Replay (`tools/lap_replay.py <bag> --peak-table --rate-hz 30 --param driving_reference=true --param lap_gate_ratio=0.85`, one fresh counter per counter run of the bag): the 674.9 s crossing of 2026-11-30 run 3 is counted (0.763 standing, 0.838 driving); the 2026-11-22 cw alias (0.72 to 0.81 at 0.76 to 0.84 of the lap) is not; 2026-11-23 matches the log in every run. Unit fixtures: `ros_ws/src/racer_perception/test/fixtures/lap_window_*.csv`.

Known limits: lap 1 is still the 0.80 rule, so a lap 1 that counts an alias or swallows a crossing sets a wrong L for the run (2026-11-22 observe runs on the 4.7 frames/s record stream double every lap in replay; the live counter's lap 1 was right there). The event comes about 0.25 L after the line, so the lap memory's 2.5 s latency limit rejects it on laps slower than about 0.55 m/s over that stretch, and a run stopped within 1.4 m after the last line does not count that lap.
