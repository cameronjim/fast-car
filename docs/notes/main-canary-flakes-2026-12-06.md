# Main's intermittent L5 canaries, 2026-12-06

Main CI went red on L5 jobs after merges that did not touch them (#294 to #298). The CI logs of the
last ~50 runs of the two jobs that failed most were read in full. Every fix below is in the test
harness; no threshold, gate, golden file or product code changes. Follows
`main-canary-flakes-2026-11-18.md`.

## 1. Oracle parity: `arrival spread 0.050 s` / `0.051 s` (limit 0.05)

Jobs 145845896125 and 145935709450, both `odom_first`. In both, the FIRST scan's two messages
arrived 0.050 and 0.051 s apart, and every one of the other 29 within 0.0016 to 0.0028 s. That is
a one-off cost in a node's first scan callback (the first publish of `LocalTrack`, lazy imports,
first allocations), not load and not the property under test (both nodes publish in the scan's
callback).

Fix: three warm-up scans are sent first, exactly like the timed ones, and must still produce one
message per node with the same shapes; only the 30 after them are timed against the same 0.05 s.

## 2. Oracle parity: `TimeoutExpired` waiting for oracle_track_node to exit

Jobs 143403477541 and 144890632999. The test sent SIGTERM to both nodes at the same moment and the
oracle node did not exit within 15 s. Two participants leaving the domain at once is the Fast-DDS
2.6 teardown race of `tests/launch_support/orderly_shutdown.py`.

Fix: the same remedy as orderly_shutdown: SIGINT one node at a time, newest first, wait for each
(still 15 s, still raises if a node does not exit), 0.5 s settle between them.

## 3. OD canary: `laps`, 2 ground truth laps of 3

Jobs 144090208581 and 145860065544, geometric backend, 0.15 m box. Both runs: 0 contacts, 0
brakes, gt laps [13.54, 13.55] and [13.66, 13.44] against [13.8, 13.54, 13.54] in a good run, and
`planner_states {'1': 2034}` / `{'1': 2013}`: no STARTING at all, about 87 DRIVING ticks fewer
than a good run (`{'0': 27, '1': 2121}`). The runner's planner status subscription matched about
1.7 s after the planner started (DDS discovery of a newly spawned node in a loaded container). The
registered truth starts at the first scan after the runner RECEIVED the first DRIVING report
(`registered_truth`), so it began after the car had left the line, and the run stopped (sim lap
tracker, 3 laps) before the truth's third crossing. It is case 4a of the 11-18 note, now with the
signature that proves it: the planner reports STARTING for at least 25 solves before its first
DRIVING, so a runner whose first status is DRIVING cannot have heard the planner from the start.

Fix: the runner records `planner_first_state`; `starvation.missed_planner_start` is a second piece
of evidence (beside the /drive_raw and /drive gaps) that a failing run was a machine problem, so it
is run again, at most 3 attempts, same judgement. The OD canary goes through
`starvation.run_judged` (it had no retry), and the lap learning canary's own rule includes it. The
registered truth rule is unchanged. A stack that fails every attempt still fails.

## 4. Localisation canary, oval: `hdg_p95_rad` over 0.12 (NOT fixed here: owner call)

See the section at the end.

### 4, the data

The oval canary's limits (`tests/l5_localization/test_localization_canary_oval.py`) were set on
2026-11-03 at "about 1.5 to 2 times the worst measured value", heading p95 worst 0.067 -> limit
0.12. The canaries moved to simulated time on 2026-11-14 (`sim-time-lockstep-2026-11-14.md`, oval
heading p95 then 0.097) and the limit was not re-derived.

Heading p95 of the oval canary in the last 34 CI runs of the job (passing and failing): 0.075 to
0.156, median about 0.10, over 0.12 in 9 of them (a few of those failed on another number too).
On an idle 10 CPU local container, two runs on main 1b7fa97: 0.0945 and 0.1129. EKF yaw drift
(`odom_yaw_drift_1s_p95_rad`, independent of AMCL) is the same locally and on CI (0.133 against
0.12 to 0.16), and the trajectory is the same in every run (677 to 680 samples). So this is not
the CI runner: the measured quantity now sits at the limit on any machine, with run to run spread
(AMCL's particle filter is not seeded by the test).

Options, none taken here because each one changes what the canary accepts:
- re-derive the oval limits from runs of the current stack by the canary's own stated rule (1.5 to
  2 times the worst measured value: a heading p95 limit around 0.24), with the measurements;
- find why sim time made heading worse (0.06 -> 0.10) and fix that instead; a real candidate is
  that AMCL now sees a different scan cadence or lags differently under the lockstep gate;
- run the AMCL canaries with a bounded rerun like the mapping canary (`--repeat until-pass:3`),
  which the 11-18 note judged right only where no run-level signal exists.
