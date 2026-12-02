# Prompts for the PnP review (identical for every model; paste as is)

## Round 1: independent report

I'm building a 1/10-scale autonomous racing car in this repo (ROS 2 Humble, Jetson Orin Nano, C++ for control, Python for training). The goal is a "Plug-and-Play Racer": put the car on a track it has never seen, with no map, and it drives a clean first lap, then gets faster lap over lap. The current system ("PnP") has four layers:
A. Track perception: a small learned net that turns each LiDAR scan into a local track (centreline, widths, per-point uncertainty).
B. Dynamics: a learned model (physics base plus a small MLP residual) used inside the planner.
C. Planner: MPPI (sampling-based MPC) over that dynamics model, behind a safety node that can brake.
D. Lap memory: learns a speed profile lap over lap (D v0: a speed cap schedule; D v1: a learned value and speed profile).

It works, but not well enough. On the car (2026-11-30): the full learned stack was too heavy for the Jetson and kept stopping and reversing. With lighter dynamics it reached a 4.69 s best lap, but the wheels twitch from brief false "blocked" stops. One safety brake resets all lap learning to the first-lap cap. The camera lap counter sometimes misses a lap. A fixed speed cap with no lap learning already gives about 5.0 s laps. Many learned versions tried overnight did not beat their baselines. I want a simple, elegant, proven design, not the most powerful one. I need a deep, concrete, end-to-end review and plan.

RULES: This is research and planning only. Do not write or change any code, config, test or existing doc, and do not run anything on the car. The only file you may create is your report: docs/research/REPORT_PNP_<your model name, lowercase>.md (for example REPORT_PNP_fable.md). Put your model name at the top of the report. The report is the plan of record for a final owner review; no code gets written until the owner has reviewed it, so make it complete enough to implement from.

Read first: docs/research/CODEBASE_DOSSIER_PNP.md and docs/research/CAR_NOTES_PNP.md. Then read the real sources yourself: CLAUDE.md, claude-docs/ (start with 00, 01, 04, 05, 13, owner-decisions-2026-11-16.md, overnight-2026-11-23.md), docs/notes/, evaluation/prereg/, and the code under ros_ws/src (racer_planner, racer_track_perception, racer_laps, racer_perception lap counter, racer_bringup) and training/. Do not trust the dossier blindly; it was written by the agent that built the system, so note anywhere it is wrong or self-serving. Car session evidence is in /Users/cameronjim/code/car-data/ (session-2026-11-22, -23, -30: logs, NOTES.md, MCAP bags). Mark anything you could not confirm from code or data.

Hard constraints (from CLAUDE.md, do not propose breaking them): no new hardware purchases; no behaviour cloning or imitation learning; the safety node and hardware RC mux are never bypassed; one source of truth for vehicle constants (config/vehicle_params.yaml); SI units; every run logged; no TensorRT, no custom ESC firmware; MPCC only as an explicitly flagged stretch. Compute budget: the Jetson Orin Nano CPU, shared with two cameras, LiDAR, and a rosbag recorder. Treat the planner's 50 Hz loop and 15 ms solve budget as real. If you think a constraint is the real problem, say so in section 8, but plan within it.

PART A: External research. Use web search extensively: many searches, not a few. Search papers (arXiv, IEEE, RSS, CoRL, ICRA, IROS), F1TENTH and autonomous racing literature and surveys, open-source race stacks on GitHub (for example the F1TENTH community stacks and ForzaETH's race stack), university team write-ups (Formula Student driverless, Indy Autonomous Challenge, Roborace), theses, and well-known blog posts. Find what actually works on small cars with limited compute, and why. For each method you recommend, name at least one place it was shown to work on a real car.
Cover at minimum:
- mapless and first-lap racing (reactive methods, local planning on unknown tracks, follow-the-gap and its limits);
- LiDAR track or boundary perception (classical geometry vs learned, centreline and width extraction, uncertainty, what runs in a few ms on CPU);
- vehicle dynamics models for 1/10 cars (kinematic vs single-track, tyre models, learned residuals, Gaussian-process and neural corrections, online adaptation, system identification from little data);
- MPPI and sampling-based MPC (cost design, sample counts, horizon, smoothing, what causes stop-and-go or "all plans blocked", and how others avoid it);
- alternatives to MPPI that are proven on F1TENTH-class cars (pure pursuit plus speed profile, MPC, MPCC as stretch);
- lap-over-lap learning (learning MPC, iterative learning control, raceline building from driven laps, speed profile learning) and how they handle safety events without throwing away all progress;
- lap and start-line detection without a map (LiDAR scan matching, odometry loop closure, camera place recognition);
- running all of this in real time on an embedded ARM CPU (scheduling, rate splitting, what runs at what Hz);
- safety layering for learned controllers;
- evaluation practice (how others measure "better", held-out tracks, sim-to-real gaps), and how much process is right for a two-person hobby project.
Cite every source with a link. Separate what a source actually says from your own inference. Do not invent paper titles, authors, repos or numbers; if you cannot find a source for a claim, say so.

PART B: Review of what was done. From the docs, code, notes and data, build an honest account of the project so far: each layer's versions, what was tried, what worked, what failed, what was tuned and why, and where effort was wasted. Identify the root cause of every complaint in CAR_NOTES_PNP.md, with file paths and line references. Distinguish architectural problems (wrong foundation, needs restructuring) from tuning problems (right structure, wrong numbers). Say plainly where the current design is over-engineered, where a simpler proven method would do as well, and where the evaluation process itself slowed progress. Flag any assumption you could not confirm.

PART C: The plan. Give a phased plan to get from the current state to a simple, robust, fast Plug-and-Play Racer. Order the phases so each builds on the last and the car can drive after every phase. Use phase IDs P1, P2, P3 and so on. For each phase:
- goal, and why it comes in this position;
- specific packages, nodes, files and training code to build, change or delete;
- target numbers to start from (rates, budgets, sample counts, horizons, model sizes, thresholds, lap-time goals), each marked as sourced or estimated;
- acceptance tests: in sim (with commands) and on the car (what to watch, what the logs must show);
- risks, and what to do if it still doesn't work.
Phase P1 must include debug tooling: a live readout of each layer's state and timing (perception age and confidence, planner state, solve time and samples, block reasons, lap memory cap and resets) and a one-command post-run report from the bag. It must also fix the car issues seen on 2026-11-30 that block reliable driving.

OUTPUT FORMAT (use these exact headings so I can compare reports from different models):
1. Executive summary (max 10 sentences)
2. Core principles (ranked, each with sources)
3. Reference architecture for a mapless 1/10 racer on an Orin Nano
4. Review and diagnosis of the current system (per layer and per car complaint; worked, failed, wasted, architectural vs tuning, with file references)
5. Phased plan (as specified above)
6. Tuning reference table (parameter, starting value, source or estimate)
7. What to remove or simplify
8. Open questions and unverified assumptions
9. Sources

Be specific and opinionated. Pick one approach and argue for it rather than listing options. Take as long as you need; depth matters more than speed.

## Round 2: cross-review (send after both reports exist)

Read every docs/research/REPORT_PNP_*.md written by another model alongside your own report. Do not change code or any report. Write docs/research/CROSSREVIEW_PNP_<your model name, lowercase>.md with these headings:
1. Where we agree (the plan items both reports support)
2. Where we disagree, and which side is right, with evidence (sources, code references, car data)
3. Errors or unsupported claims in the other report (and in your own, now that you have seen it)
4. Ideas from the other report you would adopt
5. Merged plan: one phased plan (P1, P2, ...) in the Round 1 format that you would ship
6. Questions the owner must decide before code is written

## Merge (one model, after the reports exist)

In docs/research/ are independent research reports on the Plug-and-Play racer (every REPORT_PNP_*.md, from different models), plus CODEBASE_DOSSIER_PNP.md and CAR_NOTES_PNP.md. Do not change any code, config, test or existing doc yet. CLAUDE.md's hard constraints still bind the plan.

1. Verify every claim the reports make about our codebase and car data against the real files (code under ros_ws/src and training/, docs, the logs and bags in /Users/cameronjim/code/car-data/). List each one as CONFIRMED, WRONG, or UNVERIFIABLE, with the file and line or the data you checked.
2. Compare the reports section by section. Where they agree, adopt it. Where they conflict, state both positions, pick one, and explain why with reference to our actual code, car data and constraints (Orin Nano CPU budget, no purchases, no behaviour cloning, safety layering untouched).
3. Write docs/research/PLAN_PNP.md: one merged phased plan with IDs P1, P2, and so on. Each phase must be small enough for a single focused session (one branch, one PR, one car session at most) and include: goal, files to create, touch or delete, starting tuning values (marked sourced or estimated), sim acceptance tests with the exact command, and car acceptance tests I can check by watching the car and the post-run report.
4. List anything that needs my decision before work starts.
