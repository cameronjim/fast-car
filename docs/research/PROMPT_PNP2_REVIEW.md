# Prompts for the PnP round 2 review (same text for every model; paste as is)

## Round 1: independent report (send to each model)

I'm building a 1/10-scale autonomous racing car in this repo (ROS 2 Humble, Jetson Orin Nano, C++ for control, Python for training). The goal is a "Plug-and-Play Racer": put the car on a track it has never seen, with no map, and it drives a clean first lap, then gets faster lap over lap. The driver has four layers: A, learned LiDAR track perception; B, learned dynamics (physics base plus an MLP residual); C, an MPPI planner over that dynamics model; D, lap memory that learns a speed profile lap over lap.

This is round 2. In round 1 you and another model reviewed the system. The merged result is docs/research/PLAN_PNP.md, checked in docs/research/VERIFY_PNP.md. Phases P1 to P5 are now built, merged and driven on the car. Read docs/research/HANDOVER_PNP_2026-12-02.md first. It covers what was built, the car results from 2026-12-02 (40 clean laps, 0 stops, 0 wheel locks, 512 samples throughout, 4.73 s best clockwise, counter-clockwise about 18 percent slower), the compute measured on the Jetson (the MPPI solve runs on 1 of 6 cores; the solve-time table per model and sample count), and the open problems.

**What I want, above everything else: the driver must be learned.** That was the point of Plug-and-Play from the start. Keep every learned layer learned, and make each one beat its classical baseline on the car. Find which parts are still classical (HANDOVER section 2) and say which should become learned, how, and in what order, within the compute and the constraints. A classical method is fine as a baseline, a safety fallback or a teaching signal, never as the answer. The MPPI planner with 512 samples or more is the planner. If you believe some part should stay classical, argue it in section 8 with evidence. Do not plan around it.

RULES: Research and planning only. Do not write or change any code, config, test or existing doc. Do not run anything on the car. The only file you may create is docs/research/REPORT_PNP2_<your model name, lowercase>.md (for example REPORT_PNP2_fable.md). Put your model name at the top. The report is the plan of record for the owner's final review, so make it complete enough to implement from.

Read: HANDOVER_PNP_2026-12-02.md, PLAN_PNP.md, VERIFY_PNP.md, your own round 1 report and the other model's (REPORT_PNP_*.md), CLAUDE.md, claude-docs/ (00, 01, 04, 05, 13, owner-decisions-2026-11-16.md, decisions 41 to 45 at the end), and the code: ros_ws/src/racer_planner (mppi.cpp, mppi_planner_node.cpp, mppi_bench.cpp, dynamics_model.cpp), racer_laps (engine.py, station_set.py), racer_track_perception, racer_perception lap counter, racer_bringup profiles, training/, tools/pnp_session/. The new bags and compute sweeps are in /Users/cameronjim/code/car-data/session-2026-12-02/. Older sessions are in the sibling folders. The handover was written by the agent that built the system. Check it against the code and the bags, and say where it is wrong. Mark anything you could not confirm.

Hard constraints (CLAUDE.md): no new hardware; no behaviour cloning or imitation learning; the safety node and hardware RC mux are never bypassed; one source of truth for vehicle constants (config/vehicle_params.yaml); SI units; every run logged; no TensorRT; no custom ESC firmware; MPCC only as a flagged stretch. Compute: the Jetson Orin Nano CPU (6 cores) shared with LiDAR, one or two cameras and a rosbag recorder. The planner runs at 50 Hz. Samples halve when a solve passes 15 ms; aim for p99 under 12 ms. Use the measured numbers in the handover, not guesses.

PART A: External research. Go wider and deeper than round 1. Run many searches, not a few. I want three kinds of sweep, each with its own section in the report:

1. **Literature reviews.** Find and read surveys and review papers first, then the primary papers they point to: autonomous racing surveys, learning-based control and MPC surveys, MPPI and sampling-based MPC, learned vehicle dynamics, learning MPC and iterative learning control, safe RL and safe exploration for racing, LiDAR boundary and track perception, place recognition and loop closure, real-time embedded control. Sources: arXiv, IEEE, RSS, CoRL, ICRA, IROS, L4DC, T-RO, RA-L, theses. For each method you rely on, name at least one place it was shown to work on a real car, ideally small-scale (F1TENTH, 1/10 or 1/43 cars, AutoRally, BARC).
2. **GitHub repository sweep.** Search GitHub for open-source race stacks and components and actually read their code, not just their READMEs: F1TENTH community stacks, ForzaETH race_stack, the TUM and Indy Autonomous Challenge stacks, AutoRally, MPPI implementations (for example in Nav2 and in torch- or JAX-based repos), learned-dynamics repos, LMPC and ILC repos, LiDAR boundary detection, and lap or loop detection. For each relevant repo give: the link, what it does, which parts are learned, its compute needs and hardware, whether it ran on a real car, its licence, and what we could adopt or learn from it. Look especially for **multi-threaded or SIMD MPPI on ARM CPUs** and **learned dynamics sized for embedded CPUs**.
3. **X (Twitter) findings.** Search X for posts and threads by researchers, F1TENTH and Indy Autonomous Challenge teams, and robotics engineers on these topics: MPPI tuning and stop-and-go, learned dynamics on small cars, lap-over-lap learning, sim-to-real for racing, running ML on Jetson CPUs. X often has practical results and demos that never reach a paper. Link every post. Mark X content as lower trust unless a paper, repo or video backs it up, and say what backs it.

For every source: a link, what it actually says, and your inference kept separate. Do not invent titles, authors, repos, posts or numbers. If you cannot find a source for a claim, say so.

Cover at minimum:
- making every layer learned on a CPU budget;
- multi-core and SIMD MPPI, and the samples and model size each buys;
- learned dynamics sizing and online adaptation;
- lap-over-lap speed profile learning that does not lock at a fixed point (HANDOVER 5.1), with safe exploration;
- learned terminal cost, value or proposal distributions for MPPI;
- learned perception confidence and calibration across driving directions;
- learned or classical lap detection;
- speed above 1.3 m/s in a small room;
- testing plug-and-play on a second layout;
- the lightest evaluation process that still tells the truth for a two-person project.

PART B: Review. From the handover, the code and the bags:
- Say what P1 to P5 actually fixed and what they did not, with evidence.
- Find the root cause of each open problem in HANDOVER section 5, with file and line references and the bag evidence. The counter-clockwise slowdown (5.1) and the residual click (5.4) matter most.
- Say which of round 1's conclusions now look wrong. In particular, was the "learned stack too heavy" conclusion a measurement problem?
- Separate architectural problems from tuning problems.

PART C: The plan. A phased plan, P1, P2 and so on (new numbering for this round), from today's state to a fully learned, robust, faster Plug-and-Play Racer. Order the phases so the car can drive after every phase, with the full learned stack as the default throughout. For each phase:
- the goal, and why it comes in this position;
- the packages, nodes, files and training code to build, change or delete;
- target numbers (rates, budgets, sample counts, model sizes, thresholds, lap-time goals), each marked sourced or estimated;
- acceptance tests in sim (exact commands) and on the car (what to watch, what the post-run report must show);
- risks, and what to do if it does not work.

The plan must include: a multi-core MPPI solve with a measured budget; a fix for the D v1 speed bound fixed point; a learned-gap roadmap (which classical parts become learned, and when); counter-clockwise as a standard test; and a load bench that measures what the car really does (RT priority, duty-cycled, real sensors).

OUTPUT FORMAT (use these exact headings so the reports can be compared):
1. Executive summary (max 10 sentences)
2. Core principles (ranked, each with sources)
3. Target architecture: a fully learned mapless 1/10 racer on an Orin Nano (what is learned, at what rate, on which cores, with what budget)
4. Review and diagnosis (P1 to P5 outcomes, each open problem with root cause and evidence, what round 1 got wrong)
5. Phased plan (as specified above)
6. Tuning and compute reference table (parameter, starting value, sourced or estimated)
7. What to remove or simplify
8. Open questions, unverified assumptions, and any part you argue should stay classical
9. Sources: literature reviews and papers
10. Sources: GitHub repositories (table: link, what, learned parts, compute, real car, licence, what to adopt)
11. Sources: X findings (link, author, claim, backed by what, trust level)

Be specific and opinionated. Pick one approach per problem and argue for it. Take as long as you need; depth matters more than speed.

## Merge: the solution roadmap (one model, after both round 2 reports exist)

In docs/research/ are independent round 2 reports on the Plug-and-Play racer (every REPORT_PNP2_*.md, from different models), plus HANDOVER_PNP_2026-12-02.md, PLAN_PNP.md and VERIFY_PNP.md. Do not change any code, config, test or existing doc. CLAUDE.md's hard constraints still bind. The owner's direction from the handover binds too: the driver is learned, the full learned stack is the default, and MPPI is the planner.

1. **Verify every claim about our codebase, car data and compute** that either report makes, against the real files (code under ros_ws/src and training/, docs, and the bags and sweeps in /Users/cameronjim/code/car-data/). List each one as CONFIRMED, WRONG or UNVERIFIABLE, with the file and line or the data you checked. Write this to docs/research/VERIFY_PNP2.md.
2. **Check the external sources** each report leans on most: open the paper, repo or X post, and confirm it says what the report claims. Mark claims that rest only on X content.
3. **Compare the reports section by section.** Where they agree, adopt it. Where they conflict, give both positions, pick one, and explain why against our code, car data, the measured compute, and the constraints (Orin Nano CPU, no purchases, no behaviour cloning, safety layering untouched, learned driver).
4. **Write docs/research/PLAN_PNP2.md: the solution roadmap.**
   - One merged phased plan with IDs P1, P2 and so on.
   - Each phase small enough for one focused session (one branch, one PR, at most one car session).
   - Each phase includes: goal; files to create, touch or delete; starting tuning values (marked sourced or estimated); sim acceptance tests with exact commands; car acceptance tests I can check by watching the car and reading the post-run report.
   - At the top, a one-page roadmap:
     - which layer becomes learned, or better learned, in which phase;
     - the compute budget per layer after the multi-core solve;
     - the lap-time and robustness targets per phase, cw and ccw.
5. **List every decision I must make before work starts,** each with your recommendation.
