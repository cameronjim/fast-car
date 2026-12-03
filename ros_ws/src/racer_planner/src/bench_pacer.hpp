// BenchPacer: the release times of a duty-cycled bench loop (PLAN_PNP2 P2). The planner solves once
// per 20 ms timer tick, so a bench that solves back to back measures a different machine: no idle
// time for the caches and the governor, and under SCHED_FIFO the RT throttle (950 ms of every 1 s)
// cuts in. The pacer releases solve k at start + k * period (absolute, so it never drifts), and a
// solve that runs past the next release skips the releases it missed, as the planner's wall timer
// does, counting them.
#pragma once

#include <cstdint>

namespace racer_planner {

class BenchPacer {
 public:
  // period_ns > 0; start_ns is the first release.
  BenchPacer(std::int64_t start_ns, std::int64_t period_ns)
      : next_ns_(start_ns), period_ns_(period_ns) {}

  // The release to wait for before the next solve.
  std::int64_t next_release_ns() const { return next_ns_; }

  // Call when a solve released at next_release_ns() ends at end_ns. Moves to the first release
  // after end_ns and returns how many releases were missed on the way (0 when the solve fit).
  std::int64_t finish(std::int64_t end_ns) {
    next_ns_ += period_ns_;
    std::int64_t missed = 0;
    if (end_ns >= next_ns_) {
      missed = (end_ns - next_ns_) / period_ns_ + 1;
      next_ns_ += missed * period_ns_;
    }
    missed_ += missed;
    return missed;
  }

  std::int64_t missed() const { return missed_; }
  std::int64_t period_ns() const { return period_ns_; }

 private:
  std::int64_t next_ns_;
  std::int64_t period_ns_;
  std::int64_t missed_ = 0;
};

}  // namespace racer_planner
