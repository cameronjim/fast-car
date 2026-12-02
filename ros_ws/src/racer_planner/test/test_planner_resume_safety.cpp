// A planner that is driving when safety_node's watchdog trips on a LATE /drive_raw delivery,
// against the real gate (racer_safety's own compiled sources, read only, see CMakeLists.txt).
//
// Found 2026-11-17 in the L5 canary's stall cases (arrival trace, run of the same head on a
// laptop): the planner published on time, 20 ms apart, but one message reached safety_node 58 ms
// after the one before it, so the node's watchdog (60 ms) tripped and its output went to speed 0.
// The planner's own gap was 49 ms, under gap_reset_s (50 ms), so it did not restart its speed ramp
// from 0, and the next command asked for 0.56 m/s from a standstill. The gate allows
// max_acceleration * dt of speed growth, 0.23 m/s on that cycle, and reported rate_limit.
//
// The model: the planner ticks every 20 ms and reads the gated /drive the real gate produced on the
// cycle before. safety_node's cycles run on time, but for `lost` cycles from tick `at` its newest
// /drive_raw is still the one from tick at-1, so its age passes the watchdog timeout. Then the
// newest command arrives. The test counts the gate's rate_limit activations.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "gate_safety_rig.hpp"
#include "planner_rig.hpp"
#include "test_support.hpp"

using namespace racer_planner;
using namespace racer_planner::rig;
using namespace racer_planner::test;

namespace {

constexpr double kTickS = 0.02;

struct Outcome {
  int rate_limits = 0;
  int watchdogs = 0;
  double speed_before_mps = 0.0;  // what the planner commanded the tick before the loss
};

Outcome resume_after_late_delivery(int at, int lost) {
  Rig r(small_config(0.5));
  r.gated_steering = 0.0;
  r.gated_speed = 0.0;
  const racer_safety::SafetyGateLogic safety(safety_limits(true));
  racer_safety::DriveCommand prev_out;
  GateCredits credits;
  Outcome o;
  Command visible;
  int last_delivered = -1;
  double t = 1000.0;
  for (int i = 0; i < at + lost + 40; ++i, t += kTickS) {
    const TickOutput out = r.tick(t);
    if (i == at - 1) o.speed_before_mps = out.cmd.speed_mps;
    const bool delivered = i < at || i >= at + lost;
    if (delivered) {
      visible = out.cmd;
      last_delivered = i;
    }
    racer_safety::GateInput gi;
    gi.command.speed_mps = visible.speed_mps;
    gi.command.steering_angle_rad = visible.steering_rad;
    gi.drive_raw_age_s = last_delivered < 0 ? 0.0 : (i - last_delivered) * kTickS;
    gi.dt_s = kTickS;
    gi.min_scan_range_m = std::numeric_limits<double>::infinity();
    gi.measured_speed_mps = prev_out.speed_mps;
    credits.apply(gi);
    const racer_safety::GateResult gr = safety.evaluate(gi, prev_out);
    credits.take(gr);
    for (const auto& a : gr.activations) {
      if (a.source == racer_safety::GateSource::kRateLimit) ++o.rate_limits;
      if (a.source == racer_safety::GateSource::kWatchdog) ++o.watchdogs;
    }
    prev_out = gr.output;
    r.gated_speed = gr.output.speed_mps;  // the planner reads it on its next tick
    r.gated_steering = gr.output.steering_angle_rad;
  }
  return o;
}

}  // namespace

TEST(ResumeAgainstSafety, TheLossReallyTripsTheWatchdogOfADrivingPlanner) {
  // Guards the test below against passing for the wrong reason.
  const Outcome o = resume_after_late_delivery(70, 5);
  EXPECT_GT(o.speed_before_mps, 0.2) << "the planner is not driving at tick 70";
  EXPECT_GE(o.watchdogs, 1);
}

TEST(ResumeAgainstSafety, AWatchdogTripOnALateDeliveryDoesNotMakeTheNextCommandClip) {
  for (const int lost : {4, 5, 6, 8}) {
    for (int at = 60; at < 90; ++at) {
      const Outcome o = resume_after_late_delivery(at, lost);
      EXPECT_EQ(o.rate_limits, 0) << "delivery lost for " << lost << " cycles from tick " << at;
    }
  }
}

// PLAN_PNP P3: the planner's OWN tick is late (gap over gap_reset_s), and the ramp restarts from
// the fresh gated speed instead of 0. The gate runs its own 20 ms cycles at a phase against the
// planner's ticks; each planner tick reads the newest gate output of a cycle before it (stamped
// with that cycle, delivered at once), and each gate cycle reads the newest planner command
// published before it, so the watchdog trips whenever the late tick leaves 60 ms without a
// command. Whatever the phase and the delay, the gate must never clip the command after the gap,
// and when the watchdog did not trip the command must not fall to a restart from 0 (the 386.00 s
// case of 2026-11-30: 1.16 to 0.08 m/s).
namespace {

struct LateOutcome {
  int rate_limits = 0;
  int watchdogs = 0;
  double before_mps = 0.0;     // the planner's command on the tick before the late one
  double min_after_mps = 1e9;  // the lowest command over the 10 ticks from the late one
};

LateOutcome late_planner_tick(double phase_s, double extra_s) {
  Rig r(small_config(0.9));
  const racer_safety::SafetyGateLogic safety(safety_limits(true));
  racer_safety::DriveCommand gate_out;
  GateCredits credits;
  LateOutcome o;
  const int late_at = 120;
  // planner tick times: every 20 ms, one of them extra_s late, then every 20 ms from it
  std::vector<double> ticks;
  double tp = 1000.0;
  for (int j = 0; j < late_at + 30; ++j) {
    ticks.push_back(tp);
    tp += kTickS + (j + 1 == late_at ? extra_s : 0.0);
  }
  double cycle = 1000.0 - kTickS + phase_s;
  bool have_cmd = false;
  Command cmd;
  double cmd_t = 0.0;
  double gate_t = 0.0;
  bool have_gate = false;
  for (std::size_t j = 0; j < ticks.size(); ++j) {
    // every gate cycle before this planner tick
    while (cycle < ticks[j]) {
      racer_safety::GateInput gi;
      gi.command.speed_mps = cmd.speed_mps;
      gi.command.steering_angle_rad = cmd.steering_rad;
      gi.drive_raw_age_s = have_cmd ? cycle - cmd_t : 0.0;
      gi.dt_s = kTickS;
      gi.min_scan_range_m = std::numeric_limits<double>::infinity();
      gi.measured_speed_mps = gate_out.speed_mps;
      credits.apply(gi);
      const racer_safety::GateResult gr = safety.evaluate(gi, gate_out);
      credits.take(gr);
      for (const auto& a : gr.activations) {
        if (a.source == racer_safety::GateSource::kRateLimit) ++o.rate_limits;
        if (a.source == racer_safety::GateSource::kWatchdog) ++o.watchdogs;
      }
      gate_out = gr.output;
      gate_t = cycle;
      have_gate = true;
      cycle += kTickS;
    }
    r.v = gate_out.speed_mps;
    TickInput in = r.input(ticks[j]);
    in.has_gated = have_gate;
    in.gated_stamp_s = gate_t;
    in.gated_speed_mps = gate_out.speed_mps;
    in.gated_steering_rad = gate_out.steering_angle_rad;
    const TickOutput out = r.planner.tick(in);
    if (static_cast<int>(j) == late_at - 1) o.before_mps = out.cmd.speed_mps;
    if (static_cast<int>(j) >= late_at && static_cast<int>(j) < late_at + 10) {
      o.min_after_mps = std::min(o.min_after_mps, out.cmd.speed_mps);
    }
    cmd = out.cmd;
    cmd_t = ticks[j];
    have_cmd = true;
  }
  return o;
}

}  // namespace

TEST(ResumeAgainstSafety, ALatePlannerTickRestartsFromTheGatedSpeedWithoutAClip) {
  int tripped = 0, kept = 0;
  for (int phase_ms = 1; phase_ms < 20; phase_ms += 2) {
    for (int extra_ms = 31; extra_ms <= 101; extra_ms += 5) {
      const LateOutcome o = late_planner_tick(phase_ms * 1e-3, extra_ms * 1e-3);
      ASSERT_GT(o.before_mps, 0.6) << "not driving before the late tick";
      EXPECT_EQ(o.rate_limits, 0) << "phase " << phase_ms << " ms, late by " << extra_ms << " ms";
      if (o.watchdogs == 0) {
        ++kept;
        EXPECT_GE(o.min_after_mps, 0.9 * o.before_mps)
            << "phase " << phase_ms << " ms, late by " << extra_ms << " ms: ramp restart";
      } else {
        ++tripped;
      }
    }
  }
  // both branches were exercised
  EXPECT_GT(tripped, 0);
  EXPECT_GT(kept, 0);
}
