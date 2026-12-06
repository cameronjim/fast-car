// Planner closed loop with no ROS (the L5 stand-in): a simulated car, synthetic worlds from wall
// segments, an oracle local track from the geometry and scans ray cast from the LiDAR pose at
// 10 Hz with 0.02 m noise and 0.1 s of latency. The simulated car is the model with a 10 percent
// slower speed lag and the command delay. v_max is 0.6. Seeded and deterministic.
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <iostream>
#include <random>

#include "sim_world.hpp"
#include "test_support.hpp"

using namespace racer_planner;
using namespace racer_planner::sim;

namespace {

SimSetup base_setup(const World& w) {
  SimSetup s;
  s.world = &w;
  s.geometry = test::binding_geometry();
  s.planner_dynamics = test::plain_dynamics();
  s.config.logic.v_max_mps = 0.6;
  s.config.tick_s = 0.02;
  s.config.mppi.seed = 1;
  s.config.max_samples = 768;
  s.config.mppi.samples = 768;
  return s;
}

void report(const char* name, const SimResult& r) {
  std::cout << "[closed loop] " << name << ": finished " << r.finished << ", time " << r.sim_time_s
            << " s, mean speed " << r.mean_speed_mps << " m/s, min body clearance "
            << r.min_body_clearance_m << " m, distance " << r.distance_m << " m, max solve "
            << r.max_solve_s * 1e3 << " ms, driving " << r.ticks_driving << " no_track "
            << r.ticks_no_track << " blocked " << r.ticks_blocked << " no_scan " << r.ticks_no_scan
            << "\n";
}

void expect_good_run(const SimResult& r) {
  EXPECT_TRUE(r.finished) << "did not finish in time";
  EXPECT_GE(r.min_body_clearance_m, 0.05) << "body got within 5 cm of a wall";
  EXPECT_GT(r.mean_speed_mps, 0.35);
  EXPECT_EQ(r.ticks_blocked, 0);
  EXPECT_EQ(r.ticks_no_track, 0);
}

}  // namespace

TEST(PlannerClosedLoop, StraightCorridor) {
  const World w = straight_corridor();
  SimSetup s = base_setup(w);
  s.max_time_s = 30.0;
  s.done = [](double x, double, double) { return x > 8.5; };
  const SimResult r = run_closed_loop(s);
  report("a straight corridor", r);
  expect_good_run(r);
}

TEST(PlannerClosedLoop, LeftBend) {
  const World w = left_bend();
  SimSetup s = base_setup(w);
  s.max_time_s = 30.0;
  s.done = [](double, double y, double) { return y > 3.5; };
  const SimResult r = run_closed_loop(s);
  report("b left bend", r);
  expect_good_run(r);
}

TEST(PlannerClosedLoop, RightBend) {
  const World w = right_bend();
  SimSetup s = base_setup(w);
  s.max_time_s = 30.0;
  s.done = [](double, double y, double) { return y < -3.5; };
  const SimResult r = run_closed_loop(s);
  report("c right bend", r);
  expect_good_run(r);
}

TEST(PlannerClosedLoop, StadiumTwoLaps) {
  const World w = stadium();
  SimSetup s = base_setup(w);
  s.start_x = 1.0;
  s.max_time_s = 60.0;
  const double two_laps = 2.0 * w.perimeter;
  s.done = [two_laps](double, double, double progress) { return progress >= two_laps; };
  const SimResult r = run_closed_loop(s);
  report("d stadium, two laps", r);
  expect_good_run(r);
}

TEST(PlannerClosedLoop, WallAcrossTheCorridorStopsBeforeIt) {
  const World w = corridor_with_wall(2.5);
  SimSetup s = base_setup(w);
  s.max_time_s = 15.0;
  const SimResult r = run_closed_loop(s);
  report("e wall across the corridor", r);
  EXPECT_GE(r.min_body_clearance_m, 0.05) << "touched or nearly touched the wall";
  EXPECT_LT(r.final_speed_mps, 0.02);
  EXPECT_TRUE(r.final_state == PlannerState::Blocked || r.final_state == PlannerState::Driving)
      << "final state " << static_cast<int>(r.final_state);
  EXPECT_GT(r.final_x, 1.0) << "it should have driven toward the wall first";
  EXPECT_LT(r.final_x, 2.5);
}

// Online speed adaptation on (prototype switch dynamics_adaptation): on a plant much slower to
// respond than the planner's model the stadium laps are as good as with it off, the estimate is
// finite, inside its limits, and says the car accelerates slower than the model (gain below 0).
TEST(PlannerClosedLoop, StadiumTwoLapsWithSpeedAdaptationOnASlowPlant) {
  const World w = stadium();
  for (bool adapt : {false, true}) {
    SimSetup s = base_setup(w);
    s.start_x = 1.0;
    s.max_time_s = 60.0;
    s.plant_speed_lag_factor = 1.6;
    s.config.adaptation.enabled = adapt;
    const double two_laps = 2.0 * w.perimeter;
    s.done = [two_laps](double, double, double progress) { return progress >= two_laps; };
    const SimResult r = run_closed_loop(s);
    report(adapt ? "stadium, slow plant, adaptation on" : "stadium, slow plant, adaptation off", r);
    expect_good_run(r);
    EXPECT_EQ(r.adaptation.enabled, adapt);
    if (adapt) {
      EXPECT_GT(r.adaptation.updates, 30u);  // one per 0.5 s window while driving
      EXPECT_TRUE(std::isfinite(r.adaptation.bias_mps2));
      EXPECT_LE(std::fabs(r.adaptation.bias_mps2), s.config.adaptation.bias_max_mps2);
      EXPECT_LE(std::fabs(r.adaptation.gain), s.config.adaptation.gain_max);
      EXPECT_LT(r.adaptation.gain, 0.0);
    } else {
      EXPECT_EQ(r.adaptation.updates, 0u);
      EXPECT_EQ(r.adaptation.gain, 0.0);
    }
  }
}

// Between-lap last-layer adaptation (PLAN_PNP2 P7, dynamics_adaptation last_layer): on a plant
// whose steady state speed is 10 percent under the planner's model (residual included), four
// stadium laps are as good as with it off; every lap boundary reports, the applied last layer
// stays inside its box, row 1 (yaw) is never touched, and the estimate is applied at clean laps.
TEST(PlannerClosedLoop, StadiumLapsWithLastLayerAdaptationOnASlowerPlant) {
  const World w = stadium();
  DynamicsParams dyn = test::plain_dynamics();
  dyn.residual.enabled = true;
  dyn.residual.hidden = 8;
  dyn.residual.input_mean = {0.4, 0.0, 0.4, 0.0};
  dyn.residual.input_std = {0.3, 0.3, 0.3, 0.3};
  dyn.residual.output_scale = {0.3, 0.02};
  std::mt19937 rng(7);
  std::normal_distribution<double> g(0.0, 0.3);
  dyn.residual.weights.resize(static_cast<std::size_t>(mlp_weight_count(8)));
  for (double& x : dyn.residual.weights) x = g(rng);
  for (bool adapt : {false, true}) {
    SimSetup s = base_setup(w);
    s.planner_dynamics = dyn;
    s.start_x = 1.0;
    s.max_time_s = 120.0;
    s.plant_speed_gain_factor = 0.9;
    s.lap_length_m = w.perimeter;
    s.config.last_layer.enabled = adapt;
    const double laps = 4.0 * w.perimeter;
    s.done = [laps](double, double, double progress) { return progress >= laps; };
    const SimResult r = run_closed_loop(s);
    report(adapt ? "stadium, 0.9 speed gain, last layer on" : "stadium, 0.9 speed gain, off", r);
    expect_good_run(r);
    ASSERT_GE(r.lap_times_s.size(), 3u);
    for (std::size_t i = 0; i < r.lap_times_s.size(); ++i)
      std::cout << "[closed loop]   lap " << i + 1 << " " << r.lap_times_s[i] << " s\n";
    if (!adapt) {
      EXPECT_TRUE(r.last_layer_laps.empty());
      continue;
    }
    ASSERT_GE(r.last_layer_laps.size(), 3u);
    for (const LastLayerLapStatus& st : r.last_layer_laps) {
      std::cout << "[closed loop]   last layer lap " << st.lap_index << ": applied " << st.applied
                << ", windows " << st.windows_used << " (" << st.windows_skipped
                << " skipped), innovation rms " << st.innovation_rms_mps << " mean "
                << st.innovation_mean_mps << ", drift " << st.drift_max_box << " of the box\n";
      EXPECT_TRUE(st.enabled);
      EXPECT_TRUE(st.applied);  // every lap here is clean
      EXPECT_GT(st.windows_used, 5u);
      EXPECT_TRUE(std::isfinite(st.innovation_rms_mps));
      EXPECT_LE(st.drift_max_box, 1.0);
    }
    EXPECT_GT(r.last_layer_laps.back().drift_rms, 0.0);  // the wheel speed moved row 0
  }
}

// The noise seeds change the run, not the verdict.
TEST(PlannerClosedLoop, BendsAcrossSeeds) {
  const World left = left_bend();
  const World right = right_bend();
  for (std::uint64_t seed : {2u, 3u, 4u}) {
    for (int dir = 0; dir < 2; ++dir) {
      SimSetup s = base_setup(dir == 0 ? left : right);
      s.max_time_s = 30.0;
      s.seed = seed;
      s.config.mppi.seed = seed;
      if (dir == 0) {
        s.done = [](double, double y, double) { return y > 3.5; };
      } else {
        s.done = [](double, double y, double) { return y < -3.5; };
      }
      const SimResult r = run_closed_loop(s);
      report(dir == 0 ? "bend left, seed sweep" : "bend right, seed sweep", r);
      expect_good_run(r);
    }
  }
}

// ---------------------------------------------------------------------------------------------
// v0.1: ovals at two lane widths in both directions, with and without a track, with a track that
// is wrong the way the first tracer was, on a plant with a speed dead zone and a steering lag the
// planner's model does not have. Two laps each, zero contact.

namespace {

constexpr double kDeadZone = 0.20;
constexpr double kFloorMargin = 0.03;

SimSetup oval_setup(const World& w, TrackMode mode) {
  SimSetup s = base_setup(w);
  s.track_mode = mode;
  // the bundle knows the dead zone: the planner's floor is the dead zone plus its margin
  s.planner_dynamics.nominal.speed_deadband_mps = kDeadZone;
  s.config.mppi.speed_floor_margin_mps = kFloorMargin;
  s.plant_dead_zone_mps = kDeadZone;
  s.plant_extra_steer_tau_s = 0.10;
  s.start_x = 1.0;
  s.max_time_s = 150.0;
  const double two_laps = 2.0 * w.perimeter;
  s.done = [two_laps](double, double, double progress) { return progress >= two_laps; };
  return s;
}

void run_ovals(TrackMode mode, const char* name) {
  for (double lane : {1.0, 1.3}) {
    for (int dir = 0; dir < 2; ++dir) {
      World w = oval(lane, 0.4, 2.0);
      if (dir == 1) w.mirror_y();
      SimSetup s = oval_setup(w, mode);
      const SimResult r = run_closed_loop(s);
      std::string label = std::string(name) + ", lane " + std::to_string(lane).substr(0, 3) +
                          (dir == 0 ? ", ccw" : ", cw");
      report(label.c_str(), r);
      EXPECT_TRUE(r.finished) << label << ": did not finish two laps in time";
      EXPECT_GE(r.min_body_clearance_m, 0.02) << label << ": too close to a wall";
      EXPECT_EQ(r.ticks_blocked, 0) << label;
      EXPECT_EQ(r.ticks_no_track, 0) << label;
      EXPECT_GT(r.mean_speed_mps, 0.25) << label;
      if (mode == TrackMode::None) {
        EXPECT_EQ(r.ticks_no_track_conf, r.ticks_driving) << label << ": confidence should be 0";
      }
    }
  }
}

}  // namespace

TEST(PlannerClosedLoop, OvalsWithTheOracleTrack) { run_ovals(TrackMode::Oracle, "oracle track"); }

TEST(PlannerClosedLoop, OvalsWithNoTrackAtAll) { run_ovals(TrackMode::None, "no track"); }

TEST(PlannerClosedLoop, OvalsWithTheTrackPushedTowardTheOuterWallInCorners) {
  run_ovals(TrackMode::Biased, "track pushed 0.25 m outward");
}

// A start nose-in to the outer wall at 30 degrees off its normal, 0.25 m from the nose: the forward
// arcs all hit the wall, so the planner must back out (RECOVERING) and then lap. Lane 1.3. (In a
// lane of 1.0 the same pose has the tail 4 cm from the inner wall and no 0.35 m reverse arc keeps
// the recovery's margin: see the wedged case below.)
namespace {
void nose_in_start(SimSetup* s, double lane, int dir) {
  const double wall_side = dir == 0 ? -1.0 : 1.0;  // the outer wall of the first straight
  const double yaw = wall_side * (M_PI / 2.0 - 30.0 * M_PI / 180.0);
  // The rear axle moves toward the wall until the nose is 0.25 m from it: the clearance to that
  // wall alone, measured in a world that has only the outer wall.
  World only_outer;
  only_outer.walls.push_back({-1.0, wall_side * lane / 2.0, 6.0, wall_side * lane / 2.0});
  double lo = 0.0, hi = wall_side * lane / 2.0;
  for (int i = 0; i < 60; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (body_clearance(only_outer, s->geometry, 1.0, mid, yaw) > 0.25) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  s->start_x = 1.0;
  s->start_y = 0.5 * (lo + hi);
  s->start_yaw = yaw;
}
}  // namespace

TEST(PlannerClosedLoop, NoseInToTheOuterWallRecoversAndThenLapsTwice) {
  for (int dir = 0; dir < 2; ++dir) {
    World w = oval(1.3, 0.4, 2.0);
    if (dir == 1) w.mirror_y();
    SimSetup s = oval_setup(w, TrackMode::Oracle);
    nose_in_start(&s, 1.3, dir);
    const SimResult r = run_closed_loop(s);
    const std::string label = std::string("nose-in, lane 1.3") + (dir == 0 ? ", ccw" : ", cw");
    report(label.c_str(), r);
    std::cout << "    recovering ticks " << r.ticks_recovering << "\n";
    EXPECT_TRUE(r.finished) << label << ": did not recover and finish two laps";
    EXPECT_GT(r.ticks_recovering, 20) << label << ": it never backed out";
    EXPECT_GE(r.min_body_clearance_m, 0.05) << label << ": too close to a wall";
    EXPECT_EQ(r.ticks_no_track, 0) << label;
  }
}

TEST(PlannerClosedLoop, AWedgedStartInANarrowLaneNeverTouchesAWall) {
  for (int dir = 0; dir < 2; ++dir) {
    World w = oval(1.0, 0.4, 2.0);
    if (dir == 1) w.mirror_y();
    SimSetup s = oval_setup(w, TrackMode::Oracle);
    nose_in_start(&s, 1.0, dir);
    s.max_time_s = 40.0;
    s.done = nullptr;
    const double start_clearance = body_clearance(w, s.geometry, s.start_x, s.start_y, s.start_yaw);
    const SimResult r = run_closed_loop(s);
    report("wedged start, lane 1.0", r);
    // wherever it ends up, it never got closer to a wall than where it started
    EXPECT_GE(r.min_body_clearance_m, std::min(start_clearance, 0.03) - 1e-9);
    EXPECT_EQ(r.ticks_no_track, 0);
  }
}
