// PLAN_PNP P3: stop cleanly. Ticks copied from the car bag of 2026-11-30
// (car-data/session-2026-11-30/2026-12-01T05-50-01_car_teleop; times are seconds from the first
// planner status, VERIFY_PNP N4 to N6 and F12).
//
// Each BagTick is one planner status of the bag: its arrival time, whether the bag's planner was
// BLOCKED with reason 2 (its plan under the speed floor), the speed cap it reported and the newest
// /odom/wheel speed before it. The rig cannot reproduce the bag's scene, so a tick the bag had
// under the floor is put under the floor here by a lap profile with a speed bound of 0 and a flat
// time to go (the moving samples gain nothing and pay the trust region: the solver picks the
// standing class, as it did at 931.66 and 950.50 under the lap bound). The wheel speeds, caps, tick
// times, the command before each episode and the episode lengths are the bag's. The speed floor is
// the bag's 0.25 m/s (dead zone 0.22 plus the 0.03 margin).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "planner_rig.hpp"
#include "racer_planner/lap_profile.hpp"
#include "test_support.hpp"

using namespace racer_planner;
using namespace racer_planner::rig;

namespace {

constexpr double kFloor = 0.25;  // the bag's speed floor (dead zone 0.22 + margin 0.03)

struct BagTick {
  double t;      // arrival, s from the first planner status
  bool stand;    // the bag's planner was BLOCKED, reason 2 (plan under the floor)
  double cap;    // its v_cap_mps
  double wheel;  // newest /odom/wheel speed before it
};

// A profile that makes the solver stand: speed bound 0, flat time to go, stamped now.
LapProfile stand_profile(double now) {
  std::vector<float> s, v, q;
  for (int i = 0; i < 61; ++i) {
    s.push_back(static_cast<float>(0.1 * i));
    v.push_back(0.0f);
    q.push_back(5.0f);
  }
  LapProfile p;
  EXPECT_EQ(
      make_lap_profile(s.data(), v.data(), q.data(), s.size(), v.size(), q.size(), now, now, &p),
      LapProfileStatus::kOk);
  return p;
}

struct CaseResult {
  std::vector<TickOutput> outs;  // one per bag tick
  double pre_cmd = 0.0;          // the command the warm-up reached
};

// Warm up to `pre_cmd` (the bag's last DRIVING command before the episode, used as the cap until
// the episode starts), then play the bag ticks. The gate passes everything: its output is the
// planner's previous command, as on the car with no intervention.
CaseResult play(const std::vector<BagTick>& ticks, double pre_cmd,
                PlannerConfig cfg = small_config(1.0)) {
  cfg.logic.v_max_mps = pre_cmd;
  Rig r(cfg, kFloor);
  double t = 1000.0;
  TickOutput out;
  for (int i = 0; i < 200; ++i, t += 0.02) {
    r.v = out.cmd.speed_mps;
    r.gated_speed = out.cmd.speed_mps;
    out = r.tick(t);
  }
  CaseResult res;
  res.pre_cmd = out.cmd.speed_mps;
  const double t0 = t - ticks.front().t;
  bool episode = false;
  for (const BagTick& b : ticks) {
    const double now = t0 + b.t;
    episode = episode || b.stand;
    r.planner.set_v_max(episode ? b.cap : pre_cmd);
    r.v = b.wheel;
    r.gated_speed = out.cmd.speed_mps;
    TickInput in = r.input(now);
    const LapProfile prof = stand_profile(now);
    if (b.stand) in.lap = &prof;
    out = r.planner.tick(in);
    res.outs.push_back(out);
  }
  return res;
}

// The P3 rule on a bag episode: while the wheel speed is at least the floor the command is never
// 0 and the state stays DRIVING; a standing tick is "slowing", never faster than the tick before,
// never under the floor, and falls at most stop_ramp_mps2 * elapsed; after the episode the speed
// continues from where it was, it does not restart from 0.
void expect_clean_stop(const std::vector<BagTick>& ticks, const CaseResult& res, const char* name) {
  ASSERT_EQ(res.outs.size(), ticks.size());
  const LogicParams lg;
  double prev = res.pre_cmd;
  bool after = false;
  for (std::size_t i = 0; i < ticks.size(); ++i) {
    const TickOutput& o = res.outs[i];
    const double dt = i == 0 ? 0.02 : std::min(ticks[i].t - ticks[i - 1].t, 0.02);
    if (ticks[i].wheel >= kFloor) {
      EXPECT_EQ(o.state, PlannerState::Driving) << name << " tick " << i;
      EXPECT_GT(o.cmd.speed_mps, 0.0)
          << name << " tick " << i << ": zero command at wheel " << ticks[i].wheel;
    }
    if (ticks[i].stand) {
      after = true;
      EXPECT_TRUE(o.slowing) << name << " tick " << i;
      EXPECT_EQ(o.block_reason, BlockReason::None) << name << " tick " << i;
      EXPECT_LE(o.cmd.speed_mps, prev + 1e-12) << name << " tick " << i;
      EXPECT_GE(o.cmd.speed_mps, kFloor - 1e-12) << name << " tick " << i;
      EXPECT_GE(o.cmd.speed_mps, prev - lg.stop_ramp_mps2 * dt - 1e-9) << name << " tick " << i;
    } else if (after) {
      EXPECT_FALSE(o.slowing) << name << " tick " << i;
      EXPECT_GE(o.cmd.speed_mps, kFloor - 1e-12) << name << " tick " << i << ": ramp restart";
    }
    prev = o.cmd.speed_mps;
  }
  // PLAN_PNP P3 item 5: with no hazard in the scene the command never falls under half of what it
  // was 0.2 s earlier (the stand or move preference change is needed only if it does).
  std::vector<std::pair<double, double>> hist = {{ticks.front().t - 0.02, res.pre_cmd}};
  for (std::size_t i = 0; i < ticks.size(); ++i) {
    hist.emplace_back(ticks[i].t, res.outs[i].cmd.speed_mps);
  }
  for (std::size_t j = 0; j < hist.size(); ++j) {
    for (std::size_t i = 0; i < j; ++i) {
      if (hist[j].first - hist[i].first <= 0.2 + 1e-9) {
        EXPECT_GE(hist[j].second, 0.5 * hist[i].second)
            << name << ": " << hist[i].second << " at " << hist[i].first << " to " << hist[j].second
            << " at " << hist[j].first;
      }
    }
  }
}

}  // namespace

// Run 2, 392.86 s: confidence dip, cap 1.30 to 1.14, command 1.17, 0.82, 0.70, then 8 ticks
// BLOCKED and a zero command at 0.84 m/s.
TEST(PlannerStopBag, T392_86_NoZeroCommandWhileTheWheelsTurn) {
  const std::vector<BagTick> ticks = {
      {392.846, false, 1.222, 0.842}, {392.862, true, 1.222, 0.843},
      {392.885, true, 1.222, 0.852},  {392.903, true, 1.144, 0.862},
      {392.923, true, 1.144, 0.854},  {392.943, true, 1.144, 0.820},
      {392.961, true, 1.144, 0.738},  {392.985, true, 1.144, 0.718},
      {393.008, true, 1.144, 0.745},  {393.023, false, 1.152, 0.702},
      {393.046, false, 1.160, 0.708}, {393.069, false, 1.167, 0.702},
  };
  const CaseResult res = play(ticks, 0.705);
  ASSERT_NEAR(res.pre_cmd, 0.705, 0.03);
  expect_clean_stop(ticks, res, "392.86");
}

// Run 4, 899.28 s: the lap memory reset dropped the cap 1.27 to 0.49 at 1.18 m/s; 14 ticks
// BLOCKED.
TEST(PlannerStopBag, T899_28_NoZeroCommandWhileTheWheelsTurn) {
  const std::vector<BagTick> ticks = {
      {899.260, false, 0.492, 1.144}, {899.283, true, 0.495, 1.043},
      {899.301, true, 0.498, 0.977},  {899.334, true, 0.500, 0.981},
      {899.353, true, 0.500, 0.968},  {899.378, true, 0.500, 0.948},
      {899.384, true, 0.500, 0.948},  {899.406, true, 0.500, 0.926},
      {899.421, true, 0.500, 0.905},  {899.441, true, 0.500, 0.857},
      {899.462, true, 0.500, 0.834},  {899.482, true, 0.500, 0.787},
      {899.501, true, 0.500, 0.748},  {899.520, true, 0.500, 0.705},
      {899.541, true, 0.500, 0.663},  {899.560, false, 0.500, 0.619},
      {899.581, false, 0.500, 0.586}, {899.602, false, 0.500, 0.559},
  };
  const CaseResult res = play(ticks, 0.436);
  ASSERT_NEAR(res.pre_cmd, 0.436, 0.03);
  expect_clean_stop(ticks, res, "899.28");
}

// Run 4, 931.66 s: lap bound near the floor, command 0.34 to 0.28 under a 0.75 cap, then 5 ticks
// BLOCKED and the wheels locked from 0.6 m/s.
TEST(PlannerStopBag, T931_66_NoZeroCommandWhileTheWheelsTurn) {
  const std::vector<BagTick> ticks = {
      {931.647, false, 0.748, 0.603}, {931.662, true, 0.748, 0.563},
      {931.682, true, 0.748, 0.503},  {931.702, true, 0.748, 0.522},
      {931.730, true, 0.748, 0.426},  {931.745, true, 0.748, 0.426},
      {931.766, false, 0.748, 0.456}, {931.782, false, 0.748, 0.376},
      {931.804, false, 0.748, 0.376},
  };
  const CaseResult res = play(ticks, 0.275);
  ASSERT_NEAR(res.pre_cmd, 0.275, 0.03);
  expect_clean_stop(ticks, res, "931.66");
}

// Run 4, 950.50 s: the same lap bound case, BLOCKED 3 ticks, DRIVING 1, BLOCKED 2.
TEST(PlannerStopBag, T950_50_NoZeroCommandWhileTheWheelsTurn) {
  const std::vector<BagTick> ticks = {
      {950.482, false, 0.828, 0.608}, {950.503, true, 0.828, 0.605},
      {950.523, true, 0.828, 0.571},  {950.542, true, 0.828, 0.517},
      {950.569, false, 0.828, 0.477}, {950.586, true, 0.828, 0.477},
      {950.605, true, 0.828, 0.465},  {950.623, false, 0.828, 0.412},
      {950.642, false, 0.828, 0.412}, {950.663, false, 0.828, 0.412},
  };
  const CaseResult res = play(ticks, 0.300);
  ASSERT_NEAR(res.pre_cmd, 0.300, 0.03);
  expect_clean_stop(ticks, res, "950.50");
}

// The same 931.66 ticks with slowing off (blocked_hold_s 0) reproduce the bag: BLOCKED and a zero
// command at once. Guards the tests above against passing for the wrong reason.
TEST(PlannerStopBag, WithSlowingOffTheBagEpisodeIsBlockedWithAZeroCommand) {
  const std::vector<BagTick> ticks = {
      {931.647, false, 0.748, 0.603},
      {931.662, true, 0.748, 0.563},
      {931.682, true, 0.748, 0.503},
      {931.702, true, 0.748, 0.522},
  };
  PlannerConfig cfg = small_config(1.0);
  cfg.logic.blocked_hold_s = 0.0;
  const CaseResult res = play(ticks, 0.275, cfg);
  for (std::size_t i = 1; i < ticks.size(); ++i) {
    EXPECT_EQ(res.outs[i].state, PlannerState::Blocked) << i;
    EXPECT_EQ(res.outs[i].block_reason, BlockReason::BelowSpeedFloor) << i;
    EXPECT_EQ(res.outs[i].cmd.speed_mps, 0.0) << i;
  }
}

// A plan under the floor for longer than blocked_hold_s at speed: slowing for the hold, then
// BLOCKED with speed 0 (the bound of the rule).
TEST(PlannerStop, AStandingPlanAtSpeedIsBlockedAfterTheHold) {
  std::vector<BagTick> ticks;
  for (int i = 0; i < 30; ++i) ticks.push_back({0.02 * i, i > 0, 0.8, 0.6});
  const CaseResult res = play(ticks, 0.6);
  const LogicParams lg;
  bool blocked = false;
  for (std::size_t i = 1; i < ticks.size(); ++i) {
    const double held = ticks[i].t - ticks[1].t;
    if (held < lg.blocked_hold_s - 1e-9) {
      EXPECT_TRUE(res.outs[i].slowing) << i;
      EXPECT_GE(res.outs[i].cmd.speed_mps, kFloor - 1e-12) << i;
    } else {
      blocked = true;
      EXPECT_EQ(res.outs[i].state, PlannerState::Blocked) << i;
      EXPECT_EQ(res.outs[i].block_reason, BlockReason::BelowSpeedFloor) << i;
      EXPECT_EQ(res.outs[i].cmd.speed_mps, 0.0) << i;
    }
  }
  EXPECT_TRUE(blocked);
}

// A plan under the floor once the wheel speed is under the floor: BLOCKED at once.
TEST(PlannerStop, AStandingPlanWithTheWheelsUnderTheFloorIsBlockedAtOnce) {
  const std::vector<BagTick> ticks = {
      {0.00, false, 0.8, 0.30}, {0.02, true, 0.8, 0.30}, {0.04, true, 0.8, 0.24}};
  const CaseResult res = play(ticks, 0.3);
  EXPECT_TRUE(res.outs[1].slowing);
  EXPECT_EQ(res.outs[2].state, PlannerState::Blocked);
  EXPECT_EQ(res.outs[2].cmd.speed_mps, 0.0);
}

// What must still stop at once, whatever the wheel speed.
TEST(PlannerStop, AllSamplesCollidingStopsAtOnceAtSpeed) {
  PlannerConfig cfg = small_config(0.6);
  Rig r(cfg, kFloor);
  double t = 1000.0;
  TickOutput out;
  for (int i = 0; i < 150; ++i, t += 0.02) {
    r.v = out.cmd.speed_mps;
    r.gated_speed = out.cmd.speed_mps;
    out = r.tick(t);
  }
  ASSERT_EQ(out.state, PlannerState::Driving);
  ASSERT_GT(out.cmd.speed_mps, 0.5);
  std::vector<PointXY> wall;
  for (double y = -1.0; y <= 1.0; y += 0.02) wall.push_back({0.1, y});
  r.set_points(wall);
  r.v = 0.6;
  out = r.tick(t);
  EXPECT_EQ(out.state, PlannerState::Blocked);
  EXPECT_EQ(out.block_reason, BlockReason::AllCollide);
  EXPECT_FALSE(out.slowing);
  EXPECT_EQ(out.cmd.speed_mps, 0.0);
}

// A wall across the lane close ahead at 0.6 m/s. Nearest, every sample collides (AllCollide);
// a little further, standing is clear and moving is not, but the slowing ramp would still hit it
// (its rollout is checked like a sample), so that is BLOCKED with a zero command at once too.
TEST(PlannerStop, AWallCloseAheadStopsAtOnceAtSpeedEvenWhenStandingIsClear) {
  int below_floor = 0;
  for (const double ahead_m : {0.15, 0.25, 0.35}) {
    PlannerConfig cfg = small_config(0.6);
    Rig r(cfg, kFloor);
    double t = 1000.0;
    TickOutput out;
    for (int i = 0; i < 150; ++i, t += 0.02) {
      r.v = out.cmd.speed_mps;
      r.gated_speed = out.cmd.speed_mps;
      out = r.tick(t);
    }
    ASSERT_GT(out.cmd.speed_mps, 0.5);
    std::vector<PointXY> walled = corridor_points();
    const double wall_x = r.g.body_max_x_m() + ahead_m;
    for (double y = -0.5; y <= 0.5; y += 0.02) walled.push_back({wall_x, y});
    r.set_points(walled);
    r.v = 0.6;
    out = r.tick(t);
    EXPECT_EQ(out.state, PlannerState::Blocked) << ahead_m;
    EXPECT_FALSE(out.slowing) << ahead_m;
    EXPECT_EQ(out.cmd.speed_mps, 0.0) << ahead_m;
    if (out.block_reason == BlockReason::BelowSpeedFloor) {
      ++below_floor;
      EXPECT_LT(out.collision_fraction, 1.0) << ahead_m;
    }
  }
  EXPECT_GE(below_floor, 1) << "no case where standing was clear: the test lost its point";
}

TEST(PlannerStop, AStaleScanStopsAtOnceAtSpeed) {
  PlannerConfig cfg = small_config(0.6);
  Rig r(cfg, kFloor);
  double t = 1000.0;
  TickOutput out;
  for (int i = 0; i < 150; ++i, t += 0.02) {
    r.v = out.cmd.speed_mps;
    r.gated_speed = out.cmd.speed_mps;
    out = r.tick(t);
  }
  ASSERT_EQ(out.state, PlannerState::Driving);
  ASSERT_GT(out.cmd.speed_mps, 0.5);
  r.v = 0.6;
  TickInput in = r.input(t);
  in.scan_stamp_s = t - cfg.logic.scan_hard_timeout_s - 0.01;
  out = r.planner.tick(in);
  EXPECT_EQ(out.state, PlannerState::NoScan);
  EXPECT_FALSE(out.slowing);
  EXPECT_EQ(out.cmd.speed_mps, 0.0);
}

TEST(PlannerStop, StaleOdometryStopsAtOnceAtSpeed) {
  PlannerConfig cfg = small_config(0.6);
  Rig r(cfg, kFloor);
  double t = 1000.0;
  TickOutput out;
  for (int i = 0; i < 150; ++i, t += 0.02) {
    r.v = out.cmd.speed_mps;
    r.gated_speed = out.cmd.speed_mps;
    out = r.tick(t);
  }
  ASSERT_GT(out.cmd.speed_mps, 0.5);
  r.v = 0.6;
  TickInput in = r.input(t);
  in.odom_stamp_s = t - cfg.logic.odom_hard_timeout_s - 0.01;
  out = r.planner.tick(in);
  EXPECT_EQ(out.state, PlannerState::NoOdom);
  EXPECT_EQ(out.cmd.speed_mps, 0.0);
}

// Run 2, 386.00 s: one publish tick 71 ms late, no safety event; the command went 1.16 to 0.08
// and took 0.4 s to come back. The planner held a gated /drive that arrived 12.6 ms after its last
// publish and echoed the command of the tick before (1.151).
TEST(PlannerStopBag, T386_00_NoRampRestartAfterALateTick) {
  struct T {
    double t, cap, wheel;
  };
  const std::vector<T> ticks = {
      {385.887, 1.300, 0.916}, {385.908, 1.300, 0.951}, {385.932, 1.300, 0.920},
      {386.003, 1.296, 0.876},  // 71 ms after the one before
      {386.026, 1.210, 0.880}, {386.042, 1.217, 0.874}, {386.065, 1.225, 0.886},
      {386.085, 1.233, 0.900}, {386.109, 1.241, 0.891}, {386.133, 1.249, 0.863},
  };
  // The rig's corridor holds the command a little under the bag's 1.164 at the bag's cap.
  PlannerConfig cfg = small_config(1.3);
  Rig r(cfg, kFloor);
  const VehicleGeometry g = r.g;
  double t = 1000.0;
  TickOutput out;
  std::vector<double> cmds;  // every published command, for the gate's echo
  for (int i = 0; i < 250; ++i, t += 0.02) {
    r.v = out.cmd.speed_mps;
    r.gated_speed = out.cmd.speed_mps;
    out = r.tick(t);
    cmds.push_back(out.cmd.speed_mps);
  }
  const double pre = out.cmd.speed_mps;
  ASSERT_GT(pre, 1.0);
  const double t0 = t - ticks.front().t;
  double last_pub = t - 0.02;
  for (std::size_t i = 0; i < ticks.size(); ++i) {
    const double now = t0 + ticks[i].t;
    r.planner.set_v_max(ticks[i].cap);
    r.v = ticks[i].wheel;
    TickInput in = r.input(now);
    // The gate's newest output: the command of the tick before the last, received 12.6 ms after
    // the last publish.
    in.gated_speed_mps = cmds[cmds.size() - 2];
    in.gated_stamp_s = last_pub + 0.0126;
    const double gated = in.gated_speed_mps;
    out = r.planner.tick(in);
    cmds.push_back(out.cmd.speed_mps);
    last_pub = now;
    if (i == 3) {
      EXPECT_TRUE(out.gap_reset);
      EXPECT_GE(out.cmd.speed_mps, gated - 1e-9) << "the ramp restarted under the gated speed";
      // what safety_node's limiter grows in one cycle from its output
      EXPECT_LE(out.cmd.speed_mps, gated + g.max_acceleration_mps2 * 0.02 + 1e-9);
    }
    if (i >= 3) {
      EXPECT_FALSE(out.gap_reset && i > 3) << i;
      EXPECT_GE(out.cmd.speed_mps, 0.5 * pre) << "tick " << i << ": command under half";
    }
  }
}

// The late tick with the gate's watchdog having braked (its newest output, received after the last
// publish, is 0): the ramp restarts from 0 as before.
TEST(PlannerStop, ALateTickAfterAWatchdogBrakeRestartsFromZero) {
  PlannerConfig cfg = small_config(0.9);
  Rig r(cfg, kFloor);
  double t = 1000.0;
  TickOutput out;
  for (int i = 0; i < 200; ++i, t += 0.02) {
    r.v = out.cmd.speed_mps;
    r.gated_speed = out.cmd.speed_mps;
    out = r.tick(t);
  }
  ASSERT_GT(out.cmd.speed_mps, 0.8);
  const double last_pub = t - 0.02;
  t = last_pub + 0.08;
  r.v = 0.85;
  TickInput in = r.input(t);
  in.gated_speed_mps = 0.0;
  in.gated_stamp_s = last_pub + 0.07;
  out = r.planner.tick(in);
  EXPECT_TRUE(out.gap_reset);
  EXPECT_LE(out.cmd.speed_mps, 0.45 * r.g.max_acceleration_mps2 * 0.02 + 1e-9);
}

// A late tick whose newest gated message arrived before the last publish (it says nothing about the
// gap) or is stale: restart from 0 as before.
TEST(PlannerStop, ALateTickWithoutAGatedMessageFromTheGapRestartsFromZero) {
  for (const double receipt_offset : {-0.005, -0.3}) {
    PlannerConfig cfg = small_config(0.9);
    Rig r(cfg, kFloor);
    double t = 1000.0;
    TickOutput out;
    for (int i = 0; i < 200; ++i, t += 0.02) {
      r.v = out.cmd.speed_mps;
      r.gated_speed = out.cmd.speed_mps;
      out = r.tick(t);
    }
    ASSERT_GT(out.cmd.speed_mps, 0.8);
    const double last_pub = t - 0.02;
    t = last_pub + 0.071;
    r.v = 0.85;
    TickInput in = r.input(t);
    in.gated_speed_mps = out.cmd.speed_mps;
    in.gated_stamp_s = last_pub + receipt_offset;
    out = r.planner.tick(in);
    EXPECT_TRUE(out.gap_reset) << receipt_offset;
    EXPECT_LE(out.cmd.speed_mps, 0.45 * r.g.max_acceleration_mps2 * 0.02 + 1e-9) << receipt_offset;
  }
}

// The P3 diagnostics on a driving tick.
TEST(PlannerStop, DiagnosticsAreFilled) {
  PlannerConfig cfg = small_config(0.6);
  Rig r(cfg, kFloor);
  double t = 1000.0;
  TickOutput out;
  for (int i = 0; i < 100; ++i, t += 0.02) {
    r.v = out.cmd.speed_mps;
    r.gated_speed = out.cmd.speed_mps;
    out = r.tick(t);
  }
  ASSERT_EQ(out.state, PlannerState::Driving);
  EXPECT_NEAR(out.speed_floor_mps, kFloor, 1e-12);
  EXPECT_EQ(out.confidence_binding, ConfidenceBinding::kNone);
  EXPECT_GT(out.clean_move, 0);
  EXPECT_GT(out.clean_still, 0);
  EXPECT_EQ(out.clean_move + out.clean_still,
            static_cast<int>(std::lround((1.0 - out.collision_fraction) * out.samples)));
  ASSERT_TRUE(std::isfinite(out.best_move_cost));
  ASSERT_TRUE(std::isfinite(out.best_still_cost));
  EXPECT_LT(out.best_move_cost + MppiParams{}.move_margin, out.best_still_cost);
  EXPECT_FALSE(out.slowing);
}
