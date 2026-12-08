// The layout 2 switches of the solver (car 2026-12-07, docs/notes/layout2-diagnosis-2026-12-07.md):
// creep_on_tie (a clean moving sample at the floor instead of standing on a cost tie) and
// soft_room_fraction (the soft clearance base capped by the room a clean moving sample kept).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "gate_test_support.hpp"
#include "racer_planner/mppi.hpp"
#include "test_support.hpp"

using namespace racer_planner;

namespace {

constexpr int kT = 30;
constexpr double kFloor = 0.25;

struct Env {
  VehicleGeometry g = test::binding_geometry();
  DynamicsParams dyn = test::plain_dynamics();
  DynamicsModel model{dyn, g, dyn.dt_s};
  DistanceField field;
  TrackProjector track;
  LocalTrackData data;

  Env() {
    data.frame_id = "base_link";
    data.station_spacing_m = kTrackStationSpacingM;
    data.valid_count = kTrackStations;
    for (int k = 0; k < kTrackStations; ++k) {
      data.x_m.push_back(k * kTrackStationSpacingM);
      data.y_m.push_back(0.0);
      data.half_width_left_m.push_back(0.5);
      data.half_width_right_m.push_back(0.5);
      data.sigma_m.push_back(0.02);
    }
    track.build(data, Pose2{});
    field.build(nullptr, 0);
  }

  void set_points(const std::vector<PointXY>& pts) { field.build(pts.data(), pts.size()); }

  SolveInput input(double v, double v_cap = 0.6) {
    SolveInput in;
    in.x0.v = v;
    in.v_cap_mps = v_cap;
    in.track = &track;
    in.field = &field;
    in.prev_cmd = Control{v, 0.0};
    return in;
  }

  MppiSolver solver(const MppiParams& p, int n = 256) const { return MppiSolver(p, model, g, n); }
};

// Standing always wins the stand or move choice (an extreme move margin): the tie of layout 2,
// made certain.
MppiParams standing_wins() {
  MppiParams p;
  p.horizon_steps = kT;
  p.samples = 256;
  p.seed = 5;
  p.speed_floor_mps = kFloor;
  p.move_margin = 1e6;
  return p;
}

std::vector<PointXY> wall_across(double x) {
  std::vector<PointXY> pts;
  for (double y = -1.0; y <= 1.0; y += 0.02) pts.push_back({x, y});
  return pts;
}

std::vector<PointXY> walls_along(double y_left, double y_right) {
  std::vector<PointXY> pts;
  for (double x = -1.0; x <= 6.0; x += 0.02) {
    pts.push_back({x, y_left});
    pts.push_back({x, y_right});
  }
  return pts;
}

}  // namespace

TEST(MppiCreep, OffTheTieStandsAsBefore) {
  Env e;
  e.set_points(walls_along(0.5, -0.5));
  auto s = e.solver(standing_wins());
  const SolveOutput out = s.solve(e.input(0.0));
  EXPECT_FALSE(out.creep);
  EXPECT_EQ(out.final_sequence, FinalSequence::kMean);
  EXPECT_LT(out.plan_speed_mps, kFloor);  // the standing class: under the floor over the window
  EXPECT_GT(out.clean_move, 0);           // there was a clean way forward: a tie, not a block
}

TEST(MppiCreep, OnTheTieCreepsAtTheFloorAlongACleanMovingSample) {
  Env e;
  e.set_points(walls_along(0.5, -0.5));
  MppiParams p = standing_wins();
  p.creep_on_tie = true;
  auto s = e.solver(p);
  const SolveInput in = e.input(0.0);
  const SolveOutput out = s.solve(in);
  ASSERT_TRUE(out.creep);
  EXPECT_EQ(out.final_sequence, FinalSequence::kCreep);
  EXPECT_FALSE(out.all_collide);
  EXPECT_DOUBLE_EQ(out.cmd.speed_cmd, kFloor);
  // The floor over the plan window, then never above it (the sample's own speed, capped).
  const int win = static_cast<int>(std::lround(p.plan_window_s / e.dyn.dt_s));
  const std::vector<Control>& seq = s.mean_sequence();
  for (int t = 0; t < static_cast<int>(seq.size()); ++t) {
    if (t < win) {
      EXPECT_DOUBLE_EQ(seq[t].speed_cmd, kFloor) << t;
    } else {
      EXPECT_LE(seq[t].speed_cmd, kFloor) << t;
    }
  }
  EXPECT_GE(out.plan_speed_mps, kFloor);  // the drivability monitor sees a moving plan
  EXPECT_GE(out.plan_min_clearance_m, p.creep_min_clearance_m);
  EXPECT_GE(out.plan_progress_m, p.creep_min_progress_m);
  EXPECT_FALSE(out.final_cost.collided);
  // The reported plan is the creep sequence's own rollout.
  CostBreakdown bd;
  s.evaluate_sequence(in, s.mean_sequence().data(), &bd);
  EXPECT_DOUBLE_EQ(bd.total, out.final_cost.total);
}

// The layout 2 sim stall: the clean moving samples slow down before a wall late in the horizon.
// Held at the floor to the end they hit it, so a creep re-timed that way never qualified and the
// car stood. With the sample's own (capped) speed after the plan window, a wall ahead that the
// floor would reach by the horizon's end still leaves a creep.
TEST(MppiCreep, ACreepFollowsASampleThatStopsBeforeAWallLateInTheHorizon) {
  bool found = false;
  for (double x = 0.3; x <= 1.5 && !found; x += 0.05) {
    Env e;
    std::vector<PointXY> pts = walls_along(0.5, -0.5);
    const std::vector<PointXY> across = wall_across(x);
    pts.insert(pts.end(), across.begin(), across.end());
    e.set_points(pts);
    MppiParams p = standing_wins();
    p.creep_on_tie = true;
    auto s = e.solver(p);
    const SolveInput in = e.input(0.0);
    const SolveOutput out = s.solve(in);
    if (!out.creep) continue;
    EXPECT_FALSE(out.final_cost.collided) << x;
    std::vector<Control> held = s.mean_sequence();
    for (Control& c : held) c.speed_cmd = kFloor;
    CostBreakdown bd;
    const double j = s.evaluate_sequence(in, held.data(), &bd);
    found = !std::isfinite(j) || bd.collided;
  }
  EXPECT_TRUE(found);
}

TEST(MppiCreep, ACreepThatWouldPassCloserThanItsClearanceStands) {
  Env e;
  const Footprint fp(e.g);
  // At the floor the horizon covers kFloor * 1.5 s = 0.375 m: the wall is 0.5 m beyond the front
  // circle, so a floor creep ends 0.125 m (less the circle geometry) from it.
  e.set_points(wall_across(fp.offsets()[2] + fp.radius() + 0.5));
  MppiParams p = standing_wins();
  p.creep_on_tie = true;
  p.creep_min_clearance_m = 0.3;
  auto s = e.solver(p);
  SolveOutput out = s.solve(e.input(0.0));
  EXPECT_FALSE(out.creep);
  EXPECT_LT(out.plan_speed_mps, kFloor);
  p.creep_min_clearance_m = 0.06;
  auto s2 = e.solver(p);
  out = s2.solve(e.input(0.0));
  EXPECT_TRUE(out.creep);
  EXPECT_GE(out.plan_min_clearance_m, 0.06);
}

TEST(MppiCreep, NoCreepWithoutEnoughProgressOrWithACapUnderTheFloor) {
  Env e;
  e.set_points(walls_along(0.5, -0.5));
  MppiParams p = standing_wins();
  p.creep_on_tie = true;
  p.creep_min_progress_m = 1.0;  // more than a floor creep covers in the horizon
  auto s = e.solver(p);
  EXPECT_FALSE(s.solve(e.input(0.0)).creep);
  p.creep_min_progress_m = 0.05;
  auto s2 = e.solver(p);
  const SolveOutput out = s2.solve(e.input(0.0, 0.5 * kFloor));  // cap under the floor
  EXPECT_FALSE(out.creep);
  EXPECT_EQ(out.cmd.speed_cmd, 0.0);
}

TEST(MppiCreep, EverySampleCollidingStaysAllCollide) {
  Env e;
  e.set_points(wall_across(0.2));  // the wall is inside the car already
  MppiParams p = standing_wins();
  p.creep_on_tie = true;
  p.d_hard_m = 0.03;
  auto s = e.solver(p, 128);
  const SolveOutput out = s.solve(e.input(0.0));
  EXPECT_TRUE(out.all_collide);
  EXPECT_FALSE(out.creep);
  EXPECT_EQ(out.final_sequence, FinalSequence::kAllCollide);
  EXPECT_EQ(out.cmd.speed_cmd, 0.0);
}

TEST(MppiCreep, AMovingPlanIsNotTouched) {
  Env e;
  e.set_points(walls_along(0.5, -0.5));
  MppiParams p;
  p.horizon_steps = kT;
  p.samples = 256;
  p.seed = 5;
  p.speed_floor_mps = kFloor;
  auto off = e.solver(p);
  p.creep_on_tie = true;
  auto on = e.solver(p);
  for (int i = 0; i < 5; ++i) {
    const SolveOutput a = off.solve(e.input(0.4));
    const SolveOutput b = on.solve(e.input(0.4));
    EXPECT_FALSE(b.creep);
    EXPECT_EQ(a.cmd.speed_cmd, b.cmd.speed_cmd);
    EXPECT_EQ(a.cmd.steering_cmd, b.cmd.steering_cmd);
    EXPECT_GT(b.cmd.speed_cmd, kFloor);
  }
}

TEST(MppiCreep, TheCreepChoiceIsTheSameForAnyThreadCount) {
  Env e;
  e.set_points(walls_along(0.45, -0.55));
  MppiParams p = standing_wins();
  p.creep_on_tie = true;
  auto one = e.solver(p);
  p.solve_threads = 3;
  auto three = e.solver(p);
  for (int i = 0; i < 4; ++i) {
    const SolveOutput a = one.solve(e.input(0.0));
    const SolveOutput b = three.solve(e.input(0.0));
    EXPECT_EQ(a.creep, b.creep);
    EXPECT_EQ(a.cmd.speed_cmd, b.cmd.speed_cmd);
    EXPECT_EQ(a.cmd.steering_cmd, b.cmd.steering_cmd);
  }
}

// The layout 2 sim, second stall: a creep the safety gate brakes. The planner's rollouts are clean
// (the distance field holds only the side walls), but the gate's scan has a wall just past the
// bumper: every creep would be braked (or held latched) by safety_node, so the plan stands. With
// the gate's wall far away the same tie creeps.
TEST(MppiCreep, NoCreepTheSafetyGateWouldBrake) {
  const GateConfig cfg = test::binding_gate();
  auto run = [&](double bumper_to_wall_m) {
    Env e;
    e.set_points(walls_along(0.5, -0.5));
    GateTable table(cfg.geometry, cfg.limits);
    const double x_head =
        bumper_to_wall_m - cfg.geometry.lidar_mount_x_m + cfg.geometry.body_front_x_m;
    test::ScanData scan = test::scan_of(cfg.geometry, test::wall_across_road(x_head));
    table.build(scan.view());
    MppiParams p = standing_wins();
    p.creep_on_tie = true;
    auto s = e.solver(p);
    SolveInput in = e.input(0.0);
    in.gate = &table;
    in.wheel_speed_mps = 0.0;
    return s.solve(in);
  };
  // Inside the release line at the floor: kFloor * ttc_warning_s, and at least the clearance.
  const double near_m =
      0.5 * std::max(cfg.limits.min_forward_clearance_m, kFloor * cfg.limits.ttc_warning_s);
  const SolveOutput near = run(near_m);
  EXPECT_FALSE(near.creep);
  EXPECT_LT(near.plan_speed_mps, kFloor);
  const SolveOutput far = run(5.0);
  EXPECT_TRUE(far.creep);
  EXPECT_DOUBLE_EQ(far.cmd.speed_cmd, kFloor);
}

TEST(MppiRoom, OffTheSoftBaseIsTheParameter) {
  Env e;
  e.set_points(walls_along(0.3, -0.3));
  MppiParams p;
  p.horizon_steps = kT;
  p.speed_floor_mps = kFloor;
  auto s = e.solver(p);
  for (int i = 0; i < 3; ++i) EXPECT_EQ(s.solve(e.input(0.3)).soft_base_used_m, p.d_soft_base_m);
}

TEST(MppiRoom, TheSoftBaseIsCappedByTheRoomTheLastSolveLeft) {
  Env e;
  // A lane 0.6 m wide: a 0.31 m wide car centred keeps about 0.14 m, under d_soft_base_m 0.15.
  e.set_points(walls_along(0.3, -0.3));
  MppiParams p;
  p.horizon_steps = kT;
  p.speed_floor_mps = kFloor;
  p.soft_room_fraction = 0.5;
  p.soft_base_min_m = 0.02;
  auto s = e.solver(p);
  const SolveOutput first = s.solve(e.input(0.3));
  EXPECT_EQ(first.soft_base_used_m, p.d_soft_base_m);  // no room known yet: uncapped
  ASSERT_TRUE(std::isfinite(first.room_m));
  EXPECT_LT(first.room_m, 0.3);
  const SolveOutput second = s.solve(e.input(0.3));
  EXPECT_DOUBLE_EQ(second.soft_base_used_m,
                   std::min(p.d_soft_base_m, std::max(p.soft_base_min_m, 0.5 * first.room_m)));
  EXPECT_LT(second.soft_base_used_m, p.d_soft_base_m);
  // The floor of the cap holds.
  p.soft_base_min_m = 0.12;
  auto s2 = e.solver(p);
  s2.solve(e.input(0.3));
  EXPECT_GE(s2.solve(e.input(0.3)).soft_base_used_m, 0.12);
  // A reset forgets the room.
  s.reset();
  EXPECT_EQ(s.solve(e.input(0.3)).soft_base_used_m, p.d_soft_base_m);
}

TEST(MppiRoom, AWideLaneIsNeverCapped) {
  Env e;
  e.set_points(walls_along(1.5, -1.5));
  MppiParams p;
  p.horizon_steps = kT;
  p.speed_floor_mps = kFloor;
  p.soft_room_fraction = 0.8;
  auto s = e.solver(p);
  for (int i = 0; i < 3; ++i) EXPECT_EQ(s.solve(e.input(0.3)).soft_base_used_m, p.d_soft_base_m);
}
