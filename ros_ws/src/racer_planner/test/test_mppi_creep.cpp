// The layout 2 switches of the solver (car 2026-12-07, docs/notes/layout2-diagnosis-2026-12-07.md):
// creep_on_tie (a clean moving sample at the floor instead of standing on a cost tie) and
// soft_room_fraction (the soft clearance base capped by the room a clean moving sample kept).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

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
  for (const Control& c : s.mean_sequence()) EXPECT_DOUBLE_EQ(c.speed_cmd, kFloor);
  EXPECT_GE(out.plan_speed_mps, kFloor);  // the drivability monitor sees a moving plan
  EXPECT_GE(out.plan_min_clearance_m, p.creep_min_clearance_m);
  EXPECT_GE(out.plan_progress_m, p.creep_min_progress_m);
  EXPECT_FALSE(out.final_cost.collided);
  // The reported plan is the creep sequence's own rollout.
  CostBreakdown bd;
  s.evaluate_sequence(in, s.mean_sequence().data(), &bd);
  EXPECT_DOUBLE_EQ(bd.total, out.final_cost.total);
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
