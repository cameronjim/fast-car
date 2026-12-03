// PLAN_PNP2 P3: the worker pool, and the MPPI solve split across threads returning the same
// SolveOutput, bit for bit, at any thread count. Built with the other thread tests, so the
// RACER_PLANNER_TSAN build runs it under ThreadSanitizer.
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <vector>

#include "racer_planner/mppi.hpp"
#include "racer_planner/worker_pool.hpp"
#include "test_support.hpp"

using namespace racer_planner;

namespace {

bool same_bits(double a, double b) { return std::memcmp(&a, &b, sizeof(double)) == 0; }

}  // namespace

TEST(WorkerPool, EveryIndexIsDoneOnceForAnyCountAndThreadCount) {
  for (int threads = 1; threads <= 6; ++threads) {
    WorkerPool pool(threads);
    EXPECT_EQ(pool.threads(), threads);
    for (int n : {0, 1, 2, 5, 29, 512, 1537}) {
      std::vector<std::atomic<int>> hits(static_cast<std::size_t>(n));
      for (auto& h : hits) h.store(0);
      std::atomic<int> calls{0};
      auto fn = [&](int b, int e) {
        calls.fetch_add(1);
        for (int k = b; k < e; ++k) hits[static_cast<std::size_t>(k)].fetch_add(1);
      };
      pool.run(n, fn);
      for (int k = 0; k < n; ++k) ASSERT_EQ(hits[static_cast<std::size_t>(k)].load(), 1) << k;
      EXPECT_LE(calls.load(), threads);
    }
  }
}

TEST(WorkerPool, SharesAreFixedContiguousRanges) {
  // the share a thread gets depends only on (n, index, threads)
  EXPECT_EQ(WorkerPool::share_begin(512, 0, 3), 0);
  EXPECT_EQ(WorkerPool::share_begin(512, 1, 3), 170);
  EXPECT_EQ(WorkerPool::share_begin(512, 2, 3), 341);
  EXPECT_EQ(WorkerPool::share_begin(512, 3, 3), 512);
}

TEST(WorkerPool, ManyRunsInARowAndTheCountIsClamped) {
  WorkerPool pool(4);
  long total = 0;
  std::atomic<long> sum{0};
  for (int r = 0; r < 2000; ++r) {
    auto fn = [&](int b, int e) {
      long s = 0;
      for (int k = b; k < e; ++k) s += k;
      sum.fetch_add(s);
    };
    pool.run(100, fn);
    total += 4950;
  }
  EXPECT_EQ(sum.load(), total);
  EXPECT_EQ(WorkerPool(0).threads(), 1);
  EXPECT_EQ(WorkerPool(99).threads(), WorkerPool::kMaxThreads);
}

namespace {

constexpr int kT = 30;

struct Scene {
  VehicleGeometry g = test::binding_geometry();
  DynamicsParams dyn = test::plain_dynamics();
  DynamicsModel model{dyn, g, dyn.dt_s};
  DistanceField field;
  FreespaceField free{g};
  TrackProjector track;
  LocalTrackData data;
  std::vector<PointXY> pts;

  Scene() {
    data.frame_id = "base_link";
    data.station_spacing_m = kTrackStationSpacingM;
    data.valid_count = kTrackStations;
    for (int k = 0; k < kTrackStations; ++k) {
      data.x_m.push_back(k * kTrackStationSpacingM);
      data.y_m.push_back(0.0);
      data.half_width_left_m.push_back(0.6);
      data.half_width_right_m.push_back(0.6);
      data.sigma_m.push_back(0.02);
    }
    track.build(data, Pose2{});
    // a corridor 1.2 m wide with a pillar 1.5 m ahead, so samples collide, stand and move
    for (double x = -1.0; x <= 5.0; x += 0.02) {
      pts.push_back({x, 0.6});
      pts.push_back({x, -0.6});
    }
    for (double y = -0.1; y <= 0.1; y += 0.01) pts.push_back({1.5, y});
    field.build(pts.data(), pts.size());
    free.build(field, pts.data(), pts.size(), nullptr);
  }
};

MppiParams params(int threads) {
  MppiParams p;
  p.horizon_steps = kT;
  p.samples = 512;
  p.seed = 11;
  p.speed_floor_mps = 0.2;
  p.solve_threads = threads;
  return p;
}

}  // namespace

TEST(MppiThreads, OneToFourThreadsGiveTheSameSolveOutputBitForBit) {
  Scene s;
  MppiSolver one(params(1), s.model, s.g, 768);
  EXPECT_EQ(one.solve_threads(), 1);
  for (int threads = 2; threads <= 4; ++threads) {
    MppiSolver ref(params(1), s.model, s.g, 768);
    MppiSolver mt(params(threads), s.model, s.g, 768);
    EXPECT_EQ(mt.solve_threads(), threads);
    for (int i = 0; i < 200; ++i) {
      SolveInput in;
      in.x0.y = 0.1 * std::sin(0.1 * i);
      in.x0.yaw = 0.15 * std::sin(0.07 * i);
      in.x0.delta = 0.1 * std::sin(0.13 * i);
      in.x0.v = 0.3 + 0.2 * std::sin(0.05 * i);
      in.v_cap_mps = 1.0;
      in.field = &s.field;
      in.track = &s.track;
      in.freespace = (i % 3 == 0) ? &s.free : nullptr;
      in.confidence = (i % 3 == 0) ? 0.5 : 1.0;
      in.prev_cmd = Control{in.x0.v, 0.0};
      if (i == 120) {  // the sample count changes mid run, as the budget does
        ref.set_samples(256);
        mt.set_samples(256);
      }
      const SolveOutput a = ref.solve(in);
      const SolveOutput b = mt.solve(in);
      ASSERT_TRUE(same_bits(a.cmd.speed_cmd, b.cmd.speed_cmd)) << threads << " " << i;
      ASSERT_TRUE(same_bits(a.cmd.steering_cmd, b.cmd.steering_cmd)) << threads << " " << i;
      ASSERT_TRUE(same_bits(a.best_cost, b.best_cost)) << threads << " " << i;
      ASSERT_TRUE(same_bits(a.collision_fraction, b.collision_fraction));
      ASSERT_TRUE(same_bits(a.plan_progress_m, b.plan_progress_m));
      ASSERT_TRUE(same_bits(a.plan_min_clearance_m, b.plan_min_clearance_m));
      ASSERT_EQ(a.samples, b.samples);
      ASSERT_EQ(a.all_collide, b.all_collide);
      ASSERT_EQ(a.clean_move, b.clean_move);
      ASSERT_EQ(a.clean_still, b.clean_still);
      ASSERT_EQ(a.final_sequence, b.final_sequence);
      ASSERT_EQ(a.speed_limiter, b.speed_limiter);
      ASSERT_TRUE(same_bits(a.plan_speed_mps, b.plan_speed_mps));
      ASSERT_EQ(a.cmd_would_trip, b.cmd_would_trip);
      ASSERT_TRUE(same_bits(a.final_cost.total, b.final_cost.total));
      for (int t = 0; t < kT; ++t) {
        const auto& ma = ref.mean_sequence()[static_cast<std::size_t>(t)];
        const auto& mb = mt.mean_sequence()[static_cast<std::size_t>(t)];
        ASSERT_TRUE(same_bits(ma.speed_cmd, mb.speed_cmd));
        ASSERT_TRUE(same_bits(ma.steering_cmd, mb.steering_cmd));
      }
      for (std::size_t t = 0; t < ref.plan().size(); ++t) {
        ASSERT_TRUE(same_bits(ref.plan()[t].x, mt.plan()[t].x));
        ASSERT_TRUE(same_bits(ref.plan()[t].y, mt.plan()[t].y));
        ASSERT_TRUE(same_bits(ref.plan()[t].yaw, mt.plan()[t].yaw));
      }
    }
  }
}
