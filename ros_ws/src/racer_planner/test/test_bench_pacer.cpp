// BenchPacer (PLAN_PNP2 P2): mppi_bench's duty-cycled releases.
#include <gtest/gtest.h>

#include "bench_pacer.hpp"

using racer_planner::BenchPacer;

namespace {
constexpr std::int64_t kMs = 1'000'000;
}

TEST(BenchPacer, ReleasesDoNotDriftOver500Periods) {
  BenchPacer p(1000 * kMs, 20 * kMs);
  for (int k = 0; k < 500; ++k) {
    ASSERT_EQ(p.next_release_ns(), 1000 * kMs + k * 20 * kMs) << k;
    // every solve takes 7.3 ms (not a whole number of anything): no drift, nothing missed
    EXPECT_EQ(p.finish(p.next_release_ns() + 7'300'000), 0);
  }
  EXPECT_EQ(p.next_release_ns(), 1000 * kMs + 500 * 20 * kMs);
  EXPECT_EQ(p.missed(), 0);
}

TEST(BenchPacer, AnOverrunSkipsTheReleasesItMissed) {
  BenchPacer p(0, 20 * kMs);
  EXPECT_EQ(p.finish(25 * kMs), 1);  // ran past the 20 ms release
  EXPECT_EQ(p.next_release_ns(), 40 * kMs);
  EXPECT_EQ(p.finish(40 * kMs + 41 * kMs), 2);  // 81 ms: missed 60 and 80
  EXPECT_EQ(p.next_release_ns(), 100 * kMs);
  EXPECT_EQ(p.finish(100 * kMs + 19 * kMs), 0);
  EXPECT_EQ(p.next_release_ns(), 120 * kMs);
  EXPECT_EQ(p.missed(), 3);
}

TEST(BenchPacer, EndingExactlyOnTheNextReleaseCountsAsMissed) {
  BenchPacer p(0, 20 * kMs);
  EXPECT_EQ(p.finish(20 * kMs), 1);
  EXPECT_EQ(p.next_release_ns(), 40 * kMs);
}
