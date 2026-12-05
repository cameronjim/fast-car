// L1 and L2 tests of the between-lap last-layer adaptation (last_layer_adaptation.hpp, PLAN_PNP2
// P7 step 3) and of the last-layer override in the model step: the C++ estimator equals the Python
// reference (training/racer_pnp_dynamics last_layer.py) on the committed parity fixture to 1e-9;
// the bundle's own last layer gives the bundle's step bit for bit; the residual is linear in the
// last layer through residual_features; the box, the clean-lap-only application and the fall back
// to the bundle hold; random inputs never leave the box (property, seeded).
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "racer_planner/bundle_loader.hpp"
#include "racer_planner/dynamics_model.hpp"
#include "racer_planner/last_layer_adaptation.hpp"
#include "test_support.hpp"

using namespace racer_planner;

namespace {

constexpr int kN = 9;  // 2 x 9: the 4-8-8-2 residual of dyn-v0.11

LastLayerParams on() {
  LastLayerParams p;
  p.enabled = true;
  return p;
}

std::vector<double> random_bundle(unsigned seed, int n = kN) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> g(0.0, 0.4);
  std::vector<double> b(static_cast<std::size_t>(2 * n));
  for (double& w : b) w = g(rng);
  return b;
}

// Windows of a plant whose row 0 is true_row: e = S . (true_row - applied) + noise.
void feed(LastLayerAdaptation* a, const std::vector<double>& true_row, int n, double noise,
          unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> us(-0.25, 0.25);
  std::uniform_real_distribution<double> ub(0.05, 0.25);
  std::normal_distribution<double> nz(0.0, noise > 0.0 ? noise : 1.0);
  const int m = a->row_size();
  std::vector<double> s(static_cast<std::size_t>(m));
  for (int i = 0; i < n; ++i) {
    double err = 0.0;
    for (int j = 0; j < m; ++j) {
      s[static_cast<std::size_t>(j)] = j == m - 1 ? ub(rng) : us(rng);
      err += s[static_cast<std::size_t>(j)] *
             (true_row[static_cast<std::size_t>(j)] - a->applied()[static_cast<std::size_t>(j)]);
    }
    if (noise > 0.0) err += nz(rng);
    a->update(s.data(), err, 1.0, 0.5, true);
  }
}

std::vector<double> shifted_row0(const std::vector<double>& b, double d) {
  std::vector<double> r(b.begin(), b.begin() + kN);
  for (double& w : r) w += d;
  return r;
}

VehicleGeometry synthetic() {
  VehicleGeometry g;
  g.wheelbase_m = 0.33;
  g.width_m = 0.3;
  g.rear_overhang_m = 0.1;
  g.front_overhang_m = 0.1;
  g.steering_min_rad = -0.45;
  g.steering_max_rad = 0.45;
  g.steering_max_rate_rad_per_s = 4.0;
  g.max_acceleration_mps2 = 5.0;
  g.stop_deceleration_mps2 = 1.0;
  return g;
}

// A contract 1 model with a random 4-H-H-2 residual.
DynamicsParams residual_params(int h, unsigned seed) {
  DynamicsParams p;
  p.dt_s = 0.05;
  p.nominal.speed_deadband_mps = 0.2;
  p.residual.enabled = true;
  p.residual.hidden = h;
  p.residual.input_mean = {0.7, 0.0, 0.8, 0.0};
  p.residual.input_std = {0.3, 0.3, 0.3, 0.3};
  p.residual.output_scale = {0.4, 0.1};
  std::mt19937 rng(seed);
  std::normal_distribution<double> g(0.0, 0.5);
  p.residual.weights.resize(static_cast<std::size_t>(mlp_weight_count(h)));
  for (double& w : p.residual.weights) w = g(rng);
  return p;
}

std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> out;
  std::stringstream ss(line);
  std::string tok;
  while (std::getline(ss, tok, ',')) out.push_back(tok);
  return out;
}

}  // namespace

// -- parity with the Python reference ---------------------------------------------------------

TEST(LastLayerParity, EqualsThePythonReferenceOnTheCommittedFixture) {
  std::ifstream in(std::string(RACER_PLANNER_FIXTURE_DIR) + "/last_layer_rls/parity.csv");
  ASSERT_TRUE(in) << "fixture missing";
  std::string line;
  std::getline(in, line);
  const std::vector<std::string> head = split(line);
  // kind, 13 inputs, ret, 9 theta, 9 applied, 9 pdiag, 10 lap fields
  ASSERT_EQ(head.size(), 1u + 13u + 1u + 3u * kN + 10u);
  ASSERT_EQ(head[0], "kind");
  ASSERT_EQ(head[15], "theta0");
  std::getline(in, line);
  std::vector<std::string> f = split(line);
  ASSERT_EQ(f[0], "bundle");
  std::vector<double> bundle;
  for (int k = 0; k < 2 * kN; ++k) bundle.push_back(std::stod(f[static_cast<std::size_t>(1 + k)]));
  LastLayerAdaptation a(on(), bundle);
  ASSERT_TRUE(a.enabled());
  ASSERT_EQ(a.row_size(), kN);
  int rows = 0, laps = 0, used = 0;
  double worst = 0.0;
  auto num = [&](int col) { return std::stod(f[static_cast<std::size_t>(col)]); };
  auto check = [&](double got, double want) {
    const double e = std::fabs(got - want);
    worst = std::max(worst, std::isfinite(e) ? e : 1e300);
  };
  while (std::getline(in, line)) {
    f = split(line);
    ASSERT_EQ(f.size(), head.size());
    ++rows;
    const int base = 15;
    if (f[0] == "update") {
      double s[kN];
      for (int j = 0; j < kN; ++j) s[j] = num(1 + j);
      const bool ret = a.update(s, num(10), num(11), num(12), num(13) != 0.0);
      EXPECT_EQ(ret ? 1 : 0, std::stoi(f[14])) << "row " << rows;
      used += ret ? 1 : 0;
    } else {
      ASSERT_EQ(f[0], "lap");
      ++laps;
      const LastLayerLapStatus st = a.lap_end(static_cast<std::uint32_t>(num(1)), num(2) != 0.0);
      const int l = base + 3 * kN;
      EXPECT_EQ(st.applied ? 1.0 : 0.0, num(l + 0)) << "row " << rows;
      EXPECT_EQ(static_cast<double>(st.windows_used), num(l + 1));
      EXPECT_EQ(static_cast<double>(st.windows_skipped), num(l + 2));
      check(st.innovation_rms_mps, num(l + 3));
      check(st.innovation_mean_mps, num(l + 4));
      check(st.drift_max_box, num(l + 5));
      check(st.drift_rms, num(l + 6));
      EXPECT_EQ(static_cast<double>(st.at_box), num(l + 7)) << "row " << rows;
      EXPECT_EQ(static_cast<double>(st.laps), num(l + 8));
      EXPECT_EQ(static_cast<double>(st.resets), num(l + 9));
    }
    for (int j = 0; j < kN; ++j) {
      check(a.estimate()[j], num(base + j));
      check(a.applied()[static_cast<std::size_t>(j)], num(base + kN + j));
      check(a.covariance(j, j), num(base + 2 * kN + j));
      // row 1 is never touched
      EXPECT_EQ(a.applied()[static_cast<std::size_t>(kN + j)],
                bundle[static_cast<std::size_t>(kN + j)]);
    }
  }
  EXPECT_EQ(rows, 600);
  EXPECT_EQ(laps, 12);
  EXPECT_GT(used, 400);
  EXPECT_LT(worst, 1e-9);
  std::cout << "[last layer parity] worst |C++ - Python| = " << worst << "\n";
}

// -- the estimator ----------------------------------------------------------------------------

TEST(LastLayerAdaptation, DisabledDoesNothing) {
  const std::vector<double> b = random_bundle(1);
  LastLayerAdaptation a(LastLayerParams{}, b);
  const double s[kN] = {0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};
  EXPECT_FALSE(a.update(s, 0.02, 1.0, 0.5, true));
  const LastLayerLapStatus st = a.lap_end(1, true);
  EXPECT_FALSE(st.enabled);
  EXPECT_FALSE(st.applied);
  EXPECT_EQ(st.laps, 1u);
  EXPECT_EQ(a.applied(), b);
}

TEST(LastLayerAdaptation, BadBundleDisables) {
  for (const std::vector<double>& rows :
       {std::vector<double>(3, 0.1), std::vector<double>(2, 0.1),
        std::vector<double>(18, std::numeric_limits<double>::quiet_NaN()),
        std::vector<double>(2 * 34, 0.1)}) {
    LastLayerAdaptation a(on(), rows);
    EXPECT_FALSE(a.enabled());
    EXPECT_EQ(a.row_size(), 0);
  }
}

TEST(LastLayerAdaptation, ConvergesInsideTheBoxAndIsAppliedOnlyAtACleanLap) {
  const std::vector<double> b = random_bundle(2);
  LastLayerAdaptation a(on(), b);
  std::vector<double> truth(b.begin(), b.begin() + kN);
  for (int j = 0; j < kN; ++j)
    truth[static_cast<std::size_t>(j)] += 0.5 * a.box_half_width(j) * (j % 2 ? 1.0 : -1.0);
  feed(&a, truth, 300, 0.002, 3);
  EXPECT_EQ(a.applied(), b) << "nothing is applied inside a lap";
  double min_half = 1.0;
  for (int j = 0; j < kN; ++j) min_half = std::min(min_half, a.box_half_width(j));
  for (int j = 0; j < kN; ++j)
    EXPECT_NEAR(a.estimate()[j], truth[static_cast<std::size_t>(j)], 0.2 * min_half);
  const LastLayerLapStatus st = a.lap_end(1, true);
  EXPECT_TRUE(st.applied);
  EXPECT_EQ(st.windows_used, 300u);
  EXPECT_EQ(st.at_box, 0u);
  EXPECT_GT(st.drift_max_box, 0.3);
  EXPECT_LT(st.drift_max_box, 0.7);
  for (int j = 0; j < kN; ++j) {
    EXPECT_EQ(a.applied()[static_cast<std::size_t>(j)], a.estimate()[j]);
    EXPECT_EQ(a.applied()[static_cast<std::size_t>(kN + j)], b[static_cast<std::size_t>(kN + j)]);
  }
  feed(&a, truth, 100, 0.0, 4);
  EXPECT_LT(a.lap_end(2, true).innovation_rms_mps, 0.2 * st.innovation_rms_mps);
}

TEST(LastLayerAdaptation, TheBoxHolds) {
  const std::vector<double> b = random_bundle(3);
  LastLayerAdaptation a(on(), b);
  feed(&a, shifted_row0(b, 1.0), 300, 0.0, 5);
  const LastLayerLapStatus st = a.lap_end(1, true);
  EXPECT_GE(st.at_box, 1u);
  EXPECT_DOUBLE_EQ(st.drift_max_box, 1.0);
  for (int j = 0; j < kN; ++j) {
    const double w = b[static_cast<std::size_t>(j)];
    EXPECT_EQ(a.box_half_width(j), std::max(0.2 * std::fabs(w), 0.05));
    EXPECT_LE(a.applied()[static_cast<std::size_t>(j)], w + a.box_half_width(j));
    EXPECT_GE(a.applied()[static_cast<std::size_t>(j)], w - a.box_half_width(j));
  }
}

TEST(LastLayerAdaptation, UncleanLapOrBadWindowFallsBackToTheBundle) {
  const std::vector<double> b = random_bundle(4);
  LastLayerAdaptation a(on(), b);
  feed(&a, shifted_row0(b, 0.03), 100, 0.0, 6);
  a.lap_end(1, true);
  EXPECT_NE(a.applied(), b);
  LastLayerLapStatus st = a.lap_end(2, false);
  EXPECT_FALSE(st.applied);
  EXPECT_EQ(a.applied(), b);
  EXPECT_EQ(st.resets, 1u);
  EXPECT_EQ(st.drift_max_box, 0.0);
  for (int j = 0; j < kN; ++j) EXPECT_EQ(a.estimate()[j], b[static_cast<std::size_t>(j)]);
  feed(&a, shifted_row0(b, 0.03), 100, 0.0, 7);
  const double s[kN] = {0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};
  EXPECT_FALSE(a.update(s, std::numeric_limits<double>::quiet_NaN(), 1.0, 0.5, true));
  feed(&a, shifted_row0(b, 0.03), 10, 0.0, 8);
  st = a.lap_end(3, true);  // clean, but the lap had a bad window
  EXPECT_FALSE(st.applied);
  EXPECT_EQ(a.applied(), b);
  EXPECT_EQ(st.resets, 2u);
  EXPECT_TRUE(a.lap_end(4, true).applied);  // the next lap is a normal one again
}

TEST(LastLayerAdaptation, OverflowingWindowRestartsFromTheBundle) {
  const std::vector<double> b = random_bundle(5);
  LastLayerAdaptation a(on(), b);
  feed(&a, shifted_row0(b, 0.03), 50, 0.0, 9);
  std::vector<double> big(kN, 1e200);
  EXPECT_FALSE(a.update(big.data(), 0.01, 1.0, 0.5, true));
  for (int j = 0; j < kN; ++j) EXPECT_EQ(a.estimate()[j], b[static_cast<std::size_t>(j)]);
  EXPECT_FALSE(a.lap_end(1, true).applied);
}

TEST(LastLayerAdaptation, ResetReturnsToTheBundle) {
  const std::vector<double> b = random_bundle(6);
  LastLayerAdaptation a(on(), b);
  feed(&a, shifted_row0(b, 0.03), 100, 0.0, 10);
  a.lap_end(1, true);
  a.reset();
  EXPECT_EQ(a.applied(), b);
  for (int j = 0; j < kN; ++j) EXPECT_EQ(a.estimate()[j], b[static_cast<std::size_t>(j)]);
}

TEST(LastLayerAdaptation, GatedWindowsAreSkipped) {
  LastLayerAdaptation a(on(), random_bundle(7));
  const double s[kN] = {0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};
  EXPECT_FALSE(a.update(s, 0.02, 1.0, 0.5, false));  // not driving forward
  EXPECT_FALSE(a.update(s, 0.02, 0.1, 0.5, true));   // under min_speed_mps
  EXPECT_FALSE(a.update(s, 0.0, 1.0, 0.01, true));   // window too short
  EXPECT_FALSE(a.update(s, 0.02, 1.0, 2.5, true));   // window too long
  EXPECT_FALSE(a.update(s, 3.0, 1.0, 0.5, true));    // error above the limit
  const LastLayerLapStatus st = a.lap_end(1, true);
  EXPECT_EQ(st.windows_skipped, 5u);
  EXPECT_EQ(st.windows_used, 0u);
  EXPECT_EQ(st.innovation_rms_mps, 0.0);
}

TEST(LastLayerAdaptation, ParametersCannotLoosenTheBoxOrTheForgetting) {
  LastLayerParams p = on();
  p.box_fraction = 5.0;
  p.box_abs = std::numeric_limits<double>::quiet_NaN();
  p.forgetting = 0.1;
  p.error_sigma_mps = 0.0;
  LastLayerAdaptation a(p, random_bundle(8));
  EXPECT_EQ(a.params().box_fraction, 0.2);
  EXPECT_EQ(a.params().box_abs, 0.0);
  EXPECT_EQ(a.params().forgetting, 0.9);
  EXPECT_EQ(a.params().error_sigma_mps, 0.05);
  LastLayerParams q = on();
  q.box_abs = 1.0;
  EXPECT_EQ(LastLayerAdaptation(q, random_bundle(8)).params().box_abs, 0.05);
}

TEST(LastLayerAdaptation, CovarianceCeilingAndSymmetry) {
  LastLayerParams p = on();
  p.forgetting = 0.9;
  LastLayerAdaptation a(p, random_bundle(9));
  double s[kN] = {0.2, 0, 0, 0, 0, 0, 0, 0, 0};
  for (int i = 0; i < 500; ++i) a.update(s, 0.0, 1.0, 0.5, true);
  for (int i = 0; i < kN; ++i) {
    EXPECT_LE(a.covariance(i, i), a.params().variance_max + 1e-15);
    for (int j = 0; j < kN; ++j) EXPECT_EQ(a.covariance(i, j), a.covariance(j, i));
  }
}

// L2 property: whatever finite or non-finite inputs and lap boundaries arrive, the estimate and
// the applied override stay finite and inside the box, and row 1 is never touched.
TEST(LastLayerAdaptationProperty, AlwaysFiniteAndInsideTheBox) {
  std::mt19937 rng(20261205);
  std::uniform_real_distribution<double> u(-3.0, 3.0);
  std::uniform_real_distribution<double> v(-1.0, 3.0);
  std::uniform_real_distribution<double> dtd(0.0, 2.5);
  std::uniform_int_distribution<int> pick(0, 99);
  for (int trial = 0; trial < 30; ++trial) {
    const std::vector<double> b = random_bundle(100 + static_cast<unsigned>(trial));
    LastLayerParams p = on();
    p.forgetting = std::uniform_real_distribution<double>(0.9, 1.0)(rng);
    LastLayerAdaptation a(p, b);
    double s[kN];
    for (int i = 0; i < 1500; ++i) {
      for (double& x : s) x = u(rng);
      double err = u(rng);
      if (pick(rng) == 0) err = std::numeric_limits<double>::quiet_NaN();
      a.update(s, err, v(rng), dtd(rng), pick(rng) < 90);
      if (pick(rng) < 3) a.lap_end(static_cast<std::uint32_t>(i), pick(rng) < 70);
      for (int j = 0; j < kN; ++j) {
        const double w = b[static_cast<std::size_t>(j)];
        const double h = a.box_half_width(j);
        for (double x : {a.estimate()[j], a.applied()[static_cast<std::size_t>(j)]}) {
          ASSERT_TRUE(std::isfinite(x));
          ASSERT_GE(x, w - h);
          ASSERT_LE(x, w + h);
        }
        ASSERT_EQ(a.applied()[static_cast<std::size_t>(kN + j)],
                  b[static_cast<std::size_t>(kN + j)]);
      }
    }
  }
}

// -- the override in the model step -----------------------------------------------------------

TEST(LastLayerOverride, BundleRowsGiveTheBundleStepBitForBitInEveryMlpMode) {
  for (bool fast : {false, true}) {
    for (bool f32 : {false, true}) {
      DynamicsParams p = residual_params(8, 11);
      p.fast_mlp = fast;
      p.float32_mlp = f32;
      const DynamicsModel plain(p, synthetic(), 0.05);
      DynamicsModel over(p, synthetic(), 0.05);
      const std::vector<double> rows = over.bundle_last_layer();
      ASSERT_EQ(rows.size(), 18u);
      // set something else, then the bundle back
      std::vector<double> other = rows;
      for (double& w : other) w += 0.03;
      ASSERT_TRUE(over.set_residual_last_layer(other.data(), 18));
      ASSERT_TRUE(over.set_residual_last_layer(rows.data(), 18));
      State a{0.0, 0.0, 0.1, 0.8, 0.05};
      State c = a;
      for (int i = 0; i < 200; ++i) {
        const Control u{1.3 * std::sin(0.1 * i) + 0.6, 0.3 * std::cos(0.07 * i)};
        a = plain.step(a, u);
        c = over.step(c, u);
        ASSERT_EQ(a.x, c.x);
        ASSERT_EQ(a.y, c.y);
        ASSERT_EQ(a.yaw, c.yaw);
        ASSERT_EQ(a.v, c.v);
        ASSERT_EQ(a.delta, c.delta);
      }
    }
  }
}

TEST(LastLayerOverride, ResidualIsLinearInTheLastLayerThroughTheFeatures) {
  for (int h : {8, 16}) {
    DynamicsParams p = residual_params(h, 12);
    DynamicsModel m(p, synthetic(), 0.05);
    ASSERT_EQ(m.residual_hidden(), h);
    ASSERT_EQ(m.last_layer_row_size(), h + 1);
    std::vector<double> rows = m.bundle_last_layer();
    std::mt19937 rng(13);
    std::normal_distribution<double> g(0.0, 0.1);
    for (double& w : rows) w += g(rng);
    ASSERT_TRUE(m.set_residual_last_layer(rows.data(), static_cast<int>(rows.size())));
    std::uniform_real_distribution<double> uv(0.0, 1.5), ud(-0.4, 0.4);
    for (int k = 0; k < 200; ++k) {
      const double v = uv(rng), d = ud(rng), sc = uv(rng), st = ud(rng);
      double hf[kMlpHidden];
      ASSERT_TRUE(m.residual_features(v, d, sc, st, hf));
      double r[kMlpOut];
      m.residual(v, d, sc, st, r);
      for (int i = 0; i < kMlpOut; ++i) {
        double acc = rows[static_cast<std::size_t>(i * (h + 1) + h)];
        for (int j = 0; j < h; ++j) acc += rows[static_cast<std::size_t>(i * (h + 1) + j)] * hf[j];
        EXPECT_NEAR(r[i], p.residual.output_scale[static_cast<std::size_t>(i)] * acc, 1e-12);
      }
    }
  }
}

TEST(LastLayerOverride, RefusedWithoutAResidualOrForAWrongOrBadInput) {
  DynamicsModel none(test::plain_dynamics(), synthetic(), 0.05);
  EXPECT_TRUE(none.bundle_last_layer().empty());
  double hf[kMlpHidden];
  EXPECT_FALSE(none.residual_features(1.0, 0.0, 1.0, 0.0, hf));
  const double rows[18] = {};
  EXPECT_FALSE(none.set_residual_last_layer(rows, 18));
  DynamicsModel m(residual_params(8, 14), synthetic(), 0.05);
  const std::vector<double> b = m.bundle_last_layer();
  EXPECT_FALSE(m.set_residual_last_layer(rows, 17));
  EXPECT_FALSE(m.set_residual_last_layer(nullptr, 18));
  std::vector<double> bad = b;
  bad[4] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(m.set_residual_last_layer(bad.data(), 18));
  // nothing changed
  const DynamicsModel plain(residual_params(8, 14), synthetic(), 0.05);
  const State s{0.0, 0.0, 0.0, 0.7, 0.1};
  EXPECT_EQ(m.step(s, Control{0.9, 0.1}).v, plain.step(s, Control{0.9, 0.1}).v);
}

// The loader's bundle (the committed 16 wide fixture): bundle_last_layer reads the manifest's
// weights, and the override leaves the bundle's own numbers (and so its hash) alone.
TEST(LastLayerOverride, LoadedBundleLastLayerAndUntouchedParams) {
  const auto r = load_dynamics_bundle(test::fixture_h16_dir(),
                                      test::fixture_geometry(test::fixture_h16_dir()), 0.5);
  ASSERT_TRUE(r.ok()) << (r.refusal ? r.refusal->message : "");
  DynamicsModel m(r.bundle->params, test::fixture_geometry(test::fixture_h16_dir()), 0.05);
  std::vector<double> rows = m.bundle_last_layer();
  ASSERT_EQ(rows.size(), 34u);
  for (double& w : rows) w *= 1.1;
  ASSERT_TRUE(m.set_residual_last_layer(rows.data(), 34));
  EXPECT_EQ(m.params().residual.weights, r.bundle->params.residual.weights);
  EXPECT_NE(m.bundle_last_layer(), rows);
}
