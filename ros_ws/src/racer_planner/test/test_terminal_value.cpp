// PLAN_PNP2 P9: the learned first-lap terminal value. The model's clamp and support, the per solve
// table (monotonic in progress, interpolation, clamping at the grid), the cost term in the solver
// (formula, off with a lap profile or on a collision, bit identical when off) and the bundle
// loader's refusals.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "racer_planner/mppi.hpp"
#include "racer_planner/sha256.hpp"
#include "racer_planner/terminal_value.hpp"
#include "test_support.hpp"

using namespace racer_planner;

namespace {

constexpr int kT = 30;

TerminalValueModel constant_model(double g) {
  TerminalValueModel m;
  m.model_id = "term-test";
  m.preview_m = 1.0;
  m.curvature_offsets_m = {0.0, 0.25, 0.5, 0.75, 1.0};
  m.g_min = -0.25;
  m.g_max = 1.5;
  m.support_margin = 0.25;
  m.mean.fill(0.0);
  m.scale.fill(1.0);
  m.support_lo.fill(-100.0);
  m.support_hi.fill(100.0);
  m.b2 = g;
  return m;
}

// g = gain * tanh(kappa at 1.0 m ahead): a bend ahead costs.
TerminalValueModel bend_model(double gain) {
  TerminalValueModel m = constant_model(0.0);
  m.w1[6] = 1.0;  // hidden 0 reads kappa_100
  m.w2[0] = gain;
  return m;
}

struct Env {
  VehicleGeometry g = test::binding_geometry();
  DynamicsParams dyn = test::plain_dynamics();
  DynamicsModel model{dyn, g, dyn.dt_s};
  DistanceField field;
  TrackProjector track;
  LocalTrackData data;

  // A straight track, or one that turns left at `bend_from` stations with curvature `kappa`.
  explicit Env(int bend_from = kTrackStations, double kappa = 0.0) {
    data.frame_id = "base_link";
    data.station_spacing_m = kTrackStationSpacingM;
    data.valid_count = kTrackStations;
    double x = 0.0, y = 0.0, yaw = 0.0;
    for (int k = 0; k < kTrackStations; ++k) {
      data.x_m.push_back(x);
      data.y_m.push_back(y);
      data.half_width_left_m.push_back(0.5);
      data.half_width_right_m.push_back(0.5);
      data.sigma_m.push_back(0.02);
      if (k >= bend_from) yaw += kappa * kTrackStationSpacingM;
      x += kTrackStationSpacingM * std::cos(yaw);
      y += kTrackStationSpacingM * std::sin(yaw);
    }
    track.build(data, Pose2{});
    field.build(nullptr, 0);
  }

  SolveInput input(double v, double v_cap = 1.0) {
    SolveInput in;
    in.x0.v = v;
    in.v_cap_mps = v_cap;
    in.track = &track;
    in.field = &field;
    in.prev_cmd = Control{v, 0.0};
    return in;
  }
};

MppiParams progress_only() {
  MppiParams p;
  p.horizon_steps = kT;
  p.w_progress = 1.0;
  p.w_clear = 0.0;
  p.w_bound = 0.0;
  p.w_lat = 0.0;
  p.w_du = 0.0;
  p.w_steer_rate = 0.0;
  p.w_term = 0.0;
  p.c_collision = 1e4;
  p.d_hard_m = -100.0;
  return p;
}

std::string list(const double* v, std::size_t n) {
  std::ostringstream o;
  o.precision(17);
  o << "[";
  for (std::size_t i = 0; i < n; ++i) o << (i ? ", " : "") << v[i];
  o << "]";
  return o.str();
}

std::string payload_yaml(const TerminalValueModel& m,
                         const std::string& first_feature = "v_ratio") {
  std::ostringstream o;
  o.precision(17);
  o << "features: [" << first_feature
    << ", v_cap_mps, kappa_0, kappa_25, kappa_50, kappa_75, kappa_100, half_width_min_m]\n"
    << "hidden: " << kTerminalHidden << "\n"
    << "preview_m: " << m.preview_m << "\n"
    << "curvature_offsets_m: " << list(m.curvature_offsets_m.data(), 5) << "\n"
    << "g_min: " << m.g_min << "\ng_max: " << m.g_max << "\n"
    << "support_margin: " << m.support_margin << "\n"
    << "mean: " << list(m.mean.data(), 8) << "\nscale: " << list(m.scale.data(), 8) << "\n"
    << "w1: " << list(m.w1.data(), m.w1.size()) << "\nb1: " << list(m.b1.data(), 16) << "\n"
    << "w2: " << list(m.w2.data(), 16) << "\nb2: " << m.b2 << "\n"
    << "support_lo: " << list(m.support_lo.data(), 8) << "\n"
    << "support_hi: " << list(m.support_hi.data(), 8) << "\n";
  return o.str();
}

std::string write_bundle(const std::string& name, const std::string& payload, int schema = 1,
                         const std::string& kind = "terminal_value",
                         const std::string& sha_override = "") {
  const auto dir = std::filesystem::temp_directory_path() / ("racer_terminal_" + name);
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "terminal.yaml", std::ios::binary) << payload;
  const std::string sha =
      sha_override.empty() ? sha256_hex(payload.data(), payload.size()) : sha_override;
  std::ofstream(dir / "manifest.yaml")
      << "terminal_schema_version: " << schema << "\nkind: " << kind
      << "\nmodel_id: term-test\ngit_sha: abc\npayload:\n- file: terminal.yaml\n  sha256: " << sha
      << "\n";
  return dir.string();
}

}  // namespace

TEST(TerminalValue, CorrectionIsClampedAndShrinksToZeroOutsideTheSupport) {
  TerminalValueModel m = constant_model(5.0);
  double f[kTerminalFeatures] = {0.5, 1.0, 0, 0, 0, 0, 0, 0.5};
  EXPECT_DOUBLE_EQ(m.correction(f), m.g_max);
  m.b2 = -5.0;
  EXPECT_DOUBLE_EQ(m.correction(f), m.g_min);
  m.b2 = 0.8;
  m.support_lo.fill(0.0);
  m.support_hi.fill(1.0);
  EXPECT_DOUBLE_EQ(m.support_weight(f), 1.0);
  f[1] = 1.125;  // half the margin (0.25 of the box width 1) beyond the box
  EXPECT_NEAR(m.correction(f), 0.4, 1e-12);
  f[1] = 1.3;
  EXPECT_EQ(m.correction(f), 0.0);
}

TEST(TerminalValue, TableIsMonotonicInProgressAlongEverySpeed) {
  Env e(6, 2.0);  // a sharp bend from 1.2 m: a steep model would reward stopping short of it
  const TerminalValueModel m = bend_model(1.5);
  TerminalTable t;
  ASSERT_TRUE(t.build(m, e.track, 1.0));
  ASSERT_EQ(t.stations(), kTrackStations);
  bool clipped = false;
  for (int j = 0; j < kTerminalSpeeds; ++j) {
    for (int i = 1; i < t.stations(); ++i) {
      const double ds = e.track.station_s(i) - e.track.station_s(i - 1);
      EXPECT_LT(m.preview_m * (t.at(i, j) - t.at(i - 1, j)), ds);
      clipped = clipped || t.at(i, j) - t.at(i - 1, j) > 0.99 * ds / m.preview_m;
    }
  }
  EXPECT_TRUE(clipped);  // the model alone rises faster than that: the projection acted
  // The rollout cost -s + preview_m * g(s, v) therefore falls along the track at any fixed speed.
  for (double v = 0.0; v <= 1.4; v += 0.35) {
    double prev = 1e9;
    for (double s = 0.0; s <= e.track.s_valid_end(); s += 0.05) {
      const double cost = -s + m.preview_m * t.lookup(s, v);
      EXPECT_LT(cost, prev + 1e-9);
      prev = cost;
    }
  }
}

TEST(TerminalValue, LookupIsContinuousAndClampsAtTheGrid) {
  Env e(4, 1.0);
  TerminalTable t;
  ASSERT_TRUE(t.build(bend_model(0.5), e.track, 1.0));
  const double end = e.track.s_valid_end();
  EXPECT_DOUBLE_EQ(t.lookup(-1.0, 0.5), t.lookup(0.0, 0.5));
  EXPECT_DOUBLE_EQ(t.lookup(end + 2.0, 0.5), t.lookup(end, 0.5));
  EXPECT_DOUBLE_EQ(t.lookup(1.0, 10.0), t.lookup(1.0, 1.4));
  EXPECT_DOUBLE_EQ(t.lookup(1.0, -1.0), t.lookup(1.0, 0.0));
  for (double s = 0.01; s < end; s += 0.01) {
    EXPECT_NEAR(t.lookup(s, 0.7), t.lookup(s - 0.01, 0.7), 0.05);
  }
  TerminalTable bad;
  EXPECT_FALSE(bad.build(bend_model(0.5), e.track, 0.0));
  EXPECT_FALSE(bad.valid());
  EXPECT_EQ(bad.lookup(0.5, 0.5), 0.0);
}

TEST(TerminalValue, CostTermMatchesTheFormulaAndIsReportedInProgress) {
  Env e;
  MppiParams p = progress_only();
  p.w_learned_terminal = 2.0;
  MppiSolver s(p, e.model, e.g, 256);
  const TerminalValueModel m = constant_model(0.3);
  SolveInput in = e.input(0.5);
  in.terminal = &m;
  const std::vector<Control> seq(kT, Control{0.5, 0.0});
  CostBreakdown bd;
  s.evaluate_sequence(in, seq.data(), &bd);
  EXPECT_NEAR(bd.learned_terminal, 1.0 * 1.0 * 2.0 * 1.0 * 0.3, 1e-12);
  EXPECT_NEAR(bd.total, bd.progress + bd.learned_terminal, 1e-12);
  double terms[kCostTermCount];
  cost_terms_array(bd, terms);
  EXPECT_NEAR(terms[0], bd.progress + bd.learned_terminal, 1e-12);
  // Weighted by the track confidence.
  in.confidence = 0.5;
  CostBreakdown half;
  s.evaluate_sequence(in, seq.data(), &half);
  EXPECT_NEAR(half.learned_terminal, 0.5 * bd.learned_terminal, 1e-12);
}

TEST(TerminalValue, OffWithALapProfileOnACollisionOrWithoutTheModel) {
  Env e;
  MppiParams p = progress_only();
  p.w_learned_terminal = 1.0;
  MppiSolver s(p, e.model, e.g, 256);
  const TerminalValueModel m = constant_model(0.3);
  const std::vector<Control> seq(kT, Control{0.5, 0.0});
  SolveInput in = e.input(0.5);
  in.terminal = &m;
  LapProfile lap;
  lap.active = true;
  lap.n = 4;
  for (int i = 0; i < 4; ++i) {
    lap.v_bound[i] = 1.0;
    lap.q[i] = 3.0 - i;
  }
  in.lap = &lap;
  CostBreakdown with_lap;
  s.evaluate_sequence(in, seq.data(), &with_lap);
  EXPECT_EQ(with_lap.learned_terminal, 0.0);
  in.lap = nullptr;
  // A wall across the track: the rollout collides, the learned term pays nothing either way.
  MppiParams pc = p;
  pc.d_hard_m = 0.05;
  MppiSolver sc(pc, e.model, e.g, 256);
  std::vector<PointXY> wall;
  for (double y = -1.0; y <= 1.0; y += 0.02) wall.push_back({0.6, y});
  e.field.build(wall.data(), wall.size());
  CostBreakdown hit;
  sc.evaluate_sequence(in, seq.data(), &hit);
  ASSERT_TRUE(hit.collided);
  EXPECT_EQ(hit.learned_terminal, 0.0);
}

TEST(TerminalValue, WithTheWeightAtZeroTheSolveIsBitIdentical) {
  Env e(6, 1.5);
  const TerminalValueModel m = bend_model(1.0);
  MppiParams p;
  p.horizon_steps = kT;
  MppiSolver a(p, e.model, e.g, 256), b(p, e.model, e.g, 256);
  SolveInput in = e.input(0.6);
  const SolveOutput oa = a.solve(in);
  in.terminal = &m;  // a model, but w_learned_terminal 0
  const SolveOutput ob = b.solve(in);
  EXPECT_EQ(oa.cmd.speed_cmd, ob.cmd.speed_cmd);
  EXPECT_EQ(oa.cmd.steering_cmd, ob.cmd.steering_cmd);
  EXPECT_EQ(oa.best_cost, ob.best_cost);
  EXPECT_FALSE(ob.learned_terminal);
  p.w_learned_terminal = 1.0;
  MppiSolver c(p, e.model, e.g, 256);
  const SolveOutput oc = c.solve(in);
  EXPECT_TRUE(oc.learned_terminal);
  EXPECT_TRUE(std::isfinite(oc.cmd.speed_cmd));
}

TEST(TerminalValue, AFastEndIntoABendCostsMoreThanASlowOne) {
  Env e(3, 2.0);
  MppiParams p = progress_only();
  p.w_learned_terminal = 1.0;
  MppiSolver s(p, e.model, e.g, 256);
  // g rises with the end speed ratio: hidden 1 reads v_ratio.
  TerminalValueModel m = bend_model(0.0);
  m.w1[1 * kTerminalFeatures + 0] = 1.0;
  m.w2[1] = 1.0;
  SolveInput in = e.input(0.4);
  in.terminal = &m;
  CostBreakdown slow, fast;
  const std::vector<Control> s_seq(kT, Control{0.4, 0.0}), f_seq(kT, Control{0.9, 0.0});
  s.evaluate_sequence(in, s_seq.data(), &slow);
  s.evaluate_sequence(in, f_seq.data(), &fast);
  EXPECT_GT(fast.learned_terminal, slow.learned_terminal);
}

TEST(TerminalValueLoader, LoadsAGoodBundleAndRefusesEveryMismatch) {
  const TerminalValueModel m = bend_model(0.7);
  const std::string good = payload_yaml(m);
  const TerminalLoadResult ok = load_terminal_value(write_bundle("good", good));
  ASSERT_TRUE(ok.ok) << ok.error;
  EXPECT_EQ(ok.model.model_id, "term-test");
  double f[kTerminalFeatures] = {0.5, 1.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.5};
  EXPECT_NEAR(ok.model.correction(f), m.correction(f), 1e-12);

  auto refused = [](const std::string& dir, const std::string& why) {
    const TerminalLoadResult r = load_terminal_value(dir);
    EXPECT_FALSE(r.ok);
    EXPECT_NE(r.error.find(why), std::string::npos) << r.error;
  };
  refused("/nonexistent/racer_terminal", "manifest.yaml");
  refused(write_bundle("schema", good, 2), "terminal_schema_version");
  refused(write_bundle("kind", good, 1, "dynamics"), "kind");
  refused(write_bundle("sha", good, 1, "terminal_value", std::string(64, '0')), "sha256 mismatch");
  refused(write_bundle("features", payload_yaml(m, "speed")), "feature list");
  TerminalValueModel bad = m;
  bad.scale[3] = 0.0;
  refused(write_bundle("scale", payload_yaml(bad)), "scale");
  bad = m;
  bad.support_lo[2] = 5.0;
  bad.support_hi[2] = 1.0;
  refused(write_bundle("box", payload_yaml(bad)), "support box");
  bad = m;
  bad.g_min = 0.5;
  refused(write_bundle("gmin", payload_yaml(bad)), "g_min");
  std::string short_w2 = good;
  short_w2.replace(short_w2.find("w2: ["), 5, "w2: [1.0, ");
  refused(write_bundle("size", short_w2), "w2");
  std::string nan_b2 =
      good.substr(0, good.find("b2:")) + "b2: .nan\n" + good.substr(good.find("support_lo:"));
  refused(write_bundle("nan", nan_b2), "b2");
}
