// L1 and L2 tests of the online speed adaptation (speed_adaptation.hpp) and of the speed
// correction in the model step: off is exactly the bundle's model, the estimate converges on a
// plant with a known bias and gain, every hard limit holds, reset and bad samples zero it, and
// random input sequences never leave the bounds (property, seeded).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include "racer_planner/dynamics_model.hpp"
#include "racer_planner/speed_adaptation.hpp"

using namespace racer_planner;

namespace {

SpeedAdaptationParams on() {
  SpeedAdaptationParams p;
  p.enabled = true;
  return p;
}

VehicleGeometry synthetic() {
  VehicleGeometry g;
  g.wheelbase_m = 0.5;
  g.width_m = 0.3;
  g.rear_overhang_m = 0.1;
  g.front_overhang_m = 0.1;
  g.steering_min_rad = -0.4;
  g.steering_max_rad = 0.4;
  g.steering_max_rate_rad_per_s = 2.0;
  g.max_acceleration_mps2 = 5.0;
  g.stop_deceleration_mps2 = 1.0;
  return g;
}

DynamicsParams nominal() {
  DynamicsParams p;
  p.dt_s = 0.05;
  p.nominal.speed_tau_s = 0.25;
  p.nominal.steer_tau_s = 0.1;
  p.nominal.accel_max_mps2 = 2.0;
  p.nominal.decel_max_mps2 = 1.5;
  p.nominal.speed_deadband_mps = 0.2;
  return p;
}

// Feed n windows of a plant in the model family: the window error is phi . (theta_true - theta)
// plus noise, phi = (sensitivity to bias, sensitivity to gain) of a 0.5 s window.
void feed(SpeedAdaptation* a, double bias, double gain, int n, double noise, unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> sg(-0.6, 0.6);
  std::normal_distribution<double> nz(0.0, noise);
  for (int i = 0; i < n; ++i) {
    const double pb = 0.5, pg = sg(rng);
    const SpeedCorrection c = a->correction();
    const double err =
        pb * (bias - c.bias_mps2) + pg * (gain - c.gain) + (noise > 0 ? nz(rng) : 0.0);
    a->update(pb, pg, err, 1.0, 0.5, true);
  }
}

}  // namespace

TEST(SpeedAdaptation, DisabledDoesNothing) {
  SpeedAdaptation a(SpeedAdaptationParams{});
  EXPECT_FALSE(a.update(0.5, 0.1, 0.02, 1.0, 0.5, true));
  EXPECT_EQ(a.correction().bias_mps2, 0.0);
  EXPECT_EQ(a.correction().gain, 0.0);
  EXPECT_FALSE(a.status().enabled);
  EXPECT_EQ(a.status().updates, 0u);
}

TEST(SpeedAdaptation, StartsAtZero) {
  SpeedAdaptation a(on());
  EXPECT_EQ(a.correction().bias_mps2, 0.0);
  EXPECT_EQ(a.correction().gain, 0.0);
  EXPECT_EQ(a.status().resets, 0u);
}

TEST(SpeedAdaptation, ConvergesOnAKnownPlant) {
  SpeedAdaptationParams wide = on();
  wide.gain_max = 0.3;  // the pre-P7 limit, to test the estimator itself
  SpeedAdaptation a(wide);
  feed(&a, -0.2, 0.15, 2000, 0.01, 1);
  EXPECT_NEAR(a.correction().bias_mps2, -0.2, 0.02);
  EXPECT_NEAR(a.correction().gain, 0.15, 0.03);
  EXPECT_FALSE(a.status().at_limit);
  EXPECT_EQ(a.status().updates, 2000u);
}

// PLAN_PNP2 P7: the gain is bounded to +-5 percent by default.
TEST(SpeedAdaptation, GainIsBoundedToFivePercentByDefault) {
  EXPECT_EQ(SpeedAdaptationParams{}.gain_max, 0.05);
  SpeedAdaptation a(on());
  feed(&a, 0.0, 0.15, 500, 0.0, 11);
  EXPECT_DOUBLE_EQ(a.correction().gain, 0.05);
  EXPECT_TRUE(a.status().at_limit);
}

// PLAN_PNP2 P7: outside the support (not driving forward, or under min_speed_mps) the correction
// decays toward nominal with a 2 s time constant per window; an outlier or a bad window length is
// not outside the support and leaves it alone.
TEST(SpeedAdaptation, OutsideTheSupportTheCorrectionDecaysTowardNominal) {
  SpeedAdaptation a(on());
  feed(&a, -0.3, 0.04, 300, 0.0, 12);
  const SpeedCorrection c0 = a.correction();
  ASSERT_NE(c0.bias_mps2, 0.0);
  ASSERT_NE(c0.gain, 0.0);
  const double f = std::exp(-0.5 / 2.0);
  EXPECT_FALSE(a.update(0.5, 0.1, 0.02, 1.0, 0.5, false));
  EXPECT_NEAR(a.correction().bias_mps2, c0.bias_mps2 * f, 1e-15);
  EXPECT_NEAR(a.correction().gain, c0.gain * f, 1e-15);
  EXPECT_FALSE(a.update(0.5, 0.1, 0.02, 0.1, 0.5, true));
  EXPECT_NEAR(a.correction().bias_mps2, c0.bias_mps2 * f * f, 1e-15);
  EXPECT_EQ(a.status().decayed, 2u);
  for (int i = 0; i < 40; ++i) a.update(0.5, 0.1, 0.02, 0.0, 0.5, true);
  EXPECT_LT(std::fabs(a.correction().bias_mps2), 1e-4 * std::fabs(c0.bias_mps2));
  EXPECT_LT(std::fabs(a.correction().gain), 1e-4 * std::fabs(c0.gain));

  SpeedAdaptation b(on());
  feed(&b, -0.3, 0.04, 300, 0.0, 12);
  const SpeedCorrection c1 = b.correction();
  EXPECT_FALSE(b.update(0.5, 0.1, 3.0, 1.0, 0.5, true));   // outlier
  EXPECT_FALSE(b.update(0.5, 0.1, 0.0, 1.0, 0.01, true));  // window too short
  EXPECT_EQ(b.correction().bias_mps2, c1.bias_mps2);
  EXPECT_EQ(b.correction().gain, c1.gain);
  EXPECT_EQ(b.status().decayed, 0u);

  SpeedAdaptationParams p = on();
  p.decay_tau_s = 0.0;
  SpeedAdaptation c(p);
  feed(&c, -0.3, 0.04, 300, 0.0, 12);
  const SpeedCorrection c2 = c.correction();
  c.update(0.5, 0.1, 0.02, 1.0, 0.5, false);
  EXPECT_EQ(c.correction().bias_mps2, c2.bias_mps2);
}

TEST(SpeedAdaptation, ExactPlantIsLeftAlone) {
  SpeedAdaptation a(on());
  feed(&a, 0.0, 0.0, 500, 0.0, 2);
  EXPECT_NEAR(a.correction().bias_mps2, 0.0, 1e-12);
  EXPECT_NEAR(a.correction().gain, 0.0, 1e-12);
}

TEST(SpeedAdaptation, HardLimitsHold) {
  SpeedAdaptation a(on());
  feed(&a, 1.5, 0.0, 500, 0.0, 3);
  EXPECT_DOUBLE_EQ(a.correction().bias_mps2, a.params().bias_max_mps2);
  EXPECT_TRUE(a.status().at_limit);
  SpeedAdaptation b(on());
  feed(&b, 0.0, -0.8, 500, 0.0, 4);
  EXPECT_DOUBLE_EQ(b.correction().gain, -b.params().gain_max);
  EXPECT_TRUE(b.status().at_limit);
}

TEST(SpeedAdaptation, ParametersCannotLoosenTheLimits) {
  SpeedAdaptationParams p = on();
  p.gain_max = 5.0;                                            // pulled to 0.9
  p.bias_max_mps2 = std::numeric_limits<double>::quiet_NaN();  // pulled to 0
  p.forgetting = 0.1;                                          // pulled to 0.9
  SpeedAdaptation a(p);
  EXPECT_LE(a.params().gain_max, 0.9);
  EXPECT_EQ(a.params().bias_max_mps2, 0.0);
  EXPECT_GE(a.params().forgetting, 0.9);
  feed(&a, 1.0, 0.0, 200, 0.0, 5);
  EXPECT_EQ(a.correction().bias_mps2, 0.0);
}

TEST(SpeedAdaptation, ResetZeroes) {
  SpeedAdaptation a(on());
  feed(&a, -0.3, 0.1, 500, 0.0, 6);
  ASSERT_NE(a.correction().bias_mps2, 0.0);
  a.reset();
  EXPECT_EQ(a.correction().bias_mps2, 0.0);
  EXPECT_EQ(a.correction().gain, 0.0);
  EXPECT_EQ(a.status().updates, 0u);
  EXPECT_EQ(a.status().resets, 1u);
}

TEST(SpeedAdaptation, NonFiniteSampleResets) {
  SpeedAdaptation a(on());
  feed(&a, -0.3, 0.1, 500, 0.0, 7);
  EXPECT_FALSE(a.update(std::numeric_limits<double>::quiet_NaN(), 0.1, 0.0, 1.0, 0.5, true));
  EXPECT_EQ(a.correction().bias_mps2, 0.0);
  EXPECT_EQ(a.status().resets, 1u);
  EXPECT_FALSE(a.update(0.5, 0.1, std::numeric_limits<double>::infinity(), 1.0, 0.5, true));
  EXPECT_EQ(a.status().resets, 2u);
}

TEST(SpeedAdaptation, GatedSamplesAreSkipped) {
  SpeedAdaptation a(on());
  EXPECT_FALSE(a.update(0.5, 0.1, 0.02, 1.0, 0.5, false));  // not driving forward
  EXPECT_FALSE(a.update(0.5, 0.1, 0.02, 0.1, 0.5, true));   // under min_speed_mps
  EXPECT_FALSE(a.update(0.5, 0.1, 0.0, 1.0, 0.01, true));   // window too short
  EXPECT_FALSE(a.update(0.5, 0.1, 0.02, 1.0, 2.5, true));   // window too long
  EXPECT_FALSE(a.update(0.5, 0.1, 3.0, 1.0, 0.5, true));    // error above the limit
  EXPECT_EQ(a.status().skipped, 5u);
  EXPECT_EQ(a.status().updates, 0u);
  EXPECT_EQ(a.correction().bias_mps2, 0.0);
  EXPECT_TRUE(a.update(0.5, 0.1, 0.02, 1.0, 0.5, true));
}

// L2 property: whatever finite or non-finite inputs arrive, the correction stays finite and
// inside its hard limits, and with no excitation of the gain (its sensitivity always 0) it does not
// drift.
TEST(SpeedAdaptationProperty, AlwaysBoundedAndFinite) {
  std::mt19937 rng(20261124);
  std::uniform_real_distribution<double> u(-5.0, 5.0);
  std::uniform_real_distribution<double> v(-1.0, 3.0);
  std::uniform_real_distribution<double> dtd(0.0, 2.5);
  std::uniform_int_distribution<int> pick(0, 99);
  for (int trial = 0; trial < 50; ++trial) {
    SpeedAdaptationParams p = on();
    p.bias_max_mps2 = std::uniform_real_distribution<double>(0.0, 1.0)(rng);
    p.gain_max = std::uniform_real_distribution<double>(0.0, 0.5)(rng);
    p.forgetting = std::uniform_real_distribution<double>(0.9, 1.0)(rng);
    SpeedAdaptation a(p);
    for (int i = 0; i < 2000; ++i) {
      double pb = u(rng), pg = u(rng), err = u(rng);
      if (pick(rng) == 0) err = std::numeric_limits<double>::quiet_NaN();
      a.update(pb, pg, err, v(rng), dtd(rng), pick(rng) < 90);
      const SpeedCorrection c = a.correction();
      ASSERT_TRUE(std::isfinite(c.bias_mps2));
      ASSERT_TRUE(std::isfinite(c.gain));
      ASSERT_LE(std::fabs(c.bias_mps2), p.bias_max_mps2 + 1e-15);
      ASSERT_LE(std::fabs(c.gain), p.gain_max + 1e-15);
    }
  }
}

TEST(SpeedAdaptationProperty, NoGainDriftWithoutExcitation) {
  SpeedAdaptation a(on());
  std::mt19937 rng(9);
  std::normal_distribution<double> nz(0.0, 0.05);
  for (int i = 0; i < 20000; ++i) a.update(0.5, 0.0, nz(rng), 1.0, 0.5, true);
  EXPECT_EQ(a.correction().gain, 0.0);  // phi = [0.5, 0]: the gain row is never excited
  EXPECT_LE(std::fabs(a.correction().bias_mps2), 0.2);
}

TEST(SpeedCorrectionInModel, ZeroCorrectionIsBitIdentical) {
  const DynamicsModel plain(nominal(), synthetic(), 0.05);
  DynamicsModel corrected(nominal(), synthetic(), 0.05);
  corrected.set_speed_correction(SpeedCorrection{});
  State s{0.0, 0.0, 0.1, 0.8, 0.05};
  State t = s;
  for (int i = 0; i < 100; ++i) {
    const Control u{1.3 * std::sin(0.1 * i) + 0.6, 0.3 * std::cos(0.07 * i)};
    s = plain.step(s, u);
    t = corrected.step(t, u);
    ASSERT_EQ(s.x, t.x);
    ASSERT_EQ(s.y, t.y);
    ASSERT_EQ(s.yaw, t.yaw);
    ASSERT_EQ(s.v, t.v);
    ASSERT_EQ(s.delta, t.delta);
  }
}

TEST(SpeedCorrectionInModel, ScalesTheSpeedStepOnlyWhenDriving) {
  const DynamicsModel plain(nominal(), synthetic(), 0.05);
  DynamicsModel corrected(nominal(), synthetic(), 0.05);
  corrected.set_speed_correction(SpeedCorrection{-0.2, 0.1});
  const State s{0.0, 0.0, 0.0, 0.5, 0.0};
  const Control drive{1.0, 0.0};
  const double dv = plain.step(s, drive).v - s.v;
  EXPECT_NEAR(corrected.step(s, drive).v - s.v, dv * 1.1 - 0.2 * 0.05, 1e-12);
  // The steering, the yaw and the position of this step do not depend on the correction.
  EXPECT_EQ(corrected.step(s, drive).delta, plain.step(s, drive).delta);
  EXPECT_EQ(corrected.step(s, drive).x, plain.step(s, drive).x);
  // A command in the dead zone (target 0): no correction, a standing car stays standing.
  const Control stop{0.1, 0.0};
  EXPECT_EQ(corrected.step(s, stop).v, plain.step(s, stop).v);
  EXPECT_EQ(corrected.step(State{}, stop).v, 0.0);
  // A non-finite correction is refused (treated as none).
  corrected.set_speed_correction(SpeedCorrection{std::numeric_limits<double>::quiet_NaN(), 0.1});
  EXPECT_EQ(corrected.step(s, drive).v, plain.step(s, drive).v);
}

// The planner's estimator in the loop on a plant in the model family (speed step scaled by 0.8,
// drag 0.1 m/s^2), with the window and sensitivity bookkeeping of Planner::adapt_speed: the
// estimate converges to the plant's own numbers.
TEST(SpeedCorrectionInModel, WindowedEstimateFindsTheStepParameters) {
  const double tick = 0.02;
  const DynamicsModel raw(nominal(), synthetic(), tick);
  DynamicsModel corrected(nominal(), synthetic(), tick);
  DynamicsModel plant(nominal(), synthetic(), tick);
  plant.set_speed_correction(SpeedCorrection{-0.1, -0.2});
  SpeedAdaptationParams wide = on();
  wide.gain_max = 0.3;  // the pre-P7 limit, to test the windowed estimate itself
  SpeedAdaptation a(wide);
  State car{0.0, 0.0, 0.0, 0.6, 0.0};
  State shadow = car;
  double sens[2] = {0.0, 0.0};
  double t0 = 0.0, v0 = car.v;
  for (int i = 1; i <= 6000; ++i) {
    const double t = i * tick;
    const Control u{0.9 + 0.4 * std::sin(0.9 * (t - tick)), 0.0};
    const State next = corrected.step(shadow, u);
    State bumped = shadow;
    bumped.v += 1e-4;
    const double f_v = (corrected.step(bumped, u).v - next.v) / 1e-4;
    sens[0] = f_v * sens[0] + tick;
    sens[1] = f_v * sens[1] + (raw.step(shadow, u).v - shadow.v);
    shadow = next;
    car = plant.step(car, u);
    if (t - t0 >= a.params().window_s - 1e-9) {
      a.update(sens[0], sens[1], car.v - shadow.v, v0, t - t0, true);
      corrected.set_speed_correction(a.correction());
      t0 = t;
      v0 = car.v;
      shadow = car;
      sens[0] = sens[1] = 0.0;
    }
  }
  EXPECT_NEAR(a.correction().bias_mps2, -0.1, 0.01);
  EXPECT_NEAR(a.correction().gain, -0.2, 0.02);
}
