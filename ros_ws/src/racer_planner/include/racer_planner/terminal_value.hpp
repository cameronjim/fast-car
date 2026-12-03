// C's learned first-lap terminal value (PLAN_PNP2 P9). The model comes from
// training/racer_pnp_dynamics terminal_value.py: from a rollout's end state on the local track
// it predicts the ratio of the time to cover the next preview_m metres to the nominal
// preview_m / v_cap. The planner costs only the bounded correction g = ratio - 1, as
// w_progress * w_learned_terminal * preview_m * g * confidence, on top of the progress term (the
// nominal reference). It is used only while no lap profile is active (lap 1 on an unseen track).
//
// Features, in order: v / v_cap, v_cap, the unsigned curvature at 0, 0.25, 0.5, 0.75 and 1.0 m
// ahead of the station, the smallest half width over the next preview_m metres.
#ifndef RACER_PLANNER_TERMINAL_VALUE_HPP_
#define RACER_PLANNER_TERMINAL_VALUE_HPP_

#include <array>
#include <string>

#include "racer_planner/local_track.hpp"

namespace racer_planner {

constexpr int kTerminalSchemaVersion = 1;
constexpr int kTerminalFeatures = 8;
constexpr int kTerminalHidden = 16;
constexpr int kTerminalCurvatureOffsets = 5;
// The per solve table: one row per local track station, kTerminalSpeeds speeds from 0 to
// kTerminalSpeedSpan * v_cap.
constexpr int kTerminalSpeeds = 8;
constexpr double kTerminalSpeedSpan = 1.4;

struct TerminalValueModel {
  std::string model_id;
  double preview_m = 1.0;
  std::array<double, kTerminalCurvatureOffsets> curvature_offsets_m{};
  double g_min = 0.0;
  double g_max = 0.0;
  double support_margin = 0.25;
  std::array<double, kTerminalFeatures> mean{}, scale{}, support_lo{}, support_hi{};
  std::array<double, kTerminalHidden * kTerminalFeatures> w1{};
  std::array<double, kTerminalHidden> b1{}, w2{};
  double b2 = 0.0;

  // The network output, before the clamp and the support weight.
  double raw(const double* f) const;
  // 1 inside the support box, falling linearly to 0 over support_margin of the box width.
  double support_weight(const double* f) const;
  // The correction the planner costs: clamp(raw, g_min, g_max) * support_weight.
  double correction(const double* f) const;
};

struct TerminalLoadResult {
  bool ok = false;
  std::string error;  // why the bundle was refused
  TerminalValueModel model;
};

// Loads <dir>/manifest.yaml and its payload. Refuses (ok false, error set) on a missing or
// unparsable file, a schema version or kind other than this code's, a payload sha256 mismatch,
// a feature list or hidden size other than this code's, a wrong array size, a non finite value,
// a scale that is not positive, an unordered support box or g_min > 0 > g_max not holding.
TerminalLoadResult load_terminal_value(const std::string& dir);

// The station x speed lookup a solve uses: built once per solve from the local track and the cap
// in force, then one bilinear interpolation per rollout end. Monotonic in progress: along each
// speed column the cost w * (preview_m * g - s) falls with s, so no rollout gains by stopping
// short (built in: g never rises faster than (1 - 1e-3) / preview_m per metre).
class TerminalTable {
 public:
  // False (and the table unusable) when the track has fewer than 2 stations or v_cap <= 0.
  bool build(const TerminalValueModel& m, const TrackProjector& track, double v_cap_mps);
  bool valid() const { return n_ >= 2; }
  // g at station arc length s and speed v (both clamped to the grid).
  double lookup(double s, double v) const;
  double preview_m() const { return preview_m_; }
  int stations() const { return n_; }
  double at(int station, int speed) const { return g_[station][speed]; }

 private:
  int n_ = 0;
  double preview_m_ = 1.0;
  double v_step_ = 0.0;
  std::array<double, kTrackStations> s_{};
  double g_[kTrackStations][kTerminalSpeeds] = {};
};

}  // namespace racer_planner

#endif  // RACER_PLANNER_TERMINAL_VALUE_HPP_
