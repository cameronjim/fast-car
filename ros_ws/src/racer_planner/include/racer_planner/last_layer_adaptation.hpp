// Between-lap adaptation of the dynamics residual's last layer (PLAN_PNP2 P7 step 3, claude-docs/13
// part D v2 "recursive least squares on the last layer", owner decision 5 of PLAN_PNP2). Off
// unless the node parameter dynamics_adaptation is last_layer; with it off nothing in the planner
// changes.
//
// The residual is r_i = output_scale_i * (row_i . [h2; 1]), with h2 the H activations of the
// second hidden layer (DynamicsModel::residual_features) and row_i = [W3[i], b3[i]], so each row is
// a linear model on H + 1 features (2 x 9 numbers for the 4-8-8-2 dyn-v0.11).
//
// What is observable on the car: the wheel speed only (/odom/wheel, 50 Hz; no IMU, no scan
// matching odometry). So only row 0 (the dv_dt output) is estimated; row 1 (the yaw rate output)
// has no measurement and stays the bundle's. The planner forms the samples the way it does for the
// speed adaptation (speed_adaptation.hpp): over each comparison window it steps a shadow of the
// model WITH THE APPLIED LAST LAYER from the measured speed at the window start under the commands
// that acted, with the sensitivities S = d v_shadow_end / d row0 (S <- dF/dv * S +
// output_scale_0 * dt * [h2; 1]); at the window end the error e = measured - shadow and S are one
// sample of the linear model e = S . (row0_true - row0_applied).
//
// Recursive least squares (normalised by error_sigma_mps, forgetting per window) estimates row 0
// from the bundle's row 0 as the prior, inside a box around the bundle (each weight within
// max(box_fraction * |bundle weight|, box_abs) of it). The estimate is NOT applied as it moves:
// at each lap boundary (/pnp/lap/event) a clean lap applies the estimate, an unclean lap (or a lap
// with a non-finite window) puts the bundle's numbers back and restarts the estimate from the
// bundle. The override is reported every lap (LastLayerLapStatus). The bundle file, its hash and
// the loader's refusal table are untouched: the override is a runtime state of the planner only.
//
// The Python reference is training/racer_pnp_dynamics last_layer.py; the committed fixture
// test/fixtures/last_layer_rls/parity.csv pins the two together to 1e-9.
#ifndef RACER_PLANNER_LAST_LAYER_ADAPTATION_HPP_
#define RACER_PLANNER_LAST_LAYER_ADAPTATION_HPP_

#include <cstdint>
#include <vector>

#include "racer_planner/dynamics_model.hpp"

namespace racer_planner {

constexpr int kLastLayerMaxRow = kMlpHidden + 1;  // H + 1 features at most

struct LastLayerParams {
  bool enabled = false;
  double forgetting = 0.98;        // per window (sourced: speed_adaptation.hpp)
  double initial_variance = 0.01;  // prior variance of each weight (est.: the box is 0.05 wide)
  double variance_max = 0.1;       // no diagonal entry of the covariance above this
  double error_sigma_mps = 0.05;   // the window error a sample is normalised by
  double box_fraction = 0.2;       // the box half width: max(box_fraction * |w|, box_abs) (est.)
  double box_abs = 0.05;
  double min_speed_mps = 0.3;  // no update below this wheel speed at the window start
  double min_dt_s = 0.05;      // windows shorter or longer than these are skipped
  double max_dt_s = 2.0;
  double window_s = 0.5;             // comparison window
  double innovation_max_mps2 = 4.0;  // |error| above this times the window is skipped
};

// What one lap boundary did, and the override after it.
struct LastLayerLapStatus {
  bool enabled = false;
  std::uint32_t lap_index = 0;
  bool clean = false;
  bool applied = false;            // true: the estimate is applied; false: back to the bundle
  std::uint32_t windows_used = 0;  // windows of this lap that updated the estimate
  std::uint32_t windows_skipped = 0;
  double innovation_rms_mps = 0.0;   // RMS of measured - shadow over this lap's used windows
  double innovation_mean_mps = 0.0;  // mean of the same
  double drift_max_box = 0.0;  // max over row 0 of |applied - bundle| / box half width, in [0, 1]
  double drift_rms = 0.0;      // RMS over row 0 of applied - bundle
  std::uint32_t at_box = 0;    // row 0 weights of the applied override on the box edge
  std::uint64_t laps = 0;      // lap boundaries seen since construction
  std::uint64_t resets = 0;    // falls back to the bundle since construction
};

class LastLayerAdaptation {
 public:
  // bundle_rows: the bundle's last layer, 2 * (H + 1) numbers (DynamicsModel::bundle_last_layer).
  // A wrong size (or H + 1 above kLastLayerMaxRow) or a non-finite number disables it.
  LastLayerAdaptation(const LastLayerParams& params, const std::vector<double>& bundle_rows);

  bool enabled() const { return p_.enabled; }
  int row_size() const { return n_; }

  // One closed window: S (row_size() numbers), the error measured minus shadow at its end (m/s),
  // the wheel speed at its start, its length and whether every command in it drove forward.
  // Returns true when the window updated the estimate. Never throws. A non-finite input restarts
  // the estimate from the bundle and marks the lap unclean.
  bool update(const double* sensitivity, double error_mps, double v_start, double span_s,
              bool driving_forward);

  // A lap boundary: clean applies the estimate, unclean puts the bundle back (and restarts the
  // estimate). Returns what it did. Does nothing but count while disabled.
  LastLayerLapStatus lap_end(std::uint32_t lap_index, bool clean);

  // Back to the bundle (estimate, covariance and applied override); counted as a reset.
  void reset();

  // The last layer to apply, 2 * (H + 1) numbers: the bundle's until a clean lap applied an
  // estimate. Row 1 is always the bundle's.
  const std::vector<double>& applied() const { return applied_; }
  const std::vector<double>& bundle() const { return bundle_; }
  // The current (not yet applied) estimate of row 0 and the covariance's diagonal, for tests and
  // the parity fixture.
  const double* estimate() const { return theta_; }
  double covariance(int i, int j) const { return P_[i][j]; }
  double box_half_width(int j) const { return half_[j]; }
  const LastLayerLapStatus& last_lap() const { return last_; }
  const LastLayerParams& params() const { return p_; }

 private:
  void restart_estimate();

  LastLayerParams p_;
  int n_ = 0;
  std::vector<double> bundle_;
  std::vector<double> applied_;
  double theta_[kLastLayerMaxRow] = {};
  double half_[kLastLayerMaxRow] = {};
  double P_[kLastLayerMaxRow][kLastLayerMaxRow] = {};
  // this lap
  bool lap_bad_ = false;
  std::uint32_t lap_used_ = 0;
  std::uint32_t lap_skipped_ = 0;
  double lap_err_sum_ = 0.0;
  double lap_err_sq_ = 0.0;
  // since construction
  std::uint64_t laps_ = 0;
  std::uint64_t resets_ = 0;
  LastLayerLapStatus last_;
};

}  // namespace racer_planner

#endif  // RACER_PLANNER_LAST_LAYER_ADAPTATION_HPP_
