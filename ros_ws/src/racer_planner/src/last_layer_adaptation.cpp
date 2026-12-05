#include "racer_planner/last_layer_adaptation.hpp"

#include <algorithm>
#include <cmath>

namespace racer_planner {

namespace {

double finite_or(double x, double fallback) { return std::isfinite(x) ? x : fallback; }

}  // namespace

LastLayerAdaptation::LastLayerAdaptation(const LastLayerParams& params,
                                         const std::vector<double>& bundle_rows)
    : p_(params), bundle_(bundle_rows), applied_(bundle_rows) {
  // Parameters outside their sane range are pulled in, never trusted: the box is a hard limit and
  // no parameter can make it wider than the plan's (20 percent of the weight or 0.05).
  p_.forgetting = std::clamp(finite_or(p_.forgetting, 0.98), 0.9, 1.0);
  p_.box_fraction = std::clamp(finite_or(p_.box_fraction, 0.0), 0.0, 0.2);
  p_.box_abs = std::clamp(finite_or(p_.box_abs, 0.0), 0.0, 0.05);
  p_.initial_variance = std::max(1e-9, finite_or(p_.initial_variance, 0.01));
  p_.variance_max = std::max(p_.initial_variance, finite_or(p_.variance_max, 0.1));
  p_.error_sigma_mps =
      std::isfinite(p_.error_sigma_mps) && p_.error_sigma_mps > 0.0 ? p_.error_sigma_mps : 0.05;
  const std::size_t size = bundle_rows.size();
  bool ok = size % 2 == 0 && size >= 4 && size / 2 <= static_cast<std::size_t>(kLastLayerMaxRow);
  for (double w : bundle_rows) ok = ok && std::isfinite(w);
  if (!ok) {
    p_.enabled = false;
    n_ = 0;
    return;
  }
  n_ = static_cast<int>(size / 2);
  for (int j = 0; j < n_; ++j)
    half_[j] =
        std::max(p_.box_fraction * std::fabs(bundle_[static_cast<std::size_t>(j)]), p_.box_abs);
  restart_estimate();
}

void LastLayerAdaptation::restart_estimate() {
  for (int i = 0; i < n_; ++i) {
    theta_[i] = bundle_[static_cast<std::size_t>(i)];
    for (int j = 0; j < n_; ++j) P_[i][j] = i == j ? p_.initial_variance : 0.0;
  }
}

void LastLayerAdaptation::reset() {
  restart_estimate();
  applied_ = bundle_;
  lap_bad_ = false;
  lap_used_ = lap_skipped_ = 0;
  lap_err_sum_ = lap_err_sq_ = 0.0;
  ++resets_;
}

bool LastLayerAdaptation::update(const double* sensitivity, double error_mps, double v_start,
                                 double span_s, bool driving_forward) {
  if (!p_.enabled || sensitivity == nullptr) return false;
  bool finite = std::isfinite(error_mps) && std::isfinite(v_start) && std::isfinite(span_s);
  for (int j = 0; j < n_; ++j) finite = finite && std::isfinite(sensitivity[j]);
  if (!finite) {
    // A bad window says the inputs cannot be trusted: this lap ends on the bundle.
    ++lap_skipped_;
    lap_bad_ = true;
    restart_estimate();
    return false;
  }
  if (!driving_forward || v_start < p_.min_speed_mps || span_s < p_.min_dt_s ||
      span_s > p_.max_dt_s || std::fabs(error_mps) > p_.innovation_max_mps2 * span_s) {
    ++lap_skipped_;
    return false;
  }
  const double lambda = p_.forgetting;
  double phi[kLastLayerMaxRow];
  for (int j = 0; j < n_; ++j) phi[j] = sensitivity[j] / p_.error_sigma_mps;
  const double e = error_mps / p_.error_sigma_mps;
  // The shadow ran with the applied row: the innovation of the estimate is e - phi . (theta - a).
  double pred = 0.0;
  for (int j = 0; j < n_; ++j) pred += phi[j] * (theta_[j] - applied_[static_cast<std::size_t>(j)]);
  const double eps = e - pred;
  double pphi[kLastLayerMaxRow];
  for (int i = 0; i < n_; ++i) {
    double acc = 0.0;
    for (int j = 0; j < n_; ++j) acc += P_[i][j] * phi[j];
    pphi[i] = acc;
  }
  double denom = lambda;
  for (int i = 0; i < n_; ++i) denom += phi[i] * pphi[i];
  if (!(denom > 0.0) || !std::isfinite(denom)) {
    ++lap_skipped_;
    lap_bad_ = true;
    restart_estimate();
    return false;
  }
  double k[kLastLayerMaxRow];
  for (int i = 0; i < n_; ++i) k[i] = pphi[i] / denom;
  for (int i = 0; i < n_; ++i) theta_[i] += k[i] * eps;
  // P <- (P - k (P phi)^T) / lambda, kept exactly symmetric.
  for (int i = 0; i < n_; ++i) {
    for (int j = i; j < n_; ++j) {
      const double v = 0.5 * ((P_[i][j] - k[i] * pphi[j]) + (P_[j][i] - k[j] * pphi[i])) / lambda;
      P_[i][j] = v;
      P_[j][i] = v;
    }
  }
  // Covariance ceiling: with no excitation the forgetting would grow it without bound.
  double dmax = 0.0;
  for (int i = 0; i < n_; ++i) dmax = std::max(dmax, P_[i][i]);
  if (dmax > p_.variance_max) {
    const double s = p_.variance_max / dmax;
    for (int i = 0; i < n_; ++i)
      for (int j = 0; j < n_; ++j) P_[i][j] *= s;
  }
  bool sane = true;
  for (int i = 0; i < n_; ++i) sane = sane && std::isfinite(theta_[i]) && P_[i][i] >= 0.0;
  for (int i = 0; i < n_ && sane; ++i)
    for (int j = 0; j < n_; ++j) sane = sane && std::isfinite(P_[i][j]);
  if (!sane) {
    ++lap_skipped_;
    lap_bad_ = true;
    restart_estimate();
    return false;
  }
  // The box around the bundle: a hard limit on the estimate itself.
  for (int j = 0; j < n_; ++j) {
    const double b = bundle_[static_cast<std::size_t>(j)];
    const double lo = b - half_[j];
    const double hi = b + half_[j];
    theta_[j] = theta_[j] < lo ? lo : (hi < theta_[j] ? hi : theta_[j]);
  }
  ++lap_used_;
  lap_err_sum_ += error_mps;
  lap_err_sq_ += error_mps * error_mps;
  return true;
}

LastLayerLapStatus LastLayerAdaptation::lap_end(std::uint32_t lap_index, bool clean) {
  LastLayerLapStatus s;
  s.enabled = p_.enabled;
  s.lap_index = lap_index;
  s.clean = clean;
  ++laps_;
  if (p_.enabled) {
    if (clean && !lap_bad_) {
      for (int j = 0; j < n_; ++j) applied_[static_cast<std::size_t>(j)] = theta_[j];
      s.applied = true;
    } else {
      restart_estimate();
      applied_ = bundle_;
      ++resets_;
    }
    s.windows_used = lap_used_;
    s.windows_skipped = lap_skipped_;
    if (lap_used_ > 0) {
      s.innovation_rms_mps = std::sqrt(lap_err_sq_ / static_cast<double>(lap_used_));
      s.innovation_mean_mps = lap_err_sum_ / static_cast<double>(lap_used_);
    }
    double sq = 0.0;
    for (int j = 0; j < n_; ++j) {
      const double b = bundle_[static_cast<std::size_t>(j)];
      const double a = applied_[static_cast<std::size_t>(j)];
      const double d = a - b;
      sq += d * d;
      if (half_[j] > 0.0)
        s.drift_max_box = std::max(s.drift_max_box, std::min(1.0, std::fabs(d) / half_[j]));
      if (a == b - half_[j] || a == b + half_[j]) ++s.at_box;
    }
    s.drift_rms = std::sqrt(sq / static_cast<double>(n_));
  }
  lap_bad_ = false;
  lap_used_ = lap_skipped_ = 0;
  lap_err_sum_ = lap_err_sq_ = 0.0;
  s.laps = laps_;
  s.resets = resets_;
  last_ = s;
  return s;
}

}  // namespace racer_planner
