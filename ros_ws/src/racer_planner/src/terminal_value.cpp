#include "racer_planner/terminal_value.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "racer_planner/sha256.hpp"

namespace racer_planner {

namespace {

const char* const kFeatureNames[kTerminalFeatures] = {"v_ratio",   "v_cap_mps",       "kappa_0",
                                                      "kappa_25",  "kappa_50",        "kappa_75",
                                                      "kappa_100", "half_width_min_m"};

struct Refuse : std::runtime_error {
  using std::runtime_error::runtime_error;
};

template <std::size_t N>
void read_array(const YAML::Node& node, const char* key, std::array<double, N>* out) {
  const YAML::Node v = node[key];
  if (!v || !v.IsSequence() || v.size() != N) {
    throw Refuse(std::string(key) + " is missing or has the wrong size");
  }
  for (std::size_t i = 0; i < N; ++i) {
    const double x = v[i].as<double>();
    if (!std::isfinite(x)) throw Refuse(std::string(key) + " has a non finite value");
    (*out)[i] = x;
  }
}

double read_scalar(const YAML::Node& node, const char* key) {
  const YAML::Node v = node[key];
  if (!v || !v.IsScalar()) throw Refuse(std::string(key) + " is missing");
  const double x = v.as<double>();
  if (!std::isfinite(x)) throw Refuse(std::string(key) + " is not finite");
  return x;
}

}  // namespace

double TerminalValueModel::raw(const double* f) const {
  double z[kTerminalFeatures];
  for (int i = 0; i < kTerminalFeatures; ++i) z[i] = (f[i] - mean[i]) / scale[i];
  double out = b2;
  for (int h = 0; h < kTerminalHidden; ++h) {
    double a = b1[h];
    const double* row = &w1[static_cast<std::size_t>(h) * kTerminalFeatures];
    for (int i = 0; i < kTerminalFeatures; ++i) a += row[i] * z[i];
    out += w2[h] * std::tanh(a);
  }
  return out;
}

double TerminalValueModel::support_weight(const double* f) const {
  double w = 1.0;
  for (int i = 0; i < kTerminalFeatures; ++i) {
    const double width = std::max(support_hi[i] - support_lo[i], 1e-6);
    const double excess = std::max(support_lo[i] - f[i], 0.0) + std::max(f[i] - support_hi[i], 0.0);
    w *= std::clamp(1.0 - excess / (support_margin * width), 0.0, 1.0);
  }
  return w;
}

double TerminalValueModel::correction(const double* f) const {
  const double w = support_weight(f);
  if (w <= 0.0) return 0.0;
  const double r = raw(f);
  if (!std::isfinite(r)) return 0.0;
  return std::clamp(r, g_min, g_max) * w;
}

TerminalLoadResult load_terminal_value(const std::string& bundle_dir) {
  TerminalLoadResult res;
  try {
    const std::string dir =
        bundle_dir.empty() || bundle_dir.back() == '/' ? bundle_dir : bundle_dir + "/";
    YAML::Node manifest;
    try {
      manifest = YAML::LoadFile(dir + "manifest.yaml");
    } catch (const std::exception& e) {
      throw Refuse(std::string("manifest.yaml missing or unparsable: ") + e.what());
    }
    if (!manifest.IsMap()) throw Refuse("manifest is not a mapping");
    if (!manifest["terminal_schema_version"] ||
        manifest["terminal_schema_version"].as<int>() != kTerminalSchemaVersion) {
      throw Refuse("terminal_schema_version is not " + std::to_string(kTerminalSchemaVersion));
    }
    if (!manifest["kind"] || manifest["kind"].as<std::string>() != "terminal_value") {
      throw Refuse("kind is not terminal_value");
    }
    if (!manifest["model_id"]) throw Refuse("model_id is missing");
    res.model.model_id = manifest["model_id"].as<std::string>();
    const YAML::Node payload = manifest["payload"];
    if (!payload || !payload.IsSequence() || payload.size() != 1) {
      throw Refuse("payload must list exactly one file");
    }
    const std::string file = payload[0]["file"].as<std::string>();
    const std::string want = payload[0]["sha256"].as<std::string>();
    if (file.find('/') != std::string::npos) throw Refuse("payload file must be in the bundle");
    std::string have;
    if (!sha256_file_hex(dir + file, &have)) throw Refuse("payload " + file + " is missing");
    if (have != want) throw Refuse("payload " + file + " sha256 mismatch");
    YAML::Node p;
    try {
      p = YAML::LoadFile(dir + file);
    } catch (const std::exception& e) {
      throw Refuse(std::string("payload unparsable: ") + e.what());
    }
    const YAML::Node features = p["features"];
    if (!features || !features.IsSequence() || features.size() != kTerminalFeatures) {
      throw Refuse("feature list does not match this planner");
    }
    for (int i = 0; i < kTerminalFeatures; ++i) {
      if (features[i].as<std::string>() != kFeatureNames[i]) {
        throw Refuse("feature list does not match this planner");
      }
    }
    if (!p["hidden"] || p["hidden"].as<int>() != kTerminalHidden) {
      throw Refuse("hidden size does not match this planner");
    }
    TerminalValueModel& m = res.model;
    m.preview_m = read_scalar(p, "preview_m");
    m.g_min = read_scalar(p, "g_min");
    m.g_max = read_scalar(p, "g_max");
    m.support_margin = read_scalar(p, "support_margin");
    m.b2 = read_scalar(p, "b2");
    read_array(p, "curvature_offsets_m", &m.curvature_offsets_m);
    read_array(p, "mean", &m.mean);
    read_array(p, "scale", &m.scale);
    read_array(p, "support_lo", &m.support_lo);
    read_array(p, "support_hi", &m.support_hi);
    read_array(p, "w1", &m.w1);
    read_array(p, "b1", &m.b1);
    read_array(p, "w2", &m.w2);
    if (!(m.preview_m > 0.0)) throw Refuse("preview_m must be positive");
    if (!(m.support_margin > 0.0)) throw Refuse("support_margin must be positive");
    if (!(m.g_min <= 0.0 && 0.0 <= m.g_max)) throw Refuse("g_min <= 0 <= g_max does not hold");
    for (int i = 0; i < kTerminalFeatures; ++i) {
      if (!(m.scale[i] > 0.0)) throw Refuse("scale must be positive");
      if (m.support_hi[i] < m.support_lo[i]) throw Refuse("support box is not ordered");
    }
    for (double off : m.curvature_offsets_m) {
      if (off < 0.0) throw Refuse("curvature offsets must not be negative");
    }
    res.ok = true;
  } catch (const Refuse& e) {
    res.ok = false;
    res.error = e.what();
  } catch (const std::exception& e) {
    res.ok = false;
    res.error = std::string("terminal bundle does not parse: ") + e.what();
  }
  return res;
}

bool TerminalTable::build(const TerminalValueModel& m, const TrackProjector& track,
                          double v_cap_mps) {
  n_ = 0;
  if (!track.valid() || !(v_cap_mps > 0.0) || !std::isfinite(v_cap_mps)) return false;
  const int n = std::min(track.station_count(), kTrackStations);
  preview_m_ = m.preview_m;
  v_step_ = kTerminalSpeedSpan * v_cap_mps / (kTerminalSpeeds - 1);
  for (int i = 0; i < n; ++i) s_[i] = track.station_s(i);
  // Station index at arc length s (the stations are about kTrackStationSpacingM apart).
  auto index_at = [&](double s) {
    int k = 0;
    while (k + 1 < n && s_[k + 1] <= s) ++k;
    if (k + 1 < n && s - s_[k] > s_[k + 1] - s) ++k;
    return k;
  };
  double f[kTerminalFeatures];
  for (int i = 0; i < n; ++i) {
    f[1] = v_cap_mps;
    for (int o = 0; o < kTerminalCurvatureOffsets; ++o) {
      f[2 + o] = track.curvature(index_at(s_[i] + m.curvature_offsets_m[o]));
    }
    double hw = 1e9;
    const int last = index_at(s_[i] + m.preview_m);
    for (int k = i; k <= last; ++k) hw = std::min({hw, track.half_left(k), track.half_right(k)});
    f[7] = hw;
    for (int j = 0; j < kTerminalSpeeds; ++j) {
      f[0] = (j * v_step_) / v_cap_mps;
      g_[i][j] = m.correction(f);
    }
  }
  // Monotonic in progress: g may rise by at most (1 - 1e-3) / preview_m per metre of station.
  const double max_slope = (1.0 - 1e-3) / m.preview_m;
  for (int j = 0; j < kTerminalSpeeds; ++j) {
    for (int i = 1; i < n; ++i) {
      g_[i][j] = std::min(g_[i][j], g_[i - 1][j] + max_slope * (s_[i] - s_[i - 1]));
    }
  }
  n_ = n;
  return true;
}

double TerminalTable::lookup(double s, double v) const {
  if (n_ < 2) return 0.0;
  int i = 0;
  double fs = 0.0;
  if (s <= s_[0]) {
    i = 0;
    fs = 0.0;
  } else if (s >= s_[n_ - 1]) {
    i = n_ - 2;
    fs = 1.0;
  } else {
    while (i + 2 < n_ && s_[i + 1] <= s) ++i;
    const double ds = s_[i + 1] - s_[i];
    fs = ds > 1e-9 ? (s - s_[i]) / ds : 0.0;
  }
  const double u = std::clamp(v / v_step_, 0.0, static_cast<double>(kTerminalSpeeds - 1));
  int j = std::min(static_cast<int>(u), kTerminalSpeeds - 2);
  const double fv = u - j;
  const double a = g_[i][j] + fs * (g_[i + 1][j] - g_[i][j]);
  const double b = g_[i][j + 1] + fs * (g_[i + 1][j + 1] - g_[i][j + 1]);
  return a + fv * (b - a);
}

}  // namespace racer_planner
