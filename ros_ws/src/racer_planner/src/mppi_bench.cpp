// mppi_bench: solve time of the MPPI solver on a synthetic corridor scan, with the dynamics bundle
// the car would load. Three scenes: the track fully trusted (confidence 1), the free-space field
// alone (confidence 0, no track) and both in between (confidence 0.5), plus the time to build the
// free-space field of a scan. Prints p50 / p90 / p99 / max in ms per scene and the sample count;
// exit code 1 when a scene's solve p99 is above --budget-ms (default 12, the Jetson budget) or the
// field build p99 is above --field-budget-ms (default 3).
// --fast-mlp evaluates the learned MLP in the fast mode (DynamicsParams::fast_mlp, launch
// dynamics_fast_mlp). --float32-mlp evaluates it in single precision (DynamicsParams::float32_mlp,
// launch dynamics_mlp_float32); the two combine.
// --background-threads N (or --background-load: one per CPU) runs busy threads for the length of
// the run, to measure the solve with
// the rest of the stack competing for cores.
// PLAN_PNP2 P2, to measure what the car does:
// --period-ms P releases one solve every P ms at absolute times (the planner's 50 Hz timer is 20),
//   instead of back to back; a solve that runs past the next release skips it, counted as missed.
// --pin CPUS pins the bench (and its solve threads, which inherit the mask) to a CPU list such as
//   3 or 2,3,4 (Linux).
// --threads N splits each solve's rollouts across N threads, the solving thread included
//   (MppiParams::solve_threads, planner parameter solve_threads; PLAN_PNP2 P3).
// --mppi-param KEY=VALUE sets one MppiParams field by its planner node parameter name, so the
//   bench can run the profile the car runs (tools/jetson_load_bench.sh --k6 passes the D v1 K6
//   planner parameters from pnp.launch.py); an unknown key is refused.
// --scenes lap runs only the scenes with the gate and the lap profile (what K6 drives).
// --report-json FILE writes every scene's numbers, the over-budget counts and the missed releases.
// Every scene prints how many solves passed 12 ms (the p99 aim) and 15 ms (where samples halve);
// --max-over-15 N also fails the run (exit 1) when a scene has more than N solves over 15 ms.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <thread>
#include <vector>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

#include "bench_pacer.hpp"
#include "binding_geometry.hpp"
#include "gate_binding.hpp"
#include "racer_planner/bundle_loader.hpp"
#include "racer_planner/distance_field.hpp"
#include "racer_planner/freespace_field.hpp"
#include "racer_planner/gate_predictor.hpp"
#include "racer_planner/lap_profile.hpp"
#include "racer_planner/local_track.hpp"
#include "racer_planner/mppi.hpp"
#include "racer_planner/planner.hpp"

using namespace racer_planner;

namespace {
void usage() {
  std::fprintf(
      stderr,
      "usage: mppi_bench --bundle DIR [--samples 512] [--solves 2000] [--horizon 30]\n"
      "                  [--speed 0.6] [--budget-ms 12] [--field-budget-ms 3]\n"
      "                  [--background-threads 0 | --background-load] [--fast-mlp] "
      "[--float32-mlp]\n"
      "                  [--period-ms 0] [--pin CPUS] [--threads 1] [--mppi-param KEY=VALUE ...]\n"
      "                  [--scenes all|lap] [--report-json FILE] [--max-over-15 N]\n");
}

//: The p99 aim and the solve time at which the planner halves its samples (PLAN_PNP2 P2).
constexpr double kAimMs = 12.0;
constexpr double kHalveMs = 15.0;

struct Stats {
  double p50 = 0.0, p90 = 0.0, p99 = 0.0, max = 0.0;
  int n = 0, over_aim = 0, over_halve = 0;
  std::int64_t missed = 0;  // releases missed (paced runs only)
};

Stats stats_of(std::vector<double>& ms) {
  Stats s;
  s.n = static_cast<int>(ms.size());
  for (double x : ms) {
    s.over_aim += x > kAimMs ? 1 : 0;
    s.over_halve += x > kHalveMs ? 1 : 0;
  }
  std::sort(ms.begin(), ms.end());
  auto pct = [&](double q) {
    return ms[std::min(ms.size() - 1,
                       static_cast<std::size_t>(q * static_cast<double>(ms.size())))];
  };
  s.p50 = pct(0.5);
  s.p90 = pct(0.9);
  s.p99 = pct(0.99);
  s.max = ms.back();
  return s;
}

void print_stats(const char* what, const Stats& s, double budget_ms) {
  std::printf("%s solve ms: p50 %.3f  p90 %.3f  p99 %.3f  max %.3f  (budget p99 %.1f)\n", what,
              s.p50, s.p90, s.p99, s.max, budget_ms);
  std::printf("  over %.0f ms: %d  over %.0f ms: %d  of %d  missed releases: %lld\n", kAimMs,
              s.over_aim, kHalveMs, s.over_halve, s.n, static_cast<long long>(s.missed));
}

std::int64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

// Sleep until an absolute steady-clock time (CLOCK_MONOTONIC with TIMER_ABSTIME on Linux, so a
// release never drifts by the sleep's own latency).
void sleep_until_ns(std::int64_t t_ns) {
#ifdef __linux__
  timespec ts{};
  ts.tv_sec = static_cast<time_t>(t_ns / 1'000'000'000);
  ts.tv_nsec = static_cast<long>(t_ns % 1'000'000'000);
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) != 0) {
  }
#else
  std::this_thread::sleep_until(
      std::chrono::steady_clock::time_point(std::chrono::nanoseconds(t_ns)));
#endif
}

bool parse_bool(const std::string& v, bool* out) {
  if (v == "true" || v == "True" || v == "1") {
    *out = true;
    return true;
  }
  if (v == "false" || v == "False" || v == "0") {
    *out = false;
    return true;
  }
  return false;
}

// One planner node parameter onto MppiParams; false (with why) for an unknown key or a bad value.
bool apply_mppi_param(const std::string& kv, MppiParams* mp, std::string* why) {
  const auto eq = kv.find('=');
  if (eq == std::string::npos || eq == 0) {
    *why = "--mppi-param needs KEY=VALUE, got '" + kv + "'";
    return false;
  }
  const std::string k = kv.substr(0, eq), v = kv.substr(eq + 1);
  char* end = nullptr;
  const double d = std::strtod(v.c_str(), &end);
  const bool num = end != v.c_str() && *end == '\0' && std::isfinite(d);
  auto bad = [&] {
    *why = "--mppi-param " + k + ": bad value '" + v + "'";
    return false;
  };
  if (k == "w_gate" || k == "gate_ttc_margin" || k == "gate_clear_margin" ||
      k == "w_gate_barrier" || k == "gate_barrier_margin" || k == "lap_value_gain" ||
      k == "w_lap_end_speed") {
    if (!num) return bad();
    (k == "w_gate"                ? mp->w_gate
     : k == "gate_ttc_margin"     ? mp->gate_ttc_margin
     : k == "gate_clear_margin"   ? mp->gate_clear_margin
     : k == "w_gate_barrier"      ? mp->w_gate_barrier
     : k == "gate_barrier_margin" ? mp->gate_barrier_margin
     : k == "lap_value_gain"      ? mp->lap_value_gain
                                  : mp->w_lap_end_speed) = d;
  } else if (k == "gate_barrier_steps") {
    if (!num || d != std::floor(d) || d < 0) return bad();
    mp->gate_barrier_steps = static_cast<int>(d);
  } else if (k == "memory_samples") {
    if (!num || d != std::floor(d) || d < 0 || d > kMaxMemorySamples) return bad();
    mp->memory_samples = static_cast<int>(d);
  } else if (k == "gate_barrier_predicted") {
    if (!parse_bool(v, &mp->gate_barrier_predicted)) return bad();
  } else if (k == "lap_reward_mode") {
    if (v == "replace")
      mp->lap_reward_mode = MppiParams::LapRewardMode::kReplace;
    else if (v == "keep_progress")
      mp->lap_reward_mode = MppiParams::LapRewardMode::kKeepProgress;
    else
      return bad();
  } else if (k == "lap_station_mode") {
    if (v == "path")
      mp->lap_station_mode = MppiParams::LapStationMode::kPath;
    else if (v == "track")
      mp->lap_station_mode = MppiParams::LapStationMode::kTrack;
    else
      return bad();
  } else {
    *why = "--mppi-param: unknown key '" + k +
           "' (the bench sets only the planner parameters it maps)";
    return false;
  }
  return true;
}

void json_stats(std::FILE* f, const char* name, const Stats& s, bool last) {
  std::string n(name);
  while (!n.empty() && n.back() == ' ') n.pop_back();
  std::fprintf(f,
               "    {\"scene\": \"%s\", \"n\": %d, \"p50_ms\": %.4f, \"p90_ms\": %.4f, "
               "\"p99_ms\": %.4f, \"max_ms\": %.4f, \"over_12_ms\": %d, \"over_15_ms\": %d, "
               "\"missed_releases\": %lld}%s\n",
               n.c_str(), s.n, s.p50, s.p90, s.p99, s.max, s.over_aim, s.over_halve,
               static_cast<long long>(s.missed), last ? "" : ",");
}
}  // namespace

int main(int argc, char** argv) {
  std::string bundle;
  int samples = 512, solves = 2000, horizon = 30, background_threads = 0;
  bool fast_mlp = false, float32_mlp = false;
  double speed = 0.6, budget_ms = 12.0, field_budget_ms = 3.0, period_ms = 0.0;
  int max_over_halve = -1, threads = 1;
  std::string pin_list;
  std::vector<int> pin_cpus;
  bool lap_scenes_only = false;
  std::string report_json;
  std::vector<std::string> mppi_kv;
  for (int i = 1; i < argc; ++i) {
    auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
    if (!std::strcmp(argv[i], "--bundle"))
      bundle = next();
    else if (!std::strcmp(argv[i], "--samples"))
      samples = std::atoi(next());
    else if (!std::strcmp(argv[i], "--solves"))
      solves = std::atoi(next());
    else if (!std::strcmp(argv[i], "--horizon"))
      horizon = std::atoi(next());
    else if (!std::strcmp(argv[i], "--speed"))
      speed = std::atof(next());
    else if (!std::strcmp(argv[i], "--budget-ms"))
      budget_ms = std::atof(next());
    else if (!std::strcmp(argv[i], "--field-budget-ms"))
      field_budget_ms = std::atof(next());
    else if (!std::strcmp(argv[i], "--background-load"))
      background_threads = static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
    else if (!std::strcmp(argv[i], "--background-threads"))
      background_threads = std::atoi(next());
    else if (!std::strcmp(argv[i], "--fast-mlp"))
      fast_mlp = true;
    else if (!std::strcmp(argv[i], "--float32-mlp"))
      float32_mlp = true;
    else if (!std::strcmp(argv[i], "--period-ms"))
      period_ms = std::atof(next());
    else if (!std::strcmp(argv[i], "--threads"))
      threads = std::atoi(next());
    else if (!std::strcmp(argv[i], "--pin")) {
      pin_list = next();
      std::size_t a = 0;
      while (a <= pin_list.size()) {
        const std::size_t b = std::min(pin_list.find(',', a), pin_list.size());
        const std::string one = pin_list.substr(a, b - a);
        char* end = nullptr;
        const long c = std::strtol(one.c_str(), &end, 10);
        if (one.empty() || *end != '\0' || c < 0 || c > 1023) {
          usage();
          return 2;
        }
        pin_cpus.push_back(static_cast<int>(c));
        a = b + 1;
      }
    } else if (!std::strcmp(argv[i], "--mppi-param"))
      mppi_kv.emplace_back(next());
    else if (!std::strcmp(argv[i], "--max-over-15"))
      max_over_halve = std::atoi(next());
    else if (!std::strcmp(argv[i], "--report-json"))
      report_json = next();
    else if (!std::strcmp(argv[i], "--scenes")) {
      const std::string v = next();
      if (v == "lap")
        lap_scenes_only = true;
      else if (v != "all") {
        usage();
        return 2;
      }
    } else {
      usage();
      return 2;
    }
  }
  if (bundle.empty() || solves < 1 || background_threads < 0 || background_threads > 256 ||
      samples < kMinSamples || samples > kMaxSamples || !(period_ms >= 0.0) || period_ms > 1000.0 ||
      max_over_halve < -1 || threads < 1 || threads > WorkerPool::kMaxThreads) {
    usage();
    return 2;
  }
  std::string why;
  MppiParams overrides;  // the --mppi-param fields, over the MppiParams defaults
  overrides.solve_threads = threads;
  for (const auto& kv : mppi_kv) {
    if (!apply_mppi_param(kv, &overrides, &why)) {
      std::fprintf(stderr, "mppi_bench: %s\n", why.c_str());
      return 2;
    }
  }
  if (!pin_cpus.empty()) {
#ifdef __linux__
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int c : pin_cpus) CPU_SET(c, &set);
    if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0) {
      std::fprintf(stderr, "mppi_bench: cannot pin to CPUs %s\n", pin_list.c_str());
      return 2;
    }
#else
    std::fprintf(stderr, "mppi_bench: --pin needs Linux\n");
    return 2;
#endif
  }
  const std::int64_t period_ns = static_cast<std::int64_t>(period_ms * 1e6);
  const auto geometry = geometry_from_binding(VEHICLE_PARAMS, &why);
  if (!geometry) {
    std::fprintf(stderr, "mppi_bench: %s\n", why.c_str());
    return 2;
  }
  const LoadResult loaded = load_dynamics_bundle(bundle, *geometry, speed, fast_mlp, float32_mlp);
  if (!loaded.ok()) {
    std::fprintf(stderr, "mppi_bench: %s: %s\n", refusal_code_name(loaded.refusal->code),
                 loaded.refusal->message.c_str());
    return 2;
  }
  const DynamicsParams& dyn = loaded.bundle->params;
  const DynamicsModel model(dyn, *geometry, dyn.dt_s);

  // Synthetic corridor, 1.0 m wide, closed 5 m ahead, a point every 2 cm, the car in the middle
  // looking down it.
  std::vector<PointXY> pts;
  for (double x = -1.0; x <= 5.0; x += 0.02) {
    pts.push_back({x, 0.5});
    pts.push_back({x, -0.5});
  }
  for (double y = -0.5; y <= 0.5; y += 0.02) pts.push_back({5.0, y});
  DistanceField field;
  field.build(pts.data(), pts.size());
  FreespaceField freespace(*geometry);
  if (!freespace.build(field, pts.data(), pts.size(), nullptr)) {
    std::fprintf(stderr, "mppi_bench: the synthetic scan gave no free-space field\n");
    return 3;
  }
  // The same corridor as a 720 beam scan from the LiDAR head, for the gate table and the profile
  // scenes: two side walls at y = +-0.5 and a wall across at x = 5 (base_link).
  const auto gate_cfg = gate_from_binding(VEHICLE_PARAMS, &why);
  if (!gate_cfg) {
    std::fprintf(stderr, "mppi_bench: %s\n", why.c_str());
    return 2;
  }
  std::vector<float> scan_ranges(720);
  for (int i = 0; i < 720; ++i) {
    const double b = -M_PI + i * (2.0 * M_PI / 720.0) + gate_cfg->geometry.lidar_mount_yaw_rad;
    const double dx = std::cos(b), dy = std::sin(b);
    const double ox = gate_cfg->geometry.lidar_mount_x_m, oy = gate_cfg->geometry.lidar_mount_y_m;
    double best = 1e9;
    for (double wy : {0.5, -0.5}) {
      const double t = (wy - oy) / dy;
      if (std::fabs(dy) > 1e-9 && t > 0.0) best = std::min(best, t);
    }
    if (std::fabs(dx) > 1e-9) {
      const double t = (5.0 - ox) / dx;
      if (t > 0.0) best = std::min(best, t);
    }
    scan_ranges[static_cast<std::size_t>(i)] = best < 12.0 ? static_cast<float>(best) : INFINITY;
  }
  GateScan gate_scan;
  gate_scan.ranges = scan_ranges.data();
  gate_scan.count = scan_ranges.size();
  gate_scan.angle_min_rad = -M_PI;
  gate_scan.angle_increment_rad = 2.0 * M_PI / 720.0;
  gate_scan.range_min_m = 0.05;
  gate_scan.range_max_m = 12.0;
  GateTable gate_table(gate_cfg->geometry, gate_cfg->limits);
  gate_table.build(gate_scan);
  // A lap profile: bound 1.0 m/s, 0.9 s per metre of best lap, fastest stored lap 0.95 m/s (so a
  // K8 end speed cost is exercised when w_lap_end_speed is set).
  LapProfile lap_profile;
  {
    std::vector<float> s, v, q, vl;
    for (int i = 0; i < 61; ++i) {
      s.push_back(static_cast<float>(0.1 * i));
      v.push_back(1.0f);
      q.push_back(static_cast<float>(10.0 - 0.9 * 0.1 * i));
      vl.push_back(0.95f);
    }
    make_lap_profile(s.data(), v.data(), q.data(), vl.data(), s.size(), v.size(), q.size(),
                     vl.size(), 0.0, 0.0, &lap_profile);
  }

  LocalTrackData track;
  track.frame_id = "base_link";
  track.station_spacing_m = kTrackStationSpacingM;
  track.valid_count = kTrackStations;
  for (int k = 0; k < kTrackStations; ++k) {
    track.x_m.push_back(k * kTrackStationSpacingM);
    track.y_m.push_back(0.0);
    track.half_width_left_m.push_back(0.5);
    track.half_width_right_m.push_back(0.5);
    track.sigma_m.push_back(0.02);
  }
  TrackProjector projector;
  projector.build(track, Pose2{});

  std::atomic<bool> stop{false};
  std::vector<std::thread> busy;
  for (int i = 0; i < background_threads; ++i) {
    busy.emplace_back([&stop, i] {
      volatile double x = 1.0 + i;
      while (!stop.load(std::memory_order_relaxed)) {
        for (int k = 0; k < 10000; ++k) x = std::sin(x) * 1.0000001 + 0.5;
      }
    });
  }
  auto finish_threads = [&] {
    stop.store(true);
    for (auto& t : busy) t.join();
  };

  std::printf(
      "mppi_bench: model %s, samples %d, horizon %d, solves %d, background threads %d, mlp %s\n",
      loaded.bundle->model_id.c_str(), samples, horizon, solves, background_threads,
      dyn.residual.enabled || dyn.ground.learned_enabled
          ? (float32_mlp ? (fast_mlp ? "float32+fast" : "float32") : (fast_mlp ? "fast" : "exact"))
          : "none");
  std::printf("mppi_bench: golden rollouts max abs error %.3e\n",
              loaded.bundle->golden_max_abs_error);
  std::printf("mppi_bench: solve threads %d\n", threads);
  std::printf("mppi_bench: period %s, pin %s, mppi params %zu, scenes %s\n",
              period_ns > 0 ? (std::to_string(period_ms) + " ms").c_str() : "none (back to back)",
              pin_list.empty() ? "none" : pin_list.c_str(), mppi_kv.size(),
              lap_scenes_only ? "lap" : "all");
  for (const auto& kv : mppi_kv) std::printf("mppi_bench: mppi param %s\n", kv.c_str());
  // Run `n` solves through `solve_once`, paced when --period-ms is set; the first `warm` are not
  // measured. Returns false when a solve gave a non-finite command.
  auto run_solves = [&](int n, int warm, auto&& solve_once, std::vector<double>* ms,
                        std::int64_t* missed) {
    BenchPacer pacer(now_ns() + (period_ns > 0 ? period_ns : 0), period_ns > 0 ? period_ns : 1);
    for (int i = 0; i < n; ++i) {
      if (period_ns > 0) sleep_until_ns(pacer.next_release_ns());
      const std::int64_t t0 = now_ns();
      if (!solve_once(i)) return false;
      const std::int64_t t1 = now_ns();
      if (i >= warm) ms->push_back(static_cast<double>(t1 - t0) * 1e-6);
      if (period_ns > 0) {
        const std::int64_t m = pacer.finish(t1);
        if (i >= warm) *missed += m;
      }
    }
    return true;
  };
  std::vector<std::pair<std::string, Stats>> report;

  struct Scene {
    const char* name;
    double confidence;
    bool use_track;
    bool use_free;
    bool use_gate;
    bool use_lap;
  };
  const Scene scenes[] = {{"track c=1.0     ", 1.0, true, false, false, false},
                          {"field only c=0  ", 0.0, false, true, false, false},
                          {"blend c=0.5     ", 0.5, true, true, false, false},
                          {"track +gate term", 1.0, true, false, true, false},
                          {"track +gate +lap", 1.0, true, false, true, true},
                          {"blend +gate +lap", 0.5, true, true, true, true}};
  bool over_budget = false;
  double base_p50 = 0.0;
  for (const Scene& scene : scenes) {
    if (lap_scenes_only && !scene.use_lap) continue;
    MppiParams params = overrides;
    params.horizon_steps = horizon;
    params.samples = samples;
    params.seed = 7;
    params.speed_floor_mps = 0.23;
    MppiSolver solver(params, model, *geometry, samples);
    SolveInput in;
    in.x0.v = 0.5 * speed;
    in.v_cap_mps = speed;
    in.field = &field;
    in.confidence = scene.confidence;
    in.track = scene.use_track ? &projector : nullptr;
    in.freespace = scene.use_free ? &freespace : nullptr;
    in.gate = scene.use_gate ? &gate_table : nullptr;
    in.wheel_speed_mps = 0.5 * speed;
    in.lap = scene.use_lap ? &lap_profile : nullptr;
    std::vector<double> ms;
    ms.reserve(static_cast<std::size_t>(solves));
    std::int64_t missed = 0;
    const bool finite = run_solves(
        solves + 50, 50,  // the first 50 are warm up
        [&](int i) {
          // Wobble the state a little so the warm start has something to do.
          in.x0.y = 0.05 * std::sin(0.1 * i);
          in.x0.yaw = 0.1 * std::sin(0.07 * i);
          in.x0.delta = 0.1 * std::sin(0.13 * i);
          const SolveOutput out = solver.solve(in);
          return std::isfinite(out.cmd.speed_cmd);
        },
        &ms, &missed);
    if (!finite) {
      finish_threads();
      return 3;
    }
    Stats s = stats_of(ms);
    s.missed = missed;
    print_stats(scene.name, s, budget_ms);
    report.emplace_back(scene.name, s);
    if (max_over_halve >= 0 && s.over_halve > max_over_halve) over_budget = true;
    if (!scene.use_gate && scene.confidence == 1.0) base_p50 = s.p50;
    if (scene.use_gate && scene.confidence == 1.0) {
      std::printf("  p50 against the same scene without the hooks: %+.3f ms\n", s.p50 - base_p50);
    }
    if (s.p99 > budget_ms) over_budget = true;
  }
  {
    // The gate table build: the scan thread's extra work per scan.
    std::vector<double> gate_ms;
    const int builds = std::max(200, solves / 5);
    for (int i = 0; i < builds + 20; ++i) {
      scan_ranges[static_cast<std::size_t>(i % 720)] = 1.0f + 0.001f * static_cast<float>(i % 7);
      const auto t0 = std::chrono::steady_clock::now();
      gate_table.build(gate_scan);
      const auto t1 = std::chrono::steady_clock::now();
      if (i >= 20) gate_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
    }
    const Stats gs = stats_of(gate_ms);
    std::printf("gate table      build ms: p50 %.3f  p90 %.3f  p99 %.3f  max %.3f  (720 beams)\n",
                gs.p50, gs.p90, gs.p99, gs.max);
  }

  // The whole planner pipeline on the same corridor: tick() (solve and output in one call, what the
  // planner has always had) and, on the code with the solve / publish split, the two halves apart:
  // solve() and publish(), the publish path being what the node's 50 Hz publisher timer runs.
  {
    PlannerConfig pc;
    pc.logic.v_max_mps = speed;
#ifndef RACER_BENCH_OLD
    pc.logic.require_gated_for_start = false;
    pc.logic.start_ticks = 5;
#endif
    pc.mppi = overrides;
    pc.mppi.samples = samples;
    pc.mppi.seed = 7;
    pc.max_samples = samples;
    Planner planner(pc, dyn, *geometry);
    auto make_input = [&](double now) {
      track.stamp_s = now - 0.1;
      TickInput in;
      in.now_s = now;
      in.has_odom = true;
      in.odom_stamp_s = now;
      in.wheel_speed_mps = 0.5 * speed;
      in.has_scan = true;
      in.scan_stamp_s = now - 0.1;
      in.field = &field;
      in.freespace = &freespace;
      in.track = &track;
      in.has_gated = true;
      in.gated_stamp_s = now;
      in.gated_speed_mps = 1.0;
      return in;
    };
    double t = 1000.0;
    std::vector<double> tick_ms, solve_ms, publish_ms;
    BenchPacer pacer(now_ns() + (period_ns > 0 ? period_ns : 0), period_ns > 0 ? period_ns : 1);
    std::int64_t planner_missed = 0;
    for (int i = 0; i < solves + 300; ++i) {
      t += 0.02;
      if (period_ns > 0) sleep_until_ns(pacer.next_release_ns());
      const TickInput in = make_input(t);
      const bool measure = i >= 300;  // warm up: leave STARTING, ramp, warm start
#ifdef RACER_BENCH_OLD
      const auto a = std::chrono::steady_clock::now();
      planner.tick(in);
      const auto b = std::chrono::steady_clock::now();
      if (measure) tick_ms.push_back(std::chrono::duration<double, std::milli>(b - a).count());
#else
      PublishInput pin;
      pin.now_s = t;
      pin.has_gated = true;
      pin.gated_stamp_s = t;
      const auto a = std::chrono::steady_clock::now();
      planner.solve(in);
      const auto b = std::chrono::steady_clock::now();
      planner.publish(pin);
      const auto c = std::chrono::steady_clock::now();
      if (period_ns > 0) {
        const std::int64_t m = pacer.finish(now_ns());
        if (measure) planner_missed += m;
      }
      if (measure) {
        solve_ms.push_back(std::chrono::duration<double, std::milli>(b - a).count());
        publish_ms.push_back(std::chrono::duration<double, std::milli>(c - b).count());
        tick_ms.push_back(std::chrono::duration<double, std::milli>(c - a).count());
      }
#endif
    }
    print_stats("planner tick (solve + output) ", stats_of(tick_ms), budget_ms);
    if (!solve_ms.empty()) {
      Stats ss = stats_of(solve_ms);
      ss.missed = planner_missed;
      print_stats("planner solve()               ", ss, budget_ms);
      report.emplace_back("planner solve()", ss);
      if (max_over_halve >= 0 && ss.over_halve > max_over_halve) over_budget = true;
      const Stats ps = stats_of(publish_ms);
      std::printf("planner publish() path ms: p50 %.4f  p90 %.4f  p99 %.4f  max %.4f\n", ps.p50,
                  ps.p90, ps.p99, ps.max);
    }
  }

  // The free-space field of one scan (the distance field is built by the same callback, timed
  // separately).
  std::vector<double> field_ms, df_ms;
  const int builds = std::max(50, solves / 10);
  for (int i = 0; i < builds + 10; ++i) {
    // a slightly different scan every time so the work is not cached
    for (std::size_t k = 0; k < pts.size(); k += 7) pts[k].y += (i % 2 == 0 ? 0.001 : -0.001);
    const auto t0 = std::chrono::steady_clock::now();
    field.build(pts.data(), pts.size());
    const auto t1 = std::chrono::steady_clock::now();
    freespace.build(field, pts.data(), pts.size(), nullptr);
    const auto t2 = std::chrono::steady_clock::now();
    if (i >= 10) {
      df_ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
      field_ms.push_back(std::chrono::duration<double, std::milli>(t2 - t1).count());
    }
  }
  finish_threads();
  const Stats ds = stats_of(df_ms);
  const Stats fs = stats_of(field_ms);
  std::printf("distance field  build ms: p50 %.3f  p90 %.3f  p99 %.3f  max %.3f\n", ds.p50, ds.p90,
              ds.p99, ds.max);
  std::printf(
      "free-space field build ms: p50 %.3f  p90 %.3f  p99 %.3f  max %.3f  (budget p99 %.1f)\n",
      fs.p50, fs.p90, fs.p99, fs.max, field_budget_ms);
  if (fs.p99 > field_budget_ms) over_budget = true;
  if (!report_json.empty()) {
    std::FILE* f = std::fopen(report_json.c_str(), "w");
    if (f == nullptr) {
      std::fprintf(stderr, "mppi_bench: cannot write %s\n", report_json.c_str());
      return 2;
    }
    std::fprintf(f, "{\n  \"schema\": \"mppi-bench/1\",\n  \"model\": \"%s\",\n",
                 loaded.bundle->model_id.c_str());
    std::fprintf(f,
                 "  \"samples\": %d,\n  \"horizon\": %d,\n  \"solves\": %d,\n"
                 "  \"threads\": %d,\n  \"period_ms\": %.3f,\n  \"pin_cpus\": \"%s\",\n  "
                 "\"background_threads\": %d,\n"
                 "  \"fast_mlp\": %s,\n  \"float32_mlp\": %s,\n  \"budget_ms\": %.3f,\n"
                 "  \"over_budget\": %s,\n  \"mppi_params\": [",
                 samples, horizon, solves, threads, period_ms, pin_list.c_str(), background_threads,
                 fast_mlp ? "true" : "false", float32_mlp ? "true" : "false", budget_ms,
                 over_budget ? "true" : "false");
    for (std::size_t i = 0; i < mppi_kv.size(); ++i)
      std::fprintf(f, "%s\"%s\"", i ? ", " : "", mppi_kv[i].c_str());
    std::fprintf(f, "],\n  \"field_build_p99_ms\": %.4f,\n  \"scenes\": [\n", fs.p99);
    for (std::size_t i = 0; i < report.size(); ++i)
      json_stats(f, report[i].first.c_str(), report[i].second, i + 1 == report.size());
    std::fprintf(f, "  ]\n}\n");
    std::fclose(f);
  }
  return over_budget ? 1 : 0;
}
