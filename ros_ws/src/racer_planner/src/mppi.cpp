#include "racer_planner/mppi.hpp"

#include <algorithm>
#include <cmath>

namespace racer_planner {

namespace {
// Rotates the unit vector (c, s) by the angle d: the step's yaw increment is small (under 0.1 rad
// at the vehicle's limits), so a 7th order series is exact to about 1e-12 and replaces two
// libm calls per step. Anything larger, or not finite, recomputes from the yaw itself.
inline void rotate_cs(double yaw_new, double d, double* c, double* s) {
  if (!(std::fabs(d) < 0.5)) {
    *c = std::cos(yaw_new);
    *s = std::sin(yaw_new);
    return;
  }
  const double d2 = d * d;
  const double cd = 1.0 - d2 * (0.5 - d2 * (1.0 / 24.0 - d2 * (1.0 / 720.0)));
  const double sd = d * (1.0 - d2 * (1.0 / 6.0 - d2 * (1.0 / 120.0 - d2 * (1.0 / 5040.0))));
  const double nc = *c * cd - *s * sd;
  const double ns = *s * cd + *c * sd;
  const double k = 1.5 - 0.5 * (nc * nc + ns * ns);  // one Newton step back onto the unit circle
  *c = nc * k;
  *s = ns * k;
}
}  // namespace

void smooth_steering_3tap(Control* seq, int n) {
  if (n < 1) return;
  double prev = seq[0].steering_cmd;
  for (int t = 0; t < n; ++t) {
    const double cur = seq[t].steering_cmd;
    const double next = seq[t + 1 < n ? t + 1 : n - 1].steering_cmd;
    seq[t].steering_cmd = 0.25 * prev + 0.5 * cur + 0.25 * next;
    prev = cur;
  }
}

MppiSolver::MppiSolver(const MppiParams& params, const DynamicsModel& model,
                       const VehicleGeometry& geometry, int max_samples)
    : p_(params),
      model_(model),
      footprint_(geometry, params.corner_radius_m),
      half_width_m_(geometry.width_m * 0.5),
      wheelbase_m_(geometry.wheelbase_m),
      stop_decel_mps2_(geometry.stop_deceleration_mps2),
      steer_min_(geometry.steering_min_rad),
      steer_max_(geometry.steering_max_rad),
      horizon_(std::max(2, params.horizon_steps)),
      capacity_(std::min(std::max(max_samples, kMinSamples), kMaxSamples)),
      samples_(std::min(std::max(params.samples, kMinSamples), capacity_)),
      noise_(static_cast<std::size_t>(capacity_) * static_cast<std::size_t>(horizon_) * 2),
      u_(static_cast<std::size_t>(horizon_)),
      v_(static_cast<std::size_t>(capacity_) * static_cast<std::size_t>(horizon_)),
      cost_(static_cast<std::size_t>(capacity_)),
      scratch_(static_cast<std::size_t>(capacity_)),
      hit_(static_cast<std::size_t>(capacity_)),
      cls_(static_cast<std::size_t>(capacity_)),
      clear_(static_cast<std::size_t>(capacity_)),
      creep_(static_cast<std::size_t>(horizon_)),
      u_new_(static_cast<std::size_t>(horizon_)),
      probe_(static_cast<std::size_t>(horizon_)),
      plan_(static_cast<std::size_t>(horizon_) + 1) {
  GaussianRng rng(params.seed);
  for (double& n : noise_) n = rng.normal();
  if (params.solve_threads > 1) pool_ = std::make_unique<WorkerPool>(params.solve_threads);
}

MppiSolver::~MppiSolver() = default;  // joins the workers before the buffers they use go

int MppiSolver::solve_threads() const { return pool_ ? pool_->threads() : 1; }

void MppiSolver::set_samples(int n) { samples_ = std::min(std::max(n, kMinSamples), capacity_); }

void MppiSolver::reset() {
  first_ = true;
  room_m_ = std::numeric_limits<double>::quiet_NaN();
  std::fill(u_.begin(), u_.end(), Control{});
}

MppiSolver::Ctx MppiSolver::make_ctx(const SolveInput& in) const {
  Ctx ctx;
  ctx.d_soft_base_m = p_.d_soft_base_m;
  if (p_.soft_room_fraction > 0.0 && std::isfinite(room_m_)) {
    ctx.d_soft_base_m =
        std::min(p_.d_soft_base_m, std::max(p_.soft_base_min_m, p_.soft_room_fraction * room_m_));
  }
  const double c = std::isfinite(in.confidence) ? clamp_double(in.confidence, 0.0, 1.0) : 0.0;
  ctx.use_track = c > 0.0 && in.track != nullptr && in.track->valid();
  ctx.c = ctx.use_track ? c : 0.0;
  ctx.use_free = ctx.c < 1.0 && in.freespace != nullptr && in.freespace->valid();
  if (ctx.use_track) {
    ctx.hint0 = in.track->locate(in.x0.x, in.x0.y);
    int h = ctx.hint0;
    ctx.s_start = in.track->project(in.x0.x, in.x0.y, &h).s;
  }
  if (ctx.use_free) {
    ctx.phi_start = in.freespace->phi(in.x0.x + wheelbase_m_ * std::cos(in.x0.yaw),
                                      in.x0.y + wheelbase_m_ * std::sin(in.x0.yaw));
  }
  if (in.gate != nullptr && in.gate->valid() && (p_.w_gate > 0.0 || p_.w_gate_barrier > 0.0) &&
      gate_limits_are_usable(in.gate->limits()) && p_.gate_ttc_margin > 0.0 &&
      p_.gate_clear_margin > 0.0) {
    ctx.use_gate = true;
    ctx.gate_travel_m = std::isfinite(in.gate_travel_since_scan_m)
                            ? clamp_double(in.gate_travel_since_scan_m, 0.0, 10.0)
                            : 0.0;
    ctx.gate_ttc_ref_s = p_.gate_ttc_margin * in.gate->limits().ttc_warning_s;
    ctx.gate_clear_ref_m = p_.gate_clear_margin * in.gate->limits().min_forward_clearance_m;
    ctx.gate_barrier_ref_s = p_.gate_barrier_margin * in.gate->limits().ttc_warning_s;
    ctx.gate_corridor_margin_m =
        std::max(0.0, in.gate->geometry().corridor_half_width_m - footprint_.radius());
    ctx.gate_max_steer_rad = in.gate->geometry().max_steering_angle_rad;
  }
  if (ctx.use_track && p_.terminal_curvature_bound && p_.curvature_bound_a_lat_mps2 > 0.0) {
    ctx.use_curv = true;
    ctx.curv_n = std::min(in.track->station_count(), kTrackStations);
    for (int i = 0; i < ctx.curv_n; ++i) {
      ctx.curv_s[i] = in.track->station_s(i);
      const double k = in.track->curvature(i);
      ctx.curv_v2[i] = k > 1e-6 ? p_.curvature_bound_a_lat_mps2 / k : 1e12;
    }
  }
  if (in.lap != nullptr && in.lap->active && in.lap->n >= kLapProfileMinStations) {
    ctx.use_lap = true;
    ctx.lap_track_station =
        ctx.use_track && p_.lap_station_mode == MppiParams::LapStationMode::kTrack;
    const double since = std::isfinite(in.lap_station_now_m) ? in.lap_station_now_m : 0.0;
    ctx.lap_s_now = in.lap->s0_m + since;
    ctx.lap_q_now = in.lap->q_at(ctx.lap_s_now);
  }
  if (p_.w_learned_terminal > 0.0 && in.terminal != nullptr && ctx.use_track && !ctx.use_lap) {
    ctx.use_terminal = ctx.terminal.build(*in.terminal, *in.track, in.v_cap_mps);
  }
  return ctx;
}

bool MppiSolver::arc_blocked_within(const DistanceField& field, double x, double y, double cs,
                                    double sn, double steering, double max_m,
                                    double corridor_margin_m) const {
  // Sphere tracing along the arc (the field is an exact distance transform): the leading
  // circles (front body circle and the two front corners, the parts that lead along the arc)
  // cannot reach an obstacle before their clearance less the margin is used up, and no body
  // point moves farther than `stretch` times the rear axle's arc length. kGuardM covers the
  // bilinear lookup's error; kMinStepM bounds the number of lookups. The rear axle moves on a
  // circle of curvature tan(steering) / wheelbase; the caller clamps the steering like the gate.
  constexpr double kGuardM = 0.025;
  constexpr double kMinStepM = 0.02;
  if (!(max_m > 0.0) || !std::isfinite(max_m) || !std::isfinite(steering)) return false;
  const auto& circ = footprint_.circles();
  const int lead[3] = {2, 3, 4};
  const double kappa = std::tan(steering) / wheelbase_m_;
  double stretch = 1.0;
  if (std::fabs(kappa) > 1e-9) {
    const double r = 1.0 / std::fabs(kappa);
    double far = 0.0;
    for (int k : lead) {
      const Circle& c = circ[static_cast<std::size_t>(k)];
      far = std::max(far, std::hypot(c.x, r + std::fabs(c.y)));
    }
    stretch = far / r;
  }
  double l = 0.0;
  for (int iter = 0; iter < 64; ++iter) {
    const double dyaw = kappa * l;
    double px = x, py = y, c2 = cs, s2 = sn;
    if (l > 0.0) {
      double bx, by;
      if (std::fabs(dyaw) < 1e-9) {
        bx = l;
        by = 0.0;
      } else {
        const double r = 1.0 / kappa;
        bx = r * std::sin(dyaw);
        by = r * (1.0 - std::cos(dyaw));
      }
      px = x + bx * cs - by * sn;
      py = y + bx * sn + by * cs;
      const double cd = std::cos(dyaw), sd = std::sin(dyaw);
      c2 = cs * cd - sn * sd;
      s2 = sn * cd + cs * sd;
    }
    double clear = 1e9;
    for (int k : lead) {
      const Circle& c = circ[static_cast<std::size_t>(k)];
      const double wx = px + c.x * c2 - c.y * s2;
      const double wy = py + c.x * s2 + c.y * c2;
      clear = std::min(clear, field.distance(wx, wy) - c.r);
    }
    if (clear < corridor_margin_m) return true;
    if (l >= max_m) return false;
    l = std::min(max_m, l + std::max((clear - corridor_margin_m - kGuardM) / stretch, kMinStepM));
  }
  return false;
}

double MppiSolver::evaluate(const SolveInput& in, const Ctx& ctx, const Control* u,
                            CostBreakdown* bd, Pose2* poses) const {
  const double dt = model_.dt();
  const DistanceField& field = *in.field;
  State s = in.x0;
  double cs = std::cos(s.yaw);
  double sn = std::sin(s.yaw);
  int hint = ctx.hint0;
  double j_clear = 0.0, j_bound = 0.0, j_lat = 0.0, j_du = 0.0, j_sr = 0.0;
  double j_gate = 0.0, j_trust = 0.0;
  int n_barrier = 0;  // gate barrier: forward steps with ttc_k under gate_barrier_ref_s
  // The meaning of every speed here is listed in dynamics_model.hpp (one meaning per quantity).
  // For a contract 1 bundle alpha is 1 and both distances below are the same number.
  double path_m = 0.0;  // GROUND distance travelled by the scored steps so far (obstacles, gate)
  double lap_path_m = 0.0;  // WHEEL distance of the same steps (the lap station counts this)
  // lap_station_mode kTrack: lap station = track progress at the last projection plus the wheel
  // distance since it (equal to lap_path_m until the first projection).
  double lap_track_base_m = 0.0;
  double lap_path_at_proj_m = 0.0;
  double alpha_step = 1.0;  // ground distance per wheel distance of the last step
  double s_end = ctx.s_start;
  double min_clear = 1e9;
  bool collided = false;
  int since_projection = 0;
  Pose2 last{s.x, s.y, s.yaw};  // pose at the last scored step: where the progress is measured
  Control prev = in.prev_cmd;
  if (poses != nullptr) poses[0] = last;
  for (int t = 0; t < horizon_; ++t) {
    const Control& ut = u[t];
    if (!collided) {
      const double dsp = ut.speed_cmd - prev.speed_cmd;
      const double dst = ut.steering_cmd - prev.steering_cmd;
      j_du += dsp * dsp;
      j_sr += dst * dst / dt;  // ((delta[t] - delta[t-1]) / dt)^2 * dt
    }
    prev = ut;
    const double v_before = s.v;
    // The gate's view of this command (gate_predictor.hpp): only a forward request is judged.
    if (ctx.use_gate && !collided && t < kGateCostSteps && ut.speed_cmd > 0.0) {
      const double v_k = t == 0 ? std::max(v_before, in.wheel_speed_mps) : v_before;
      // A car already inside the band (d_k <= 0) has a time to collision of 0, and the distance
      // term stops growing 0.5 m inside it: the cost stays finite for every input.
      const double d_k =
          std::max(in.gate->distance(ut.steering_cmd) - ctx.gate_travel_m - path_m, -0.5);
      const double ttc_k = d_k > 0.0 ? d_k / std::max(std::max(ut.speed_cmd, v_k), 1e-3) : 0.0;
      const double a = std::max(0.0, 1.0 - ttc_k / ctx.gate_ttc_ref_s);
      const double b = std::max(0.0, 1.0 - d_k / ctx.gate_clear_ref_m);
      j_gate += a * a + b * b;
      if (t < p_.gate_barrier_steps && p_.w_gate_barrier > 0.0) {
        if (p_.gate_barrier_predicted && t > 0) {
          const double v_judge = std::max(std::max(ut.speed_cmd, v_k), 1e-3);
          const double steer =
              clamp_double(ut.steering_cmd, -ctx.gate_max_steer_rad, ctx.gate_max_steer_rad);
          if (arc_blocked_within(field, s.x, s.y, cs, sn, steer, ctx.gate_barrier_ref_s * v_judge,
                                 ctx.gate_corridor_margin_m)) {
            ++n_barrier;
          }
        } else if (ttc_k < ctx.gate_barrier_ref_s) {
          ++n_barrier;
        }
      }
    }
    const bool moving = !collided;
    const double yaw_before = s.yaw;
    double yaw_rate = 0.0;
    s = model_.step_trig(s, ut, cs, sn, &yaw_rate, &alpha_step);
    const double v_ground_before = alpha_step * v_before;  // the speed the step moved the car by
    if (moving) {
      path_m += v_ground_before * dt;
      lap_path_m += v_before * dt;
    }
    rotate_cs(s.yaw, s.yaw - yaw_before, &cs, &sn);
    if (poses != nullptr) poses[t + 1] = Pose2{s.x, s.y, s.yaw};
    if (collided) {
      if (poses == nullptr) break;
      const double c = footprint_.clearance(field, s.x, s.y, cs, sn);
      min_clear = std::min(min_clear, c);
      continue;
    }
    const double clearance = footprint_.clearance(field, s.x, s.y, cs, sn);
    min_clear = std::min(min_clear, clearance);
    last = Pose2{s.x, s.y, s.yaw};
    ++since_projection;
    // The track is projected on every second step (and on the last), the boundary term of a
    // projected step covers the steps since the previous projection.
    const bool project = ctx.use_track && ((t & 1) == 1 || t == horizon_ - 1);
    Projection pr;
    if (project) {
      pr = in.track->project(s.x, s.y, &hint);
      s_end = pr.s;
      if (ctx.lap_track_station) {
        lap_track_base_m = s_end - ctx.s_start;
        lap_path_at_proj_m = lap_path_m;
      }
    }
    if (clearance < p_.d_hard_m) {
      collided = true;  // progress is frozen at this step, the rest of the rollout is not scored
      if (poses == nullptr) break;
      continue;
    }
    const double d_soft = ctx.d_soft_base_m + p_.t_headway_s * (alpha_step * s.v);
    if (clearance < d_soft) {
      const double e = d_soft - clearance;
      j_clear += e * e * dt;
    }
    if (ctx.use_lap) {
      const double lap_step_m =
          ctx.lap_track_station ? lap_track_base_m + (lap_path_m - lap_path_at_proj_m) : lap_path_m;
      const double over = s.v - in.lap->v_bound_at(ctx.lap_s_now + lap_step_m);
      if (over > 0.0) j_trust += over * over * dt;
    }
    if (project) {
      const double side = pr.d >= 0.0 ? pr.half_left : pr.half_right;
      const double excess = std::fabs(pr.d) - (side - half_width_m_ - p_.m_bound_m);
      if (excess > 0.0) j_bound += excess * excess * dt * since_projection;
      since_projection = 0;
    }
    const double lat = std::fabs(v_ground_before * yaw_rate);
    if (lat > p_.a_lat_max_mps2) {
      const double e = lat - p_.a_lat_max_mps2;
      j_lat += e * e * dt;
    }
  }
  const double c = ctx.c;
  const double progress_track = ctx.use_track ? s_end - ctx.s_start : 0.0;
  double phi_end = 0.0;
  double progress_free = 0.0;
  if (ctx.use_free) {
    phi_end = in.freespace->phi(last.x + wheelbase_m_ * std::cos(last.yaw),
                                last.y + wheelbase_m_ * std::sin(last.yaw));
    progress_free = ctx.phi_start - phi_end;
  }
  const double progress = c * progress_track + (1.0 - c) * progress_free;
  CostBreakdown local;
  CostBreakdown& o = bd != nullptr ? *bd : local;
  o.progress = -p_.w_progress * progress;
  o.gate = p_.w_gate * j_gate;
  if (n_barrier > 0 && p_.w_gate_barrier > 0.0) o.gate += p_.w_gate_barrier * n_barrier;
  o.lap_trust = 0.0;
  o.lap_terminal = 0.0;
  if (ctx.use_lap) {
    o.lap_trust = p_.w_trust * j_trust;
    if (p_.lap_reward_mode == MppiParams::LapRewardMode::kReplace) {
      // The cost-to-go replaces the progress term: seconds of the best lap gained, in metres at
      // the cap in force.
      const double lap_end_m =
          ctx.lap_track_station ? lap_track_base_m + (lap_path_m - lap_path_at_proj_m) : lap_path_m;
      const double q_end = in.lap->q_at(ctx.lap_s_now + lap_end_m);
      o.lap_terminal = -p_.w_progress * std::max(0.0, in.v_cap_mps) * (ctx.lap_q_now - q_end);
      if (p_.lap_value_gain != 1.0) o.lap_terminal *= p_.lap_value_gain;
      o.progress = 0.0;
      if (p_.w_lap_end_speed > 0.0 && in.lap->has_v_lap) {
        const double over = s.v - in.lap->v_lap_at(ctx.lap_s_now + lap_end_m);
        if (over > 0.0) {
          o.lap_trust += p_.w_progress * std::max(0.0, in.v_cap_mps) * p_.w_lap_end_speed * over;
        }
      }
    }
  }
  o.collision = collided ? p_.c_collision : 0.0;
  o.clearance = p_.w_clear * j_clear;
  o.boundary = c * p_.w_bound * j_bound;
  o.lateral = p_.w_lat * j_lat;
  o.smoothness = p_.w_du * j_du;
  o.steer_rate = p_.w_steer_rate * j_sr;
  double terminal = 0.0;
  if (!collided) {
    const double sight = (ctx.use_track ? c * (in.track->s_valid_end() - s_end) : 0.0) +
                         (ctx.use_free ? (1.0 - c) * phi_end : 0.0);
    const double v_ground_end = alpha_step * s.v;  // the stopping distance is on the ground
    const double need = v_ground_end * v_ground_end / (2.0 * stop_decel_mps2_) - sight;
    if (need > 0.0) terminal = p_.w_term * need * need;
    if (ctx.use_curv) {
      // The speed the car may have at s_end and still slow to sqrt(a / kappa) at every visible
      // station ahead with the stop deceleration.
      double v2_allow = 1e12;
      for (int i = 0; i < ctx.curv_n; ++i) {
        const double ahead = ctx.curv_s[i] - s_end;
        if (ahead < 0.0) continue;
        v2_allow = std::min(v2_allow, ctx.curv_v2[i] + 2.0 * stop_decel_mps2_ * ahead);
      }
      const double excess = v_ground_end - std::sqrt(v2_allow);
      if (excess > 0.0) terminal += c * p_.w_curvature_bound * excess * excess;
    }
  }
  o.terminal = terminal;
  o.learned_terminal = 0.0;
  if (ctx.use_terminal && !collided) {
    o.learned_terminal = c * p_.w_progress * p_.w_learned_terminal * ctx.terminal.preview_m() *
                         ctx.terminal.lookup(s_end, alpha_step * s.v);
  }
  o.total = o.progress + o.collision + o.clearance + o.boundary + o.lateral + o.smoothness +
            o.steer_rate + o.terminal + o.gate + o.lap_trust + o.lap_terminal + o.learned_terminal;
  o.s_end_m = s_end;
  o.progress_m = progress;
  o.min_clearance_m = min_clear;
  o.v_end_mps = s.v;
  o.collided = collided;
  return o.total;
}

double MppiSolver::evaluate_sequence(const SolveInput& in, const Control* seq,
                                     CostBreakdown* out) const {
  return evaluate(in, make_ctx(in), seq, out, nullptr);
}

int MppiSolver::build_samples(const SolveInput& in, const Ctx& ctx, double v_cap) {
  const int T = horizon_;
  const int N = samples_;
  const double floor_mps = p_.speed_floor_mps;
  auto snap = [&](double v) { return snap_speed(v, floor_mps, v_cap); };
  // 0: the nominal, 1: the nominal steering at speed 0.
  {
    Control* v0 = &v_[0];
    Control* v1 = &v_[static_cast<std::size_t>(T)];
    for (int t = 0; t < T; ++t) {
      v0[t] = Control{snap(u_[t].speed_cmd), u_[t].steering_cmd};
      v1[t] = Control{0.0, u_[t].steering_cmd};
    }
  }
  // 2 to 28: constant command arcs, 9 steering values from the lower to the upper limit, speed at
  // the floor, the cap and their mean.
  const double speeds[kArcSpeedValues] = {snap(floor_mps), snap(v_cap),
                                          snap(0.5 * (floor_mps + v_cap))};
  for (int a = 0; a < kArcSteeringValues * kArcSpeedValues; ++a) {
    const int is = a / kArcSpeedValues;
    const double steer =
        steer_min_ + (steer_max_ - steer_min_) * static_cast<double>(is) / (kArcSteeringValues - 1);
    Control* vk = &v_[static_cast<std::size_t>(2 + a) * T];
    const Control c{speeds[a % kArcSpeedValues], steer};
    for (int t = 0; t < T; ++t) vk[t] = c;
  }
  // PLAN_PNP2 P6 memory proposals: the stored lap's commands replayed from the car's station. The
  // station advances by the replayed speed, so each sample follows the stored lap's command at
  // the place the rollout would be (before clipping).
  const int mem = (p_.memory_samples > 0 && in.lap != nullptr && in.lap->active && in.lap->has_u)
                      ? std::min(p_.memory_samples, kMaxMemorySamples)
                      : 0;
  static constexpr double kMemoryScale[kMaxMemorySamples] = {1.0, 0.9, 1.1};
  const double dt = model_.dt();
  for (int m = 0; m < mem; ++m) {
    Control* vk = &v_[static_cast<std::size_t>(kStructuredSamples + m) * T];
    double s_m = ctx.lap_s_now;
    for (int t = 0; t < T; ++t) {
      const double v_lap = kMemoryScale[m] * in.lap->u_speed_at(s_m);
      vk[t].speed_cmd = snap(std::min(v_lap, in.lap->v_bound_at(s_m)));
      vk[t].steering_cmd = clamp_double(in.lap->u_steering_at(s_m), steer_min_, steer_max_);
      s_m += std::max(0.0, v_lap) * dt;
    }
  }
  // The rest: AR(1) noise around the nominal from the frozen table, the second half of the noise
  // samples being the negation of the first (antithetic).
  const double inno = std::sqrt(std::max(0.0, 1.0 - p_.beta * p_.beta));
  const int first_noise = kStructuredSamples + mem;
  const int M = N - first_noise;
  const int h = M / 2;
  for (int j = 0; j < M; ++j) {
    int set = j;
    double sign = 1.0;
    if (j >= h && j < 2 * h) {
      set = j - h;
      sign = -1.0;
    }
    const double* nz = &noise_[static_cast<std::size_t>(set) * T * 2];
    Control* vk = &v_[static_cast<std::size_t>(first_noise + j) * T];
    double e_s = 0.0, e_d = 0.0;
    for (int t = 0; t < T; ++t) {
      const double n1 = sign * nz[2 * t];
      const double n2 = sign * nz[2 * t + 1];
      if (t == 0) {
        e_s = n1;
        e_d = n2;
      } else {
        e_s = p_.beta * e_s + inno * n1;
        e_d = p_.beta * e_d + inno * n2;
      }
      vk[t].speed_cmd = snap(u_[t].speed_cmd + p_.sigma_speed_mps * e_s);
      vk[t].steering_cmd =
          clamp_double(u_[t].steering_cmd + p_.sigma_steering_rad * e_d, steer_min_, steer_max_);
    }
  }
  return mem;
}

SpeedLimiter MppiSolver::limiter_of(const SolveInput& in, const Ctx& ctx, const CostBreakdown& base,
                                    double plan_speed_mps, double v_cap) {
  if (!(plan_speed_mps >= std::max(p_.speed_floor_mps, 1e-3))) return SpeedLimiter::kNone;
  const int T = horizon_;
  for (int t = 0; t < T; ++t) {
    probe_[t] = Control{u_new_[t].speed_cmd + p_.limiter_probe_mps, u_new_[t].steering_cmd};
  }
  CostBreakdown pb;
  evaluate(in, ctx, probe_.data(), &pb, nullptr);
  const double d_clear = pb.clearance - base.clearance;
  const double d_term = pb.terminal - base.terminal;
  const double d_gate = pb.gate - base.gate;
  const double d_lap = pb.lap_trust - base.lap_trust;
  const double reward = -((pb.progress - base.progress) + (pb.lap_terminal - base.lap_terminal) +
                          (pb.learned_terminal - base.learned_terminal));
  const double d[4] = {d_clear, d_term, d_gate, d_lap};
  double positive = 0.0;
  int arg = -1;
  double arg_v = 0.0;
  for (int i = 0; i < 4; ++i) {
    if (!(d[i] > 0.0)) continue;  // also drops NaN
    positive += d[i];
    if (arg < 0 || d[i] > arg_v) {
      arg = i;
      arg_v = d[i];
    }
  }
  if (arg >= 0 && positive >= std::max(reward, 0.0)) {
    static constexpr SpeedLimiter kOf[4] = {SpeedLimiter::kClearance, SpeedLimiter::kTerminal,
                                            SpeedLimiter::kGate, SpeedLimiter::kLapBound};
    return kOf[arg];
  }
  return plan_speed_mps >= v_cap - p_.limiter_cap_band_mps ? SpeedLimiter::kCap
                                                           : SpeedLimiter::kSampleChoice;
}

bool MppiSolver::try_creep(const SolveInput& in, const Ctx& ctx, double v_cap, CostBreakdown* pbd) {
  const int T = horizon_;
  const int N = samples_;
  const double v_creep = snap_speed(p_.speed_floor_mps, p_.speed_floor_mps, v_cap);
  if (!(v_creep > 0.0)) return false;
  // The creep_candidates cheapest collision free moving samples, cheapest first (insertion into a
  // short sorted list; index order breaks ties, so the choice is the same for any thread count).
  const int want = std::min(std::max(p_.creep_candidates, 1), kMaxCreepCandidates);
  int idx[kMaxCreepCandidates];
  int n = 0;
  for (int k = 0; k < N; ++k) {
    if (hit_[k] || !cls_[k]) continue;
    if (n == want && !(cost_[k] < cost_[idx[n - 1]])) continue;
    int pos = n < want ? n++ : n - 1;
    while (pos > 0 && cost_[k] < cost_[idx[pos - 1]]) {
      idx[pos] = idx[pos - 1];
      --pos;
    }
    idx[pos] = k;
  }
  // The re-timing: the floor over the plan window (so the plan moves), then the sample's own
  // speed capped at the floor. A clean moving sample may slow or stop late in the horizon; holding
  // the floor to the end would run it on past where it stops and into a wall it never reaches.
  const int win =
      std::min(T, std::max(1, static_cast<int>(std::lround(p_.plan_window_s / model_.dt()))));
  auto retime = [&](const Control* vk, Control* out) {
    for (int t = 0; t < T; ++t) {
      const double v = t < win ? v_creep : std::min(vk[t].speed_cmd, v_creep);
      out[t] = Control{v, vk[t].steering_cmd};
    }
  };
  // A creep the safety gate would brake (or hold latched) is no way forward: with a gate table the
  // command sent now must keep the predicted in-path distance at or over min_forward_clearance_m
  // and its time to collision over ttc_warning_s (the latch's release line), judged at the larger
  // of the creep speed and the wheel speed (gate_predictor.hpp). The gate itself is unchanged.
  const bool gate_ok =
      in.gate != nullptr && in.gate->valid() && gate_limits_are_usable(in.gate->limits());
  const double v_judge = std::max(v_creep, std::max(0.0, in.wheel_speed_mps));
  auto gate_passes = [&](double steering) {
    if (!gate_ok) return true;
    const GateLimits& lim = in.gate->limits();
    const double d = in.gate->distance(steering) - ctx.gate_travel_m;
    return d >= lim.min_forward_clearance_m && d / v_judge > lim.ttc_warning_s;
  };
  double j_best = 1e300;
  int chosen = -1;
  CostBreakdown bd;
  for (int i = 0; i < n; ++i) {
    const Control* vk = &v_[static_cast<std::size_t>(idx[i]) * T];
    if (!gate_passes(vk[0].steering_cmd)) continue;
    retime(vk, creep_.data());
    const double j = evaluate(in, ctx, creep_.data(), &bd, nullptr);
    if (!std::isfinite(j) || bd.collided || !(bd.min_clearance_m >= p_.creep_min_clearance_m) ||
        !(bd.progress_m >= p_.creep_min_progress_m)) {
      continue;
    }
    if (j < j_best) {
      j_best = j;
      chosen = idx[i];
    }
  }
  if (chosen < 0) return false;
  retime(&v_[static_cast<std::size_t>(chosen) * T], u_new_.data());
  evaluate(in, ctx, u_new_.data(), pbd, plan_.data());
  return true;
}

SolveOutput MppiSolver::solve(const SolveInput& in) {
  const int T = horizon_;
  const int N = samples_;
  const double v_cap = std::max(0.0, in.v_cap_mps);
  const Ctx ctx = make_ctx(in);
  if (first_) {
    for (auto& c : u_) c = Control{clamp_double(in.x0.v, 0.0, v_cap), 0.0};
    first_ = false;
  }
  for (auto& c : u_) {
    c.speed_cmd = clamp_double(c.speed_cmd, 0.0, v_cap);
    c.steering_cmd = clamp_double(c.steering_cmd, steer_min_, steer_max_);
  }
  const int mem = build_samples(in, ctx, v_cap);

  // The rollouts: each sample's cost and collision flag, from the inputs and the samples only
  // (evaluate() is const), so they can be split across the pool's threads (PLAN_PNP2 P3).
  auto rollouts = [&](int k0, int k1) {
    for (int k = k0; k < k1; ++k) {
      const Control* vk = &v_[static_cast<std::size_t>(k) * T];
      CostBreakdown bd;
      double j = evaluate(in, ctx, vk, &bd, nullptr);
      if (!std::isfinite(j)) {
        j = 1e9 + p_.c_collision;
        bd.collided = true;
      }
      cost_[k] = j;
      hit_[k] = bd.collided ? 1 : 0;
      clear_[k] = bd.min_clearance_m;
    }
  };
  if (pool_)
    pool_->run(N, rollouts);
  else
    rollouts(0, N);
  // Reductions in index order, whatever the thread count.
  double j_min = 1e300;
  int best = 0;
  int hits = 0;
  int clean = 0;
  for (int k = 0; k < N; ++k) {
    const double j = cost_[k];
    hits += hit_[k];
    if (!hit_[k]) scratch_[clean++] = j;
    if (j < j_min) {
      j_min = j;
      best = k;
    }
  }
  SolveOutput out;
  out.learned_terminal = ctx.use_terminal;
  out.samples = N;
  out.memory_samples = mem;
  out.best_is_memory = best >= kStructuredSamples && best < kStructuredSamples + mem;
  out.best_cost = j_min;
  out.collision_fraction = static_cast<double>(hits) / N;
  out.all_collide = hits == N;
  // The weighted mean rollout, for the plan topic and the status numbers (and, since brief 42,
  // the check of the final sequence).
  CostBreakdown pbd;
  if (out.all_collide) {
    const Control* vb = &v_[static_cast<std::size_t>(best) * T];
    for (int t = 0; t < T; ++t) u_new_[t] = Control{0.0, vb[t].steering_cmd};
    out.final_sequence = FinalSequence::kAllCollide;
  } else {
    // The samples fall in two classes: those that move (mean speed command over the first
    // plan_window_s at or above the floor) and those that stand. A weighted mean across the two
    // is neither (a car commanded half a floor speed does not move), so the mean is taken inside
    // the class of the best sample: the plan either moves or it does not.
    const int win =
        std::min(T, std::max(1, static_cast<int>(std::lround(p_.plan_window_s / model_.dt()))));
    const double thr = std::max(p_.speed_floor_mps, 1e-3);
    for (int k = 0; k < N; ++k) {
      const Control* vk = &v_[static_cast<std::size_t>(k) * T];
      double sum = 0.0;
      for (int t = 0; t < win; ++t) sum += vk[t].speed_cmd;
      cls_[k] = sum / win >= thr ? 1 : 0;
    }
    // Standing still is the default: the plan moves only when the best moving sample beats the best
    // standing one by move_margin, so a car at the edge of what it can do does not flicker
    // between creeping and stopping.
    double best_move = 1e300, best_still = 1e300;
    for (int k = 0; k < N; ++k) {
      if (hit_[k]) continue;
      double& b = cls_[k] ? best_move : best_still;
      b = std::min(b, cost_[k]);
      ++(cls_[k] ? out.clean_move : out.clean_still);
    }
    if (out.clean_move > 0) out.best_move_cost = best_move;
    if (out.clean_still > 0) out.best_still_cost = best_still;
    const unsigned char best_class = best_move + p_.move_margin < best_still ? 1 : 0;
    // soft_room_fraction: the room a clean moving sample kept, for the next solve's margin.
    double room = -1.0;
    for (int k = 0; k < N; ++k) {
      if (!hit_[k] && cls_[k] && std::isfinite(clear_[k])) room = std::max(room, clear_[k]);
    }
    out.room_m = room >= 0.0 ? room : std::numeric_limits<double>::quiet_NaN();
    int in_class = 0;
    double j_min_c = 1e300;
    int best_clean = -1;  // the cheapest collision free sample of the chosen class
    for (int k = 0; k < N; ++k) {
      if (hit_[k] || cls_[k] != best_class) continue;
      scratch_[in_class++] = cost_[k];
      if (cost_[k] < j_min_c) {
        j_min_c = cost_[k];
        best_clean = k;
      }
    }
    // Robust temperature: the spread of the class sets the scale, lambda is a fraction of
    // (median - minimum) with a floor so a flat cost field does not give an arbitrary weighting.
    std::nth_element(scratch_.begin(), scratch_.begin() + in_class / 2,
                     scratch_.begin() + in_class);
    const double j_med = scratch_[static_cast<std::size_t>(in_class / 2)];
    const double scale = p_.lambda * std::max(j_med - j_min_c, p_.cost_scale_floor);
    for (auto& c : u_new_) c = Control{};
    double wsum = 0.0;
    for (int k = 0; k < N; ++k) {
      if (hit_[k] || cls_[k] != best_class) continue;
      const double w = std::exp(-(cost_[k] - j_min_c) / scale);
      wsum += w;
      const Control* vk = &v_[static_cast<std::size_t>(k) * T];
      for (int t = 0; t < T; ++t) {
        u_new_[t].speed_cmd += w * vk[t].speed_cmd;
        u_new_[t].steering_cmd += w * vk[t].steering_cmd;
      }
    }
    for (auto& c : u_new_) {
      c.speed_cmd /= wsum;
      c.steering_cmd /= wsum;
    }
    smooth_steering_3tap(u_new_.data(), T);
    // The mean is not a sample: two clean families on either side of an obstacle average into a
    // sequence through it. It is evaluated like every sample, and a collision or a non finite cost
    // replaces it by the best clean sample of its class, which was evaluated and is feasible.
    const double jf = evaluate(in, ctx, u_new_.data(), &pbd, plan_.data());
    const bool unchecked_bad = pbd.collided || !std::isfinite(jf);
    out.unchecked_final_collided = unchecked_bad && best_clean >= 0;
    if (out.unchecked_final_collided && p_.check_final_sequence) {
      const Control* vb = &v_[static_cast<std::size_t>(best_clean) * T];
      for (int t = 0; t < T; ++t) u_new_[t] = vb[t];
      out.final_sequence = FinalSequence::kFallback;
      evaluate(in, ctx, u_new_.data(), &pbd, plan_.data());
    }
    if (best_class == 0 && out.clean_move > 0 && p_.creep_on_tie) {
      if (try_creep(in, ctx, v_cap, &pbd)) {
        out.creep = true;
        out.final_sequence = FinalSequence::kCreep;
      }
    }
  }
  if (out.all_collide) evaluate(in, ctx, u_new_.data(), &pbd, plan_.data());
  out.cmd = u_new_[0];
  if (ctx.use_gate) {
    out.cmd_would_trip = would_trip_exact(*in.gate, out.cmd.steering_cmd, out.cmd.speed_cmd,
                                          in.wheel_speed_mps, in.gate->limits());
  }
  {
    const int n =
        std::min(T, std::max(1, static_cast<int>(std::lround(p_.plan_window_s / model_.dt()))));
    double sum = 0.0;
    for (int t = 0; t < n; ++t) sum += u_new_[t].speed_cmd;
    out.plan_speed_mps = sum / n;
    // A creep plan is the floor on every step; the mean of n equal values can round under it.
    if (out.creep) out.plan_speed_mps = std::max(out.plan_speed_mps, p_.speed_floor_mps);
  }
  out.plan_progress_m = pbd.progress_m;
  out.plan_min_clearance_m = pbd.min_clearance_m;
  out.final_cost = pbd;
  out.speed_limiter = limiter_of(in, ctx, pbd, out.plan_speed_mps, v_cap);
  out.soft_base_used_m = ctx.d_soft_base_m;
  room_m_ = out.room_m;
  // Warm start: advance the sequence by tick_s / dt of a model step with linear interpolation,
  // the last value held.
  const double f = clamp_double(p_.tick_s / model_.dt(), 0.0, 1.0);
  for (int t = 0; t + 1 < T; ++t) {
    u_[t].speed_cmd = (1.0 - f) * u_new_[t].speed_cmd + f * u_new_[t + 1].speed_cmd;
    u_[t].steering_cmd = (1.0 - f) * u_new_[t].steering_cmd + f * u_new_[t + 1].steering_cmd;
  }
  u_[T - 1] = u_new_[T - 1];
  return out;
}

}  // namespace racer_planner
