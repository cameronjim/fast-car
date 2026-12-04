// The lap profile the planner consumes from lap-over-lap learning (racer_pnp_msgs/LapGuidance):
// per station speed bounds and time to finish, from the car's own clean laps. Nothing here is
// learned in the planner. The solver uses the profile as a trust region on speed along every
// rollout and as a terminal cost-to-go (Learning MPC in the style of Rosolia and Borrelli, reduced
// to station and speed).
//
// The producer sends stations s_m[0] = the car's station at header.stamp, then every 0.10 m for
// 6.0 m (61 stations). make_lap_profile validates one message against the rules below and copies
// it into a fixed capacity LapProfile, so the 50 Hz path never allocates.
#ifndef RACER_PLANNER_LAP_PROFILE_HPP_
#define RACER_PLANNER_LAP_PROFILE_HPP_

#include <cstddef>

namespace racer_planner {

constexpr std::size_t kLapProfileCapacity = 128;
constexpr std::size_t kLapProfileMinStations = 2;
// The station spacing the producer promises, and how far a step may be from it.
constexpr double kLapStationSpacingM = 0.10;
constexpr double kLapSpacingToleranceM = 1e-3;
// cost_to_go_s must be non-increasing within this (it is a time to finish).
constexpr double kLapCostToGoToleranceS = 1e-3;
// Age of the profile, now minus header.stamp, must be inside [0, kLapProfileMaxAgeS].
constexpr double kLapProfileMaxAgeS = 0.5;

struct LapProfile {
  bool active = false;
  double stamp_s = 0.0;                    // the time the station s0_m refers to
  double s0_m = 0.0;                       // station of the first entry
  double spacing_m = kLapStationSpacingM;  // measured: (s[n-1] - s[0]) / (n - 1)
  std::size_t n = 0;
  double v_bound[kLapProfileCapacity] = {};  // m/s, per station speed bound
  double q[kLapProfileCapacity] = {};        // s, per station time to finish
  // PLAN_PNP2 P6: per station, the fastest any lap behind q drove there (LapGuidance v_lap_mps);
  // has_v_lap false when the message carried none.
  bool has_v_lap = false;
  double v_lap[kLapProfileCapacity] = {};  // m/s
  // PLAN_PNP2 P6 memory proposals: per station, the commands of the fastest lap behind q
  // (LapGuidance u_speed_mps, u_steering_rad); has_u false when the message carried none.
  bool has_u = false;
  double u_speed[kLapProfileCapacity] = {};     // m/s
  double u_steering[kLapProfileCapacity] = {};  // rad

  // Linear interpolation at station s (metres). Before s0 the first value is used. Beyond the
  // last station v_bound holds its last value and q continues with its last slope. An inactive
  // profile gives a large bound and 0.
  double v_bound_at(double s_m) const;
  double q_at(double s_m) const;
  // As v_bound_at; +infinity when inactive or without v_lap.
  double v_lap_at(double s_m) const;
  // As v_bound_at (the last value beyond the last station); 0 when inactive or without u.
  double u_speed_at(double s_m) const;
  double u_steering_at(double s_m) const;
};

enum class LapProfileStatus {
  kNone,  // all three arrays empty: no guidance profile (D v0), not an error
  kOk,    // `out` holds an active profile
  kBad,  // refused: the planner falls back to v_no_guidance_mps (LogicInputs::guidance_profile_bad)
};

// Validation, in this order, kBad on the first failure:
//   1. the three lengths are equal (all empty is kNone, checked first);
//   2. the length is between 2 and 128 inclusive;
//   3. every value of s, v, q and both times is finite;
//   4. s increases by 0.10 per step, each step within 1e-3 of 0.10;
//   5. v >= 0 everywhere;
//   6. q is non-increasing: q[i+1] <= q[i] + 1e-3 everywhere;
//   7. the age now_s - stamp_s is in [0, 0.5] seconds, both ends inclusive.
// With v_lap (PLAN_PNP2 P6), also: its length is 0 (no v_lap, has_v_lap false) or that of s, and
// every value is finite and >= 0. The overload without it is n_vl = 0.
// out->active is false unless the result is kOk; out is not otherwise touched on kNone or kBad
// except for the active flag.
// The time make_lap_profile judges a profile's age at. On simulated time every node gets /clock on
// its own, so the lap node can stamp guidance one or a few sim steps ahead of the planner's clock
// (age -0.01 s in sim; on the car both read the one system clock and the age is never negative).
// With `sim_skew_tolerance_s` > 0 (the node allows it only with use_sim_time) a stamp at most that
// far ahead is judged at the stamp itself (age 0); otherwise, and always with 0, it is `now_s`, so
// rule 7 of make_lap_profile is unchanged.
double lap_profile_judge_time(double stamp_s, double now_s, double sim_skew_tolerance_s);

LapProfileStatus make_lap_profile(const float* s, const float* v, const float* q, std::size_t n_s,
                                  std::size_t n_v, std::size_t n_q, double stamp_s, double now_s,
                                  LapProfile* out);
LapProfileStatus make_lap_profile(const float* s, const float* v, const float* q, const float* vl,
                                  std::size_t n_s, std::size_t n_v, std::size_t n_q,
                                  std::size_t n_vl, double stamp_s, double now_s, LapProfile* out);

// PLAN_PNP2 P6 memory proposals: attach the command arrays to a profile make_lap_profile
// accepted. Both lengths 0: kOk, has_u false. Otherwise kBad unless `out` is active, both lengths
// equal out->n, every value is finite and every speed is >= 0; on kBad out->active is set false
// (the whole message is refused, as for any other bad array).
LapProfileStatus attach_lap_commands(const float* u_speed, const float* u_steering,
                                     std::size_t n_speed, std::size_t n_steering, LapProfile* out);

}  // namespace racer_planner

#endif  // RACER_PLANNER_LAP_PROFILE_HPP_
