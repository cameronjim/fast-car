// The per tick pipeline of the planner without any ROS, in two pieces that the node runs on two
// threads and that tick() runs one after the other:
//
//   solve(in)    staleness gate, ego motion bookkeeping, delay roll-forward, the MPPI solve, the
//                state machine. Makes a plan snapshot (the filtered nominal control sequence, the
//                time it was made for, the cap and the status numbers). Slow, can be late.
//   publish(pin) the 50 Hz output: takes the latest snapshot, indexes the control sequence by the
//                time since it was made, shapes the command (state table, speed floor snap,
//                steering low-pass, slew limit by the measured elapsed time) and does the model
//                side bookkeeping in publish order. A few hundred microseconds, never waits for a
//                solve.
//
// mppi_planner_node is plumbing around this class (solve on one timer, publish on another, in
// their own callback groups); the closed loop tests and planner_replay_cli call tick(). Nothing
// here is a safety function: safety_node gates /drive_raw.
//
// Threads: solve() from one thread, publish() from another, the accessors marked solve thread
// only from the solve thread. The two share a plan snapshot and the published state under one
// mutex that is held only to copy fixed size data (never across a solve, never allocating).
#ifndef RACER_PLANNER_PLANNER_HPP_
#define RACER_PLANNER_PLANNER_HPP_

#include <array>
#include <atomic>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <vector>

#include "racer_planner/distance_field.hpp"
#include "racer_planner/dynamics_model.hpp"
#include "racer_planner/ego_motion.hpp"
#include "racer_planner/freespace_field.hpp"
#include "racer_planner/gate_predictor.hpp"
#include "racer_planner/lap_profile.hpp"
#include "racer_planner/last_layer_adaptation.hpp"
#include "racer_planner/local_track.hpp"
#include "racer_planner/mppi.hpp"
#include "racer_planner/planner_logic.hpp"
#include "racer_planner/recovery.hpp"
#include "racer_planner/speed_adaptation.hpp"
#include "racer_planner/track_consistency.hpp"
#include "racer_planner/vehicle_geometry.hpp"

namespace racer_planner {

constexpr int kMaxPlanSteps = 128;  // horizon_steps upper bound (the node allows 100)

struct PlannerConfig {
  LogicParams logic;
  MppiParams mppi;
  SampleBudgetParams budget;
  RecoveryParams recovery;
  DrivabilityParams drivability;
  TrackConsistencyParams consistency;  // the one-frame track bridge (track_consistency.hpp)
  SpeedAdaptationParams adaptation;    // online speed correction (speed_adaptation.hpp), off
  // Between-lap last-layer adaptation (last_layer_adaptation.hpp, PLAN_PNP2 P7), off. Needs a
  // contract 1 bundle with a residual: without one it stays disabled (the node refuses first).
  LastLayerParams last_layer;
  int max_samples = 768;  // solver capacity, also the budget's upper bound
  double tick_s = 0.02;
};

struct TickInput {
  double now_s = 0.0;
  bool has_odom = false;
  double odom_stamp_s = 0.0;
  double wheel_speed_mps = 0.0;
  bool has_scan = false;
  double scan_stamp_s = 0.0;
  const DistanceField* field = nullptr;       // built from the scan stamped scan_stamp_s
  const FreespaceField* freespace = nullptr;  // built from the same scan, null or invalid: none
  const LocalTrackData* track = nullptr;      // latest track, null when none yet
  bool has_guidance = false;
  double guidance_stamp_s = 0.0;
  double guidance_v_cap_mps = 0.0;
  bool guidance_profile_bad = false;  // see LogicInputs
  // The gated /drive as seen by the node, read only. A stale or missing one never counts as the
  // gate refusing.
  bool has_gated = false;
  double gated_stamp_s = 0.0;
  double gated_speed_mps = 0.0;
  // The in-path distances of the scan stamped scan_stamp_s as the safety gate judges them
  // (gate_predictor.hpp), null or not valid(): no gate aware cost.
  const GateTable* gate = nullptr;
  // The lap profile (lap_profile.hpp), null or not active: no profile.
  const LapProfile* lap = nullptr;
  // PLAN_PNP2 P9 learned terminal value (null: none; costed only with w_learned_terminal > 0).
  const TerminalValueModel* terminal = nullptr;
  double gated_steering_rad = 0.0;  // where STARTING slews the steering from
  // Message counter and receipt time of the gated /drive (brief 42). The counter changes with every
  // gated message; with it constant (0, the default) no gated command is ever matched to a
  // published one and the actuator estimate follows the published commands, as it did before.
  std::uint64_t gated_seq = 0;
  double gated_receipt_s = 0.0;
};

// What the publish side needs from outside.
struct PublishInput {
  double now_s = 0.0;
  bool has_gated = false;  // the gated /drive has been seen at least once
  double gated_stamp_s = 0.0;
  double gated_steering_rad = 0.0;
  double gated_speed_mps = 0.0;
  std::uint64_t gated_seq = 0;   // changes with every gated message, see TickInput
  double gated_receipt_s = 0.0;  // node clock time the latest gated message arrived
};

struct TickOutput {
  PlannerState state = PlannerState::Starting;
  Command cmd;
  double solve_time_s = 0.0;
  double est_speed_mps = 0.0;
  double est_steering_rad = 0.0;
  double v_cap_mps = 0.0;
  double best_cost = 0.0;
  double plan_progress_m = 0.0;
  double plan_min_clearance_m = 0.0;
  double collision_fraction = 0.0;
  double track_age_s = 0.0;  // of the newest track, whether or not it was used
  double scan_age_s = 0.0;
  int samples = 0;
  bool samples_halved = false;  // the budget halved the sample count after this tick's solve
  double track_confidence = 0.0;
  // The newest track was inconsistent with the last accepted one (track_consistency.hpp): this
  // solve used the accepted track instead, and the confidence was judged on it.
  bool track_bridged = false;
  bool has_freespace_goal = false;
  double freespace_goal_x_m = 0.0;  // base_link now, valid when has_freespace_goal
  double freespace_goal_y_m = 0.0;
  double freespace_reach_m = 0.0;
  BlockReason block_reason = BlockReason::None;
  int recovery_attempts = 0;
  // The tick after a stall: the speed ramp restarted from gap_restart_speed (the fresh gated speed,
  // or zero), not from the last published speed.
  bool gap_reset = false;
  // Timing of the publish side.
  bool bunched = false;     // arrived under half a tick after the last publish: republished it
  bool plan_stale = false;  // the snapshot was too old for a moving state: speed 0, FAULT
  double plan_age_s = 0.0;  // now minus the plan time of the snapshot used (0 when none)
  double elapsed_s = 0.0;   // the elapsed time the slew limits used
  StartMissing start_missing = StartMissing::None;  // while STARTING: the first missing condition
  bool start_timed_out = false;                     // STARTING for longer than start_timeout_s
  double starting_s = 0.0;                          // how long STARTING has lasted
  bool left_starting = false;                       // this publish ended STARTING
  bool drive_suppressed =
      false;  // STARTING before the gated /drive is known: publish no /drive_raw
  // Timing chain (brief 42): the plan this tick used and what the solver said about it.
  double plan_time_s = 0.0;  // node clock time of the solve the plan comes from (0 when none)
  bool has_final_sequence = false;  // a solver ran for this plan (the next fields are set)
  FinalSequence final_sequence = FinalSequence::kMean;
  bool unchecked_final_collided = false;            // M-C1, see SolveOutput
  std::array<double, kCostTermCount> cost_terms{};  // of the final sequence, kCostTermCount order
  SpeedLimiter speed_limiter = SpeedLimiter::kNone;
  // PLAN_PNP P3. slowing: Driving with a plan under the floor while the wheels still turn above it
  // (LogicParams::blocked_hold_s); the command ramps down at stop_ramp_mps2. The stand or move
  // diagnostics of the solve (SolveOutput), the speed floor in use and what binds the confidence.
  bool slowing = false;
  double best_move_cost = std::numeric_limits<double>::quiet_NaN();
  double best_still_cost = std::numeric_limits<double>::quiet_NaN();
  int clean_move = 0;
  int clean_still = 0;
  // PLAN_PNP2 P6 memory proposals (SolveOutput).
  int memory_samples = 0;
  bool best_is_memory = false;
  bool learned_terminal = false;  // PLAN_PNP2 P9: the learned terminal was costed this solve
  double speed_floor_mps = 0.0;
  ConfidenceBinding confidence_binding = ConfidenceBinding::kNoTrack;
};

struct SolveReport {
  bool bunched = false;  // arrived under half a tick after the last solve: nothing was solved
  PlannerState state = PlannerState::Starting;
  double solve_time_s = 0.0;
  bool solver_ran = false;
  bool samples_halved = false;
  int samples = 0;  // the count the budget set for the next solve (0 when no solve ran)
  bool track_bridged =
      false;  // this solve bridged a new, inconsistent track frame (see TickOutput)
};

// What publish() works from. Fixed size, copied under the mutex.
struct PlanSnapshot {
  bool valid = false;
  PlannerState state = PlannerState::Starting;  // the state the solve side decided
  bool internal_fault = false;                  // Fault from an exception: 0, 0
  bool use_sequence = false;                    // seq is the plan; otherwise hold is
  bool plan_moves = false;
  bool slowing = false;  // Driving with a plan under the floor: the speed ramps down (TickOutput)
  int n = 0;
  double dt_s = 0.05;
  double plan_time_s = 0.0;  // the time of the inputs the plan was made for
  Command hold;              // a constant command (recovery, or no plan)
  std::array<Control, kMaxPlanSteps> seq{};
  TickOutput status;  // the status numbers of the solve (the publish side fills the rest)
  // Facts for start_gate, from the solve side.
  bool scan_fresh = false;
  bool odom_fresh = false;
  bool track_ever = false;
  bool track_fresh = false;
  int solve_good_ticks = 0;
};

class Planner {
 public:
  Planner(const PlannerConfig& config, const DynamicsParams& dynamics,
          const VehicleGeometry& geometry);

  // Solve side. Never throws: an internal error makes a Fault snapshot.
  SolveReport solve(const TickInput& in);

  // Publish side. Never throws: an internal error gives Fault with speed 0 and steering 0.
  TickOutput publish(const PublishInput& in);

  // solve(in) then publish(in): what one tick of the old planner was, built from the same two
  // pieces the node runs on two timers.
  TickOutput tick(const TickInput& in);

  // Weighted mean plan of the last Driving solve, in the planning frame (the scan frame). Solve
  // thread only.
  const std::vector<Pose2>& plan_scan_frame() const { return solver_.plan(); }
  // Car pose now in the planning frame, valid after a solve that was not Fault, NoOdom or NoScan.
  // Solve thread only.
  const Pose2& ego_in_scan_frame() const { return ego_pose_; }
  bool plan_valid() const { return plan_valid_; }  // solve thread only
  int horizon_steps() const { return horizon_; }
  int delay_ticks() const { return delay_ticks_; }
  // The magnitude limit of a reverse command: max(recover_speed_mps, the speed floor).
  double reverse_speed_mps() const { return reverse_limit_mps_; }
  const PlannerConfig& config() const { return cfg_; }
  void set_v_max(double v_max_mps) { cfg_.logic.v_max_mps = v_max_mps; }
  // Timer callbacks (solve or publish) that arrived under half a tick after the previous one.
  // The model's actuator estimate (v from the model or the last wheel speed, delta from the
  // model) as the next solve will read it. For tests and diagnostics; takes the shared mutex.
  State actuator_estimate() {
    std::lock_guard<std::mutex> lock(mu_);
    return shared_.est;
  }
  // Publish side tick counts of the actuator estimate (brief 42): a tick whose ring entry was
  // corrected from the gated /drive (it differed from what was published), one whose gated command
  // equalled the published one, and one that used the published command because no gated message
  // matched it.
  std::uint32_t gated_corrected_ticks() const {
    return gated_corrected_.load(std::memory_order_relaxed);
  }
  std::uint32_t gated_equal_ticks() const { return gated_equal_.load(std::memory_order_relaxed); }
  std::uint32_t gated_fallback_ticks() const {
    return gated_fallback_.load(std::memory_order_relaxed);
  }
  std::uint32_t bunched_ticks() const { return bunched_ticks_.load(std::memory_order_relaxed); }
  // Online speed adaptation (speed_adaptation.hpp). The status is solve thread only; a reset may
  // be requested from any thread and takes effect at the next solve.
  SpeedAdaptationStatus adaptation_status() const { return adapt_.status(); }
  void request_adaptation_reset() {
    adapt_reset_.store(true, std::memory_order_relaxed);
    ll_reset_.store(true, std::memory_order_relaxed);
  }
  // Between-lap last-layer adaptation (last_layer_adaptation.hpp). A lap boundary may be reported
  // from any thread and is taken at the next solve (two before one solve: an unclean one wins).
  // The lap status is published by the solve; last_layer_laps() counts them (any thread) and
  // last_layer_status() copies the newest (any thread).
  void report_lap_boundary(std::uint32_t lap_index, bool clean);
  bool last_layer_enabled() const { return ll_ != nullptr && ll_->enabled(); }
  std::uint64_t last_layer_laps() const { return ll_laps_.load(std::memory_order_acquire); }
  LastLayerLapStatus last_layer_status(std::vector<double>* applied = nullptr) {
    std::lock_guard<std::mutex> lock(ll_mu_);
    if (applied != nullptr) *applied = ll_applied_pub_;
    return ll_status_pub_;
  }
  // Track frames bridged so far (track_consistency.hpp); any thread.
  std::uint32_t bridged_track_frames() const {
    return bridged_frames_.load(std::memory_order_relaxed);
  }

 private:
  // Published state shared with the solve side: what the commands in flight and the model say.
  struct Shared {
    std::array<Control, 32> ring{};  // commands published but not yet acting
    int ring_head = 0;
    State est;  // v from the wheel (solve side) or the model (publish side), delta from the model
    Command last_published;
    bool starting = true;
  };

  SolveReport solve_impl(const TickInput& in);
  SolveReport solve_fault(const TickInput& in);
  TickOutput publish_impl(const PublishInput& in);
  void advance_model(const Command& published, int steps, const Command& before);
  void adapt_speed(const TickInput& in, bool odom_fresh, double delta, const Control& acting);
  void adapt_last_layer(const TickInput& in, bool odom_fresh, double delta, const Control& acting);
  void apply_last_layer();
  void apply_gated(const PublishInput& in, double now);
  void store_snapshot(const PlanSnapshot& s);
  static bool is_moving_state(PlannerState s) {
    return s == PlannerState::Driving || s == PlannerState::Recovering;
  }

  PlannerConfig cfg_;
  VehicleGeometry geometry_;
  SlewLimits slew_;
  SlewLimits start_slew_;    // the STARTING pre-turn: same limits at start_steer_fraction
  DynamicsModel model_pub_;  // publish side (the model has scratch space: one instance per thread)
  double plan_dt_s_;
  double reverse_limit_mps_;

  // -- solve side only ----------------------------------------------------------------------
  DynamicsModel model_roll_;  // the delay roll-forward
  DynamicsModel model_ego_;   // ground motion of the dead reckoning (contract 2 only)
  EgoMotion ego_;
  MppiSolver solver_;
  SampleBudget budget_;
  DrivabilityMonitor drivability_;
  Recovery recovery_;
  bool recovery_was_active_ = false;
  TrackProjector projector_;
  TrackGate track_gate_;
  double confidence_ = 0.0;
  int horizon_;
  int delay_ticks_;
  double last_solve_s_ = 0.0;     // the last real solve
  double last_solve_cb_s_ = 0.0;  // the last solve callback of any kind (a bunched one counts)
  bool have_last_solve_ = false;
  PlannerState last_solve_state_ = PlannerState::Starting;
  int solve_good_ticks_ = 0;
  Pose2 ego_pose_;
  bool plan_valid_ = false;
  std::array<Control, kMaxPlanSteps> slow_seq_{};  // the slowing ramp checked for collision
  // Online speed adaptation: the estimator, the shadow models at the control tick (one with the
  // current correction, one without), and the open comparison window.
  SpeedAdaptation adapt_;
  DynamicsModel model_adapt_;
  DynamicsModel model_adapt_raw_;
  bool adapt_win_ = false;
  double adapt_t0_ = 0.0;
  double adapt_v0_ = 0.0;
  double adapt_last_t_ = 0.0;
  State adapt_shadow_;
  double adapt_sens_[2] = {0.0, 0.0};
  bool adapt_fwd_ = true;
  Control adapt_u_;
  // Between-lap last-layer adaptation: the estimator (null when off), the shadow model at the
  // control tick with the applied last layer, and the open comparison window.
  std::unique_ptr<LastLayerAdaptation> ll_;
  DynamicsModel model_ll_;
  bool ll_win_ = false;
  double ll_t0_ = 0.0;
  double ll_v0_ = 0.0;
  double ll_last_t_ = 0.0;
  State ll_shadow_;
  double ll_sens_[kLastLayerMaxRow] = {};
  bool ll_fwd_ = true;
  Control ll_u_;

  // -- publish side only --------------------------------------------------------------------
  Command last_published_;
  double steer_lp_ = 0.0;  // output low-pass state, valid while driving
  bool steer_lp_valid_ = false;
  double last_publish_s_ = 0.0;  // the last message of any kind (a republish counts)
  double last_real_s_ = 0.0;     // the last real publish (a plan snapshot through the shaping)
  bool have_last_publish_ = false;
  int publish_good_ticks_ = 0;
  bool starting_ = true;
  bool start_seeded_ = false;
  double starting_since_s_ = 0.0;
  bool have_starting_since_ = false;
  double last_nonzero_s_ = 0.0;
  TickOutput last_out_;
  // The last tick's ring entry, waiting for its gated value (publish side only).
  struct Pending {
    bool valid = false;
    int slot = 0;         // ring slot the entry was written to
    int steps_since = 0;  // model steps taken since (the slot is consumed after delay_ticks_)
    double publish_s = 0.0;
    Command published;
    State est_before;  // delay 0 only: the estimate before the step that used the command
  };
  Pending pending_;
  double pending_publish_s_ = 0.0;
  std::array<Command, 4> sent_hist_{};  // newest first, for matching a gated message to its tick
  int sent_hist_n_ = 0;
  std::uint64_t last_gated_seq_ = 0;
  std::atomic<std::uint32_t> gated_corrected_{0};
  std::atomic<std::uint32_t> gated_equal_{0};
  std::atomic<std::uint32_t> gated_fallback_{0};

  // -- shared, under mu_ --------------------------------------------------------------------
  std::mutex mu_;
  PlanSnapshot snapshot_;
  Shared shared_;

  std::atomic<std::uint32_t> bunched_ticks_{0};
  std::atomic<std::uint32_t> bridged_frames_{0};
  std::atomic<bool> adapt_reset_{false};
  std::atomic<bool> ll_reset_{false};
  // lap boundary waiting for the solve: 0 none, 1 clean, 2 unclean; and its lap index
  std::atomic<int> ll_lap_req_{0};
  std::atomic<std::uint32_t> ll_lap_index_{0};
  std::atomic<std::uint64_t> ll_laps_{0};
  std::mutex ll_mu_;
  LastLayerLapStatus ll_status_pub_;
  std::vector<double> ll_applied_pub_;
};

}  // namespace racer_planner

#endif  // RACER_PLANNER_PLANNER_HPP_
