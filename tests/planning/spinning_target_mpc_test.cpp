#include <Eigen/Geometry>
#include <fmt/core.h>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/spinning_target_generator.hpp"
#include "tasks/auto_aim/planner/tinympc/tiny_api.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"

namespace
{
using Clock = std::chrono::steady_clock;
using Pair = std::array<double, 2>;
using namespace std::chrono_literals;

constexpr double rad = CV_PI / 180.0;
constexpr double deg = 180.0 / CV_PI;
constexpr double missing = std::numeric_limits<double>::quiet_NaN();
constexpr int horizon = 100;
constexpr int command_index = horizon / 2;
constexpr int shoot_offset = 2;
constexpr double small_armor_half_width = 0.0675;   // 135 mm / 2
constexpr double small_armor_half_height = 0.0275;  // 55 mm / 2

const cv::Scalar ink(225, 228, 235), muted(145, 150, 165);
const cv::Scalar ref_color(20, 215, 250), cmd_color(225, 80, 225), rx_color(245, 210, 65);
const cv::Scalar fire_color(70, 220, 110), warn_color(70, 140, 245);

struct Params
{
  auto_aim::SpinningTargetParams target;
  double ramp = 0.8;
  double max_velocity = 720.0 * rad;
};

struct Motion
{
  Pair p{}, v{}, a{};
  bool valid = false;
};

Motion evaluate_reference(
  const Params & p, double t, const Pair & start, double fixed_fly_time = -1.0,
  auto_aim::SpinningTargetSample * target_out = nullptr)
{
  Motion out;
  const double eval_t = std::max(0.0, t);
  const auto ts = auto_aim::SpinningTargetGenerator::evaluate(p.target, eval_t, fixed_fly_time);
  if (target_out) *target_out = ts;
  if (!ts.valid) return out;

  if (t <= 0.0) {
    out.p = start;
    out.v = {0.0, 0.0};
    out.a = {0.0, 0.0};
    out.valid = true;
    return out;
  }

  out.p = {ts.yaw, ts.pitch};
  out.v = {ts.yaw_vel, ts.pitch_vel};
  out.a = {ts.yaw_acc, ts.pitch_acc};
  out.valid = true;

  if (t >= p.ramp) return out;

  const double u = t / p.ramp;
  const double gain = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
  const double velocity = 30.0 * u * u * (1.0 - u) * (1.0 - u) / p.ramp;
  const double acceleration =
    (60.0 * u - 180.0 * u * u + 120.0 * u * u * u) / (p.ramp * p.ramp);
  for (int axis = 0; axis < 2; ++axis) {
    const double delta = (axis == 0) ? tools::limit_rad(out.p[axis] - start[axis])
                                     : (out.p[axis] - start[axis]);
    out.a[axis] = gain * out.a[axis] + 2.0 * velocity * out.v[axis] + acceleration * delta;
    out.v[axis] = gain * out.v[axis] + velocity * delta;
    out.p[axis] = start[axis] + gain * delta;
  }
  return out;
}

struct SolverDeleter
{
  void operator()(TinySolver * p) const
  {
    if (!p) return;
    delete p->solution;
    delete p->settings;
    delete p->cache;
    delete p->work;
    delete p;
  }
};

struct AxisResult
{
  double p = missing, v = missing, a = missing;
  double shoot_ref_p = missing, shoot_sol_p = missing;
  int iterations = 0;
  bool converged = false, limited = false;
  double primal = missing, dual = missing;
};

// Reference-initialized middle-of-horizon TinyMPC planner (same convention as auto_aim::Planner).
class AxisMpc
{
public:
  AxisMpc(
    const YAML::Node & yaml, const std::string & axis, double dt, int iterations,
    double max_acc_override)
  : dt_(dt),
    max_acc_(max_acc_override > 0.0 ? max_acc_override : yaml["max_" + axis + "_acc"].as<double>())
  {
    const auto q = yaml["Q_" + axis].as<std::vector<double>>();
    const auto r = yaml["R_" + axis].as<std::vector<double>>();
    if (q.size() != 2 || r.size() != 1 || !std::isfinite(max_acc_) || max_acc_ <= 0.0 ||
        !std::isfinite(q[0]) || !std::isfinite(q[1]) || !std::isfinite(r[0]) ||
        q[0] <= 0.0 || q[1] < 0.0 || r[0] <= 0.0) {
      throw std::runtime_error("Invalid MPC weights / acceleration bounds: " + axis);
    }
    Eigen::Matrix2d A;
    A << 1.0, dt, 0.0, 1.0;
    Eigen::Vector2d B(0.0, dt), f(0.0, 0.0);
    Eigen::Matrix2d Q = Eigen::Vector2d(q[0], q[1]).asDiagonal();
    Eigen::Matrix<double, 1, 1> R;
    R << r[0];
    TinySolver * raw = nullptr;
    const int result = tiny_setup(&raw, A, B, f, Q, R, 1.0, 2, 1, horizon, 0);
    solver_.reset(raw);
    if (result != 0) throw std::runtime_error("TinyMPC setup failed: " + axis);
    solver_->settings->max_iter = iterations;
    solver_->settings->adaptive_rho = 0;
  }

  double max_acceleration() const { return max_acc_; }

  void reset()
  {
    auto & w = *solver_->work;
    w.x.setZero();
    w.u.setZero();
    w.q.setZero();
    w.r.setZero();
    w.v.setZero();
    w.vnew.setZero();
    w.z.setZero();
    w.znew.setZero();
    w.g.setZero();
    w.y.setZero();
  }

  AxisResult solve(
    const std::array<Motion, horizon> & horizon_ref, double max_velocity, int axis)
  {
    AxisResult out;
    auto & w = *solver_->work;
    double max_abs_pos = 0.0;
    for (int i = 0; i < horizon; ++i) {
      if (!horizon_ref[i].valid) return out;
      w.Xref.col(i) << horizon_ref[i].p[axis], horizon_ref[i].v[axis];
      max_abs_pos = std::max(max_abs_pos, std::abs(horizon_ref[i].p[axis]));
    }
    const double position_bound = max_abs_pos + 15.0 * rad;
    Eigen::MatrixXd lo(2, horizon), hi(2, horizon);
    lo.row(0).setConstant(-position_bound);
    hi.row(0).setConstant(position_bound);
    lo.row(1).setConstant(-max_velocity);
    hi.row(1).setConstant(max_velocity);
    tiny_set_bound_constraints(
      solver_.get(), lo, hi, Eigen::MatrixXd::Constant(1, horizon - 1, -max_acc_),
      Eigen::MatrixXd::Constant(1, horizon - 1, max_acc_));
    tiny_set_x0(solver_.get(), w.Xref.col(0));
    tiny_solve(solver_.get());

    const int shoot_idx = std::min(command_index + shoot_offset, horizon - 1);
    out.p = w.x(0, command_index);
    out.v = w.x(1, command_index);
    out.a = w.u(0, command_index);
    out.shoot_ref_p = w.Xref(0, shoot_idx);
    out.shoot_sol_p = w.x(0, shoot_idx);
    out.iterations = solver_->solution->iter;
    out.converged = solver_->solution->solved != 0;
    out.primal = std::max(w.primal_residual_state, w.primal_residual_input);
    out.dual = std::max(w.dual_residual_state, w.dual_residual_input);
    out.limited = std::abs(out.a) >= max_acc_ * 0.99 ||
                  std::abs(out.v) >= max_velocity * 0.99 ||
                  std::abs(out.p) >= position_bound * 0.99;

    out.p = std::clamp(out.p, -position_bound, position_bound);
    out.v = std::clamp(out.v, -max_velocity, max_velocity);
    out.a = std::clamp(out.a, -max_acc_, max_acc_);
    return out;
  }

private:
  double dt_, max_acc_;
  std::unique_ptr<TinySolver, SolverDeleter> solver_;
};

enum class State
{
  offline,
  waiting,
  preview,
  follow,
  paused,
  idle,
  stale_gui,
  invalid_mpc,
  pitch_limit,
  fault
};

const char * state_name(State state)
{
  switch (state) {
    case State::offline: return "OFFLINE PREVIEW: trajectory + MPC only";
    case State::waiting: return "WAIT: no fresh gimbal feedback";
    case State::preview: return "RX ONLY: trajectory + MPC preview";
    case State::follow: return "TX FOLLOW: tracking spinning target";
    case State::paused: return "PAUSED: control released";
    case State::idle: return "TX STOP: board is not AUTO_AIM";
    case State::stale_gui: return "TX STOP: GUI heartbeat stale";
    case State::invalid_mpc: return "TX STOP: invalid MPC / ballistic solution";
    case State::pitch_limit: return "TX STOP: pitch outside Euler range";
    default: return "FAULT: see terminal log";
  }
}

struct Sample
{
  double t = 0.0, phase = 0.0;
  Motion ref;
  Motion cmd{{missing, missing}, {missing, missing}, {missing, missing}, false};
  Motion rx{{missing, missing}, {missing, missing}, {missing, missing}, false};
  std::array<double, 4> raw_q{missing, missing, missing, missing};
  std::array<AxisResult, 2> solver;
  auto_aim::SpinningTargetSample target;
  double solve_ms = 0.0, loop_ms = 0.0, jitter_ms = 0.0, age_ms = missing;
  double loop_hz = 0.0, rx_hz = 0.0, tx_hz = 0.0;
  double mpc_aim_err = missing;
  uint64_t generation = 0, overruns = 0;
  int mode = -1;
  bool feedback_valid = false, acceleration_valid = false, plan_valid = false;
  bool control = false, fire_ready = false, fire_tx = false, rx_on_armor = false;
  State state = State::waiting;
};

struct UiInput
{
  Params params;
  bool paused = false;
  bool enable_fire = false;
  uint64_t revision = 0, recenter = 0, clear = 0;
  Clock::time_point heartbeat = Clock::now();
};

struct Snapshot
{
  Sample latest;
  std::vector<Sample> history;
  double center_yaw = 0.0;
  Pair max_acc{};
  Params params;
  double fire_thresh = 0.0035;
  bool centered = false;
  bool offline = false;
  bool enable_fire = false;
};

class SpinningWorker
{
public:
  SpinningWorker(
    const std::string & config_path, const std::string & port_override, const YAML::Node & yaml,
    Params params, double rate, int iterations, double max_yaw_acc_override,
    double max_pitch_acc_override, double fire_thresh, bool enable_control, bool enable_fire,
    bool offline, bool enable_plot)
  : yaw_(yaml, "yaw", 1.0 / rate, iterations, max_yaw_acc_override),
    pitch_(yaml, "pitch", 1.0 / rate, iterations, max_pitch_acc_override),
    dt_(1.0 / rate),
    fire_thresh_(fire_thresh),
    enable_control_(enable_control && !offline),
    offline_(offline)
  {
    if (!offline_) {
      gimbal_ = std::make_unique<io::Gimbal>(config_path, port_override);
    }
    if (enable_plot) {
      plotter_ = std::make_unique<tools::Plotter>();
    }
    input_.params = params;
    input_.enable_fire = enable_fire;
    published_.params = params;
    published_.max_acc = {yaw_.max_acceleration(), pitch_.max_acceleration()};
    published_.fire_thresh = fire_thresh_;
    published_.offline = offline_;
    published_.enable_fire = enable_fire;
    thread_ = std::thread([this] { run(); });
  }

  ~SpinningWorker() { stop(); }

  void stop()
  {
    quit_ = true;
    if (thread_.joinable()) thread_.join();
  }

  void update(const UiInput & input)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    input_ = input;
  }

  Snapshot snapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Snapshot out = published_;
    out.history.assign(history_.begin(), history_.end());
    return out;
  }

private:
  void run()
  {
    try {
      loop();
    } catch (const std::exception & e) {
      tools::logger()->error("[SpinningMPC] 控制循环退出：{}", e.what());
      std::lock_guard<std::mutex> lock(mutex_);
      published_.latest.state = State::fault;
      published_.latest.control = false;
      published_.latest.fire_tx = false;
    }
    if (enable_control_ && gimbal_) gimbal_->send(false, false, 0, 0, 0, 0, 0, 0);
  }

  void loop()
  {
    const auto origin = Clock::now();
    auto next = origin, previous_tick = origin, phase_origin = origin, rate_origin = origin;
    std::optional<io::GimbalFeedback> previous_rx;
    Pair filtered_acc{missing, missing}, start{0.0, 0.0};
    double center_yaw = 0.0;
    uint64_t generation = 0, revision = 0, recenter = 0, clear = 0, overruns = 0;
    uint64_t rx_count = 0, tx_count = 0, loop_count = 0;
    bool centered = offline_, was_fresh = false, was_paused = false, was_auto = false;
    double paused_phase = 0.0, rx_hz = 0.0, tx_hz = 0.0, loop_hz = 0.0;
    State previous_state = State::fault;
    const auto period =
      std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(dt_));

    while (!quit_) {
      const auto tick = Clock::now();
      UiInput input;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        input = input_;
      }

      std::optional<io::GimbalFeedback> feedback;
      if (gimbal_) feedback = gimbal_->feedback();

      const bool fresh = !offline_ && feedback && tick - feedback->received <= 100ms &&
                         std::isfinite(feedback->state.yaw) &&
                         std::isfinite(feedback->state.pitch) &&
                         std::isfinite(feedback->state.yaw_vel) &&
                         std::isfinite(feedback->state.pitch_vel);
      const bool auto_mode = fresh && feedback->mode == io::GimbalMode::AUTO_AIM;
      const bool generation_changed = fresh && generation != feedback->generation;
      const bool center_changed =
        !offline_ && fresh &&
        (!centered || generation_changed || !was_fresh || recenter != input.recenter ||
         (enable_control_ && auto_mode && !was_auto));
      const bool params_changed = revision != input.revision;
      const bool offline_recenter = offline_ && recenter != input.recenter;
      const bool restart =
        (offline_ && (params_changed || offline_recenter || (was_paused && !input.paused))) ||
        (fresh && (center_changed || params_changed || (was_paused && !input.paused)));

      if (center_changed) {
        center_yaw = feedback->state.yaw;
        centered = true;
        filtered_acc = {missing, missing};
        previous_rx.reset();
      }
      if (restart) {
        if (fresh) {
          start = {
            tools::limit_rad(feedback->state.yaw - center_yaw),
            static_cast<double>(feedback->state.pitch)};
        } else {
          start = {0.0, 0.0};
        }
        phase_origin = tick;
        paused_phase = 0.0;
        yaw_.reset();
        pitch_.reset();
      }
      if (input.paused && !was_paused) {
        paused_phase = std::chrono::duration<double>(tick - phase_origin).count();
      }
      if (center_changed || params_changed || offline_recenter || clear != input.clear) {
        std::lock_guard<std::mutex> lock(mutex_);
        history_.clear();
      }
      revision = input.revision;
      recenter = input.recenter;
      clear = input.clear;
      if (fresh) generation = feedback->generation;

      Sample sample;
      sample.t = std::chrono::duration<double>(tick - origin).count();
      sample.phase =
        input.paused ? paused_phase : std::chrono::duration<double>(tick - phase_origin).count();
      sample.loop_ms = std::chrono::duration<double, std::milli>(tick - previous_tick).count();
      sample.jitter_ms = sample.loop_ms - dt_ * 1000.0;
      previous_tick = tick;
      sample.feedback_valid = fresh;

      if (feedback) {
        sample.mode = static_cast<int>(feedback->mode);
        sample.age_ms =
          std::chrono::duration<double, std::milli>(tick - feedback->received).count();
        sample.generation = feedback->generation;
        sample.raw_q = {feedback->q.w(), feedback->q.x(), feedback->q.y(), feedback->q.z()};
      }
      if (fresh) {
        sample.rx.p = {
          tools::limit_rad(feedback->state.yaw - center_yaw),
          static_cast<double>(feedback->state.pitch)};
        sample.rx.v = {feedback->state.yaw_vel, feedback->state.pitch_vel};
        sample.rx.valid = true;
        if (!previous_rx || previous_rx->received != feedback->received) {
          ++rx_count;
          if (previous_rx && previous_rx->generation == feedback->generation) {
            const double elapsed =
              std::chrono::duration<double>(feedback->received - previous_rx->received).count();
            if (elapsed > 0.001 && elapsed <= 0.1) {
              const Pair prev_v{previous_rx->state.yaw_vel, previous_rx->state.pitch_vel};
              const double alpha = elapsed / (0.03 + elapsed);
              for (int axis = 0; axis < 2; ++axis) {
                const double deriv = (sample.rx.v[axis] - prev_v[axis]) / elapsed;
                filtered_acc[axis] = std::isfinite(filtered_acc[axis])
                                       ? filtered_acc[axis] + alpha * (deriv - filtered_acc[axis])
                                       : deriv;
              }
            } else {
              filtered_acc = {missing, missing};
            }
          }
          previous_rx = feedback;
        }
        sample.rx.a = filtered_acc;
        sample.acceleration_valid =
          std::isfinite(filtered_acc[0]) && std::isfinite(filtered_acc[1]);
      }

      // Always compute target kinematics snapshot so bird's-eye preview stays live even while waiting
      sample.ref = evaluate_reference(input.params, sample.phase, start, -1.0, &sample.target);
      if (input.paused && sample.ref.valid) sample.ref.v = sample.ref.a = Pair{0.0, 0.0};

      if ((offline_ || fresh) && centered && !input.paused && sample.ref.valid) {
        const auto solve_start = Clock::now();
        std::array<Motion, horizon> horizon_ref;
        const double fixed_ft = sample.target.fly_time;
        bool horizon_ok = true;
        for (int i = 0; i < horizon; ++i) {
          const double ti = sample.phase + (i - command_index) * dt_;
          horizon_ref[i] = evaluate_reference(input.params, ti, start, fixed_ft);
          if (!horizon_ref[i].valid) {
            horizon_ok = false;
            break;
          }
        }
        if (horizon_ok) {
          sample.solver[0] = yaw_.solve(horizon_ref, input.params.max_velocity, 0);
          sample.solver[1] = pitch_.solve(horizon_ref, input.params.max_velocity, 1);
          sample.solve_ms =
            std::chrono::duration<double, std::milli>(Clock::now() - solve_start).count();
          sample.plan_valid = true;
          for (int axis = 0; axis < 2; ++axis) {
            const auto & res = sample.solver[axis];
            sample.cmd.p[axis] = res.p;
            sample.cmd.v[axis] = res.v;
            sample.cmd.a[axis] = res.a;
            sample.plan_valid = sample.plan_valid && std::isfinite(res.p) &&
                                std::isfinite(res.v) && std::isfinite(res.a);
          }
          sample.cmd.valid = sample.plan_valid;
          if (sample.plan_valid) {
            const double dy =
              tools::limit_rad(sample.solver[0].shoot_ref_p - sample.solver[0].shoot_sol_p);
            const double dp = sample.solver[1].shoot_ref_p - sample.solver[1].shoot_sol_p;
            sample.mpc_aim_err = std::hypot(dy, dp);
            sample.fire_ready =
              (sample.phase >= input.params.ramp) && (sample.mpc_aim_err < fire_thresh_);
          }
        }
      }

      if (fresh && sample.ref.valid && sample.target.valid && sample.target.active_dist_xy > 0.1) {
        const double half_yaw = std::atan2(
          small_armor_half_width * std::max(0.15, std::cos(sample.target.active_facing_angle)),
          sample.target.active_dist_xy);
        const double half_pitch =
          std::atan2(small_armor_half_height, sample.target.active_dist_xy);
        const double rx_dy = std::abs(tools::limit_rad(sample.ref.p[0] - sample.rx.p[0]));
        const double rx_dp = std::abs(sample.ref.p[1] - sample.rx.p[1]);
        sample.rx_on_armor =
          (sample.phase >= input.params.ramp) && (rx_dy <= half_yaw) && (rx_dp <= half_pitch);
      }

      bool ui_current = true;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        ui_current = !input_.paused && input_.revision == revision && input_.recenter == recenter &&
                     Clock::now() - input_.heartbeat <= 1000ms;
      }

      if (offline_) {
        if (input.paused) sample.state = State::paused;
        else if (!sample.plan_valid) sample.state = State::invalid_mpc;
        else sample.state = State::offline;
      } else {
        const auto latest = gimbal_->feedback();
        const bool link_current = fresh && latest && latest->generation == generation &&
                                  Clock::now() - latest->received <= 100ms;
        if (!link_current) sample.state = State::waiting;
        else if (input.paused) sample.state = State::paused;
        else if (!enable_control_) sample.state = State::preview;
        else if (!ui_current) sample.state = State::stale_gui;
        else if (!auto_mode || latest->mode != io::GimbalMode::AUTO_AIM) sample.state = State::idle;
        else if (!sample.plan_valid) sample.state = State::invalid_mpc;
        else if (std::abs(sample.cmd.p[1]) >= 89.0 * rad) sample.state = State::pitch_limit;
        else sample.state = State::follow;
      }

      sample.control = sample.state == State::follow && !quit_;
      sample.fire_tx = sample.control && input.enable_fire && sample.fire_ready;
      if (enable_control_ && gimbal_) {
        if (sample.control) {
          gimbal_->send(
            true, sample.fire_tx,
            static_cast<float>(tools::limit_rad(center_yaw + sample.cmd.p[0])),
            static_cast<float>(sample.cmd.v[0]), static_cast<float>(sample.cmd.a[0]),
            static_cast<float>(sample.cmd.p[1]), static_cast<float>(sample.cmd.v[1]),
            static_cast<float>(sample.cmd.a[1]));
        } else {
          gimbal_->send(false, false, 0, 0, 0, 0, 0, 0);
        }
        ++tx_count;
      }

      if (plotter_) {
        nlohmann::json j;
        j["t"] = sample.t;
        j["ref_yaw_deg"] = sample.ref.valid ? sample.ref.p[0] * deg : 0.0;
        j["ref_pitch_deg"] = sample.ref.valid ? sample.ref.p[1] * deg : 0.0;
        j["mpc_yaw_deg"] = sample.plan_valid ? sample.cmd.p[0] * deg : 0.0;
        j["mpc_pitch_deg"] = sample.plan_valid ? sample.cmd.p[1] * deg : 0.0;
        j["mpc_yaw_vel_dps"] = sample.plan_valid ? sample.cmd.v[0] * deg : 0.0;
        j["mpc_pitch_vel_dps"] = sample.plan_valid ? sample.cmd.v[1] * deg : 0.0;
        j["rx_yaw_deg"] = sample.feedback_valid ? sample.rx.p[0] * deg : 0.0;
        j["rx_pitch_deg"] = sample.feedback_valid ? sample.rx.p[1] * deg : 0.0;
        j["armor_id"] = sample.target.active_armor_id;
        j["fire_ready"] = sample.fire_ready ? 1 : 0;
        j["fire_tx"] = sample.fire_tx ? 1 : 0;
        j["rx_on_armor"] = sample.rx_on_armor ? 1 : 0;
        plotter_->plot(j);
      }

      ++loop_count;
      const double rate_elapsed = std::chrono::duration<double>(tick - rate_origin).count();
      if (rate_elapsed >= 0.5) {
        rx_hz = rx_count / rate_elapsed;
        tx_hz = tx_count / rate_elapsed;
        loop_hz = loop_count / rate_elapsed;
        rx_count = tx_count = loop_count = 0;
        rate_origin = tick;
      }
      sample.rx_hz = rx_hz;
      sample.tx_hz = tx_hz;
      sample.loop_hz = loop_hz;

      next += period;
      if (Clock::now() > next) {
        ++overruns;
        next = Clock::now() + period;
      }
      sample.overruns = overruns;

      if (sample.state != previous_state) {
        tools::logger()->info("[SpinningMPC] {}", state_name(sample.state));
        previous_state = sample.state;
      }

      {
        std::lock_guard<std::mutex> lock(mutex_);
        history_.push_back(sample);
        while (!history_.empty() && sample.t - history_.front().t > 30.0) history_.pop_front();
        published_.latest = sample;
        published_.params = input.params;
        published_.center_yaw = center_yaw;
        published_.centered = centered;
        published_.enable_fire = input.enable_fire;
      }

      was_fresh = fresh;
      was_auto = auto_mode;
      was_paused = input.paused;
      std::this_thread::sleep_until(next);
    }
  }

  std::unique_ptr<io::Gimbal> gimbal_;
  std::unique_ptr<tools::Plotter> plotter_;
  AxisMpc yaw_, pitch_;
  double dt_, fire_thresh_;
  bool enable_control_, offline_;
  std::mutex mutex_;
  UiInput input_;
  Snapshot published_;
  std::deque<Sample> history_;
  std::atomic<bool> quit_ = false;
  std::thread thread_;
};

void label(
  cv::Mat & image, const std::string & value, int x, int y, const cv::Scalar & color = ink,
  double scale = 0.46)
{
  cv::putText(image, value, {x, y}, cv::FONT_HERSHEY_SIMPLEX, scale, color, 1, cv::LINE_AA);
}

struct Slider
{
  std::string title;
  cv::Rect bar;
  int value, low, high;
  double divisor;
  std::string unit;
};

enum Action
{
  none,
  apply,
  pause,
  recenter,
  clear_stats,
  save_csv,
  save_png,
  reverse_spin,
  toggle_armor_num,
  toggle_ballistic,
  toggle_fire,
  quit
};

struct Button
{
  cv::Rect bounds;
  std::string title;
  Action action;
};

struct Controls
{
  std::vector<Slider> sliders;
  std::vector<Button> buttons;
  cv::Point mouse{-1, -1};
  int dragging = -1;
  Action pending = none;
  bool reverse = false;
  int armor_num = 4;
  bool use_ballistic = true;
  bool enable_fire = false;
  double ramp = 0.8;
  double max_velocity = 720.0 * rad;
  double spin_var_freq = 0.5;
  double radial_amp = 0.0;
  double move_freq = 0.35;
  double phase0 = 0.0;

  Controls(const Params & p, double history, bool fire_enabled)
  {
    const auto & t = p.target;
    reverse = t.reverse;
    armor_num = auto_aim::SpinningTargetGenerator::sanitize_armor_num(t.armor_num);
    use_ballistic = t.use_ballistic;
    enable_fire = fire_enabled;
    ramp = p.ramp;
    max_velocity = p.max_velocity;
    spin_var_freq = t.spin_var_freq;
    radial_amp = t.radial_amp;
    move_freq = t.move_freq;
    phase0 = t.phase0;

    const int x = 1356, w = 452, y0 = 92, dy = 27;
    sliders = {
      {"Distance (m)", {x, y0 + 0 * dy, w, 8}, cvRound(t.distance * 10), 10, 100, 10.0, "m"},
      {"Spin omega (rad/s)", {x, y0 + 1 * dy, w, 8}, cvRound(std::abs(t.spin_omega) * 10), 0, 150, 10.0, "r/s"},
      {"Var-spin amp (rad/s)", {x, y0 + 2 * dy, w, 8}, cvRound(t.spin_var_amp * 10), 0, 100, 10.0, "r/s"},
      {"Radius r1 (mm)", {x, y0 + 3 * dy, w, 8}, cvRound(t.radius1 * 1000), 80, 500, 1.0, "mm"},
      {"Radius r2 (mm)", {x, y0 + 4 * dy, w, 8}, cvRound(t.radius2 * 1000), 80, 500, 1.0, "mm"},
      {"Armor dz = z2-z1 (mm)", {x, y0 + 5 * dy, w, 8}, cvRound(t.dz * 1000), -300, 300, 1.0, "mm"},
      {"Target Z height (m)", {x, y0 + 6 * dy, w, 8}, cvRound(t.z_offset * 20), -30, 30, 20.0, "m"},
      {"Lateral sway (m)", {x, y0 + 7 * dy, w, 8}, cvRound(t.sway_amp * 20), 0, 50, 20.0, "m"},
      {"Bullet speed (m/s)", {x, y0 + 8 * dy, w, 8}, cvRound(t.bullet_speed * 2), 20, 60, 2.0, "m/s"},
      {"Visible history (s)", {x, y0 + 9 * dy, w, 8}, cvRound(history * 10), 10, 200, 10.0, "s"}};

    buttons = {
      {{1350, 362, 150, 26}, "Apply [Enter]", apply},
      {{1510, 362, 150, 26}, "Pause [Space]", pause},
      {{1670, 362, 150, 26}, "Recenter [C]", recenter},
      {{1350, 394, 150, 26}, "Clear [R]", clear_stats},
      {{1510, 394, 150, 26}, "CSV[S] / PNG[P]", save_csv},
      {{1670, 394, 150, 26}, "RevSpin [D]", reverse_spin},
      {{1350, 426, 150, 26}, "3/4 Armor [N]", toggle_armor_num},
      {{1510, 426, 150, 26}, "Ballistic [B]", toggle_ballistic},
      {{1670, 426, 150, 26}, "Fire TX [F]", toggle_fire}};
  }

  Params params() const
  {
    Params p;
    p.target.distance = sliders[0].value / sliders[0].divisor;
    p.target.spin_omega = sliders[1].value / sliders[1].divisor;
    p.target.spin_var_amp = sliders[2].value / sliders[2].divisor;
    p.target.spin_var_freq = spin_var_freq;
    p.target.radius1 = sliders[3].value / 1000.0;
    p.target.radius2 = sliders[4].value / 1000.0;
    p.target.dz = sliders[5].value / 1000.0;
    p.target.z_offset = sliders[6].value / sliders[6].divisor;
    p.target.sway_amp = sliders[7].value / sliders[7].divisor;
    p.target.radial_amp = radial_amp;
    p.target.move_freq = move_freq;
    p.target.bullet_speed = sliders[8].value / sliders[8].divisor;
    p.target.phase0 = phase0;
    p.target.armor_num = armor_num;
    p.target.use_ballistic = use_ballistic;
    p.target.reverse = reverse;
    p.ramp = ramp;
    p.max_velocity = max_velocity;
    return p;
  }

  double history() const { return sliders[9].value / sliders[9].divisor; }

  static void mouse_callback(int event, int x, int y, int, void * context)
  {
    auto & ui = *static_cast<Controls *>(context);
    ui.mouse = {x, y};
    if (event == cv::EVENT_LBUTTONDOWN) {
      for (std::size_t i = 0; i < ui.sliders.size(); ++i) {
        const auto & bar = ui.sliders[i].bar;
        if (cv::Rect(bar.x - 8, bar.y - 14, bar.width + 16, 26).contains(ui.mouse)) {
          ui.dragging = static_cast<int>(i);
          break;
        }
      }
      for (const auto & button : ui.buttons) {
        if (button.bounds.contains(ui.mouse)) ui.pending = button.action;
      }
    }
    if (ui.dragging >= 0 && (event == cv::EVENT_MOUSEMOVE || event == cv::EVENT_LBUTTONDOWN)) {
      auto & slider = ui.sliders[ui.dragging];
      const double fraction =
        std::clamp((x - slider.bar.x) / static_cast<double>(slider.bar.width), 0.0, 1.0);
      slider.value = slider.low + cvRound(fraction * (slider.high - slider.low));
    }
    if (event == cv::EVENT_LBUTTONUP) ui.dragging = -1;
  }

  void draw(cv::Mat & image) const
  {
    label(image, "SPINNING TARGET SETTINGS - Enter applies", 1350, 68, ref_color, 0.49);
    for (const auto & slider : sliders) {
      label(image, slider.title, slider.bar.x, slider.bar.y - 5, ink, 0.40);
      const std::string val_str = (slider.divisor <= 1.0)
                                    ? fmt::format("{:d} {}", slider.value, slider.unit)
                                    : fmt::format("{:.2f} {}", slider.value / slider.divisor, slider.unit);
      label(image, val_str, slider.bar.x + 340, slider.bar.y - 5, ref_color, 0.40);
      cv::rectangle(image, slider.bar, cv::Scalar(58, 62, 74), cv::FILLED);
      const int cx = slider.bar.x +
                     cvRound((slider.value - slider.low) * slider.bar.width /
                             static_cast<double>(slider.high - slider.low));
      cv::circle(image, {cx, slider.bar.y + 4}, 6, ref_color, cv::FILLED, cv::LINE_AA);
    }
    for (const auto & button : buttons) {
      cv::Scalar border(65, 68, 84);
      cv::Scalar text_c = ink;
      if (button.action == toggle_fire && enable_fire) {
        border = fire_color;
        text_c = fire_color;
      } else if (button.action == toggle_ballistic && use_ballistic) {
        border = ref_color;
      }
      cv::rectangle(image, button.bounds, border, 1);
      label(image, button.title, button.bounds.x + 7, button.bounds.y + 18, text_c, 0.39);
    }
  }
};

double series(const Sample & s, int axis, int metric, int curve)
{
  if (metric == 2) {
    if (curve == 0) {
      if (!s.feedback_valid || !s.ref.valid) return missing;
      const double diff =
        (axis == 0) ? tools::limit_rad(s.ref.p[0] - s.rx.p[0]) : (s.ref.p[1] - s.rx.p[1]);
      return diff * deg;
    }
    if (curve == 1) {
      if (!s.feedback_valid || !s.plan_valid) return missing;
      const double diff =
        (axis == 0) ? tools::limit_rad(s.cmd.p[0] - s.rx.p[0]) : (s.cmd.p[1] - s.rx.p[1]);
      return diff * deg;
    }
    if (!s.plan_valid || !s.ref.valid) return missing;
    const double diff =
      (axis == 0) ? tools::limit_rad(s.ref.p[0] - s.cmd.p[0]) : (s.ref.p[1] - s.cmd.p[1]);
    return diff * deg;
  }
  const Motion & m = (curve == 0) ? s.ref : ((curve == 1) ? s.cmd : s.rx);
  const bool valid = (curve == 0) ? s.ref.valid : ((curve == 1) ? s.plan_valid : s.feedback_valid);
  if (!valid || (curve == 2 && metric == 3 && !s.acceleration_valid)) return missing;
  return (metric == 0 ? m.p[axis] : (metric == 1 ? m.v[axis] : m.a[axis])) * deg;
}

void chart(
  cv::Mat & image, const cv::Rect & area, const Snapshot & snapshot, double window, int axis,
  int metric, const cv::Point & mouse)
{
  cv::rectangle(image, area, cv::Scalar(60, 63, 75));
  const std::array<std::string, 4> names = {
    axis == 0 ? "angle rel to center (deg)" : "world pitch (deg, neg = up)",
    "velocity (deg/s)",
    "error (deg): REF-RX / CMD-RX / REF-CMD",
    "acceleration (deg/s2); RX = d(v)/dt + LPF"};
  label(image, (axis == 0 ? "YAW " : "PITCH ") + names[metric], area.x + 10, area.y + 20, ink, 0.45);
  const cv::Rect plot(area.x + 62, area.y + 34, area.width - 76, area.height - 66);
  const double end = snapshot.latest.t;
  const double begin = std::max(0.0, end - window);
  const double span_t = std::max(window, end - begin);

  double low = missing, high = missing;
  for (const auto & s : snapshot.history) {
    if (s.t < begin) continue;
    for (int c = 0; c < 3; ++c) {
      const double value = series(s, axis, metric, c);
      if (!std::isfinite(value)) continue;
      if (!std::isfinite(low)) low = high = value;
      low = std::min(low, value);
      high = std::max(high, value);
    }
  }
  if (!std::isfinite(low)) {
    label(image, "Waiting for data", area.x + 100, area.y + 115, muted);
    return;
  }

  const double pad = std::max((high - low) * 0.10, metric == 3 ? 25.0 : (metric == 1 ? 2.0 : 0.2));
  low -= pad;
  high += pad;

  const auto point = [&](double t, double value) {
    return cv::Point(
      plot.x + cvRound((t - begin) / span_t * plot.width),
      plot.y + cvRound((high - value) / (high - low) * plot.height));
  };

  // Highlight fire-ready windows on angle & error charts
  if (metric == 0 || metric == 2) {
    bool in_band = false;
    int band_x0 = plot.x;
    for (const auto & s : snapshot.history) {
      if (s.t < begin) continue;
      const int x = plot.x + cvRound((s.t - begin) / span_t * plot.width);
      if (s.fire_ready && !in_band) {
        in_band = true;
        band_x0 = x;
      } else if (!s.fire_ready && in_band) {
        cv::rectangle(
          image, cv::Rect(band_x0, plot.y, std::max(1, x - band_x0), plot.height),
          cv::Scalar(24, 42, 30), cv::FILLED);
        in_band = false;
      }
    }
    if (in_band) {
      const int x_end = plot.x + cvRound((end - begin) / span_t * plot.width);
      cv::rectangle(
        image, cv::Rect(band_x0, plot.y, std::max(1, x_end - band_x0), plot.height),
        cv::Scalar(24, 42, 30), cv::FILLED);
    }
  }

  for (int i = 0; i <= 4; ++i) {
    const double value = low + (high - low) * i / 4.0;
    const auto p = point(begin, value);
    cv::line(image, p, {plot.x + plot.width, p.y}, {46, 49, 60});
    label(image, fmt::format("{:.1f}", value), area.x + 3, p.y + 4, muted, 0.35);
    const double time = begin + window * i / 4.0;
    const int x = plot.x + i * plot.width / 4;
    cv::line(image, {x, plot.y}, {x, plot.y + plot.height}, {38, 41, 52});
    label(image, fmt::format("{:.1f}", time), x - 12, area.y + area.height - 8, muted, 0.37);
  }

  const std::array<cv::Scalar, 3> colors{ref_color, cmd_color, rx_color};
  for (int c = 0; c < 3; ++c) {
    std::optional<cv::Point> previous;
    for (const auto & s : snapshot.history) {
      if (s.t < begin) continue;
      const double value = series(s, axis, metric, c);
      if (!std::isfinite(value)) {
        previous.reset();
        continue;
      }
      const auto p = point(s.t, value);
      if (previous) cv::line(image, *previous, p, colors[c], c == 1 ? 2 : 1, cv::LINE_AA);
      previous = p;
    }
  }

  if (plot.contains(mouse)) {
    const double wanted = begin + (mouse.x - plot.x) * span_t / plot.width;
    const auto it = std::lower_bound(
      snapshot.history.begin(), snapshot.history.end(), wanted,
      [](const Sample & s, double t) { return s.t < t; });
    if (it != snapshot.history.end()) {
      cv::line(image, {mouse.x, plot.y}, {mouse.x, plot.y + plot.height}, muted);
      label(
        image,
        fmt::format(
          "t {:.3f} [#{}]: {:+.2f} / {:+.2f} / {:+.2f}", it->t, it->target.active_armor_id,
          series(*it, axis, metric, 0), series(*it, axis, metric, 1), series(*it, axis, metric, 2)),
        area.x + 70, area.y + area.height - 8, ink, 0.39);
    }
  }
}

void draw_topdown_and_xy(cv::Mat & image, const Snapshot & snapshot, double window)
{
  // Left sub-panel: Zoomed Top-Down view of the spinning robot & aim rays
  const cv::Rect top_area(1350, 478, 232, 290);
  cv::rectangle(image, top_area, cv::Scalar(60, 63, 75));
  label(image, "Top-Down Robot (+X up)", top_area.x + 8, top_area.y + 18, ink, 0.42);

  const auto & s = snapshot.latest;
  if (s.target.valid) {
    const cv::Rect clip_box(top_area.x + 6, top_area.y + 26, top_area.width - 12, top_area.height - 54);
    const cv::Point c_px(clip_box.x + clip_box.width / 2, clip_box.y + clip_box.height / 2);
    const double max_r = std::max(snapshot.params.target.radius1, snapshot.params.target.radius2);
    const double scale = std::min(clip_box.width, clip_box.height) * 0.42 / std::max(0.25, max_r + 0.16);
    const Eigen::Vector3d rc = s.target.center;

    const auto world_to_px = [&](double wx, double wy) {
      return cv::Point(
        c_px.x - cvRound((wy - rc.y()) * scale),
        c_px.y - cvRound((wx - rc.x()) * scale));
    };

    // Draw reference radii circles
    cv::circle(image, c_px, cvRound(snapshot.params.target.radius1 * scale), cv::Scalar(48, 52, 65), 1, cv::LINE_AA);
    if (std::abs(snapshot.params.target.radius2 - snapshot.params.target.radius1) > 1e-3 &&
        snapshot.params.target.armor_num == 4) {
      cv::circle(image, c_px, cvRound(snapshot.params.target.radius2 * scale), cv::Scalar(42, 46, 58), 1, cv::LINE_AA);
    }

    // Helper to draw an aim laser ray from gimbal (0,0) clipped to the zoomed robot box
    const auto draw_ray = [&](double yaw_rel, const cv::Scalar & color, int thickness) {
      if (!std::isfinite(yaw_rel)) return;
      const double d = std::hypot(rc.x(), rc.y());
      const double s0 = std::max(0.0, d - 1.2);
      const double s1 = d + 0.8;
      cv::Point p0 = world_to_px(s0 * std::cos(yaw_rel), s0 * std::sin(yaw_rel));
      cv::Point p1 = world_to_px(s1 * std::cos(yaw_rel), s1 * std::sin(yaw_rel));
      if (cv::clipLine(clip_box, p0, p1)) {
        cv::line(image, p0, p1, color, thickness, cv::LINE_AA);
      }
    };

    if (s.ref.valid) draw_ray(s.ref.p[0], ref_color, 1);
    if (s.plan_valid) draw_ray(s.cmd.p[0], cmd_color, 2);
    if (s.feedback_valid) draw_ray(s.rx.p[0], rx_color, 2);

    // Draw chassis spokes and armor plates
    for (const auto & armor : s.target.armors) {
      const bool active = armor.id == s.target.active_armor_id;
      const cv::Point a_px = world_to_px(armor.xyz.x(), armor.xyz.y());
      cv::line(image, c_px, a_px, active ? ref_color : cv::Scalar(75, 80, 95), 1, cv::LINE_AA);

      // Armor plate bar perpendicular to radial vector (-cos(angle), -sin(angle))
      const double tx = -std::sin(armor.angle) * small_armor_half_width;
      const double ty = std::cos(armor.angle) * small_armor_half_width;
      const cv::Point b0 = world_to_px(armor.xyz.x() - tx, armor.xyz.y() - ty);
      const cv::Point b1 = world_to_px(armor.xyz.x() + tx, armor.xyz.y() + ty);
      const cv::Scalar plate_col = active ? (s.fire_ready ? fire_color : ref_color) : cv::Scalar(125, 132, 150);
      cv::line(image, b0, b1, plate_col, active ? 5 : 3, cv::LINE_AA);
      label(image, fmt::format("{}", armor.id), a_px.x + 5, a_px.y - 4, plate_col, 0.38);
    }
    cv::circle(image, c_px, 3, ink, cv::FILLED, cv::LINE_AA);

    const std::string badge =
      s.fire_ready ? (s.rx_on_armor ? "FIRE WIN | RX HIT" : "FIRE WINDOW") : "ARMOR SWITCHING";
    const cv::Scalar badge_col = s.fire_ready ? fire_color : muted;
    label(image, badge, top_area.x + 8, top_area.y + top_area.height - 8, badge_col, 0.40);
  } else {
    label(image, "Invalid target", top_area.x + 48, top_area.y + 150, warn_color, 0.45);
  }

  // Right sub-panel: Yaw / Pitch trajectory plot
  const cv::Rect xy_area(1588, 478, 232, 290);
  cv::rectangle(image, xy_area, cv::Scalar(60, 63, 75));
  label(image, "Yaw / Pitch Path (deg)", xy_area.x + 8, xy_area.y + 18, ink, 0.42);

  double min_x = -2.0, max_x = 2.0, min_y = -2.0, max_y = 2.0;
  bool has_pts = false;
  for (const auto & item : snapshot.history) {
    if (snapshot.latest.t - item.t > window) continue;
    const auto expand = [&](const Motion & m) {
      if (!m.valid) return;
      const double vx = m.p[0] * deg;
      const double vy = m.p[1] * deg;
      if (!has_pts) {
        min_x = max_x = vx;
        min_y = max_y = vy;
        has_pts = true;
      } else {
        min_x = std::min(min_x, vx);
        max_x = std::max(max_x, vx);
        min_y = std::min(min_y, vy);
        max_y = std::max(max_y, vy);
      }
    };
    expand(item.ref);
    if (item.plan_valid) expand(item.cmd);
    if (item.feedback_valid) expand(item.rx);
  }

  const double cx_deg = 0.5 * (min_x + max_x);
  const double cy_deg = 0.5 * (min_y + max_y);
  const double half_span_x = std::max(1.5, 0.5 * (max_x - min_x) * 1.25);
  const double half_span_y = std::max(1.0, 0.5 * (max_y - min_y) * 1.25);
  const cv::Point origin(xy_area.x + xy_area.width / 2, xy_area.y + 148);
  const double scale_x = (xy_area.width - 36) / (2.0 * half_span_x);
  const double scale_y = (xy_area.height - 68) / (2.0 * half_span_y);
  const double scale = std::min(scale_x, scale_y);

  const auto to_xy = [&](const Pair & p) {
    return origin + cv::Point(
                      cvRound((p[0] * deg - cx_deg) * scale),
                      cvRound((p[1] * deg - cy_deg) * scale));
  };

  cv::line(image, {xy_area.x + 12, origin.y}, {xy_area.x + xy_area.width - 12, origin.y}, {50, 53, 66});
  cv::line(image, {origin.x, xy_area.y + 30}, {origin.x, xy_area.y + xy_area.height - 26}, {50, 53, 66});

  const std::array<cv::Scalar, 3> cols{ref_color, cmd_color, rx_color};
  for (int c = 0; c < 3; ++c) {
    std::optional<cv::Point> prev;
    for (const auto & item : snapshot.history) {
      if (snapshot.latest.t - item.t > window) continue;
      const bool ok = (c == 0) ? item.ref.valid : ((c == 1) ? item.plan_valid : item.feedback_valid);
      if (!ok) {
        prev.reset();
        continue;
      }
      const auto p = to_xy((c == 0) ? item.ref.p : ((c == 1) ? item.cmd.p : item.rx.p));
      if (prev) cv::line(image, *prev, p, cols[c], c == 0 ? 1 : 2, cv::LINE_AA);
      prev = p;
    }
    if (prev) cv::circle(image, *prev, 4, cols[c], cv::FILLED, cv::LINE_AA);
  }
  label(image, "+yaw ->  neg pitch = up", xy_area.x + 8, xy_area.y + xy_area.height - 8, muted, 0.37);
}

struct Statistics
{
  Pair rmse{}, fire_rmse{}, servo{};
  double fire_duty = missing, rx_hit_rate = missing;
  std::size_t count = 0, fire_count = 0, total_plan = 0;
};

Statistics statistics(const Snapshot & view, double window)
{
  Statistics r;
  std::size_t fire_plan_count = 0, rx_hit_count = 0;
  for (const auto & s : view.history) {
    if (view.latest.t - s.t > window) continue;
    if (s.plan_valid) {
      ++r.total_plan;
      if (s.fire_ready) ++fire_plan_count;
    }
    if (!s.feedback_valid || !s.plan_valid || !s.ref.valid) continue;
    ++r.count;
    for (int axis = 0; axis < 2; ++axis) {
      const double err =
        ((axis == 0) ? tools::limit_rad(s.ref.p[0] - s.rx.p[0]) : (s.ref.p[1] - s.rx.p[1])) * deg;
      const double serr =
        ((axis == 0) ? tools::limit_rad(s.cmd.p[0] - s.rx.p[0]) : (s.cmd.p[1] - s.rx.p[1])) * deg;
      r.rmse[axis] += err * err;
      r.servo[axis] += serr * serr;
      if (s.fire_ready) r.fire_rmse[axis] += err * err;
    }
    if (s.fire_ready) {
      ++r.fire_count;
      if (s.rx_on_armor) ++rx_hit_count;
    }
  }
  if (r.total_plan > 0) r.fire_duty = 100.0 * fire_plan_count / r.total_plan;
  if (r.fire_count > 0) r.rx_hit_rate = 100.0 * rx_hit_count / r.fire_count;
  for (int axis = 0; axis < 2; ++axis) {
    if (r.count == 0) {
      r.rmse[axis] = r.servo[axis] = missing;
    } else {
      r.rmse[axis] = std::sqrt(r.rmse[axis] / r.count);
      r.servo[axis] = std::sqrt(r.servo[axis] / r.count);
    }
    if (r.fire_count == 0) {
      r.fire_rmse[axis] = missing;
    } else {
      r.fire_rmse[axis] = std::sqrt(r.fire_rmse[axis] / r.fire_count);
    }
  }
  return r;
}

cv::Mat render(
  const Snapshot & view, const Controls & controls, bool enable_control, double requested_rate,
  const std::string & notice)
{
  cv::Mat image(1120, 1840, CV_8UC3, cv::Scalar(23, 25, 32));
  const auto & s = view.latest;
  const cv::Scalar header_col =
    s.fire_tx ? fire_color : (s.control ? cmd_color : ref_color);

  label(
    image,
    std::string("SPINNING TARGET MPC | ") + state_name(s.state) +
      " | [Space] pause | [F] fire TX | [q/Esc] exit",
    16, 28, header_col, 0.60);
  label(
    image,
    fmt::format(
      "Loop {:.1f}/{:.0f} Hz | RX {:.1f} Hz | TX {:.1f} Hz | MPC {:.2f} ms | jitter {:+.2f} ms | "
      "overruns {} | Armor #{} | FlyTime {:.0f} ms | FireWin {}",
      s.loop_hz, requested_rate, s.rx_hz, s.tx_hz, s.solve_ms, s.jitter_ms, s.overruns,
      s.target.active_armor_id, s.target.fly_time * 1000.0, s.fire_ready ? "ON" : "OFF"),
    16, 52, ink, 0.45);
  label(
    image,
    "YELLOW sawtooth ref | MAGENTA TinyMPC | CYAN gimbal RX | GREEN band = MPC fire window",
    16, 76, muted, 0.43);

  for (int metric = 0; metric < 4; ++metric) {
    for (int axis = 0; axis < 2; ++axis) {
      chart(
        image, {16 + axis * 660, 94 + metric * 245, 644, 230}, view, controls.history(), axis,
        metric, controls.mouse);
    }
  }

  controls.draw(image);
  const auto & tp = view.params.target;
  label(
    image,
    fmt::format(
      "Active: {}A d={:.1f}m w={:+.1f}+/-{:.1f} r={:.0f}/{:.0f} dz={:+.0f}mm {}",
      tp.armor_num, tp.distance, tp.reverse ? -tp.spin_omega : tp.spin_omega, tp.spin_var_amp,
      tp.radius1 * 1000.0, tp.radius2 * 1000.0, tp.dz * 1000.0, tp.use_ballistic ? "BALLIST" : "GEOM"),
    1350, 469, ref_color, 0.41);

  draw_topdown_and_xy(image, view, controls.history());

  const auto stats = statistics(view, controls.history());
  int y = 788;
  const auto row = [&](const std::string & value, const cv::Scalar & color = ink) {
    label(image, value, 1350, y, color, 0.41);
    y += 20;
  };

  row("Abs Yaw / World Pitch: REF / MPC / RX (deg)", muted);
  const double cyaw = view.centered ? view.center_yaw : missing;
  row(fmt::format(
    "Yaw   {:+.2f} / {:+.2f} / {:+.2f}",
    tools::limit_rad(cyaw + s.ref.p[0]) * deg, tools::limit_rad(cyaw + s.cmd.p[0]) * deg,
    tools::limit_rad(cyaw + s.rx.p[0]) * deg));
  row(fmt::format(
    "Pitch {:+.2f} / {:+.2f} / {:+.2f}", s.ref.p[1] * deg, s.cmd.p[1] * deg, s.rx.p[1] * deg));
  row(fmt::format("All REF-RX RMSE  Y/P {:.3f} / {:.3f} deg", stats.rmse[0], stats.rmse[1]), ref_color);
  row(fmt::format("FireWin RMSE     Y/P {:.3f} / {:.3f} deg", stats.fire_rmse[0], stats.fire_rmse[1]), fire_color);
  row(fmt::format("CMD-RX Servo RMSE Y/P {:.3f} / {:.3f} deg", stats.servo[0], stats.servo[1]), cmd_color);
  row(fmt::format(
    "FireWin duty {:.1f}% | RX on-armor {:.1f}% (n={})", stats.fire_duty, stats.rx_hit_rate,
    stats.fire_count), fire_color);
  row(fmt::format(
    "Armor #{} | face {:.1f} deg | dist {:.2f} m | w {:+.1f} r/s", s.target.active_armor_id,
    s.target.active_facing_angle * deg, s.target.active_dist_xy, s.target.omega));
  row(fmt::format(
    "MPC iter {}/{} | conv {}/{} | lim {}/{} | aMax {:.0f}/{:.0f}",
    s.solver[0].iterations, s.solver[1].iterations, s.solver[0].converged ? "Y" : "N",
    s.solver[1].converged ? "Y" : "N", s.solver[0].limited ? "Y" : "N",
    s.solver[1].limited ? "Y" : "N", view.max_acc[0], view.max_acc[1]));
  row(fmt::format(
    "Res pri {:.1e}/{:.1e} | dual {:.1e}/{:.1e} | err {:.2f} deg",
    s.solver[0].primal, s.solver[1].primal, s.solver[0].dual, s.solver[1].dual,
    s.mpc_aim_err * deg), muted);
  row(fmt::format(
    "RX age {:.1f} ms | mode {} | gen {} | v0 {:.1f} m/s", s.age_ms, s.mode, s.generation,
    tp.bullet_speed));

  const Eigen::Quaterniond q(s.raw_q[0], s.raw_q[1], s.raw_q[2], s.raw_q[3]);
  if (s.feedback_valid && q.coeffs().allFinite() && q.norm() > 1e-6) {
    const Eigen::Matrix3d rm = q.normalized().toRotationMatrix();
    row(fmt::format(
      "Raw q YPR {:+.2f} / {:+.2f} / {:+.2f} deg",
      std::atan2(rm(1, 0), rm(0, 0)) * deg, std::asin(std::clamp(-rm(2, 0), -1.0, 1.0)) * deg,
      std::atan2(rm(2, 1), rm(2, 2)) * deg), rx_color);
  } else {
    row(view.offline ? "Offline mode: pure trajectory + MPC" : "Raw quaternion: N/A (waiting RX)", muted);
  }

  row(
    fmt::format(
      "Mode: {} | Fire TX: {} | thresh {:.2f} deg",
      view.offline ? "OFFLINE" : (enable_control ? "FOLLOW" : "RX ONLY"),
      view.enable_fire ? "ARMED (in window)" : "OFF (safe)", view.fire_thresh * deg),
    view.enable_fire ? fire_color : cmd_color);
  row(fmt::format("Stats: {} RX samples / {:.1f} s window", stats.count, controls.history()), muted);

  label(
    image,
    notice.empty()
      ? "Drag sliders + Enter | Space pause | C recenter | D rev | N 3/4A | B ballistic | F fire TX | S CSV | P PNG"
      : notice,
    16, 1105, ink, 0.43);
  return image;
}

std::filesystem::path output_path(const std::filesystem::path & folder, const std::string & ext)
{
  std::filesystem::create_directories(folder);
  const auto stamp = std::chrono::duration_cast<std::chrono::milliseconds>(
                       std::chrono::system_clock::now().time_since_epoch())
                       .count();
  return folder / fmt::format("spinning_target_{}.{}", stamp, ext);
}

void save_history(const Snapshot & snapshot, const std::filesystem::path & path)
{
  std::ofstream file;
  file.exceptions(std::ios::badbit | std::ios::failbit);
  file.open(path);
  file << std::setprecision(12);
  file << "t_s,phase_s,feedback_valid,plan_valid,control,fire_ready,fire_tx,rx_on_armor,"
          "mode,generation,state,center_yaw_deg,armor_id,armor_facing_deg,armor_dist_m,"
          "fly_time_s,spin_omega_rps,target_cx_m,target_cy_m,target_cz_m";
  for (const auto * axis : {"yaw", "pitch"}) {
    for (const auto * name : {"ref_deg", "mpc_deg", "rx_deg", "ref_vel_dps", "mpc_vel_dps",
                              "rx_vel_dps", "ref_acc_dps2", "mpc_acc_dps2", "rx_acc_lpf_dps2",
                              "ref_rx_error_deg", "cmd_rx_error_deg"}) {
      file << ',' << axis << '_' << name;
    }
  }
  file << ",q_w,q_x,q_y,q_z,mpc_aim_err_deg,mpc_ms,loop_ms,jitter_ms,rx_age_ms,"
          "loop_hz,rx_hz,tx_hz,overruns,distance_m,spin_omega_base_rps,spin_var_amp_rps,"
          "radius1_m,radius2_m,dz_m,sway_amp_m,bullet_speed_mps,armor_num,ballistic\n";

  const auto & tp = snapshot.params.target;
  for (const auto & s : snapshot.history) {
    file << s.t << ',' << s.phase << ',' << s.feedback_valid << ',' << s.plan_valid << ','
         << s.control << ',' << s.fire_ready << ',' << s.fire_tx << ',' << s.rx_on_armor << ','
         << s.mode << ',' << s.generation << ',' << state_name(s.state) << ','
         << snapshot.center_yaw * deg << ',' << s.target.active_armor_id << ','
         << s.target.active_facing_angle * deg << ',' << s.target.active_dist_xy << ','
         << s.target.fly_time << ',' << s.target.omega << ',' << s.target.center.x() << ','
         << s.target.center.y() << ',' << s.target.center.z();
    for (int axis = 0; axis < 2; ++axis) {
      const double ref_abs =
        (axis == 0) ? tools::limit_rad(snapshot.center_yaw + s.ref.p[0]) : s.ref.p[1];
      const double cmd_abs =
        (axis == 0) ? tools::limit_rad(snapshot.center_yaw + s.cmd.p[0]) : s.cmd.p[1];
      const double rx_abs =
        (axis == 0) ? tools::limit_rad(snapshot.center_yaw + s.rx.p[0]) : s.rx.p[1];
      file << ',' << ref_abs * deg << ',' << cmd_abs * deg << ',' << rx_abs * deg;
      for (int metric : {1, 3}) {
        for (int c = 0; c < 3; ++c) file << ',' << series(s, axis, metric, c);
      }
      file << ',' << series(s, axis, 2, 0) << ',' << series(s, axis, 2, 1);
    }
    for (const auto v : s.raw_q) file << ',' << v;
    file << ',' << s.mpc_aim_err * deg << ',' << s.solve_ms << ',' << s.loop_ms << ','
         << s.jitter_ms << ',' << s.age_ms << ',' << s.loop_hz << ',' << s.rx_hz << ','
         << s.tx_hz << ',' << s.overruns << ',' << tp.distance << ','
         << (tp.reverse ? -tp.spin_omega : tp.spin_omega) << ',' << tp.spin_var_amp << ','
         << tp.radius1 << ',' << tp.radius2 << ',' << tp.dz << ',' << tp.sway_amp << ','
         << tp.bullet_speed << ',' << tp.armor_num << ',' << tp.use_ballistic << '\n';
  }
}

Action key_action(int key)
{
  if (key == 'q' || key == 'Q' || key == 27) return quit;
  if (key == 10 || key == 13) return apply;
  if (key == ' ') return pause;
  if (key == 'c' || key == 'C') return recenter;
  if (key == 'r' || key == 'R') return clear_stats;
  if (key == 's' || key == 'S') return save_csv;
  if (key == 'p' || key == 'P') return save_png;
  if (key == 'd' || key == 'D') return reverse_spin;
  if (key == 'n' || key == 'N') return toggle_armor_num;
  if (key == 'b' || key == 'B') return toggle_ballistic;
  if (key == 'f' || key == 'F') return toggle_fire;
  return none;
}

const std::string keys =
  "{help h usage ?   |                         | 输出参数说明 }"
  "{@config-path     | configs/sentry.yaml     | Gimbal AB 串口及 MPC 参数 YAML }"
  "{port             |                         | 覆盖 YAML 中的 com_port (如 /tmp/rm_sentry_mpc) }"
  "{offline          | false                   | 离线模式：不打开串口，仅生成小陀螺轨迹与 MPC 规划 }"
  "{headless         | false                   | 无窗口模式：不创建 GUI，仅后台控制/终端统计 }"
  "{enable-control   | true                    | 开启云台跟随控制 (false=仅接收反馈预览) }"
  "{enable-fire      | false                   | 允许在命中窗口内下发 fire=true (默认关闭) }"
  "{distance         | 3.5                     | 小陀螺中心水平距离，1.0..10.0 m }"
  "{z-offset         | 0.0                     | 0/2 号装甲板相对枪口高度，-1.5..1.5 m (+Z向上) }"
  "{spin-omega       | 6.0                     | 小陀螺基础转速，-15.0..15.0 rad/s (逆时针为正) }"
  "{spin-var-amp     | 0.0                     | 变速小陀螺正弦幅值，0..10.0 rad/s }"
  "{spin-var-freq    | 0.5                     | 变速小陀螺调制频率，0.05..5.0 Hz }"
  "{radius1          | 0.26                    | 0/2 号装甲板半径 r1，0.08..0.50 m }"
  "{radius2          | 0.20                    | 1/3 号装甲板半径 r2，0.08..0.50 m (长短轴) }"
  "{dz               | 0.06                    | 1/3 号相对 0/2 号高度差 z2-z1，-0.30..0.30 m }"
  "{armor-num        | 4                       | 装甲板数量：4(步兵/英雄/哨兵) 或 3(前哨站) }"
  "{sway-amp         | 0.0                     | 目标左右横移幅值，0..2.5 m }"
  "{radial-amp       | 0.0                     | 目标前后移动幅值，0..2.0 m }"
  "{move-freq        | 0.35                    | 目标平移频率，0.05..3.0 Hz }"
  "{bullet-speed     | 0                       | 弹速 m/s (<=0 读取 YAML default_bullet_speed) }"
  "{ballistic        | true                    | 是否开启弹道重力补偿与飞行时间提前量 }"
  "{fire-thresh      | 0                       | 命中窗口误差阈值 rad (<=0 读取 YAML fire_thresh) }"
  "{rate             | 100                     | MPC 规划与发送频率，50..500 Hz (默认 100 同 Planner) }"
  "{ramp             | 0.8                     | 起步/切参平滑过渡时间，0.1..5.0 s }"
  "{max-velocity     | 720                     | 两轴 MPC 速度上限，30..1440 deg/s }"
  "{max-yaw-acc      | 0                       | 覆盖 YAML max_yaw_acc (rad/s2, <=0 用 YAML) }"
  "{max-pitch-acc    | 0                       | 覆盖 YAML max_pitch_acc (rad/s2, <=0 用 YAML) }"
  "{iterations       | 10                      | TinyMPC 单轴最大迭代次数，1..100 }"
  "{history          | 6                       | GUI 波形显示时长，1..20 s }"
  "{reverse          | false                   | 反向旋转小陀螺 }"
  "{plot             | false                   | 通过 UDP 9870 向 PlotJuggler 发送实时曲线 }"
  "{output-folder    | out/spinning_target_mpc | CSV 和波形截图保存目录 }";

int run(int argc, char ** argv)
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto config_path = cli.get<std::string>(0);
  const auto port_override = cli.get<std::string>("port");
  const bool offline = cli.get<bool>("offline");
  const bool headless = cli.get<bool>("headless");
  const bool enable_control = cli.get<bool>("enable-control");
  const bool enable_fire = cli.get<bool>("enable-fire");
  const bool enable_plot = cli.get<bool>("plot");

  const double distance = cli.get<double>("distance");
  const double z_offset = cli.get<double>("z-offset");
  const double spin_omega_raw = cli.get<double>("spin-omega");
  const double spin_var_amp = cli.get<double>("spin-var-amp");
  const double spin_var_freq = cli.get<double>("spin-var-freq");
  const double radius1 = cli.get<double>("radius1");
  const double radius2 = cli.get<double>("radius2");
  const double dz = cli.get<double>("dz");
  const int armor_num = cli.get<int>("armor-num");
  const double sway_amp = cli.get<double>("sway-amp");
  const double radial_amp = cli.get<double>("radial-amp");
  const double move_freq = cli.get<double>("move-freq");
  const double bullet_speed_cli = cli.get<double>("bullet-speed");
  const bool ballistic = cli.get<bool>("ballistic");
  const double fire_thresh_cli = cli.get<double>("fire-thresh");
  const double rate = cli.get<double>("rate");
  const double ramp = cli.get<double>("ramp");
  const double max_vel_deg = cli.get<double>("max-velocity");
  const double max_yaw_acc_cli = cli.get<double>("max-yaw-acc");
  const double max_pitch_acc_cli = cli.get<double>("max-pitch-acc");
  const int iterations = cli.get<int>("iterations");
  const double history = cli.get<double>("history");
  const bool reverse_cli = cli.get<bool>("reverse");
  const std::filesystem::path output_folder(cli.get<std::string>("output-folder"));

  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }

  const std::array<double, 17> numeric{
    distance, z_offset, spin_omega_raw, spin_var_amp, spin_var_freq, radius1,
    radius2, dz, sway_amp, radial_amp, move_freq, bullet_speed_cli,
    fire_thresh_cli, rate, ramp, max_vel_deg, history};
  if (!std::all_of(numeric.begin(), numeric.end(), [](double x) { return std::isfinite(x); }) ||
      distance < 1.0 || distance > 10.0 || z_offset < -1.5 || z_offset > 1.5 ||
      std::abs(spin_omega_raw) > 15.0 || spin_var_amp < 0.0 || spin_var_amp > 10.0 ||
      spin_var_freq < 0.05 || spin_var_freq > 5.0 || radius1 < 0.08 || radius1 > 0.50 ||
      radius2 < 0.08 || radius2 > 0.50 || dz < -0.30 || dz > 0.30 ||
      (armor_num != 3 && armor_num != 4) || sway_amp < 0.0 || sway_amp > 2.5 ||
      radial_amp < 0.0 || radial_amp > 2.0 || move_freq < 0.05 || move_freq > 3.0 ||
      rate < 50.0 || rate > 500.0 || ramp < 0.1 || ramp > 5.0 ||
      max_vel_deg < 30.0 || max_vel_deg > 1440.0 || iterations < 1 || iterations > 100 ||
      history < 1.0 || history > 20.0) {
    throw std::runtime_error("参数超出范围，请使用 --help 查看各参数范围");
  }

  const auto yaml = YAML::LoadFile(config_path);
  const double yaml_bullet =
    yaml["default_bullet_speed"] ? yaml["default_bullet_speed"].as<double>() : 22.0;
  const double bullet_speed =
    bullet_speed_cli > 0.0 ? bullet_speed_cli : std::clamp(yaml_bullet, 10.0, 30.0);
  if (bullet_speed < 10.0 || bullet_speed > 30.0) {
    throw std::runtime_error("bullet-speed 必须在 10..30 m/s 范围内");
  }
  const double yaml_fire_thresh =
    yaml["fire_thresh"] ? yaml["fire_thresh"].as<double>() : 0.0035;
  const double fire_thresh = fire_thresh_cli > 0.0 ? fire_thresh_cli : yaml_fire_thresh;

  Params params;
  params.target.distance = distance;
  params.target.z_offset = z_offset;
  params.target.spin_omega = std::abs(spin_omega_raw);
  params.target.spin_var_amp = spin_var_amp;
  params.target.spin_var_freq = spin_var_freq;
  params.target.radius1 = radius1;
  params.target.radius2 = radius2;
  params.target.dz = dz;
  params.target.armor_num = armor_num;
  params.target.sway_amp = sway_amp;
  params.target.radial_amp = radial_amp;
  params.target.move_freq = move_freq;
  params.target.bullet_speed = bullet_speed;
  params.target.use_ballistic = ballistic;
  params.target.reverse = (spin_omega_raw < 0.0) ^ reverse_cli;
  params.ramp = ramp;
  params.max_velocity = max_vel_deg * rad;

  tools::Exiter exiter;
  SpinningWorker worker(
    config_path, port_override, yaml, params, rate, iterations, max_yaw_acc_cli,
    max_pitch_acc_cli, fire_thresh, enable_control, enable_fire, offline, enable_plot);

  UiInput input;
  input.params = params;
  input.enable_fire = enable_fire;

  tools::logger()->info(
    "[SpinningMPC] 启动：{} | {}A 小陀螺 d={:.2f}m w={:+.2f} rad/s r={:.2f}/{:.2f}m dz={:+.2f}m | "
    "MPC {:.0f} Hz | fire TX={}",
    offline ? "离线预览" : (enable_control ? "云台跟随" : "仅接收预览"), armor_num, distance,
    params.target.reverse ? -params.target.spin_omega : params.target.spin_omega, radius1, radius2,
    dz, rate, enable_fire ? "ON" : "OFF");

  if (headless) {
    auto last_log = Clock::now();
    while (!exiter.exit()) {
      input.heartbeat = Clock::now();
      worker.update(input);
      if (Clock::now() - last_log >= 1000ms) {
        last_log = Clock::now();
        const auto snap = worker.snapshot();
        const auto st = statistics(snap, history);
        tools::logger()->info(
          "[SpinningMPC] {} | Armor #{} | REF/MPC/RX Y=({:+.2f},{:+.2f},{:+.2f}) P=({:+.2f},{:+.2f},{:+.2f}) deg | "
          "FireWinRMSE=({:.2f},{:.2f}) deg | Hit={:.1f}%",
          state_name(snap.latest.state), snap.latest.target.active_armor_id,
          snap.latest.ref.p[0] * deg, snap.latest.cmd.p[0] * deg, snap.latest.rx.p[0] * deg,
          snap.latest.ref.p[1] * deg, snap.latest.cmd.p[1] * deg, snap.latest.rx.p[1] * deg,
          st.fire_rmse[0], st.fire_rmse[1], st.rx_hit_rate);
      }
      std::this_thread::sleep_for(20ms);
    }
    worker.stop();
    return 0;
  }

  Controls controls(params, history, enable_fire);
  const std::string window =
    offline ? "Spinning Target MPC - OFFLINE PREVIEW"
            : (enable_control ? "Spinning Target MPC - FOLLOW" : "Spinning Target MPC - RX ONLY");
  cv::namedWindow(window, cv::WINDOW_NORMAL);
  cv::resizeWindow(window, 1472, 896);
  cv::setMouseCallback(window, Controls::mouse_callback, &controls);

  bool query_enabled = true, window_observed = false, window_closed = false;
  std::string notice;
  while (!exiter.exit()) {
    input.heartbeat = Clock::now();
    worker.update(input);
    const auto snapshot = worker.snapshot();
    auto image = render(snapshot, controls, enable_control, rate, notice);
    cv::imshow(window, image);

    const auto action_from_key = key_action(cv::waitKey(15));
    const auto action = action_from_key != none ? action_from_key : controls.pending;
    controls.pending = none;

    if (action == quit) break;
    if (action == apply) {
      input.params = controls.params();
      ++input.revision;
      notice = "Applied spinning target parameters; restarting smooth ramp from current pose";
    }
    if (action == pause) {
      input.paused = !input.paused;
      notice = input.paused ? "Paused; gimbal control released" : "Resuming with smooth ramp";
    }
    if (action == recenter) {
      ++input.recenter;
      notice = "Recenter requested: anchoring target ahead of current gimbal yaw";
    }
    if (action == clear_stats) {
      ++input.clear;
      notice = "History and window statistics cleared";
    }
    if (action == reverse_spin) {
      controls.reverse = !controls.reverse;
      input.params = controls.params();
      ++input.revision;
      notice = controls.reverse ? "Spin direction switched to CW (applied)"
                                : "Spin direction switched to CCW (applied)";
    }
    if (action == toggle_armor_num) {
      controls.armor_num = (controls.armor_num == 4) ? 3 : 4;
      input.params = controls.params();
      ++input.revision;
      notice = fmt::format("Switched to {}-armor target (applied)", controls.armor_num);
    }
    if (action == toggle_ballistic) {
      controls.use_ballistic = !controls.use_ballistic;
      input.params = controls.params();
      ++input.revision;
      notice = controls.use_ballistic
                 ? "Ballistic gravity + fly-time lead ENABLED (applied)"
                 : "Pure geometric line-of-sight mode (ballistic OFF, applied)";
    }
    if (action == toggle_fire) {
      controls.enable_fire = !controls.enable_fire;
      input.enable_fire = controls.enable_fire;
      notice = controls.enable_fire ? "Fire TX ARMED (will set fire=true inside MPC fire window)"
                                    : "Fire TX DISARMED (fire always false)";
    }
    if (action == save_csv || action == save_png) {
      try {
        const auto path = output_path(output_folder, action == save_csv ? "csv" : "png");
        if (action == save_csv) save_history(snapshot, path);
        else if (!cv::imwrite(path.string(), image)) throw std::runtime_error("Failed to write PNG");
        notice = "Saved: " + path.string();
        tools::logger()->info("[SpinningMPC] {}", notice);
      } catch (const std::exception & e) {
        notice = std::string("Save failed: ") + e.what();
        tools::logger()->error("[SpinningMPC] {}", notice);
      }
    }

    if (query_enabled) {
      try {
        const double exists = cv::getWindowProperty(window, cv::WND_PROP_AUTOSIZE);
        if (std::isfinite(exists) && exists >= 0) window_observed = true;
        else if (window_observed) {
          window_closed = true;
          break;
        } else {
          query_enabled = false;
        }
      } catch (const cv::Exception &) {
        if (window_observed) {
          window_closed = true;
          break;
        }
        query_enabled = false;
      }
    }
  }

  worker.stop();
  if (!window_closed) cv::destroyWindow(window);
  tools::logger()->info(
    "[SpinningMPC] 已退出{}",
    (enable_control && !offline) ? "，已请求停控、不开火" : "");
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    return run(argc, argv);
  } catch (const std::exception & e) {
    tools::logger()->error("[SpinningMPC] {}", e.what());
    return 1;
  }
}
