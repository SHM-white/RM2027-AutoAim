#include "planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
Planner::Planner(const std::string & config_path, bool collect_trace)
: collect_trace_(collect_trace)
{
  auto yaml = tools::load(config_path);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  actual_aim_tol_rad_ = yaml["actual_aim_tol_rad"] ? yaml["actual_aim_tol_rad"].as<double>() : 0.0;
  auto_fire_ = yaml["auto_fire"] ? yaml["auto_fire"].as<bool>() : true;
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");
  default_bullet_speed_ = yaml["default_bullet_speed"]
    ? yaml["default_bullet_speed"].as<double>() : 22.0;
  if (!std::isfinite(default_bullet_speed_) || default_bullet_speed_ < 10 ||
      default_bullet_speed_ > 25)
    throw std::runtime_error("default_bullet_speed must be within 10..25 m/s for this MPC planner");
  if (yaml["t_muzzle2gimbal"]) {
    auto m = yaml["t_muzzle2gimbal"].as<std::vector<double>>();
    if (m.size() != 3) {
      throw std::runtime_error("t_muzzle2gimbal must have 3 elements [x, y, z] in meters");
    }
    t_muzzle2gimbal_ = Eigen::Vector3d(m[0], m[1], m[2]);
  }

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);
}

Plan Planner::plan(Target target, double bullet_speed)
{
  trace_.reset();
  // 0. Check bullet speed
  if (!std::isfinite(bullet_speed) || bullet_speed < 10 || bullet_speed > 25) {
    bullet_speed = default_bullet_speed_;
  }

  // 1. Refine flight time from the same target state on each iteration.
  double fly_time = 0.0;
  for (int i = 0; i < 3; ++i) {
    auto target_iter = target;
    target_iter.predict(fly_time);
    double min_dist = std::numeric_limits<double>::infinity();
    double z = 0.0;
    for (const auto & xyza : target_iter.armor_xyza_list()) {
      const double dist = xyza.head<2>().norm();
      if (dist < min_dist) {
        min_dist = dist;
        z = xyza.z();
      }
    }
    if (!std::isfinite(min_dist) || !std::isfinite(z)) return {};
    const double horiz_dist =
      std::sqrt(std::max(0.0, min_dist * min_dist - t_muzzle2gimbal_.y() * t_muzzle2gimbal_.y()));
    const auto bullet_traj = tools::Trajectory(
      bullet_speed, horiz_dist, z, t_muzzle2gimbal_.x(), t_muzzle2gimbal_.z());
    if (bullet_traj.unsolvable || !std::isfinite(bullet_traj.fly_time)) return {};

    const double new_fly_time = bullet_traj.fly_time;
    const bool converged = std::abs(new_fly_time - fly_time) < 1e-4;
    fly_time = new_fly_time;
    if (converged) break;
  }
  target.predict(fly_time);

  // 2. Get trajectory
  double yaw0;
  Trajectory traj;
  PlannerTrace trace;
  try {
    yaw0 = aim(target, bullet_speed)(0);
    traj = get_trajectory(
      target, yaw0, bullet_speed, collect_trace_ ? &trace.aim_xyza : nullptr);
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);

  Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);

  auto shoot_offset_ = 2;
  plan.fire =
    auto_fire_ &&
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_;

  if (collect_trace_) {
    trace.reference = traj;
    trace.reference.row(0).array() += yaw0;
    trace.solution.block(0, 0, 2, HORIZON) = yaw_solver_->work->x;
    trace.solution.block(2, 0, 2, HORIZON) = pitch_solver_->work->x;
    trace.solution.row(0).array() += yaw0;
    trace.bullet_speed = bullet_speed;
    trace.fly_time = fly_time;
    debug_xyza = trace.aim_xyza[HALF_HORIZON];
    trace_ = std::move(trace);
  }
  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  return plan(std::move(target), bullet_speed, std::nullopt);
}

Plan Planner::plan(
  std::optional<Target> target, double bullet_speed, std::optional<Eigen::Vector2d> actual_gimbal_yp)
{
  trace_.reset();
  if (!target.has_value()) return {false};

  const double speed = std::abs(target->ekf_x()[7]);
  const double blend = std::clamp((speed - (decision_speed_ - 1.5)) / 3.0, 0.0, 1.0);
  const double delay_time = (1.0 - blend) * low_speed_delay_time_ + blend * high_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  auto result = plan(std::move(*target), bullet_speed);
  if (result.fire && actual_aim_tol_rad_ > 0.0 && actual_gimbal_yp.has_value()) {
    result.fire = std::hypot(
      tools::limit_rad(result.target_yaw - (*actual_gimbal_yp)[0]),
      result.target_pitch - (*actual_gimbal_yp)[1]) <= actual_aim_tol_rad_;
  }
  return result;
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter = 10;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = 10;
}

Eigen::Matrix<double, 2, 1> Planner::aim(const Target & target, double bullet_speed)
{
  Eigen::Vector3d xyz;
  double yaw;
  auto min_dist = 1e10;

  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
      yaw = xyza[3];
    }
  }
  debug_xyza = Eigen::Vector4d(xyz.x(), xyz.y(), xyz.z(), yaw);

  auto azim = std::atan2(xyz.y(), xyz.x());
  if (std::abs(t_muzzle2gimbal_.y()) > 1e-6 && min_dist > std::abs(t_muzzle2gimbal_.y())) {
    azim -= std::asin(t_muzzle2gimbal_.y() / min_dist);
  }
  const double horiz_dist =
    std::sqrt(std::max(0.0, min_dist * min_dist - t_muzzle2gimbal_.y() * t_muzzle2gimbal_.y()));
  auto bullet_traj = tools::Trajectory(
    bullet_speed, horiz_dist, xyz.z(), t_muzzle2gimbal_.x(), t_muzzle2gimbal_.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_};
}

Trajectory Planner::get_trajectory(
  Target & target, double yaw0, double bullet_speed,
  std::array<Eigen::Vector4d, HORIZON> * aim_points)
{
  Trajectory traj;

  // 从同一中心状态分别向前、向后采样，两端各留一个点用于中心差分。
  std::array<Eigen::Vector2d, HORIZON + 2> samples;
  auto sample = [&](const Target & state, int i) {
    samples[i + 1] = aim(state, bullet_speed);
    if (aim_points && i >= 0 && i < HORIZON) (*aim_points)[i] = debug_xyza;
  };
  sample(target, HALF_HORIZON);
  auto past = target;
  for (int i = HALF_HORIZON - 1; i >= -1; --i) {
    past.predict(-DT);
    sample(past, i);
  }
  for (int i = HALF_HORIZON + 1; i <= HORIZON; ++i) {
    target.predict(DT);
    sample(target, i);
  }

  for (int i = 0; i < HORIZON; i++) {
    const auto & yaw_pitch_last = samples[i];
    const auto & yaw_pitch = samples[i + 1];
    const auto & yaw_pitch_next = samples[i + 2];

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

  }

  return traj;
}

}  // namespace auto_aim
