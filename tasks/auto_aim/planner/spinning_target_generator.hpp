#ifndef AUTO_AIM__SPINNING_TARGET_GENERATOR_HPP
#define AUTO_AIM__SPINNING_TARGET_GENERATOR_HPP

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
struct SpinningTargetParams
{
  double distance = 3.5;       // 机器人中心水平距离 (m)
  double z_offset = 0.0;       // 0/2 号装甲板相对枪口高度 (m, +Z 向上)
  double spin_omega = 6.0;     // 基础小陀螺角速度 (rad/s, 逆时针为正)
  double spin_var_amp = 0.0;   // 变速小陀螺正弦幅值 (rad/s)
  double spin_var_freq = 0.5;  // 变速小陀螺调制频率 (Hz)
  double radius1 = 0.26;       // 0/2 号装甲板半径 r1 (m)
  double radius2 = 0.20;       // 1/3 号装甲板半径 r2 (m, 4 装甲板长短轴)
  double dz = 0.06;            // 1/3 号相对 0/2 号高度差 z2 - z1 (m)
  double sway_amp = 0.0;       // 横向平移(左右横移)幅值 (m)
  double radial_amp = 0.0;     // 径向移动(前后移动)幅值 (m)
  double move_freq = 0.35;     // 平移/横移频率 (Hz)
  double bullet_speed = 22.0;  // 弹速 (m/s)
  double phase0 = 0.0;         // 初始相位 (rad)
  int armor_num = 4;           // 4 (步兵/英雄/哨兵) 或 3 (前哨站)
  bool use_ballistic = true;   // 弹道重力补偿 + 飞行时间提前量
  bool reverse = false;        // 反向旋转 (对基础角速度取反)
};

struct SyntheticArmorPose
{
  int id = 0;
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();  // 相对锚定 yaw 的局部水平系: +X前, +Y左, +Z上
  double angle = 0.0;                             // 装甲板方位角 (与 auto_aim::Target 一致)
  double radius = 0.0;
  double dist_xy = 0.0;
  double facing_angle = 0.0;  // 装甲板法向与视线夹角 (rad, 0 = 正对枪口)
};

struct SpinningTargetSample
{
  bool valid = false;
  double t_eval = 0.0;      // 含弹丸飞行提前量后的评估时刻 (s)
  double fly_time = 0.0;    // 弹丸飞行时间 (s)
  double theta = 0.0;       // 0 号装甲板当前旋转相位 (rad)
  double omega = 0.0;       // 当前瞬时角速度 (rad/s)
  Eigen::Vector3d center = Eigen::Vector3d::Zero();

  int active_armor_id = -1;
  double active_dist_xy = 0.0;
  double active_facing_angle = 0.0;

  // 相对 center_yaw 的局部瞄准角及同装甲板运动导数
  // 约定与 auto_aim::Planner / AB 协议一致：yaw 逆时针为正，pitch 抬头为负、低头为正
  double yaw = 0.0;
  double yaw_vel = 0.0;
  double yaw_acc = 0.0;
  double pitch = 0.0;
  double pitch_vel = 0.0;
  double pitch_acc = 0.0;

  std::vector<SyntheticArmorPose> armors;
};

// 合成小陀螺目标的 3D 运动学与瞄准轨迹生成器
// 几何定义与 auto_aim::Target::h_armor_xyz 及 auto_aim::Planner::aim 保持一致：
// - armor_x = cx - r * cos(angle), armor_y = cy - r * sin(angle), armor_z = cz (+ dz)
// - 选取水平距离最近的装甲板，可选 tools::Trajectory 弹道重力补偿与飞行时间提前量
class SpinningTargetGenerator
{
public:
  static constexpr double kPi = 3.14159265358979323846;

  static int sanitize_armor_num(int n) { return n == 3 ? 3 : 4; }

  static double omega_at(const SpinningTargetParams & p, double t)
  {
    const double base_w = p.reverse ? -p.spin_omega : p.spin_omega;
    if (p.spin_var_amp <= 0.0 || p.spin_var_freq <= 1e-6) return base_w;
    return base_w + p.spin_var_amp * std::sin(2.0 * kPi * p.spin_var_freq * t);
  }

  static double theta_at(const SpinningTargetParams & p, double t)
  {
    const double base_w = p.reverse ? -p.spin_omega : p.spin_omega;
    double angle = p.phase0 + base_w * t;
    if (p.spin_var_amp > 0.0 && p.spin_var_freq > 1e-6) {
      const double mod_w = 2.0 * kPi * p.spin_var_freq;
      angle += (p.spin_var_amp / mod_w) * (1.0 - std::cos(mod_w * t));
    }
    return angle;
  }

  static Eigen::Vector3d center_at(const SpinningTargetParams & p, double t)
  {
    const double move_w = 2.0 * kPi * p.move_freq;
    const double min_cx = std::max(p.radius1, p.radius2) + 0.35;
    const double cx = std::max(min_cx, p.distance + p.radial_amp * std::sin(move_w * t));
    const double cy = p.sway_amp * std::sin(move_w * t);
    const double cz = p.z_offset;
    return {cx, cy, cz};
  }

  static SyntheticArmorPose armor_pose_at(const SpinningTargetParams & p, double t, int armor_id)
  {
    const int n = sanitize_armor_num(p.armor_num);
    const double theta = theta_at(p, t);
    const Eigen::Vector3d center = center_at(p, t);

    const double angle = tools::limit_rad(theta + armor_id * (2.0 * kPi / n));
    const bool alt = (n == 4) && (armor_id == 1 || armor_id == 3);
    const double r = alt ? p.radius2 : p.radius1;
    const double ax = center.x() - r * std::cos(angle);
    const double ay = center.y() - r * std::sin(angle);
    const double az = alt ? (center.z() + p.dz) : center.z();

    SyntheticArmorPose pose;
    pose.id = armor_id;
    pose.xyz = {ax, ay, az};
    pose.angle = angle;
    pose.radius = r;
    pose.dist_xy = std::hypot(ax, ay);
    const double los_azim = std::atan2(ay, ax);
    pose.facing_angle = std::abs(tools::limit_rad(angle - los_azim));
    return pose;
  }

  static std::vector<SyntheticArmorPose> armors_at(const SpinningTargetParams & p, double t)
  {
    const int n = sanitize_armor_num(p.armor_num);
    std::vector<SyntheticArmorPose> list;
    list.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) list.push_back(armor_pose_at(p, t, i));
    return list;
  }

  static bool solve_aim_for_xyz(
    const Eigen::Vector3d & xyz, double bullet_speed, bool use_ballistic,
    double & yaw_out, double & pitch_out, double & fly_time_out)
  {
    const double dist_xy = std::hypot(xyz.x(), xyz.y());
    if (!std::isfinite(dist_xy) || dist_xy < 1e-3) return false;
    yaw_out = std::atan2(xyz.y(), xyz.x());
    if (use_ballistic) {
      const tools::Trajectory traj(bullet_speed, dist_xy, xyz.z());
      if (traj.unsolvable || !std::isfinite(traj.pitch) || !std::isfinite(traj.fly_time)) {
        return false;
      }
      pitch_out = -traj.pitch;  // AB 协议：抬头为负，低头为正
      fly_time_out = traj.fly_time;
    } else {
      pitch_out = -std::atan2(xyz.z(), dist_xy);
      fly_time_out = 0.0;
    }
    return std::isfinite(yaw_out) && std::isfinite(pitch_out);
  }

  // 在给定时刻 t (s) 计算小陀螺状态、当前锁定装甲板与同装甲板瞄准参考（含速度/加速度）
  // 如果传入 fixed_fly_time >= 0，则直接复用该飞行时间提前量（便于同一 MPC 时域内一致预测）
  static SpinningTargetSample evaluate(
    const SpinningTargetParams & p, double t, double fixed_fly_time = -1.0)
  {
    SpinningTargetSample out;
    const double bullet_speed = std::clamp(p.bullet_speed, 10.0, 30.0);

    double fly_time = 0.0;
    if (fixed_fly_time >= 0.0) {
      fly_time = fixed_fly_time;
    } else if (p.use_ballistic) {
      const auto now_armors = armors_at(p, t);
      const auto nearest_now = std::min_element(
        now_armors.begin(), now_armors.end(),
        [](const SyntheticArmorPose & a, const SyntheticArmorPose & b) {
          return a.dist_xy < b.dist_xy;
        });
      double tmp_yaw = 0.0, tmp_pitch = 0.0;
      if (!solve_aim_for_xyz(nearest_now->xyz, bullet_speed, true, tmp_yaw, tmp_pitch, fly_time)) {
        return out;
      }
    }

    const double t_eval = t + fly_time;
    out.t_eval = t_eval;
    out.fly_time = fly_time;
    out.theta = tools::limit_rad(theta_at(p, t_eval));
    out.omega = omega_at(p, t_eval);
    out.center = center_at(p, t_eval);
    out.armors = armors_at(p, t_eval);

    const auto nearest = std::min_element(
      out.armors.begin(), out.armors.end(),
      [](const SyntheticArmorPose & a, const SyntheticArmorPose & b) {
        return a.dist_xy < b.dist_xy;
      });
    out.active_armor_id = nearest->id;
    out.active_dist_xy = nearest->dist_xy;
    out.active_facing_angle = nearest->facing_angle;

    double yaw_mid = 0.0, pitch_mid = 0.0, ft_mid = 0.0;
    if (!solve_aim_for_xyz(nearest->xyz, bullet_speed, p.use_ballistic, yaw_mid, pitch_mid, ft_mid)) {
      return out;
    }
    if (p.use_ballistic && fixed_fly_time < 0.0) out.fly_time = ft_mid;

    // 针对同一块被锁定装甲板做对称中心差分，得到真实的切向角速度与角加速度，
    // 避免装甲板切换瞬间将角度阶跃误算为数千度/秒的虚假初速度。
    constexpr double eps = 1e-3;
    const auto pose_minus = armor_pose_at(p, t_eval - eps, out.active_armor_id);
    const auto pose_plus = armor_pose_at(p, t_eval + eps, out.active_armor_id);
    double yaw_minus = 0.0, pitch_minus = 0.0, ft_dummy = 0.0;
    double yaw_plus = 0.0, pitch_plus = 0.0;
    if (!solve_aim_for_xyz(pose_minus.xyz, bullet_speed, p.use_ballistic, yaw_minus, pitch_minus, ft_dummy) ||
        !solve_aim_for_xyz(pose_plus.xyz, bullet_speed, p.use_ballistic, yaw_plus, pitch_plus, ft_dummy)) {
      return out;
    }

    const double dy_fwd = tools::limit_rad(yaw_plus - yaw_mid);
    const double dy_bwd = tools::limit_rad(yaw_mid - yaw_minus);
    out.yaw = yaw_mid;
    out.yaw_vel = tools::limit_rad(yaw_plus - yaw_minus) / (2.0 * eps);
    out.yaw_acc = (dy_fwd - dy_bwd) / (eps * eps);

    out.pitch = pitch_mid;
    out.pitch_vel = (pitch_plus - pitch_minus) / (2.0 * eps);
    out.pitch_acc = (pitch_plus - 2.0 * pitch_mid + pitch_minus) / (eps * eps);

    out.valid = std::isfinite(out.yaw) && std::isfinite(out.yaw_vel) &&
      std::isfinite(out.yaw_acc) && std::isfinite(out.pitch) &&
      std::isfinite(out.pitch_vel) && std::isfinite(out.pitch_acc);
    return out;
  }
};

}  // namespace auto_aim

#endif  // AUTO_AIM__SPINNING_TARGET_GENERATOR_HPP
