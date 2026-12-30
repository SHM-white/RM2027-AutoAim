#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "armor.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{

struct EkfParams
{
  double v1 = 100.0;                 // 普通目标线性加速度方差
  double v1_z = 1.0;                 // 竖直方向线性加速度方差（地面机器人近似平面运动）
  double v1_moving_max = 100.0;        // 平移机动目标水平加速度方差上限
  double v1_speed_deadband = 0.25;     // 低于该水平速度 (m/s) 保持基线 ekf_v1
  double v1_speed_full = 0.70;         // 高于该水平速度 (m/s) 达到 v1_moving_max
  double accel_lead_gain = 0.0;       // 水平加速度前馈系数（0=关闭，推荐 0.8~1.5）
  double accel_lead_tau_s = 0.12;     // 水平加速度低通时间常数 (s)
  double accel_lead_max_m_s2 = 3.5;   // 水平加速度限幅 (m/s^2)
  double v2 = 400.0;                 // 普通目标角加速度方差
  double outpost_v1 = 10.0;          // 前哨站线性加速度方差
  double outpost_v2 = 0.1;           // 前哨站角加速度方差
  double r_yaw = 4e-3;               // 观测 yaw 测量方差
  double r_pitch = 4e-3;             // 观测 pitch 测量方差
  double r_distance_log_coeff = 1.0; // distance 测量方差 log(|delta_angle|+1) 系数
  double r_distance_base = 1.0;      // distance 测量方差常数项
  double r_armor_yaw_log_coeff = 0.005; // armor yaw 测量方差 log(|distance|+1) 系数
  double r_armor_yaw_base = 0.09;    // armor yaw 测量方差常数项
  double nis_threshold = 0.711;      // 卡方检验 NIS 阈值
  double nees_threshold = 0.711;     // 卡方检验 NEES 阈值
  size_t nis_window = 100;           // NIS 滑窗长度
};

class Target
{
public:
  ArmorName name;
  ArmorType armor_type;
  ArmorPriority priority;
  bool jumped;
  int last_id;  // debug only

  Target() = default;
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig, const EkfParams & ekf_params = EkfParams{});
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t, bool apply_accel_lead = true);
  void predict(double dt, bool apply_accel_lead = true);
  void update(const Armor & armor);

  Eigen::VectorXd ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  double motion_speed_ema() const;
  double effective_v1_xy() const;
  Eigen::Vector2d accel_xy_ema() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;

  bool diverged() const;

  bool convergened();

  bool isinit = false;

  bool checkinit();

private:
  int armor_num_;
  int switch_count_;
  int update_count_;

  bool is_switch_, is_converged_;

  tools::ExtendedKalmanFilter ekf_;
  EkfParams ekf_params_;
  double motion_speed_ema_ = 0.0;
  double last_v1_xy_ = 0.0;
  Eigen::Vector2d prev_vel_xy_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d accel_xy_ema_ = Eigen::Vector2d::Zero();
  std::chrono::steady_clock::time_point last_accel_t_{};
  bool has_prev_vel_ = false;
  std::chrono::steady_clock::time_point t_;

  void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
