#include "target.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
constexpr int kStateSize = 13;
constexpr int kAx = 11;
constexpr int kAy = 12;

bool uses_singer(ArmorName name)
{
  return name != ArmorName::outpost && name != ArmorName::base;
}

// Q = 2 * alpha * sigma_a2 * integral(g g^T), g = [f_pa, f_va, exp(-alpha*t)].
Eigen::Matrix3d singer_noise(
  double dt, double alpha, double sigma_a2, double e, double f_pa, double f_va)
{
  const double u = alpha * dt;
  const double half_loss = -0.5 * std::expm1(-2.0 * u);
  double pp, pa, vv;
  if (u < 0.1) {
    // 展开闭式中的指数项，直接从非零的三阶、五阶项累加，避免相消。
    double term3 = 1.0 / 6.0;    // (-u)^(n-3) / n!
    double term5 = 1.0 / 120.0;  // (-u)^(n-5) / n!
    pp = pa = vv = 0.0;
    for (int n = 3; n <= 12; ++n) {
      const double power = 1 << (n - 1);
      vv += (power - 2) * term3;
      pa += (power - n) * term3;
      term3 *= -u / (n + 1);
      if (n >= 5) {
        pp += (power - 2 * n) * term5;
        term5 *= -u / (n + 1);
      }
    }
    const double dt3 = dt * dt * dt;
    vv *= dt3;
    pa *= dt3;
    pp *= dt3 * dt * dt;
  } else {
    const double alpha3 = alpha * alpha * alpha;
    vv = (u + 2.0 * std::expm1(-u) + half_loss) / alpha3;
    pa = (half_loss - u * e) / alpha3;
    pp = (u * (1.0 - u + u * u / 3.0) - 2.0 * u * e + half_loss) /
         (alpha3 * alpha * alpha);
  }

  const double pv = 0.5 * f_pa * f_pa;
  const double va = 0.5 * f_va * f_va;
  Eigen::Matrix3d Q;
  Q << pp, pv, pa,
       pv, vv, va,
       pa, va, half_loss / alpha;
  return (2.0 * alpha * sigma_a2) * Q;
}
}  // namespace

Target::Target(
  const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
  Eigen::VectorXd P0_dig, const EkfParams & ekf_params)
: name(armor.name),
  armor_type(armor.type),
  jumped(false),
  last_id(0),
  update_count_(0),
  armor_num_(armor_num),
  ekf_params_(ekf_params),
  t_(t),
  is_switch_(false),
  is_converged_(false),
  switch_count_(0)
{
  auto r = radius;
  priority = armor.priority;
  const Eigen::VectorXd & xyz = armor.xyz_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;

  // 旋转中心的坐标
  auto center_x = xyz[0] + r * std::cos(ypr[0]);
  auto center_y = xyz[1] + r * std::sin(ypr[0]);
  auto center_z = xyz[2];

  // x vx y vy z vz a w r l h ax ay
  // a: angle
  // w: angular velocity
  // l: r2 - r1
  // h: z2 - z1
  Eigen::VectorXd x0{{center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, 0, 0, 0, 0}};
  P0_dig.conservativeResize(kStateSize);
  P0_dig.tail<2>().setConstant(uses_singer(name) ? std::max(0.0, ekf_params_.p0_accel) : 0.0);
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
  ekf_.nis_threshold = ekf_params_.nis_threshold;
  ekf_.nees_threshold = ekf_params_.nees_threshold;
  ekf_.window_size = ekf_params_.nis_window;
}

Target::Target(double x, double vyaw, double radius, double h)
: name(ArmorName::three),
  jumped(false),
  last_id(0),
  armor_num_(4),
  switch_count_(0),
  update_count_(0),
  is_switch_(false),
  is_converged_(false)
{
  Eigen::VectorXd x0{{x, 0, 0, 0, 0, 0, 0, vyaw, radius, 0, h, 0, 0}};
  Eigen::VectorXd P0_dig = Eigen::VectorXd::Zero(kStateSize);
  P0_dig.tail<2>().setConstant(ekf_params_.p0_accel);
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
  ekf_.nis_threshold = ekf_params_.nis_threshold;
  ekf_.nees_threshold = ekf_params_.nees_threshold;
  ekf_.window_size = ekf_params_.nis_window;
}

void Target::predict(std::chrono::steady_clock::time_point t, bool apply_accel_lead)
{
  auto dt = tools::delta_time(t, t_);
  predict(dt, apply_accel_lead);
  t_ = t;
}

void Target::predict(double dt, bool /*apply_accel_lead*/)
{
  if (!std::isfinite(dt) || dt == 0.0) return;

  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(kStateSize, kStateSize);
  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(kStateSize, kStateSize);
  for (int p : {0, 2, 4, 6}) F(p, p + 1) = dt;

  const bool is_outpost = name == ArmorName::outpost;
  const double horiz_speed = std::hypot(ekf_.x[1], ekf_.x[3]);
  if (dt > 0.0 && std::isfinite(horiz_speed)) {
    const double tau = (horiz_speed > motion_speed_ema_) ? 0.15 : 1.5;
    motion_speed_ema_ += (1.0 - std::exp(-dt / tau)) * (horiz_speed - motion_speed_ema_);
  }

  // Z 和角度保持独立的分段白噪声模型，反向采样不注入过程噪声。
  const Eigen::Vector2d g(0.5 * dt * dt, dt);
  const Eigen::Matrix2d cv_noise = g * g.transpose();
  if (dt > 0.0) {
    Q.block<2, 2>(4, 4) = ekf_params_.v1_z * cv_noise;
    Q.block<2, 2>(6, 6) = (is_outpost ? ekf_params_.outpost_v2 : ekf_params_.v2) * cv_noise;
  }

  if (uses_singer(name)) {
    // 反向只做有界匀加速外推，不对阻尼取逆。
    double e = 1.0, f_pa = 0.5 * dt * dt, f_va = dt;
    Eigen::Matrix3d axis_noise = Eigen::Matrix3d::Zero();
    last_v1_xy_ = std::max(0.0, ekf_params_.singer_sigma_a2);
    if (dt > 0.0) {
      const double alpha = 1.0 / std::max(1e-6, ekf_params_.singer_tau_s);
      const double u = alpha * dt;
      if (u < 1e-3) {
        e = 1.0 - u + u * u / 2.0 - u * u * u / 6.0;
        f_pa = dt * dt * (0.5 - u / 6.0 + u * u / 24.0);
        f_va = dt * (1.0 - u / 2.0 + u * u / 6.0);
      } else {
        e = std::exp(-u);
        f_pa = (std::expm1(-u) + u) / (alpha * alpha);
        f_va = -std::expm1(-u) / alpha;
      }
      axis_noise = singer_noise(dt, alpha, last_v1_xy_, e, f_pa, f_va);
    }

    for (int axis = 0; axis < 2; ++axis) {
      const int p = 2 * axis;
      const int a = axis == 0 ? kAx : kAy;
      F(p, a) = f_pa;
      F(p + 1, a) = f_va;
      F(a, a) = e;
      const int idx[] = {p, p + 1, a};
      for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) Q(idx[i], idx[j]) = axis_noise(i, j);
    }
  } else {
    // 前哨站和基地沿用 CV，ax、ay 的初始方差与过程噪声均为零。
    last_v1_xy_ = is_outpost ? ekf_params_.outpost_v1 : ekf_params_.v1;
    if (dt > 0.0) {
      for (int p : {0, 2}) Q.block<2, 2>(p, p) = last_v1_xy_ * cv_noise;
    }
  }

  auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_prior = F * x;
    x_prior[6] = tools::limit_rad(x_prior[6]);
    return x_prior;
  };

  // 前哨站转速特判
  if (this->convergened() && this->name == ArmorName::outpost && std::abs(this->ekf_.x[7]) > 2)
    this->ekf_.x[7] = this->ekf_.x[7] > 0 ? 2.51 : -2.51;

  ekf_.predict(F, Q, f);
}

void Target::update(const Armor & armor)
{
  // 装甲板匹配
  int id;
  auto min_angle_error = 1e10;
  const std::vector<Eigen::Vector4d> & xyza_list = armor_xyza_list();

  std::vector<std::pair<Eigen::Vector4d, int>> xyza_i_list;
  for (int i = 0; i < armor_num_; i++) {
    xyza_i_list.push_back({xyza_list[i], i});
  }

  std::sort(
    xyza_i_list.begin(), xyza_i_list.end(),
    [](const std::pair<Eigen::Vector4d, int> & a, const std::pair<Eigen::Vector4d, int> & b) {
      Eigen::Vector3d ypd1 = tools::xyz2ypd(a.first.head(3));
      Eigen::Vector3d ypd2 = tools::xyz2ypd(b.first.head(3));
      return ypd1[2] < ypd2[2];
    });

  // 取前3个distance最小的装甲板
  for (int i = 0; i < std::min(3, armor_num_); i++) {
    const auto & xyza = xyza_i_list[i].first;
    Eigen::Vector3d ypd = tools::xyz2ypd(xyza.head(3));
    auto angle_error = std::abs(tools::limit_rad(armor.ypr_in_world[0] - xyza[3])) +
                       std::abs(tools::limit_rad(armor.ypd_in_world[0] - ypd[0]));

    if (std::abs(angle_error) < std::abs(min_angle_error)) {
      id = xyza_i_list[i].second;
      min_angle_error = angle_error;
    }
  }

  if (id != 0) jumped = true;

  if (id != last_id) {
    is_switch_ = true;
  } else {
    is_switch_ = false;
  }

  if (is_switch_) switch_count_++;

  last_id = id;
  update_count_++;

  update_ypda(armor, id);

  const double max_a = uses_singer(name) ? std::max(0.0, ekf_params_.accel_lead_max_m_s2) : 0.0;
  for (int a : {kAx, kAy}) {
    ekf_.x[a] = std::clamp(ekf_.x[a], -max_a, max_a);
    if (is_switch_) ekf_.x[a] *= 0.5;
  }
}

void Target::update_ypda(const Armor & armor, int id)
{
  //观测jacobi
  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);
  // Eigen::VectorXd R_dig{{4e-3, 4e-3, 1, 9e-2}};
  auto center_yaw = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
  auto delta_angle = tools::limit_rad(armor.ypr_in_world[0] - center_yaw);
  Eigen::VectorXd R_dig{
    {ekf_params_.r_yaw, ekf_params_.r_pitch,
     ekf_params_.r_distance_log_coeff * std::log(std::abs(delta_angle) + 1.0) +
       ekf_params_.r_distance_base,
     ekf_params_.r_armor_yaw_log_coeff * std::log(std::abs(armor.ypd_in_world[2]) + 1.0) +
       ekf_params_.r_armor_yaw_base}};

  //测量过程噪声偏差的方差
  Eigen::MatrixXd R = R_dig.asDiagonal();

  // 定义非线性转换函数h: x -> z
  auto h = [&](const Eigen::VectorXd & x) -> Eigen::Vector4d {
    Eigen::VectorXd xyz = h_armor_xyz(x, id);
    Eigen::VectorXd ypd = tools::xyz2ypd(xyz);
    auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    return {ypd[0], ypd[1], ypd[2], angle};
  };

  // 防止夹角求差出现异常值
  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a - b;
    c[0] = tools::limit_rad(c[0]);
    c[1] = tools::limit_rad(c[1]);
    c[3] = tools::limit_rad(c[3]);
    return c;
  };

  const Eigen::VectorXd & ypd = armor.ypd_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], ypr[0]}};  //获得观测量

  ekf_.update(z, H, R, h, z_subtract);
}

Eigen::VectorXd Target::ekf_x() const { return ekf_.x; }

const tools::ExtendedKalmanFilter & Target::ekf() const { return ekf_; }

double Target::motion_speed_ema() const { return motion_speed_ema_; }

double Target::effective_v1_xy() const { return last_v1_xy_; }

Eigen::Vector2d Target::accel_xy_ema() const { return Eigen::Vector2d(ekf_.x[kAx], ekf_.x[kAy]); }

std::vector<Eigen::Vector4d> Target::armor_xyza_list() const
{
  std::vector<Eigen::Vector4d> _armor_xyza_list;

  for (int i = 0; i < armor_num_; i++) {
    auto angle = tools::limit_rad(ekf_.x[6] + i * 2 * CV_PI / armor_num_);
    Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
    _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return _armor_xyza_list;
}

bool Target::diverged() const
{
  auto r_ok = ekf_.x[8] > 0.05 && ekf_.x[8] < 0.5;
  auto l_ok = ekf_.x[8] + ekf_.x[9] > 0.05 && ekf_.x[8] + ekf_.x[9] < 0.5;

  if (r_ok && l_ok) return false;

  tools::logger()->debug("[Target] r={:.3f}, l={:.3f}", ekf_.x[8], ekf_.x[9]);
  return true;
}

bool Target::convergened()
{
  if (this->name != ArmorName::outpost && update_count_ > 3 && !this->diverged()) {
    is_converged_ = true;
  }

  //前哨站特殊判断
  if (this->name == ArmorName::outpost && update_count_ > 10 && !this->diverged()) {
    is_converged_ = true;
  }

  return is_converged_;
}

// 计算出装甲板中心的坐标（考虑长短轴）
Eigen::Vector3d Target::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto armor_x = x[0] - r * std::cos(angle);
  auto armor_y = x[2] - r * std::sin(angle);
  auto armor_z = (use_l_h) ? x[4] + x[10] : x[4];

  return {armor_x, armor_y, armor_z};
}

Eigen::MatrixXd Target::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto dx_da = r * std::sin(angle);
  auto dy_da = -r * std::cos(angle);

  auto dx_dr = -std::cos(angle);
  auto dy_dr = -std::sin(angle);
  auto dx_dl = (use_l_h) ? -std::cos(angle) : 0.0;
  auto dy_dl = (use_l_h) ? -std::sin(angle) : 0.0;

  auto dz_dh = (use_l_h) ? 1.0 : 0.0;

  // clang-format off
  Eigen::MatrixXd H_armor_xyza{
    {1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, dx_dl,     0, 0, 0},
    {0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, dy_dl,     0, 0, 0},
    {0, 0, 0, 0, 1, 0,     0, 0,     0,     0, dz_dh, 0, 0},
    {0, 0, 0, 0, 0, 0,     1, 0,     0,     0,     0, 0, 0}
  };
  // clang-format on

  Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
  // clang-format off
  Eigen::MatrixXd H_armor_ypda{
    {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0},
    {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0},
    {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0},
    {                0,                 0,                 0, 1}
  };
  // clang-format on

  return H_armor_ypda * H_armor_xyza;
}

bool Target::checkinit() { return isinit; }

}  // namespace auto_aim
