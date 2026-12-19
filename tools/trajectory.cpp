#include "trajectory.hpp"

#include <algorithm>
#include <cmath>

namespace tools
{
constexpr double g = 9.7833;

namespace
{
bool solve_point_mass(double v0, double d, double h, double & pitch_out, double & fly_time_out)
{
  if (!(v0 > 0.0) || !(d > 1e-4) || !std::isfinite(v0) || !std::isfinite(d) || !std::isfinite(h)) {
    return false;
  }
  const double a = g * d * d / (2.0 * v0 * v0);
  const double b = -d;
  const double c = a + h;
  const double delta = b * b - 4.0 * a * c;
  if (delta < 0.0) return false;

  const double sqrt_delta = std::sqrt(delta);
  const double pitch_1 = std::atan((-b + sqrt_delta) / (2.0 * a));
  const double pitch_2 = std::atan((-b - sqrt_delta) / (2.0 * a));
  const double t_1 = d / (v0 * std::cos(pitch_1));
  const double t_2 = d / (v0 * std::cos(pitch_2));
  pitch_out = (t_1 < t_2) ? pitch_1 : pitch_2;
  fly_time_out = (t_1 < t_2) ? t_1 : t_2;
  return std::isfinite(pitch_out) && std::isfinite(fly_time_out) && fly_time_out > 0.0;
}
}  // namespace

Trajectory::Trajectory(
  const double v0, const double d, const double h,
  const double muzzle_x, const double muzzle_z)
{
  if (muzzle_x == 0.0 && muzzle_z == 0.0) {
    unsolvable = !solve_point_mass(v0, d, h, pitch, fly_time);
    return;
  }

  double theta = 0.0;
  double seed_t = 0.0;
  if (!solve_point_mass(v0, d - muzzle_x, h - muzzle_z, theta, seed_t) &&
      !solve_point_mass(v0, d, h, theta, seed_t)) {
    unsolvable = true;
    return;
  }

  // Exact ballistic equation when projectile exits rotating barrel at (muzzle_x, muzzle_z):
  //   delta_d(theta) = d - muzzle_x * cos(theta) + muzzle_z * sin(theta)
  //   t(theta)       = delta_d / (v0 * cos(theta))
  //   F(theta)       = d * tan(theta) + muzzle_z / cos(theta) - 0.5 * g * t(theta)^2 - h = 0
  for (int iter = 0; iter < 8; ++iter) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    if (c <= 1e-4) {
      unsolvable = true;
      return;
    }
    const double delta_d = d - muzzle_x * c + muzzle_z * s;
    if (delta_d <= 1e-4) {
      unsolvable = true;
      return;
    }
    const double t = delta_d / (v0 * c);
    const double f = d * (s / c) + muzzle_z / c - 0.5 * g * t * t - h;
    if (std::abs(f) < 1e-10) break;

    const double inv_c2 = 1.0 / (c * c);
    const double dt_dtheta = (d * s + muzzle_z) * inv_c2 / v0;
    const double df = (d + muzzle_z * s) * inv_c2 - g * t * dt_dtheta;
    if (!std::isfinite(df) || std::abs(df) < 1e-9) {
      unsolvable = true;
      return;
    }
    const double step = std::clamp(f / df, -0.35, 0.35);
    theta -= step;
    if (std::abs(step) < 1e-10) break;
  }

  const double c = std::cos(theta);
  const double s = std::sin(theta);
  const double delta_d = d - muzzle_x * c + muzzle_z * s;
  if (!std::isfinite(theta) || c <= 1e-4 || delta_d <= 1e-4) {
    unsolvable = true;
    return;
  }
  const double t = delta_d / (v0 * c);
  const double residual = d * (s / c) + muzzle_z / c - 0.5 * g * t * t - h;
  if (!std::isfinite(t) || t <= 0.0 || std::abs(residual) > 1e-4) {
    unsolvable = true;
    return;
  }

  unsolvable = false;
  pitch = theta;
  fly_time = t;
}

}  // namespace tools