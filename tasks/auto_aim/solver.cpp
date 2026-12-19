#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <vector>
#include <stdexcept>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Solver::Solver(const std::string & config_path) : R_gimbal2world_(Eigen::Matrix3d::Identity())
{
  auto yaml = YAML::LoadFile(config_path);
  auto R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  auto R_camera2gimbal_data = yaml["R_camera2gimbal"].as<std::vector<double>>();
  auto t_camera2gimbal_data = yaml["t_camera2gimbal"].as<std::vector<double>>();
  R_gimbal2imubody_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_gimbal2imubody_data.data());
  R_camera2gimbal_ = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(R_camera2gimbal_data.data());
  t_camera2gimbal_ = Eigen::Matrix<double, 3, 1>(t_camera2gimbal_data.data());

  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> camera_matrix(camera_matrix_data.data());
  Eigen::Matrix<double, 1, 5> distort_coeffs(distort_coeffs_data.data());
  cv::eigen2cv(camera_matrix, camera_matrix_);
  cv::eigen2cv(distort_coeffs, distort_coeffs_);
  fx_ = camera_matrix(0, 0);
  fy_ = camera_matrix(1, 1);
  cx_ = camera_matrix(0, 2);
  cy_ = camera_matrix(1, 2);
  k1_ = distort_coeffs[0];
  k2_ = distort_coeffs[1];
  p1_ = distort_coeffs[2];
  p2_ = distort_coeffs[3];
  k3_ = distort_coeffs[4];
  has_distortion_ = distort_coeffs.cwiseAbs().maxCoeff() > 1e-12;
}

Eigen::Matrix3d Solver::R_gimbal2world() const { return R_gimbal2world_; }

void Solver::set_R_gimbal2world(const Eigen::Quaterniond & q)
{
  Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
  R_gimbal2world_ = R_gimbal2imubody_.transpose() * R_imubody2imuabs * R_gimbal2imubody_;
}

// PnP requires four real, ordered correspondences for this geometry.
void Solver::solve(Armor & armor) const
{
  if (armor.points.size() != 4)
    throw std::invalid_argument("PnP requires four observed physical corner/keypoint locations");
  const auto & object_points =
    armor_object_points(armor.type, armor.name);

  cv::Vec3d rvec, tvec;
  cv::solvePnP(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  // 平衡不做yaw优化，因为pitch假设不成立
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);
  if (is_balance) return;

  optimize_yaw(armor);
}

std::optional<Eigen::Vector3d> Solver::solve_gimbal_xyz(const Armor & armor) const
{
  if (armor.points.size() != 4) return std::nullopt;
  const auto & object_points = armor_object_points(armor.type, armor.name);
  cv::Vec3d rvec, tvec;
  try {
    if (!cv::solvePnP(
          object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
          cv::SOLVEPNP_IPPE))
      return std::nullopt;
  } catch (const cv::Exception &) {
    return std::nullopt;
  }
  if (!std::isfinite(tvec[0]) || !std::isfinite(tvec[1]) || !std::isfinite(tvec[2]))
    return std::nullopt;
  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  const Eigen::Vector3d xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  if (!xyz_in_gimbal.allFinite()) return std::nullopt;
  return xyz_in_gimbal;
}

std::vector<cv::Point2f> Solver::reproject_armor(
  const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const
{
  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto pitch = (name == ArmorName::outpost) ? -15.0 * CV_PI / 180.0 : 15.0 * CV_PI / 180.0;
  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  const auto & object_points = armor_object_points(type, name);
  cv::projectPoints(object_points, rvec, tvec, camera_matrix_, distort_coeffs_, image_points);
  return image_points;
}

double Solver::oupost_reprojection_error(Armor armor, const double & pitch)
{
  // solve
  const auto & object_points =
    armor_object_points(armor.type, armor.name);

  cv::Vec3d rvec, tvec;
  cv::solvePnP(
    object_points, armor.points, camera_matrix_, distort_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);

  Eigen::Vector3d xyz_in_camera;
  cv::cv2eigen(tvec, xyz_in_camera);
  armor.xyz_in_gimbal = R_camera2gimbal_ * xyz_in_camera + t_camera2gimbal_;
  armor.xyz_in_world = R_gimbal2world_ * armor.xyz_in_gimbal;

  cv::Mat rmat;
  cv::Rodrigues(rvec, rmat);
  Eigen::Matrix3d R_armor2camera;
  cv::cv2eigen(rmat, R_armor2camera);
  Eigen::Matrix3d R_armor2gimbal = R_camera2gimbal_ * R_armor2camera;
  Eigen::Matrix3d R_armor2world = R_gimbal2world_ * R_armor2gimbal;
  armor.ypr_in_gimbal = tools::eulers(R_armor2gimbal, 2, 1, 0);
  armor.ypr_in_world = tools::eulers(R_armor2world, 2, 1, 0);

  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);

  auto yaw = armor.ypr_in_world[0];
  auto xyz_in_world = armor.xyz_in_world;

  auto sin_yaw = std::sin(yaw);
  auto cos_yaw = std::cos(yaw);

  auto sin_pitch = std::sin(pitch);
  auto cos_pitch = std::cos(pitch);

  // clang-format off
  const Eigen::Matrix3d _R_armor2world {
    {cos_yaw * cos_pitch, -sin_yaw, cos_yaw * sin_pitch},
    {sin_yaw * cos_pitch,  cos_yaw, sin_yaw * sin_pitch},
    {         -sin_pitch,        0,           cos_pitch}
  };
  // clang-format on

  // get R_armor2camera t_armor2camera
  const Eigen::Vector3d & t_armor2world = xyz_in_world;
  Eigen::Matrix3d _R_armor2camera =
    R_camera2gimbal_.transpose() * R_gimbal2world_.transpose() * _R_armor2world;
  Eigen::Vector3d t_armor2camera =
    R_camera2gimbal_.transpose() * (R_gimbal2world_.transpose() * t_armor2world - t_camera2gimbal_);

  // get rvec tvec
  cv::Vec3d _rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(_R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, _rvec);
  cv::Vec3d _tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  // reproject
  std::vector<cv::Point2f> image_points;
  cv::projectPoints(object_points, _rvec, _tvec, camera_matrix_, distort_coeffs_, image_points);

  auto error = 0.0;
  for (int i = 0; i < 4; i++) error += cv::norm(armor.points[i] - image_points[i]);
  return error;
}

double Solver::project_yaw_error(
  double yaw, double sin_p, double cos_p, const Eigen::Matrix3d & R_world2cam,
  const Eigen::Vector3d & t_armor2cam, const Eigen::Vector3d obj[4], const double obs_x[4],
  const double obs_y[4]) const
{
  const double sy = std::sin(yaw), cy = std::cos(yaw);
  const Eigen::Matrix3d R_a2w{
    {cy * cos_p, -sy, cy * sin_p},
    {sy * cos_p, cy, sy * sin_p},
    {-sin_p, 0, cos_p}};
  const Eigen::Matrix3d R_a2c = R_world2cam * R_a2w;
  double error = 0.0;
  for (int k = 0; k < 4; ++k) {
    const Eigen::Vector3d p = R_a2c * obj[k] + t_armor2cam;
    if (p.z() <= 1e-4) return 1e9;
    const double inv_z = 1.0 / p.z();
    const double x = p.x() * inv_z, y = p.y() * inv_z;
    double xd = x, yd = y;
    if (has_distortion_) {
      const double xx = x * x, yy = y * y, xy2 = 2.0 * x * y;
      const double r2 = xx + yy;
      const double radial = 1.0 + r2 * (k1_ + r2 * (k2_ + r2 * k3_));
      xd = x * radial + p1_ * xy2 + p2_ * (r2 + 2.0 * xx);
      yd = y * radial + p1_ * (r2 + 2.0 * yy) + p2_ * xy2;
    }
    const double dx = fx_ * xd + cx_ - obs_x[k];
    const double dy = fy_ * yd + cy_ - obs_y[k];
    error += std::sqrt(dx * dx + dy * dy);
  }
  return error;
}

void Solver::optimize_yaw(Armor & armor) const
{
  constexpr double deg = CV_PI / 180.0;
  const Eigen::Vector3d gimbal_ypr = tools::eulers(R_gimbal2world_, 2, 1, 0);
  const Eigen::Matrix3d R_world2cam = R_camera2gimbal_.transpose() * R_gimbal2world_.transpose();
  const Eigen::Vector3d t_armor2cam =
    R_world2cam * armor.xyz_in_world - R_camera2gimbal_.transpose() * t_camera2gimbal_;
  const double pitch = (armor.name == ArmorName::outpost ? -15.0 : 15.0) * deg;
  const double sin_p = std::sin(pitch), cos_p = std::cos(pitch);
  const auto & corners = armor_object_points(armor.type, armor.name);
  Eigen::Vector3d obj[4];
  double obs_x[4], obs_y[4];
  for (int k = 0; k < 4; ++k) {
    obj[k] = Eigen::Vector3d(corners[k].x, corners[k].y, corners[k].z);
    obs_x[k] = armor.points[k].x;
    obs_y[k] = armor.points[k].y;
  }

  // Keep the search interval continuous across the +/- pi boundary.
  const auto yaw_at = [&](int i) { return gimbal_ypr[0] + (-70 + 5 * i) * deg; };
  const auto error_at = [&](double yaw) {
    return project_yaw_error(yaw, sin_p, cos_p, R_world2cam, t_armor2cam, obj, obs_x, obs_y);
  };
  double errors[29];
  int first = 0;
  for (int i = 0; i <= 28; ++i) {
    errors[i] = error_at(yaw_at(i));
    if (errors[i] < errors[first]) first = i;
  }

  int second = -1;
  for (int i = 0; i <= 28; ++i) {
    if (std::abs(i - first) < 4 || errors[i] > 1.5 * errors[first]) continue;
    if (i > 0 && errors[i] > errors[i - 1]) continue;
    if (i < 28 && errors[i] > errors[i + 1]) continue;
    if (second < 0 || errors[i] < errors[second]) second = i;
  }

  double best_yaw = yaw_at(first), best_error = errors[first];
  constexpr double phi = 0.6180339887498949;
  for (int i : {first, second}) {
    if (i < 0) break;
    double left = yaw_at(std::max(0, i - 1)), right = yaw_at(std::min(28, i + 1));
    double a = right - phi * (right - left), b = left + phi * (right - left);
    double fa = error_at(a), fb = error_at(b);
    for (int step = 0; step < 12; ++step) {
      if (fa <= fb) {
        right = b;
        b = a;
        fb = fa;
        a = right - phi * (right - left);
        fa = error_at(a);
      } else {
        left = a;
        a = b;
        fa = fb;
        b = left + phi * (right - left);
        fb = error_at(b);
      }
    }
    if (std::min(fa, fb) < best_error) {
      best_error = std::min(fa, fb);
      best_yaw = fa <= fb ? a : b;
    }
  }

  armor.yaw_raw = armor.ypr_in_world[0];
  armor.ypr_in_world[0] = tools::limit_rad(best_yaw);
}

double Solver::SJTU_cost(
  const std::vector<cv::Point2f> & cv_refs, const std::vector<cv::Point2f> & cv_pts,
  const double & inclined) const
{
  std::size_t size = cv_refs.size();
  std::vector<Eigen::Vector2d> refs;
  std::vector<Eigen::Vector2d> pts;
  for (std::size_t i = 0u; i < size; ++i) {
    refs.emplace_back(cv_refs[i].x, cv_refs[i].y);
    pts.emplace_back(cv_pts[i].x, cv_pts[i].y);
  }
  double cost = 0.;
  for (std::size_t i = 0u; i < size; ++i) {
    std::size_t p = (i + 1u) % size;
    // i - p 构成线段。过程：先移动起点，再补长度，再旋转
    Eigen::Vector2d ref_d = refs[p] - refs[i];  // 标准
    Eigen::Vector2d pt_d = pts[p] - pts[i];
    // 长度差代价 + 起点差代价(1 / 2)（0 度左右应该抛弃)
    double pixel_dis =  // dis 是指方差平面内到原点的距离
      (0.5 * ((refs[i] - pts[i]).norm() + (refs[p] - pts[p]).norm()) +
       std::fabs(ref_d.norm() - pt_d.norm())) /
      ref_d.norm();
    double angular_dis = ref_d.norm() * tools::get_abs_angle(ref_d, pt_d) / ref_d.norm();
    // 平方可能是为了配合 sin 和 cos
    // 弧度差代价（0 度左右占比应该大）
    double cost_i =
      tools::square(pixel_dis * std::sin(inclined)) +
      tools::square(angular_dis * std::cos(inclined)) * 2.0;  // DETECTOR_ERROR_PIXEL_BY_SLOPE
    // 重投影像素误差越大，越相信斜率
    cost += std::sqrt(cost_i);
  }
  return cost;
}

// 世界坐标到像素坐标的转换
std::vector<cv::Point2f> Solver::world2pixel(const std::vector<cv::Point3f> & worldPoints)
{
  Eigen::Matrix3d R_world2camera = R_camera2gimbal_.transpose() * R_gimbal2world_.transpose();
  Eigen::Vector3d t_world2camera = -R_camera2gimbal_.transpose() * t_camera2gimbal_;

  cv::Mat rvec;
  cv::Mat tvec;
  cv::eigen2cv(R_world2camera, rvec);
  cv::eigen2cv(t_world2camera, tvec);

  std::vector<cv::Point3f> valid_world_points;
  for (const auto & world_point : worldPoints) {
    Eigen::Vector3d world_point_eigen(world_point.x, world_point.y, world_point.z);
    Eigen::Vector3d camera_point = R_world2camera * world_point_eigen + t_world2camera;

    if (camera_point.z() > 0) {
      valid_world_points.push_back(world_point);
    }
  }
  // 如果没有有效点，返回空vector
  if (valid_world_points.empty()) {
    return std::vector<cv::Point2f>();
  }
  std::vector<cv::Point2f> pixelPoints;
  cv::projectPoints(valid_world_points, rvec, tvec, camera_matrix_, distort_coeffs_, pixelPoints);
  return pixelPoints;
}
}  // namespace auto_aim
