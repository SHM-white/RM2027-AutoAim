#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <exception>
#include <initializer_list>
#include <tuple>
#include <vector>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
double read_ekf_double(const YAML::Node & yaml, const char * key, double fallback)
{
  if (!yaml[key]) return fallback;
  try {
    return yaml[key].as<double>();
  } catch (const std::exception & e) {
    tools::logger()->warn("[Tracker] EKF 参数 {} 解析失败（{}），使用默认值 {}", key, e.what(),
      fallback);
    return fallback;
  }
}

size_t read_ekf_window(const YAML::Node & yaml, const char * key, size_t fallback)
{
  if (!yaml[key]) return fallback;
  try {
    const auto value = yaml[key].as<long long>();
    if (value > 0) return static_cast<size_t>(value);
    tools::logger()->warn("[Tracker] EKF 参数 {} 必须为正整数，使用默认值 {}", key, fallback);
  } catch (const std::exception & e) {
    tools::logger()->warn("[Tracker] EKF 参数 {} 解析失败（{}），使用默认值 {}", key, e.what(),
      fallback);
  }
  return fallback;
}

Eigen::VectorXd read_ekf_vector(
  const YAML::Node & yaml, const char * key, std::initializer_list<double> fallback)
{
  if (yaml[key]) {
    try {
      const auto values = yaml[key].as<std::vector<double>>();
      if (values.size() == fallback.size()) {
        Eigen::VectorXd result(values.size());
        for (std::size_t i = 0; i < values.size(); ++i) result[static_cast<Eigen::Index>(i)] = values[i];
        return result;
      }
      tools::logger()->warn("[Tracker] EKF 参数 {} 需要 {} 个数，实际 {} 个，使用默认值", key,
        fallback.size(), values.size());
    } catch (const std::exception & e) {
      tools::logger()->warn("[Tracker] EKF 参数 {} 解析失败（{}），使用默认值 {}", key, e.what());
    }
  }
  Eigen::VectorXd result(fallback.size());
  std::size_t i = 0;
  for (const double value : fallback) result[static_cast<Eigen::Index>(i++)] = value;
  return result;
}
}  // namespace

Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth}
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_ = max_temp_lost_count_;

  ekf_params_.v1 = read_ekf_double(yaml, "ekf_v1", ekf_params_.v1);
  ekf_params_.v1_z = read_ekf_double(yaml, "ekf_v1_z", ekf_params_.v1_z);
  ekf_params_.singer_tau_s =
    read_ekf_double(yaml, "ekf_singer_tau_s", ekf_params_.singer_tau_s);
  ekf_params_.singer_sigma_a2 =
    read_ekf_double(yaml, "ekf_singer_sigma_a2", ekf_params_.singer_sigma_a2);
  ekf_params_.p0_accel = read_ekf_double(yaml, "ekf_p0_accel", ekf_params_.p0_accel);
  ekf_params_.v1_moving_max = read_ekf_double(yaml, "ekf_v1_moving_max", ekf_params_.v1);
  ekf_params_.v1_speed_deadband =
    read_ekf_double(yaml, "ekf_v1_speed_deadband", ekf_params_.v1_speed_deadband);
  ekf_params_.v1_speed_full =
    read_ekf_double(yaml, "ekf_v1_speed_full", ekf_params_.v1_speed_full);
  ekf_params_.accel_lead_gain =
    read_ekf_double(yaml, "ekf_accel_lead_gain", ekf_params_.accel_lead_gain);
  ekf_params_.accel_lead_tau_s =
    read_ekf_double(yaml, "ekf_accel_lead_tau_s", ekf_params_.accel_lead_tau_s);
  ekf_params_.accel_lead_max_m_s2 =
    read_ekf_double(yaml, "ekf_accel_lead_max_m_s2", ekf_params_.accel_lead_max_m_s2);
  ekf_params_.v2 = read_ekf_double(yaml, "ekf_v2", ekf_params_.v2);
  ekf_params_.outpost_v1 = read_ekf_double(yaml, "ekf_outpost_v1", ekf_params_.outpost_v1);
  ekf_params_.outpost_v2 = read_ekf_double(yaml, "ekf_outpost_v2", ekf_params_.outpost_v2);
  ekf_params_.r_yaw = read_ekf_double(yaml, "ekf_r_yaw", ekf_params_.r_yaw);
  ekf_params_.r_pitch = read_ekf_double(yaml, "ekf_r_pitch", ekf_params_.r_pitch);
  ekf_params_.r_distance_log_coeff =
    read_ekf_double(yaml, "ekf_r_distance_log_coeff", ekf_params_.r_distance_log_coeff);
  ekf_params_.r_distance_base =
    read_ekf_double(yaml, "ekf_r_distance_base", ekf_params_.r_distance_base);
  ekf_params_.r_armor_yaw_log_coeff =
    read_ekf_double(yaml, "ekf_r_armor_yaw_log_coeff", ekf_params_.r_armor_yaw_log_coeff);
  ekf_params_.r_armor_yaw_base =
    read_ekf_double(yaml, "ekf_r_armor_yaw_base", ekf_params_.r_armor_yaw_base);
  ekf_params_.nis_threshold =
    read_ekf_double(yaml, "ekf_nis_threshold", ekf_params_.nis_threshold);
  ekf_params_.nees_threshold =
    read_ekf_double(yaml, "ekf_nees_threshold", ekf_params_.nees_threshold);
  ekf_params_.nis_window =
    read_ekf_window(yaml, "ekf_nis_window", ekf_params_.nis_window);
  nis_bad_rate_ = read_ekf_double(yaml, "ekf_nis_bad_rate", nis_bad_rate_);
  if (nis_bad_rate_ < 0.0 || nis_bad_rate_ > 1.0) {
    tools::logger()->warn("[Tracker] EKF 参数 ekf_nis_bad_rate={} 超出 0..1，使用默认值 0.4",
      nis_bad_rate_);
    nis_bad_rate_ = 0.4;
  }
  p0_normal_ = read_ekf_vector(yaml, "ekf_p0_normal", {1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1});
  p0_balance_ = read_ekf_vector(yaml, "ekf_p0_balance", {1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1});
  p0_outpost_ =
    read_ekf_vector(yaml, "ekf_p0_outpost", {1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0});
  p0_base_ = read_ekf_vector(yaml, "ekf_p0_base", {1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0});
}

std::string Tracker::state() const { return state_; }

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }
  // 过滤掉非我方装甲板；可选保留灯条未亮（extinguish）的装甲板用于测试与预测
  armors.remove_if([&](const auto_aim::Armor & a) {
    if (a.color == enemy_color_) return false;
    return !(allow_unlit_ && a.color == Color::extinguish);
  });

  // 过滤前哨站顶部装甲板
  // armors.remove_if([this](const auto_aim::Armor & a) {
  //   return a.name == ArmorName::outpost &&
  //          solver_.oupost_reprojection_error(a, 27.5 * CV_PI / 180.0) <
  //            solver_.oupost_reprojection_error(a, -15 * CV_PI / 180.0);
  // });

  // 优先选择靠近图像中心的装甲板
  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);  // TODO
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort(
    [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->info(
      "[Tracker] Reset to lost: diverged (r={:.3f}, l={:.3f})",
      target_.ekf_x()[8], target_.ekf_x()[9]);
    state_ = "lost";
    return {};
  }

  // 收敛效果检测：
  const int nis_fails = std::accumulate(
    target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0);
  if (nis_fails >= (nis_bad_rate_ * target_.ekf().window_size)) {
    tools::logger()->info(
      "[Tracker] Reset to lost: nis_bad_rate ({}/{}, last_nis={:.2f})",
      nis_fails, target_.ekf().window_size, target_.ekf().last_nis);
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") return {};

  std::list<Target> targets = {target_};
  return targets;
}

std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;

  // 时间间隔过长，说明可能发生了相机离线
  if (state_ != "lost" && dt > 0.1) {
    tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
    state_ = "lost";
  }

  // 优先选择靠近图像中心的装甲板
  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);  // TODO
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort([](const Armor & a, const Armor & b) { return a.priority < b.priority; });

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 此时主相机画面中出现了优先级更高的装甲板，切换目标
  else if (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t);
    tools::logger()->debug("auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 此时全向感知相机画面中出现了优先级更高的装甲板，切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
    tools::logger()->debug("omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  pre_state_ = state_;
  // 更新状态机
  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {switch_target, {}};  // 返回switch_target和空的targets
  }

  if (state_ == "lost") return {switch_target, {}};  // 返回switch_target和空的targets

  std::list<Target> targets = {target_};
  return {switch_target, targets};
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
    detect_miss_count_ = 0;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      detect_miss_count_ = 0;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_miss_count_++;
      if (detect_miss_count_ > 2) {
        detect_count_ = 0;
        detect_miss_count_ = 0;
        state_ = "lost";
      }
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) {
        tools::logger()->info(
          "[Tracker] Reset to lost: temp_lost_timeout (count={}/{})",
          temp_lost_count_, max_temp_lost_count_);
        state_ = "lost";
      }
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  solver_.solve(armor);

  // 根据兵种优化初始化参数
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  if (is_balance) {
    target_ = Target(armor, t, 0.2, 2, p0_balance_, ekf_params_);
  }

  else if (armor.name == ArmorName::outpost) {
    target_ = Target(armor, t, 0.2765, 3, p0_outpost_, ekf_params_);
  }

  else if (armor.name == ArmorName::base) {
    target_ = Target(armor, t, 0.3205, 3, p0_base_, ekf_params_);
  }

  else {
    target_ = Target(armor, t, 0.2, 4, p0_normal_, ekf_params_);
  }

  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t, false);

  int found_count = 0;
  double min_x = 1e10;  // 画面最左侧
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    found_count++;
    min_x = armor.center.x < min_x ? armor.center.x : min_x;
  }

  if (found_count == 0) return false;

  for (auto & armor : armors) {
    if (
      armor.name != target_.name || armor.type != target_.armor_type
      //  || armor.center.x != min_x
    )
      continue;

    solver_.solve(armor);

    target_.update(armor);
  }

  return true;
}

}  // namespace auto_aim
