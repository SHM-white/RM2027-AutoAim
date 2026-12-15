#include <Eigen/Geometry>
#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <list>
#include <memory>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/omni.hpp"
#include "tools/recorder.hpp"
#include "detection_timing_panel.hpp"

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | yaml 配置文件路径 }"
  "{enable-control | true                | 开启云台跟随，默认开启，始终不开火 }"
  "{detect-timing  | true                | 显示 detect 分段耗时及最近 60 帧统计 }"
  "{headless       | false               | 无头模式：不创建任何窗口，终端约每秒刷新一次帧率 }"
  "{omniscope      | true                | 启用 OmniScope 局域网遥测/网页调试（曲线、3D、图像、日志） }"
  "{allow-unlit    | false               | 允许灯条未亮（extinguish）的装甲板参与跟踪、预测与瞄准 }"
  "{record         | false               | 保存视频与对应云台四元数到 records/（仅记录云台姿态有效的帧）}"
  "{record-fps     | 30                  | 录像帧率上限，同时作为保存视频的帧率 }";

namespace
{
constexpr double degrees = 180.0 / CV_PI;
const cv::Scalar foreground(225, 225, 230);
const cv::Scalar muted(145, 150, 160);
const cv::Scalar detection_color(255, 180, 70);
const cv::Scalar tracked_color(90, 225, 100);
const cv::Scalar feedback_color(255, 220, 80);
const cv::Scalar reference_color(0, 220, 255);
const cv::Scalar command_color(230, 80, 230);

struct OmniGuard
{
  ~OmniGuard() { tools::omni::shutdown(); }
};

void text(cv::Mat & image, const std::string & value, int x, int y,
          const cv::Scalar & color = foreground, double scale = 0.52)
{
  cv::putText(image, value, {x, y}, cv::FONT_HERSHEY_SIMPLEX, scale, color, 1, cv::LINE_AA);
}

Eigen::Quaterniond from_ypr(double yaw, double pitch, double roll = 0)
{
  return Eigen::Quaterniond(
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()));
}

std::optional<Eigen::Vector3d> eulers(const Eigen::Quaterniond & q)
{
  if (!q.coeffs().allFinite() || q.norm() < 1e-6) return std::nullopt;
  const Eigen::Matrix3d r = q.normalized().toRotationMatrix();
  return Eigen::Vector3d{
    std::atan2(r(1, 0), r(0, 0)), std::asin(std::clamp(-r(2, 0), -1.0, 1.0)),
    std::atan2(r(2, 1), r(2, 2))};
}

void draw_pose(cv::Mat & image, int y, const std::string & title,
               const std::optional<Eigen::Quaterniond> & q, const cv::Scalar & color)
{
  constexpr int x = 990;
  text(image, title, x, y, color, 0.55);
  if (!q) {
    text(image, "N/A", x, y + 24, muted);
    return;
  }
  text(image, fmt::format("wxyz {:+.5f} {:+.5f} {:+.5f} {:+.5f}",
    q->w(), q->x(), q->y(), q->z()), x, y + 24);
  const auto ypr = eulers(*q);
  if (ypr)
    text(image, fmt::format("YPR {:+.2f} / {:+.2f} / {:+.2f} deg",
      (*ypr)[0] * degrees, (*ypr)[1] * degrees, (*ypr)[2] * degrees), x, y + 48);
  else
    text(image, "INVALID QUATERNION: Euler / direction unavailable", x, y + 48,
      cv::Scalar(70, 70, 255));
}

struct PlanView
{
  auto_aim::Plan plan{};
  std::optional<auto_aim::PlannerTrace> trace;
  Clock::time_point source_time{};
  Clock::time_point computed{};
  double solve_ms = 0;
  bool tx_fire_request = false;
  std::string status = "Waiting for live image and pose";
  std::string control_status = "RX ONLY - no serial TX";
};

// Owns the planner and its trace. The GUI receives copies under one mutex.
// The optional gimbal is the only command writer. A null pointer preserves RX-only mode.
class PlanningWorker
{
public:
  PlanningWorker(const std::string & config_path, io::Gimbal * control_gimbal)
  : planner_(config_path, true), control_gimbal_(control_gimbal), thread_([this] { run(); })
  {}

  ~PlanningWorker() { stop(); }

  void stop()
  {
    quit_ = true;
    if (thread_.joinable()) thread_.join();
  }

  void submit(const std::optional<auto_aim::Target> & target, Clock::time_point t,
              bool pose_valid, bool tracking_ready, double bullet_speed, uint64_t generation)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool same_target = input_.target && target &&
      input_.target->name == target->name && input_.target->armor_type == target->armor_type;
    const bool ready = pose_valid && tracking_ready && target.has_value();
    if (!ready || !input_.pose_valid || !input_.tracking_ready || !same_target ||
        input_.generation != generation)
      ++input_.epoch;
    input_ = {target, t, pose_valid, tracking_ready, bullet_speed, generation, input_.epoch};
  }

  PlanView view()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return output_;
  }

private:
  struct Input
  {
    std::optional<auto_aim::Target> target;
    Clock::time_point t{};
    bool pose_valid = false;
    bool tracking_ready = false;
    double bullet_speed = 0;
    uint64_t generation = 0;
    uint64_t epoch = 0;
  };

  void transmit(const Input & input, PlanView & output)
  {
    if (!control_gimbal_) return;
    const auto now = Clock::now();
    const auto feedback = control_gimbal_->feedback();
    bool current_input;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      current_input = input.epoch == input_.epoch;
    }
    const std::array<double, 6> command = {
      output.plan.yaw, output.plan.yaw_vel, output.plan.yaw_acc,
      output.plan.pitch, output.plan.pitch_vel, output.plan.pitch_acc};
    auto_aim::Plan tx{};
    if (quit_)
      output.control_status = "TX STOP: exiting";
    else if (!feedback || now - feedback->received > 100ms)
      output.control_status = "TX STOP: feedback missing / stale";
    else if (feedback->mode != io::GimbalMode::AUTO_AIM)
      output.control_status = "TX STOP: board mode is not AUTO_AIM";
    else if (feedback->generation != input.generation || !current_input)
      output.control_status = "TX STOP: source changed / reconnected";
    else if (!input.pose_valid || input.t == Clock::time_point{} || now - input.t > 250ms)
      output.control_status = "TX STOP: image / pose missing or stale";
    else if (!input.target || !input.tracking_ready)
      output.control_status = "TX STOP: target is not TRACKING";
    else if (!output.plan.control || !output.trace ||
             !std::all_of(command.begin(), command.end(), [](double x) { return std::isfinite(x); }))
      output.control_status = "TX STOP: no valid MPC command";
    else {
      tx = output.plan;
      output.control_status = "TX FOLLOW";
    }
    output.tx_fire_request = tx.control && tx.fire;
    control_gimbal_->send(
      tx.control, tx.fire, tx.yaw, tx.yaw_vel, tx.yaw_acc, tx.pitch, tx.pitch_vel, tx.pitch_acc);
  }

  void run()
  {
    std::string last_control_status;
    while (!quit_) {
      const auto start = Clock::now();
      Input input;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        input = input_;
      }
      PlanView output;
      output.source_time = input.t;
      if (!input.pose_valid)
        output.status = "No image-matched pose: planning paused";
      else if (start - input.t > 250ms)
        output.status = "Image / target older than 250 ms: planning paused";
      else if (!input.target)
        output.status = "No tracked target";
      else {
        try {
          output.plan = planner_.plan(input.target, input.bullet_speed);
          if (output.plan.control && planner_.trace() &&
              planner_.trace()->reference.allFinite() &&
              planner_.trace()->solution.allFinite() &&
              std::isfinite(output.plan.yaw) && std::isfinite(output.plan.pitch)) {
            output.trace = planner_.trace();
            output.status = "Live MPC result";
          } else {
            output.plan = {};
            output.status = "No valid ballistic / MPC solution";
          }
        } catch (const std::exception & e) {
          output.plan = {};
          output.status = std::string("Planner: ") + e.what();
        }
      }
      output.computed = Clock::now();
      output.solve_ms = std::chrono::duration<double, std::milli>(output.computed - start).count();
      transmit(input, output);
      if (control_gimbal_ && output.control_status != last_control_status) {
        tools::logger()->info("[AutoAim GUI] {}", output.control_status);
        tools::omni::log("INFO", "[AutoAim GUI] " + output.control_status);
        last_control_status = output.control_status;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        output_ = std::move(output);
      }
      std::this_thread::sleep_until(start + 10ms);
    }
    if (control_gimbal_) {
      control_gimbal_->send(false, false, 0, 0, 0, 0, 0, 0);
      tools::logger()->info("[AutoAim GUI] 控制线程退出，已请求停控、不开火");
    }
  }

  auto_aim::Planner planner_;
  io::Gimbal * control_gimbal_;
  std::mutex mutex_;
  Input input_;
  PlanView output_;
  std::atomic<bool> quit_ = false;
  std::thread thread_;
};

class Projection
{
public:
  explicit Projection(const YAML::Node & yaml)
  {
    const auto k = yaml["camera_matrix"].as<std::vector<double>>();
    const auto d = yaml["distort_coeffs"].as<std::vector<double>>();
    const auto r = yaml["R_camera2gimbal"].as<std::vector<double>>();
    const auto t = yaml["t_camera2gimbal"].as<std::vector<double>>();
    const auto imu = yaml["R_gimbal2imubody"].as<std::vector<double>>();
    if (k.size() != 9 || r.size() != 9 || t.size() != 3 || imu.size() != 9 || d.empty())
      throw std::runtime_error("Invalid camera / gimbal calibration dimensions");
    camera_matrix_ = cv::Mat(3, 3, CV_64F, const_cast<double *>(k.data())).clone();
    distortion_ = cv::Mat(d).clone();
    camera2gimbal_ = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(r.data());
    translation_ = Eigen::Map<const Eigen::Vector3d>(t.data());
    gimbal2imubody_ = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(imu.data());
  }

  Eigen::Quaterniond raw_in_gimbal_world(const Eigen::Quaterniond & q) const
  {
    return Eigen::Quaterniond(
      gimbal2imubody_.transpose() * q.normalized().toRotationMatrix() * gimbal2imubody_);
  }

  std::vector<std::optional<cv::Point>> pixels(
    const std::vector<Eigen::Vector3d> & world, const Eigen::Matrix3d & gimbal2world,
    const cv::Point2d & display_scale) const
  {
    std::vector<std::optional<cv::Point>> result(world.size());
    std::vector<cv::Point3d> camera_points;
    std::vector<std::size_t> indices;
    for (std::size_t i = 0; i < world.size(); ++i) {
      const Eigen::Vector3d p = camera2gimbal_.transpose() *
        (gimbal2world.transpose() * world[i] - translation_);
      if (!p.allFinite() || p.z() <= 0.01) continue;
      camera_points.emplace_back(p.x(), p.y(), p.z());
      indices.push_back(i);
    }
    if (camera_points.empty()) return result;
    std::vector<cv::Point2d> image_points;
    cv::projectPoints(camera_points, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0),
      camera_matrix_, distortion_, image_points);
    for (std::size_t i = 0; i < image_points.size(); ++i) {
      const auto & p = image_points[i];
      if (std::isfinite(p.x) && std::isfinite(p.y) &&
          std::abs(p.x) < 1e6 && std::abs(p.y) < 1e6)
        result[indices[i]] = cv::Point(cvRound(p.x * display_scale.x), cvRound(p.y * display_scale.y));
    }
    return result;
  }

private:
  cv::Mat camera_matrix_, distortion_;
  Eigen::Matrix3d camera2gimbal_, gimbal2imubody_;
  Eigen::Vector3d translation_;
};

void draw_path(cv::Mat & image, const std::vector<std::optional<cv::Point>> & points,
               const cv::Scalar & color, int thickness = 2)
{
  for (std::size_t i = 1; i < points.size(); ++i) {
    if (!points[i - 1] || !points[i]) continue;
    auto a = *points[i - 1], b = *points[i];
    if (cv::clipLine(image.size(), a, b)) cv::line(image, a, b, color, thickness, cv::LINE_AA);
  }
}

void draw_polygon(cv::Mat & image, const std::vector<cv::Point2f> & points,
                  const cv::Scalar & color, const cv::Point2d & display_scale)
{
  if (points.empty()) return;
  std::vector<std::optional<cv::Point>> polygon;
  polygon.reserve(points.size() + 1);
  for (const auto & p : points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
        std::abs(p.x) > 1e6 || std::abs(p.y) > 1e6) return;
    polygon.emplace_back(cv::Point(cvRound(p.x * display_scale.x), cvRound(p.y * display_scale.y)));
  }
  polygon.push_back(polygon.front());
  draw_path(image, polygon, color);
}

void draw_camera(
  cv::Mat & image, const cv::Size & source_size, const std::list<auto_aim::Armor> & detections,
  const std::optional<auto_aim::Target> & target, auto_aim::Solver & solver,
  const Projection & projection, const PlanView & view, bool pose_valid)
{
  const cv::Point2d display_scale(
    static_cast<double>(image.cols) / source_size.width,
    static_cast<double>(image.rows) / source_size.height);
  for (const auto & armor : detections) {
    draw_polygon(image, armor.points, detection_color, display_scale);
    const cv::Point origin(
      std::clamp(cvRound(armor.center.x * display_scale.x), 0, image.cols - 1),
      std::clamp(cvRound(armor.center.y * display_scale.y), std::min(18, image.rows - 1), image.rows - 1));
    text(image, fmt::format("{} {} {:.2f}", auto_aim::COLORS.at(armor.color),
      auto_aim::ARMOR_NAMES.at(armor.name), armor.confidence), origin.x, origin.y,
      detection_color, 0.6);
  }
  if (!pose_valid || !target) return;
  const Eigen::Matrix3d rotation = solver.R_gimbal2world();
  for (const auto & xyza : target->armor_xyza_list()) {
    if (!projection.pixels({xyza.head<3>()}, rotation, display_scale).front()) continue;
    draw_polygon(image,
      solver.reproject_armor(xyza.head<3>(), xyza[3], target->armor_type, target->name),
      tracked_color, display_scale);
  }
  if (!view.trace || !view.plan.control) return;
  const auto & trace = *view.trace;
  std::vector<Eigen::Vector3d> aim_path, command_path;
  const double distance = std::max(0.2, trace.aim_xyza[auto_aim::HALF_HORIZON].head<3>().norm());
  for (int i = auto_aim::HALF_HORIZON; i < auto_aim::HORIZON; ++i) {
    aim_path.push_back(trace.aim_xyza[i].head<3>());
    command_path.push_back(
      from_ypr(trace.solution(0, i), trace.solution(2, i)) * Eigen::Vector3d::UnitX() * distance);
  }
  draw_path(image, projection.pixels(aim_path, rotation, display_scale), reference_color);
  draw_path(image, projection.pixels(command_path, rotation, display_scale), command_color, 3);
  const auto aim = projection.pixels(
    {trace.aim_xyza[auto_aim::HALF_HORIZON].head<3>()}, rotation, display_scale);
  if (aim.front() && cv::Rect(0, 0, image.cols, image.rows).contains(*aim.front()))
    cv::drawMarker(image, *aim.front(), reference_color, cv::MARKER_DIAMOND, 22, 2);
  const Eigen::Vector3d current = rotation * Eigen::Vector3d::UnitX() * distance;
  const Eigen::Vector3d command =
    from_ypr(view.plan.yaw, view.plan.pitch) * Eigen::Vector3d::UnitX() * distance;
  const auto direction = projection.pixels({current, command}, rotation, display_scale);
  if (direction[0] && direction[1]) {
    auto a = *direction[0], b = *direction[1];
    if (cv::clipLine(image.size(), a, b))
      cv::arrowedLine(image, a, b, command_color, 3, cv::LINE_AA, 0, 0.15);
  }
  if (direction[1] && cv::Rect(0, 0, image.cols, image.rows).contains(*direction[1]))
    cv::drawMarker(image, *direction[1], command_color, cv::MARKER_CROSS, 26, 2);
}

void draw_curve(cv::Mat & canvas, const cv::Rect & area, const PlanView & view, int row,
                const std::string & title, std::optional<double> received)
{
  cv::rectangle(canvas, area, cv::Scalar(65, 65, 75));
  text(canvas, title + " (deg)", area.x + 10, area.y + 20);
  if (!view.trace) {
    text(canvas, "Waiting for a live MPC solution", area.x + 16, area.y + 85, muted);
    return;
  }
  const auto & trace = *view.trace;
  double low = std::min(trace.reference.row(row).minCoeff(), trace.solution.row(row).minCoeff());
  double high = std::max(trace.reference.row(row).maxCoeff(), trace.solution.row(row).maxCoeff());
  if (received) {
    if (row == 0) {
      const double center = trace.reference(0, auto_aim::HALF_HORIZON);
      *received = center + std::remainder(*received - center, 2 * CV_PI);
    }
    low = std::min(low, *received);
    high = std::max(high, *received);
  }
  const double pad = std::max((high - low) * 0.12, 0.25 / degrees);
  low -= pad;
  high += pad;
  const cv::Rect plot(area.x + 60, area.y + 35, area.width - 74, area.height - 62);
  const auto point = [&](int i, double value) {
    return cv::Point(plot.x + cvRound(i * (plot.width - 1.0) / (auto_aim::HORIZON - 1)),
      plot.y + cvRound((high - value) / (high - low) * (plot.height - 1)));
  };
  for (int i = 0; i <= 2; ++i) {
    const double value = low + (high - low) * i / 2;
    const auto p = point(0, value);
    cv::line(canvas, p, {plot.x + plot.width, p.y}, {55, 55, 65});
    text(canvas, fmt::format("{:.1f}", value * degrees), area.x + 4, p.y + 4, muted, 0.4);
  }
  for (int i = 1; i < auto_aim::HORIZON; ++i) {
    cv::line(canvas, point(i - 1, trace.reference(row, i - 1)),
      point(i, trace.reference(row, i)), reference_color, 1, cv::LINE_AA);
    cv::line(canvas, point(i - 1, trace.solution(row, i - 1)),
      point(i, trace.solution(row, i)), command_color, 2, cv::LINE_AA);
  }
  if (received)
    cv::line(canvas, point(0, *received), point(auto_aim::HORIZON - 1, *received),
      feedback_color, 1, cv::LINE_AA);
  const auto now = point(auto_aim::HALF_HORIZON, low);
  cv::line(canvas, {now.x, plot.y}, {now.x, plot.y + plot.height}, muted, 1);
  text(canvas, "-0.50 s", plot.x, area.y + area.height - 7, muted, 0.4);
  text(canvas, "0", now.x - 4, area.y + area.height - 7, muted, 0.4);
  text(canvas, "+0.49 s", plot.x + plot.width - 58, area.y + area.height - 7, muted, 0.4);
}

void draw_directions(cv::Mat & canvas, const std::optional<Eigen::Quaterniond> & received,
                     const std::optional<Eigen::Quaterniond> & command,
                     const std::optional<Eigen::Quaterniond> & armor, const std::string & control_status)
{
  text(canvas, "Directions in world | view from +Z side", 990, 680, foreground, 0.55);
  const cv::Point origin(1260, 840);
  const auto project = [&](const Eigen::Vector3d & p) {
    return origin + cv::Point(cvRound(118 * (p.y() - p.x()) / std::sqrt(2.0)),
      cvRound(118 * ((p.x() + p.y()) / std::sqrt(8.0) - 0.8660254 * p.z())));
  };
  for (int axis = 0; axis < 3; ++axis) {
    const auto end = project(Eigen::Vector3d::Unit(axis) * 1.35);
    cv::arrowedLine(canvas, origin, end, muted, 1, cv::LINE_AA);
    text(canvas, std::string("W") + "XYZ"[axis], end.x, end.y, muted);
  }
  const auto arrow = [&](const std::optional<Eigen::Quaterniond> & q,
                         const cv::Scalar & color, const std::string & label, double length) {
    if (!q || !eulers(*q)) return;
    const auto end = project(*q * Eigen::Vector3d::UnitX() * length);
    cv::arrowedLine(canvas, origin, end, color, 3, cv::LINE_AA, 0, 0.13);
    text(canvas, label, end.x + 5, end.y - 5, color, 0.48);
  };
  arrow(received, feedback_color, "RX forward", 1.10);
  arrow(command, command_color, "CMD forward", 1.30);
  arrow(armor, tracked_color, "armor normal", 0.85);
  text(canvas, "Cyan RX | Magenta command | Green armor normal", 990, 963, muted, 0.48);
  text(canvas, control_status, 990, 986, command_color, 0.5);
}

void publish_omni_markers(const std::optional<auto_aim::Target> & target, const PlanView & view,
                          bool pose_valid, const Eigen::Matrix3d & rotation)
{
  using omniscope::ColorRGBA;
  using omniscope::Marker;
  using omniscope::TransformStamped;
  using omniscope::Vector3;
  const ColorRGBA cyan{0.0f, 0.9f, 1.0f, 1.0f};
  const ColorRGBA magenta{1.0f, 0.35f, 1.0f, 1.0f};
  const ColorRGBA green{0.35f, 0.92f, 0.45f, 1.0f};
  const ColorRGBA yellow{1.0f, 0.82f, 0.25f, 1.0f};
  const ColorRGBA orange{1.0f, 0.65f, 0.2f, 1.0f};
  std::vector<Marker> markers;

  if (pose_valid) {
    const Eigen::Vector3d dir = rotation * Eigen::Vector3d::UnitX();
    Marker arrow = Marker::make_arrow(
      {0.0f, 0.0f, 0.0f}, {1.2f * static_cast<float>(dir.x()), 1.2f * static_cast<float>(dir.y()),
        1.2f * static_cast<float>(dir.z())}, cyan, 0.025f, 0.06f);
    arrow.set_ns("gimbal").set_id(0).set_frame("world").set_lifetime(0.4f);
    markers.push_back(arrow);
  }

  if (view.plan.control && view.trace) {
    const auto & trace = *view.trace;
    const Eigen::Vector3d command_dir =
      from_ypr(view.plan.yaw, view.plan.pitch) * Eigen::Vector3d::UnitX();
    Marker arrow = Marker::make_arrow(
      {0.0f, 0.0f, 0.0f}, {1.2f * static_cast<float>(command_dir.x()),
        1.2f * static_cast<float>(command_dir.y()), 1.2f * static_cast<float>(command_dir.z())},
      magenta, 0.025f, 0.06f);
    arrow.set_ns("gimbal").set_id(1).set_frame("world").set_lifetime(0.4f);
    markers.push_back(arrow);

    const double distance = std::max(0.2, trace.aim_xyza[auto_aim::HALF_HORIZON].head<3>().norm());
    std::vector<Vector3> reference_points, command_points;
    reference_points.reserve(auto_aim::HORIZON - auto_aim::HALF_HORIZON);
    command_points.reserve(auto_aim::HORIZON - auto_aim::HALF_HORIZON);
    for (int i = auto_aim::HALF_HORIZON; i < auto_aim::HORIZON; ++i) {
      const Eigen::Vector3d p = trace.aim_xyza[i].head<3>();
      reference_points.push_back(
        {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())});
      const Eigen::Vector3d c =
        from_ypr(trace.solution(0, i), trace.solution(2, i)) * Eigen::Vector3d::UnitX() * distance;
      command_points.push_back(
        {static_cast<float>(c.x()), static_cast<float>(c.y()), static_cast<float>(c.z())});
    }
    Marker reference = Marker::make_line_strip(reference_points, yellow, 0.02f);
    reference.set_ns("mpc_reference").set_id(0).set_frame("world").set_lifetime(0.4f);
    markers.push_back(std::move(reference));
    Marker command = Marker::make_line_strip(command_points, magenta, 0.03f);
    command.set_ns("mpc_command").set_id(0).set_frame("world").set_lifetime(0.4f);
    markers.push_back(std::move(command));
  }

  if (pose_valid && target) {
    const auto armors = target->armor_xyza_list();
    for (std::size_t i = 0; i < armors.size(); ++i) {
      const auto & p = armors[i];
      Marker sphere = Marker::make_sphere(
        {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())}, 0.055f,
        green);
      sphere.set_ns("target_armor").set_id(static_cast<int32_t>(i)).set_frame("world").set_lifetime(
        0.3f);
      markers.push_back(sphere);
    }
    const auto state = target->ekf_x();
    if (state.size() >= 8 && state.allFinite()) {
      Marker center = Marker::make_sphere(
        {static_cast<float>(state[0]), static_cast<float>(state[2]), static_cast<float>(state[4])},
        0.035f, orange);
      center.set_ns("target").set_id(0).set_frame("world").set_lifetime(0.3f);
      markers.push_back(center);
    }
  }

  tools::omni::markers(markers);
  TransformStamped tf;
  tf.parent = "world";
  tf.child = "base_link";
  tools::omni::tf(tf);
}

struct GuiSnapshot
{
  cv::Mat image;
  std::list<auto_aim::Armor> detections;
  std::optional<auto_aim::Target> target;
  PlanView view;
  std::optional<io::GimbalFeedback> feedback;
  std::optional<Eigen::Quaterniond> image_q;
  std::optional<Eigen::Quaterniond> armor_q;
  bool pose_valid = false;
  double speed = 0;
  double board_speed = 0;
  bool use_default = false;
  double fps = 0;
  double detection_ms = 0;
  double tracker_ms = 0;
  double read_age = 0;
  double image_age = 0;
  std::string tracker_state;
  auto_aim::DetectionTiming detect_profile;
  Clock::time_point snapshot_time{};
};

// All HighGUI drawing/window operations live on this thread. The vision loop only
// publishes the latest immutable snapshot, so slow rendering never blocks detection,
// tracking or control.
class GuiWorker
{
public:
  GuiWorker(const std::string & config_path, bool enable_control, bool detect_timing)
  : enable_control_(enable_control),
    detect_timing_(detect_timing),
    window_(enable_control ? "Auto aim MPC - FOLLOW / NO FIRE" : "Auto aim MPC - RX ONLY"),
    projection_(YAML::LoadFile(config_path)),
    solver_(config_path),
    timing_panel_(detect_timing)
  {
    const auto yaml = YAML::LoadFile(config_path);
    yaw_offset_ = yaml["yaw_offset"].as<double>();
    pitch_offset_ = yaml["pitch_offset"].as<double>();
    thread_ = std::thread([this] { run(); });
  }

  ~GuiWorker() { stop(); }

  void publish(GuiSnapshot && snapshot)
  {
    std::optional<GuiSnapshot> stale;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stale.swap(latest_);
      latest_.emplace(std::move(snapshot));
      ++latest_seq_;
    }
    condition_.notify_one();
  }

  bool should_exit() const { return exit_requested_.load(); }
  const std::string & exit_reason() const { return exit_reason_; }

  void stop()
  {
    quit_ = true;
    condition_.notify_all();
    if (thread_.joinable()) thread_.join();
  }

private:
  void fail(const std::string & reason)
  {
    exit_reason_ = reason;
    exit_requested_ = true;
    tools::logger()->error("{}", reason);
  }

  void run()
  {
    try {
      cv::namedWindow(window_, cv::WINDOW_NORMAL);
      cv::resizeWindow(window_, 1280, 800);
      window_created_ = true;

      uint64_t rendered_seq = 0;
      while (!quit_) {
        std::optional<GuiSnapshot> snapshot;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          condition_.wait_for(lock, 20ms, [&] {
            return quit_.load() || latest_seq_ != rendered_seq;
          });
          if (quit_) break;
          if (latest_ && latest_seq_ != rendered_seq) {
            snapshot.emplace(std::move(*latest_));
            latest_.reset();
            rendered_seq = latest_seq_;
          }
        }

        if (snapshot) render(*snapshot);

        const int key = cv::waitKey(1);
        if (key == 't' || key == 'T') timing_panel_.toggle();
        if (key == 'r' || key == 'R') timing_panel_.reset();
        if (key == 'q' || key == 'Q' || key == 27) {
          exit_reason_ = key == 27 ? "Esc key" : "q / Q key";
          exit_requested_ = true;
          break;
        }

        const auto now = Clock::now();
        if (window_query_enabled_ && now - last_window_check_ >= 100ms) {
          last_window_check_ = now;
          try {
            // GTK can return -1 for WND_PROP_VISIBLE even while the window is open.
            // AUTOSIZE describes window existence without treating an unmapped/minimized
            // window as closed. Arm closure detection only after a successful query.
            const double autosize = cv::getWindowProperty(window_, cv::WND_PROP_AUTOSIZE);
            if (std::isfinite(autosize) && autosize >= 0) {
              window_observed_ = true;
            } else if (window_observed_) {
              window_closed_ = true;
              exit_reason_ = "GUI window closed";
              exit_requested_ = true;
              break;
            } else {
              window_query_enabled_ = false;
              tools::logger()->warn(
                "HighGUI 不支持窗口状态查询（返回 {}），继续运行；请按 q / Esc 或 Ctrl+C 退出", autosize);
            }
          } catch (const cv::Exception & e) {
            if (window_observed_) {
              window_closed_ = true;
              exit_reason_ = "GUI window closed (window query unavailable after creation)";
              exit_requested_ = true;
              break;
            }
            window_query_enabled_ = false;
            tools::logger()->warn(
              "HighGUI 窗口状态查询不可用，继续运行；请按 q / Esc 或 Ctrl+C 退出：{}", e.what());
          }
        }
      }
    } catch (const std::exception & e) {
      fail(std::string("GUI error: ") + e.what());
    }

    timing_panel_.close();
    if (window_created_ && !window_closed_) {
      try {
        cv::destroyWindow(window_);
      } catch (const cv::Exception &) {
      }
    }
  }

  void render(GuiSnapshot & snapshot)
  {
    const cv::Size canvas_size(1600, 1000);
    const cv::Scalar canvas_background(24, 25, 30);

    std::optional<Eigen::Quaterniond> raw_q, raw_direction, command_q, pipeline_q;
    if (snapshot.pose_valid && snapshot.image_q) {
      solver_.set_R_gimbal2world(*snapshot.image_q);
      pipeline_q = Eigen::Quaterniond(solver_.R_gimbal2world());
    }
    if (snapshot.feedback) {
      raw_q = snapshot.feedback->q;
      if (eulers(*raw_q)) raw_direction = projection_.raw_in_gimbal_world(*raw_q);
    }
    if (snapshot.view.plan.control && snapshot.view.trace)
      command_q = from_ypr(snapshot.view.plan.yaw, snapshot.view.plan.pitch);

    if (canvas_.empty()) canvas_.create(canvas_size, CV_8UC3);
    canvas_.setTo(canvas_background);
    text(canvas_, fmt::format("AUTO AIM: CAMERA -> DETECTION -> TRACKER -> MPC | {} | q / Esc exit",
      enable_control_ ? "FOLLOW / FIRE OFF" : "RX ONLY"),
      16, 29, command_color, 0.65);
    const cv::Mat & image = snapshot.image;
    const double scale = std::min(960.0 / image.cols, 720.0 / image.rows);
    const cv::Size preview_size(
      std::max(1, cvRound(image.cols * scale)), std::max(1, cvRound(image.rows * scale)));
    const cv::Rect preview_area(10 + (960 - preview_size.width) / 2,
      48 + (720 - preview_size.height) / 2, preview_size.width, preview_size.height);
    cv::Mat preview = canvas_(preview_area);
    if (enable_control_) {
      image.copyTo(drawing_);
      draw_camera(drawing_, image.size(), snapshot.detections, snapshot.target, solver_, projection_,
        snapshot.view, snapshot.pose_valid);
      cv::resize(drawing_, resized_, preview_size, 0, 0, cv::INTER_AREA);
      resized_.copyTo(preview);
    } else {
      cv::resize(image, preview, preview_size, 0, 0, cv::INTER_LINEAR);
      draw_camera(preview, image.size(), snapshot.detections, snapshot.target, solver_, projection_,
        snapshot.view, snapshot.pose_valid);
    }

    const auto now = snapshot.snapshot_time;
    text(canvas_,
      fmt::format("{:.1f} FPS | detect {:.1f} ms | track {:.1f} ms | read age {:.1f} ms | image age {:.1f} ms",
        snapshot.fps, snapshot.detection_ms, snapshot.tracker_ms, snapshot.read_age, snapshot.image_age),
      22, 73, cv::Scalar(255, 255, 255), 0.55);
    const auto & detect_profile = snapshot.detect_profile;
    if (detect_timing_ && detect_profile.valid) {
      text(canvas_,
        fmt::format("pre {:.2f} | forward {:.2f} | post {:.2f} | other {:.2f} ms | T timing / R reset",
          detect_profile.preprocessing_ms(), detect_profile.ms(auto_aim::DetectStage::forward),
          detect_profile.postprocessing_ms(), detect_profile.ms(auto_aim::DetectStage::other)),
        22, 96, cv::Scalar(255, 255, 255), 0.49);
      timing_panel_.add(detect_profile);
    }
    text(canvas_, "Blue detection | Green track | Yellow aim prediction | Magenta MPC / command", 18, 795,
      foreground, 0.53);
    text(canvas_, fmt::format("TX fire request: {}", snapshot.view.tx_fire_request ? "YES" : "NO"), 18, 768,
      snapshot.view.tx_fire_request ? command_color : muted, 0.58);
    text(canvas_,
      fmt::format("Feedback: {} | matched pose: {} | mode: {}",
        snapshot.feedback ? "LIVE" : "MISSING", snapshot.pose_valid ? "YES" : "NO",
        snapshot.feedback ? gimbal_string(snapshot.feedback->mode) : "N/A"),
      990, 58, snapshot.pose_valid ? tracked_color : reference_color, 0.52);

    draw_pose(canvas_, 90, "RECEIVED RAW q (latest AB packet, body -> world)", raw_q, feedback_color);
    if (snapshot.feedback)
      text(canvas_,
        fmt::format("|q| {:.6f} | age {:.1f} ms | packet Y/P {:+.2f}/{:+.2f}",
          snapshot.feedback->q.norm(),
          std::chrono::duration<double, std::milli>(now - snapshot.feedback->received).count(),
          snapshot.feedback->state.yaw * degrees, snapshot.feedback->state.pitch * degrees),
        990, 162, muted, 0.49);
    draw_pose(canvas_, 192, "PIPELINE @ IMAGE (yaw/pitch source, roll = 0)", pipeline_q, foreground);
    draw_pose(canvas_, 282, "DESIRED GIMBAL q (MPC command; roll = 0)", command_q, command_color);
    if (command_q && snapshot.feedback) {
      text(canvas_,
        fmt::format("CMD - packet Y/P: {:+.2f} / {:+.2f} deg",
          std::remainder(snapshot.view.plan.yaw - snapshot.feedback->state.yaw, 2 * CV_PI) * degrees,
          std::remainder(snapshot.view.plan.pitch - snapshot.feedback->state.pitch, 2 * CV_PI) * degrees),
        990, 354);
      text(canvas_,
        fmt::format("CMD vel Y/P {:+.2f}/{:+.2f} deg/s | planned fire {}",
          snapshot.view.plan.yaw_vel * degrees, snapshot.view.plan.pitch_vel * degrees,
          snapshot.view.plan.fire ? "YES" : "NO"),
        990, 378, command_color, 0.49);
    }
    draw_pose(canvas_, 414, "OBSERVED ARMOR q (PnP + yaw fit, armor -> world)", snapshot.armor_q, tracked_color);
    if (snapshot.target) {
      const auto state = snapshot.target->ekf_x();
      text(canvas_,
        fmt::format("Target {} | tracker {} | detections {}",
          auto_aim::ARMOR_NAMES.at(snapshot.target->name), snapshot.tracker_state,
          snapshot.detections.size()),
        990, 492);
      text(canvas_,
        fmt::format("Filtered center XYZ {:+.3f} / {:+.3f} / {:+.3f} m",
          state[0], state[2], state[4]), 990, 516);
      text(canvas_,
        fmt::format("Filtered heading {:+.2f} deg | spin {:+.2f} rad/s",
          state[6] * degrees, state[7]), 990, 540);
    } else {
      text(canvas_,
        fmt::format("Target N/A | tracker {} | detections {}",
          snapshot.pose_valid ? snapshot.tracker_state : "WAIT FOR POSE", snapshot.detections.size()),
        990, 492, muted);
    }
    text(canvas_,
      fmt::format("Bullet speed {:.2f} m/s [{}] | board {:.2f}", snapshot.speed,
        snapshot.use_default ? "CONFIG DEFAULT" : "BOARD", snapshot.board_speed),
      990, 576, snapshot.use_default ? reference_color : foreground, 0.51);
    if (snapshot.view.trace)
      text(canvas_,
        fmt::format("Fly time {:.3f} s | source age {:.1f} ms | MPC {:.1f} ms",
          snapshot.view.trace->fly_time,
          std::chrono::duration<double, std::milli>(now - snapshot.view.source_time).count(),
          snapshot.view.solve_ms),
        990, 600, muted, 0.49);
    text(canvas_, snapshot.view.status.substr(0, 68), 990, 630,
      command_q ? tracked_color : reference_color, 0.49);
    text(canvas_,
      fmt::format("Configured offsets Y/P {:+.2f} / {:+.2f} deg", yaw_offset_, pitch_offset_),
      990, 654, muted, 0.49);
    const auto raw_angles = raw_direction ? eulers(*raw_direction) : std::nullopt;
    draw_curve(canvas_, {10, 815, 475, 180}, snapshot.view, 0, "Yaw: REF / MPC / RX",
      raw_angles ? std::optional<double>((*raw_angles)[0]) : std::nullopt);
    draw_curve(canvas_, {495, 815, 475, 180}, snapshot.view, 2, "Pitch: REF / MPC / RX",
      raw_angles ? std::optional<double>((*raw_angles)[1]) : std::nullopt);
    draw_directions(canvas_, raw_direction, command_q, snapshot.armor_q, snapshot.view.control_status);
    tools::omni::image(preview, "auto_aim_hud");
    timing_panel_.show();
    cv::imshow(window_, canvas_);
  }

  static std::string gimbal_string(io::GimbalMode mode)
  {
    switch (mode) {
      case io::GimbalMode::AUTO_AIM:
        return "AUTO_AIM";
      case io::GimbalMode::SMALL_BUFF:
        return "SMALL_BUFF";
      case io::GimbalMode::BIG_BUFF:
        return "BIG_BUFF";
      case io::GimbalMode::IDLE:
        return "IDLE";
      default:
        return "INVALID";
    }
  }

  const bool enable_control_;
  const bool detect_timing_;
  const std::string window_;
  Projection projection_;
  auto_aim::Solver solver_;
  DetectionTimingPanel timing_panel_;
  double yaw_offset_ = 0;
  double pitch_offset_ = 0;

  cv::Mat canvas_, drawing_, resized_;
  bool window_created_ = false;
  bool window_query_enabled_ = true;
  bool window_observed_ = false;
  bool window_closed_ = false;
  Clock::time_point last_window_check_{};

  std::atomic<bool> quit_ = false;
  std::atomic<bool> exit_requested_ = false;
  std::string exit_reason_;
  std::mutex mutex_;
  std::condition_variable condition_;
  std::optional<GuiSnapshot> latest_;
  uint64_t latest_seq_ = 0;
  std::thread thread_;
};

int run(const std::string & config_path, bool enable_control, bool detect_timing, bool headless,
        bool omniscope, bool allow_unlit, bool record, double record_fps)
{
  const auto yaml = YAML::LoadFile(config_path);
  const double default_speed = yaml["default_bullet_speed"].as<double>();
  if (!std::isfinite(default_speed) || default_speed < 10 || default_speed > 25)
    throw std::runtime_error("default_bullet_speed must be within 10..25 m/s for this MPC planner");
  OmniGuard omni_guard;
  const bool omni_enabled = omniscope && tools::omni::init(config_path, "auto_aim_mpc");
  if (omni_enabled) {
    tools::omni::log("INFO", "auto_aim_debug_mpc started");
    tools::omni::log("INFO", enable_control ? "control: FOLLOW / FIRE OFF" : "control: RX ONLY");
    tools::omni::log("INFO", headless ? "local GUI: headless" : "local GUI: enabled");
  }
  tools::Exiter exiter;
  // Only the opt-in planning worker can send; no IMU forwarding or navigation callbacks.
  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path, enable_control
    ? io::CameraFramePolicy::keep_queued : io::CameraFramePolicy::keep_latest);
  auto_aim::YOLO yolo(config_path, false);
  yolo.set_timing_enabled(detect_timing);
  auto_aim::Solver solver(config_path);
  auto tracker = std::make_unique<auto_aim::Tracker>(config_path, solver);
  tracker->set_allow_unlit(allow_unlit);
  PlanningWorker worker(config_path, enable_control ? &gimbal : nullptr);
  std::optional<tools::Recorder> recorder;
  if (record) {
    recorder.emplace(record_fps);
    tools::logger()->info("录像已开启：records/ 下保存 .avi 与逐帧云台四元数 .txt，帧率上限 {} Hz",
      record_fps);
  }
  tools::logger()->info("灯条未亮（extinguish）的装甲板：{}",
    allow_unlit ? "允许跟踪 / 预测 / 瞄准" : "仍按敌方颜色过滤");
  tools::logger()->info("自瞄实机可视化：{}", headless ? "无头模式，不创建窗口，终端约每秒刷新帧率"
    : (enable_control ? "已启用云台跟随，开火位始终关闭" : "仅接收串口反馈，不发送任何控制/开火帧"));
  tools::logger()->info("弹速反馈不可用时读取配置默认值 {} m/s", default_speed);
  if (detect_timing && !headless)
    tools::logger()->info("detect 分段计时已开启：T 显示/隐藏计时窗口，R 清除最近 60 帧统计");

  std::unique_ptr<GuiWorker> gui;
  if (!headless)
    gui = std::make_unique<GuiWorker>(config_path, enable_control, detect_timing);

  cv::Mat image;
  Clock::time_point image_time;
  int frame_count = 0;
  int fps_frames = 0;
  auto fps_window_start = Clock::now();
  bool had_pose = false;
  std::string exit_reason = "SIGINT / Ctrl+C";
  auto previous_frame = Clock::now();
  auto last_omni_markers = Clock::time_point{};
  std::string last_omni_tracker_state;

  while (!exiter.exit() && (!gui || !gui->should_exit())) {
    camera.read(image, image_time);
    const auto frame_read = Clock::now();
    if (image.empty()) continue;
    const auto image_q = gimbal.try_q(image_time);
    const auto feedback = gimbal.feedback();
    const bool pose_valid = image_q.has_value() && feedback.has_value();
    if (recorder && pose_valid && image_q) recorder->record(image, *image_q, image_time);
    const auto detection_start = Clock::now();
    auto detections = yolo.detect(image, frame_count++);
    const auto tracking_start = Clock::now();
    std::optional<auto_aim::Target> target;
    std::optional<Eigen::Quaterniond> armor_q;
    if (pose_valid) {
      solver.set_R_gimbal2world(*image_q);
      auto armors = detections;
      const auto targets = tracker->track(armors, image_time);
      if (!targets.empty()) {
        target = targets.front();
        const auto observed = std::find_if(armors.begin(), armors.end(), [&](const auto & armor) {
          return armor.name == target->name && armor.type == target->armor_type;
        });
        if (observed != armors.end() && observed->ypr_in_world.allFinite()) {
          const auto & ypr = observed->ypr_in_world;
          armor_q = from_ypr(ypr[0], ypr[1], ypr[2]);
        }
      }
    } else if (had_pose) {
      tracker = std::make_unique<auto_aim::Tracker>(config_path, solver);
      tracker->set_allow_unlit(allow_unlit);
    }
    had_pose = pose_valid;
    const double board_speed = feedback ? feedback->state.bullet_speed : 0;
    const bool use_default = !std::isfinite(board_speed) || board_speed < 10 || board_speed > 25;
    const double speed = use_default ? default_speed : board_speed;
    const std::string tracker_state = tracker->state();
    worker.submit(target, image_time, pose_valid, tracker_state == "tracking", speed,
      feedback ? feedback->generation : 0);
    const auto tracking_finish = Clock::now();
    const auto snapshot_time = Clock::now();
    const double frame_seconds = std::chrono::duration<double>(snapshot_time - previous_frame).count();
    previous_frame = snapshot_time;
    const double inst_fps = frame_seconds > 0 ? 1 / frame_seconds : 0;
    const double detection_ms =
      std::chrono::duration<double, std::milli>(tracking_start - detection_start).count();
    const double tracker_ms =
      std::chrono::duration<double, std::milli>(tracking_finish - tracking_start).count();
    const double read_age = std::chrono::duration<double, std::milli>(frame_read - image_time).count();
    const double image_age =
      std::chrono::duration<double, std::milli>(snapshot_time - image_time).count();

    std::optional<PlanView> view;
    if (!headless || omni_enabled) {
      view = worker.view();
      if (!pose_valid || !target || view->source_time == Clock::time_point{} ||
          snapshot_time - view->source_time > 250ms) {
        view->plan = {};
        view->trace.reset();
        view->status = !pose_valid ? "No image-matched pose: planning paused" :
          (!target ? "No tracked target" : "Waiting for a fresh MPC result");
      }
    }

    if (omni_enabled) {
      nlohmann::json data;
      data["fps"] = inst_fps;
      data["detect_ms"] = detection_ms;
      data["tracker_ms"] = tracker_ms;
      data["read_age_ms"] = read_age;
      data["image_age_ms"] = image_age;
      data["bullet_speed"] = speed;
      data["board_bullet_speed"] = board_speed;
      data["use_default_speed"] = use_default ? 1 : 0;
      data["pose_valid"] = pose_valid ? 1 : 0;
      if (feedback) {
        data["feedback_age_ms"] =
          std::chrono::duration<double, std::milli>(snapshot_time - feedback->received).count();
        data["gimbal_yaw_deg"] = feedback->state.yaw * degrees;
        data["gimbal_pitch_deg"] = feedback->state.pitch * degrees;
        data["gimbal_yaw_vel_deg_s"] = feedback->state.yaw_vel * degrees;
        data["gimbal_pitch_vel_deg_s"] = feedback->state.pitch_vel * degrees;
        data["bullet_count"] = feedback->state.bullet_count;
      }
      if (view && view->plan.control && view->trace) {
        const auto & plan = view->plan;
        data["cmd_yaw_deg"] = plan.yaw * degrees;
        data["cmd_pitch_deg"] = plan.pitch * degrees;
        data["cmd_yaw_vel_deg_s"] = plan.yaw_vel * degrees;
        data["cmd_pitch_vel_deg_s"] = plan.pitch_vel * degrees;
        data["cmd_yaw_acc_deg_s2"] = plan.yaw_acc * degrees;
        data["cmd_pitch_acc_deg_s2"] = plan.pitch_acc * degrees;
        data["planned_fire"] = plan.fire ? 1 : 0;
        data["fly_time_s"] = view->trace->fly_time;
        data["mpc_solve_ms"] = view->solve_ms;
        data["mpc_source_age_ms"] =
          std::chrono::duration<double, std::milli>(snapshot_time - view->source_time).count();
        if (feedback) {
          data["err_yaw_deg"] =
            std::remainder(plan.yaw - feedback->state.yaw, 2 * CV_PI) * degrees;
          data["err_pitch_deg"] =
            std::remainder(plan.pitch - feedback->state.pitch, 2 * CV_PI) * degrees;
        }
      }
      if (target) {
        const auto state = target->ekf_x();
        if (state.size() >= 11) {
          data["target_x"] = state[0];
          data["target_y"] = state[2];
          data["target_z"] = state[4];
          data["target_vx"] = state[1];
          data["target_vy"] = state[3];
          data["target_vz"] = state[5];
          data["target_yaw_deg"] = state[6] * degrees;
          data["target_spin_rad_s"] = state[7];
          data["target_radius_m"] = state[8];
          data["target_radius_offset_m"] = state[9];
          data["target_height_offset_m"] = state[10];
          data["target_distance_m"] =
            std::sqrt(state[0] * state[0] + state[2] * state[2] + state[4] * state[4]);
        }
        const auto & ekf_data = target->ekf().data;
        const auto ekf_value = [&](const char * key) {
          const auto it = ekf_data.find(key);
          return it != ekf_data.end() ? it->second : 0.0;
        };
        data["ekf_residual_yaw_deg"] = ekf_value("residual_yaw") * degrees;
        data["ekf_residual_pitch_deg"] = ekf_value("residual_pitch") * degrees;
        data["ekf_residual_distance_m"] = ekf_value("residual_distance");
        data["ekf_residual_angle_deg"] = ekf_value("residual_angle") * degrees;
        data["ekf_nis"] = ekf_value("nis");
        data["ekf_nees"] = ekf_value("nees");
        data["ekf_recent_nis_failure_rate"] = ekf_value("recent_nis_failures");
        data["ekf_nis_fail"] = ekf_value("nis_fail");
        data["ekf_nees_fail"] = ekf_value("nees_fail");
      }
      if (detect_timing) {
        const auto & profile = yolo.timing();
        if (profile.valid) {
          data["detect_pre_ms"] = profile.preprocessing_ms();
          data["detect_forward_ms"] = profile.ms(auto_aim::DetectStage::forward);
          data["detect_post_ms"] = profile.postprocessing_ms();
          data["detect_other_ms"] = profile.ms(auto_aim::DetectStage::other);
          data["detect_total_ms"] = profile.total_ms;
        }
      }

      struct ArmorObservation
      {
        const auto_aim::Armor * armor;
        Eigen::Vector3d ypd;
        double center_distance;
      };
      std::vector<ArmorObservation> observations;
      if (pose_valid) {
        const cv::Point2f image_center(image.cols / 2.0f, image.rows / 2.0f);
        observations.reserve(detections.size());
        for (const auto & armor : detections) {
          const auto xyz_in_gimbal = solver.solve_gimbal_xyz(armor);
          if (!xyz_in_gimbal) continue;
          const Eigen::Vector3d ypd = tools::xyz2ypd(*xyz_in_gimbal);
          if (!ypd.allFinite()) continue;
          observations.push_back({&armor, ypd, cv::norm(armor.center - image_center)});
        }
        std::sort(
          observations.begin(), observations.end(), [](const auto & a, const auto & b) {
            return a.center_distance < b.center_distance;
          });
      }
      data["obs_armor_count"] = static_cast<int>(observations.size());
      constexpr std::size_t max_obs_armors = 8;
      for (std::size_t i = 0; i < std::min(observations.size(), max_obs_armors); ++i) {
        const auto & obs = observations[i];
        const std::string prefix = fmt::format("obs_armor{}", i);
        data[prefix + "_yaw_deg"] = obs.ypd[0] * degrees;
        data[prefix + "_pitch_deg"] = obs.ypd[1] * degrees;
        data[prefix + "_distance_m"] = obs.ypd[2];
        data[prefix + "_confidence"] = obs.armor->confidence;
        data[prefix + "_name"] = static_cast<int>(obs.armor->name);
        data[prefix + "_type"] = static_cast<int>(obs.armor->type);
        if (i == 0) {
          data["obs_armor_yaw_deg"] = obs.ypd[0] * degrees;
          data["obs_armor_pitch_deg"] = obs.ypd[1] * degrees;
          data["obs_armor_distance_m"] = obs.ypd[2];
        }
      }
      tools::omni::plot(data);
      tools::omni::image(image, "camera_feed");
      if (snapshot_time - last_omni_markers >= 50ms) {
        publish_omni_markers(target, view ? *view : PlanView{}, pose_valid,
          solver.R_gimbal2world());
        last_omni_markers = snapshot_time;
      }
      if (tracker_state != last_omni_tracker_state) {
        tools::omni::log("INFO", fmt::format("tracker -> {}", tracker_state));
        last_omni_tracker_state = tracker_state;
      }
    }

    if (headless) {
      ++fps_frames;
      const double elapsed = std::chrono::duration<double>(snapshot_time - fps_window_start).count();
      if (elapsed >= 1.0) {
        tools::logger()->info("FPS {:.1f} | detect {:.1f} ms | track {:.1f} ms | image age {:.1f} ms",
          fps_frames / elapsed, detection_ms, tracker_ms, image_age);
        fps_frames = 0;
        fps_window_start = snapshot_time;
      }
      continue;
    }

    GuiSnapshot snapshot;
    snapshot.image = image;
    snapshot.detections = std::move(detections);
    snapshot.target = std::move(target);
    snapshot.view = std::move(*view);
    snapshot.feedback = feedback;
    snapshot.image_q = image_q;
    snapshot.armor_q = armor_q;
    snapshot.pose_valid = pose_valid;
    snapshot.speed = speed;
    snapshot.board_speed = board_speed;
    snapshot.use_default = use_default;
    snapshot.fps = inst_fps;
    snapshot.detection_ms = detection_ms;
    snapshot.tracker_ms = tracker_ms;
    snapshot.read_age = read_age;
    snapshot.image_age = image_age;
    snapshot.tracker_state = tracker_state;
    if (detect_timing) snapshot.detect_profile = yolo.timing();
    snapshot.snapshot_time = snapshot_time;
    gui->publish(std::move(snapshot));
  }
  if (gui) {
    gui->stop();
    if (gui->should_exit()) exit_reason = gui->exit_reason();
  }
  worker.stop();
  tools::logger()->info("自瞄可视化正常退出：{}，已处理 {} 帧", exit_reason, frame_count);
  return 0;
}
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto config_path = cli.get<std::string>(0);
  const auto enable_control = cli.get<bool>("enable-control");
  const auto detect_timing = cli.get<bool>("detect-timing");
  const auto headless = cli.get<bool>("headless");
  const auto omniscope = cli.get<bool>("omniscope");
  const auto allow_unlit = cli.get<bool>("allow-unlit");
  const auto record = cli.get<bool>("record");
  const auto record_fps = cli.get<double>("record-fps");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }
  if (!std::isfinite(record_fps) || record_fps <= 0) {
    tools::logger()->error("record-fps 必须为正数，当前为 {}", record_fps);
    return 1;
  }
  try {
    return run(config_path, enable_control, detect_timing, headless, omniscope, allow_unlit, record,
      record_fps);
  } catch (const std::exception & e) {
    tools::logger()->error("自瞄可视化退出：{}", e.what());
    return 1;
  }
}
