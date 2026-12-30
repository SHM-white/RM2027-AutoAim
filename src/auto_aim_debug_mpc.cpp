#include <Eigen/Geometry>
#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <deque>
#include <list>
#include <memory>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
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
  "{export-csv     |                     | 退出时将 detect 耗时窗口导出为 CSV 的路径}"
  "{summary-json   |                     | 退出时将跟踪统计摘要写入 JSON 文件}"
  "{max-frames     |                     | 处理 N 帧后退出（正整数，默认不限） }"
  "{target-fps     | 100.0               | detect 耗时面板的目标帧率（正数） }"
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
const cv::Scalar command_color(230, 90, 235);
const cv::Scalar warning_color(65, 185, 255);
const cv::Scalar error_color(95, 95, 255);
const cv::Scalar card_background(30, 32, 39);
const cv::Scalar card_border(62, 66, 78);
const cv::Scalar grid_color(52, 55, 66);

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

// Bounds let variable-width telemetry stay inside its column.
void label(cv::Mat & image, const std::string & value, int x, int y, int width,
           const cv::Scalar & color = foreground, double scale = 0.46, double align = 0)
{
  const int pixels = cv::getTextSize(value, cv::FONT_HERSHEY_SIMPLEX, scale, 1, nullptr).width;
  if (pixels > width) scale *= static_cast<double>(width - 1) / pixels;
  text(image, value, x + cvRound(align * std::max(0, width - pixels)), y, color, scale);
}

void pill(cv::Mat & image, const cv::Rect & box, const std::string & value,
          const cv::Scalar & color, double scale = 0.43)
{
  cv::rectangle(image, box, card_background * 0.86 + color * 0.14, cv::FILLED);
  label(image, value, box.x + 5, box.y + box.height / 2 + 5, box.width - 10, color, scale, 0.5);
}

void card(cv::Mat & image, int y, int height, const std::string & title, const cv::Scalar & accent)
{
  const cv::Rect area(980, y, 610, height);
  cv::rectangle(image, area, card_background, cv::FILLED);
  cv::rectangle(image, area, card_border);
  cv::rectangle(image, {992, y + 8, 4, 16}, accent, cv::FILLED);
  text(image, title, 1005, y + 21, foreground, 0.51);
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
    else if (feedback->generation != input.generation)
      output.control_status = "TX STOP: serial reconnected";
    else if (!current_input)
      output.control_status = "TX STOP: target epoch changed";
    else if (!input.pose_valid || input.t == Clock::time_point{} || now - input.t > 250ms)
      output.control_status = "TX STOP: image / pose missing or stale";
    else if (!input.target || !input.tracking_ready)
      output.control_status = "TX STOP: target is not TRACKING/COAST";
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
          std::optional<Eigen::Vector2d> actual_gimbal_yp;
          if (control_gimbal_) {
            const auto state = control_gimbal_->state();
            actual_gimbal_yp.emplace(state.yaw, state.pitch);
          }
          output.plan = planner_.plan(input.target, input.bullet_speed, actual_gimbal_yp);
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
    if (k.size() != 9 || r.size() != 9 || t.size() != 3 || d.empty())
      throw std::runtime_error("Invalid camera / gimbal calibration dimensions");
    camera_matrix_ = cv::Mat(3, 3, CV_64F, const_cast<double *>(k.data())).clone();
    distortion_ = cv::Mat(d).clone();
    camera2gimbal_ = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(r.data());
    translation_ = Eigen::Map<const Eigen::Vector3d>(t.data());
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
  Eigen::Matrix3d camera2gimbal_;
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
  bool use_default = false;
  double fps = 0;
  double detection_ms = 0;
  double tracker_ms = 0;
  double image_age = 0;
  std::optional<double> nis, nis_fail_rate, res_yaw_deg, res_pitch_deg;
  std::string tracker_state;
  auto_aim::DetectionTiming detect_profile;
  Clock::time_point snapshot_time{};
};

// All HighGUI drawing/window operations live on this thread. The vision loop only
// publishes the latest immutable snapshot, so slow rendering never blocks detection,
// tracking or control.
void export_timing_csv(DetectionTimingPanel & panel, const std::string & path)
{
  if (path.empty()) return;
  const auto parent = std::filesystem::path(path).parent_path();
  std::error_code ec;
  if (!parent.empty()) std::filesystem::create_directories(parent, ec);
  if (ec) {
    tools::logger()->warn("无法创建 CSV 目录 {}：{}", parent.string(), ec.message());
  } else if (panel.export_csv(path)) {
    tools::logger()->info("detect 耗时已导出至 {}", path);
  } else {
    tools::logger()->warn("detect 耗时数据为空或写入失败：{}", path);
  }
}

class GuiWorker
{
public:
  GuiWorker(const std::string & config_path, bool enable_control, bool detect_timing,
            double target_fps, const std::string & export_csv_path)
  : enable_control_(enable_control),
    detect_timing_(detect_timing),
    export_csv_path_(export_csv_path),
    window_(enable_control ? "Auto aim MPC - FOLLOW / NO FIRE" : "Auto aim MPC - RX ONLY"),
    projection_(YAML::LoadFile(config_path)),
    solver_(config_path),
    timing_panel_(detect_timing)
  {
    timing_panel_.set_target_fps(target_fps);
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

      uint64_t consumed_seq = 0;
      Clock::time_point last_render{};
      bool force_redraw = false;
      while (true) {
        std::optional<GuiSnapshot> snapshot;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          condition_.wait_for(lock, 20ms, [&] {
            return quit_.load() || latest_seq_ != consumed_seq;
          });
          // Consume the last published timing sample before exporting on shutdown.
          if (quit_ && !latest_) break;
          if (latest_ && latest_seq_ != consumed_seq) {
            snapshot.emplace(std::move(*latest_));
            latest_.reset();
            consumed_seq = latest_seq_;
          }
        }

        if (snapshot) {
          push_history(*snapshot);
          if (detect_timing_ && snapshot->detect_profile.valid)
            timing_panel_.add(snapshot->detect_profile);
          if (last_render == Clock::time_point{} || force_redraw || Clock::now() - last_render >= 33ms) {
            render(*snapshot);
            last_render = Clock::now();
            force_redraw = false;
          }
        }

        const int key = cv::waitKey(1);
        if (key == 't' || key == 'T') {
          timing_panel_.toggle();
          force_redraw = true;
        }
        if (key == 'e' || key == 'E') {
          const auto path = fmt::format("logs/detect_timing_{}.csv", std::time(nullptr));
          export_timing_csv(timing_panel_, path);
        }
        if (key == 'h' || key == 'H') {
          horizon_ = !horizon_;
          scales_ = {};
          force_redraw = true;
        }
        if (key == 'd' || key == 'D') {
          details_ = !details_;
          force_redraw = true;
        }
        if (key == 'r' || key == 'R') {
          timing_panel_.reset();
          history_.clear();
          scales_ = {};
          force_redraw = true;
        }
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

    export_timing_csv(timing_panel_, export_csv_path_);
    timing_panel_.close();
    if (window_created_ && !window_closed_) {
      try {
        cv::destroyWindow(window_);
      } catch (const cv::Exception &) {
      }
    }
  }

  struct HistorySample
  {
    double t_s = 0;
    bool has_rx = false;
    double rx_yaw_deg = 0, rx_pitch_deg = 0;
    bool has_cmd = false;
    double ref_yaw_deg = 0, ref_pitch_deg = 0, cmd_yaw_deg = 0, cmd_pitch_deg = 0;

    double error(bool yaw) const
    {
      return yaw ? std::remainder(cmd_yaw_deg - rx_yaw_deg, 360.0) : cmd_pitch_deg - rx_pitch_deg;
    }
  };

  struct PlotScale
  {
    double lo = 0, hi = 0;

    void update(double low, double high)
    {
      const double mid = (low + high) * 0.5;
      const double half = std::max(1.0, (high - low) * 0.65);
      if (hi == lo) {
        lo = mid - half;
        hi = mid + half;
      } else {
        lo = std::min(mid - half, lo + 0.08 * (mid - half - lo));
        hi = std::max(mid + half, hi + 0.08 * (mid + half - hi));
      }
    }
  };

  static double unwrap(double angle, double anchor)
  {
    return anchor + std::remainder(angle - anchor, 360.0);
  }

  void push_history(const GuiSnapshot & snapshot)
  {
    HistorySample sample;
    sample.t_s = std::chrono::duration<double>(snapshot.snapshot_time.time_since_epoch()).count();
    while (!history_.empty() && (history_.front().t_s < sample.t_s - 4.0 || history_.size() >= 600))
      history_.pop_front();

    const auto & view = snapshot.view;
    if (snapshot.feedback) {
      const auto & state = snapshot.feedback->state;
      sample.has_rx = std::isfinite(state.yaw) && std::isfinite(state.pitch);
      sample.rx_yaw_deg = state.yaw * degrees;
      sample.rx_pitch_deg = state.pitch * degrees;
    }
    if (view.plan.control && view.trace) {
      sample.has_cmd = true;
      sample.ref_yaw_deg = view.trace->reference(0, auto_aim::HALF_HORIZON) * degrees;
      sample.ref_pitch_deg = view.trace->reference(2, auto_aim::HALF_HORIZON) * degrees;
      sample.cmd_yaw_deg = view.plan.yaw * degrees;
      sample.cmd_pitch_deg = view.plan.pitch * degrees;
    }

    // Use the same turn for newly available signals, including after an RX or MPC gap.
    const auto prev = std::find_if(history_.rbegin(), history_.rend(), [](const auto & item) {
      return item.has_rx || item.has_cmd;
    });
    if (sample.has_rx && prev != history_.rend())
      sample.rx_yaw_deg = unwrap(sample.rx_yaw_deg, prev->has_rx ? prev->rx_yaw_deg : prev->cmd_yaw_deg);
    if (sample.has_cmd) {
      if (prev != history_.rend() && prev->has_cmd) {
        sample.cmd_yaw_deg = unwrap(sample.cmd_yaw_deg, prev->cmd_yaw_deg);
        sample.ref_yaw_deg = unwrap(sample.ref_yaw_deg, prev->ref_yaw_deg);
      } else {
        if (sample.has_rx) sample.cmd_yaw_deg = unwrap(sample.cmd_yaw_deg, sample.rx_yaw_deg);
        sample.ref_yaw_deg = unwrap(sample.ref_yaw_deg, sample.cmd_yaw_deg);
      }
    }
    history_.push_back(sample);
  }

  std::deque<HistorySample> horizon_samples(const PlanView & view) const
  {
    std::deque<HistorySample> samples;
    if (!view.trace) return samples;
    const auto & trace = *view.trace;
    const auto & live = history_.back();
    double cmd = live.cmd_yaw_deg, ref = live.ref_yaw_deg;
    for (int i = 0; i < auto_aim::HORIZON; ++i) {
      const double t = (i - auto_aim::HALF_HORIZON) * auto_aim::DT;
      cmd = unwrap(trace.solution(0, i) * degrees, cmd);
      ref = unwrap(trace.reference(0, i) * degrees, ref);
      samples.push_back({t, live.has_rx, live.rx_yaw_deg, live.rx_pitch_deg, true,
        ref, trace.reference(2, i) * degrees, cmd, trace.solution(2, i) * degrees});
    }
    return samples;
  }

  void draw_error_badge(cv::Mat & panel, bool yaw) const
  {
    double sum = 0;
    int count = 0;
    for (const auto & sample : history_) {
      if (!sample.has_cmd || !sample.has_rx) continue;
      const double err = sample.error(yaw);
      sum += err * err;
      ++count;
    }
    const auto & live = history_.back();
    const auto error = live.has_rx && live.has_cmd ? fmt::format("{:+.2f}", live.error(yaw)) : "--";
    const double rmse = count ? std::sqrt(sum / count) : 0;
    const auto color = !count ? muted : rmse < 0.8 ? tracked_color :
      rmse < 2.0 ? reference_color : error_color;
    pill(panel, {221, 5, 247, 23}, fmt::format("ERR {} | RMSE {} deg", error,
      count ? fmt::format("{:.2f}", rmse) : "--"), color, 0.45);
  }

  void draw_curve(const cv::Rect & area, const std::deque<HistorySample> & samples, bool yaw)
  {
    auto panel = canvas_(area);
    panel.setTo(card_background);
    cv::rectangle(panel, {0, 0, panel.cols, panel.rows}, cv::Scalar(68, 72, 86));
    const std::string title = yaw ? "YAW" : "PITCH";
    label(panel, title + (horizon_ ? " MPC HORIZON (deg)" : " TRACKING (deg)"),
      10, 21, 205, foreground, 0.49);
    draw_error_badge(panel, yaw);
    pill(panel, {65, 32, 50, 19}, "REF", reference_color);
    pill(panel, {120, 32, 52, 19}, "CMD", command_color);
    pill(panel, {177, 32, 44, 19}, "RX", feedback_color);
    label(panel, horizon_ ? "RX held at t=0  |  RMSE 4s" : "LIVE  /  4s",
      230, 46, 233, muted, 0.4, 1);

    const auto values = [yaw](const HistorySample & s) {
      return std::array<double, 3>{yaw ? s.ref_yaw_deg : s.ref_pitch_deg,
        yaw ? s.cmd_yaw_deg : s.cmd_pitch_deg, yaw ? s.rx_yaw_deg : s.rx_pitch_deg};
    };
    double low = 0, high = 0;
    bool have_data = false;
    for (const auto & sample : samples) {
      const auto v = values(sample);
      for (int k = 0; k < 3; ++k) {
        if (!(k == 2 ? sample.has_rx : sample.has_cmd)) continue;
        low = have_data ? std::min(low, v[k]) : v[k];
        high = have_data ? std::max(high, v[k]) : v[k];
        have_data = true;
      }
    }
    if (!have_data) {
      text(panel, horizon_ ? "Waiting for MPC solution" : "Waiting for telemetry", 115, 118, muted);
      return;
    }
    auto & scale = scales_[yaw ? 0 : 1];
    scale.update(low, high);
    constexpr int left = 65, right = 454, top = 62, bottom = 168;
    const double t0 = horizon_ ? samples.front().t_s : history_.back().t_s - 4.0;
    const double t1 = samples.back().t_s;
    const auto x_at = [&](double t) { return left + cvRound((t - t0) * (right - left) / (t1 - t0)); };
    const auto y_at = [&](double v) {
      return top + cvRound((scale.hi - v) * (bottom - top) / (scale.hi - scale.lo));
    };
    for (int i = 0; i <= 4; ++i) {
      const double v = scale.hi - (scale.hi - scale.lo) * i / 4;
      const int y = y_at(v);
      cv::line(panel, {left, y}, {right, y}, grid_color);
      label(panel, fmt::format("{:.2f}", v), 4, y + 4, left - 11, muted, 0.41, 1);
      const double tick = horizon_ ? (i == 4 ? t1 : (i - 2) * 0.25) : t0 + i;
      const int x = x_at(tick);
      cv::line(panel, {x, top}, {x, bottom}, horizon_ && i == 2 ? muted : grid_color);
      const auto stamp = horizon_ && i != 2 ? fmt::format("{:+.2f}s", tick) :
        fmt::format("{}s", horizon_ ? 0 : i - 4);
      label(panel, stamp, std::min(x - 31, panel.cols - 65), 186, 62, muted, 0.4, 0.5);
    }

    const std::array<cv::Scalar, 3> colors{reference_color, command_color, feedback_color};
    for (int k = 0; k < 3; ++k) {
      std::optional<cv::Point> last;
      for (const auto & sample : samples) {
        if (!(k == 2 ? sample.has_rx : sample.has_cmd)) {
          last.reset();
          continue;
        }
        const cv::Point p(x_at(sample.t_s), y_at(values(sample)[k]));
        if (last && (k != 0 || (p.x - left) % 10 < 6))
          cv::line(panel, *last, p, colors[k], k == 0 ? 1 : 2, cv::LINE_AA);
        last = p;
      }
      if (last) cv::circle(panel, *last, 4, colors[k], cv::FILLED, cv::LINE_AA);
    }
  }

  void draw_system(const GuiSnapshot & s)
  {
    card(canvas_, 44, 142, "SYSTEM & PIPELINE", feedback_color);
    const auto & status = s.view.control_status;
    const bool follow = status == "TX FOLLOW";
    const bool coast = s.tracker_state == "temp_lost";
    const bool tracking = s.tracker_state == "tracking";
    const bool detecting = s.tracker_state == "detecting";
    pill(canvas_, {993, 73, 124, 23}, follow ? "TX FOLLOW" : "TX STOP",
      follow ? tracked_color : enable_control_ ? error_color : warning_color);
    pill(canvas_, {1125, 73, 122, 23}, tracking ? "TRACKING" : coast ? "COAST" :
      detecting ? "DETECT" : "LOST", tracking ? tracked_color : coast || detecting ? warning_color : muted);
    const std::string mode = s.feedback ? gimbal_string(s.feedback->mode) : "--";
    pill(canvas_, {1255, 73, 181, 23}, "MODE: " + mode, foreground);
    pill(canvas_, {1444, 73, 133, 23}, s.view.tx_fire_request ? "FIRE: ON" : "FIRE: OFF",
      s.view.tx_fire_request ? error_color : muted);
    if (!follow) {
      const std::string reason = status.rfind("TX STOP: ", 0) == 0 ? status.substr(9) : status;
      label(canvas_, reason, 994, 114, 582, warning_color, 0.43);
    }

    const auto metric = [&](int x, int y, int width, const std::string & name,
                            const std::string & value, const cv::Scalar & color = foreground) {
      text(canvas_, name, x, y, muted, 0.41);
      label(canvas_, value, x + 59, y, width - 59, color, 0.45, 1);
    };
    text(canvas_, "FPS", 994, 142, muted, 0.45);
    label(canvas_, fmt::format("{:.1f}", s.fps), 1032, 143, 82, feedback_color, 0.68, 1);
    metric(994, 172, 120, "Img Age", fmt::format("{:.1f} ms", s.image_age));
    metric(1130, 142, 123, "Detect", fmt::format("{:.2f} ms", s.detection_ms));
    metric(1130, 172, 123, "FB Age", s.feedback ? fmt::format("{:.1f} ms",
      std::chrono::duration<double, std::milli>(s.snapshot_time - s.feedback->received).count()) : "--");
    metric(1269, 142, 131, "Track", fmt::format("{:.2f} ms", s.tracker_ms));
    metric(1269, 172, 131, "Fly Time", s.view.trace ?
      fmt::format("{:.1f} ms", s.view.trace->fly_time * 1000) : "--");
    metric(1416, 142, 160, "MPC", s.view.trace ? fmt::format("{:.2f} ms", s.view.solve_ms) : "--");
    metric(1416, 172, 160, "Bullet", fmt::format("{:.2f} m/s {}", s.speed,
      s.use_default ? "DEF" : "BOARD"), s.use_default ? warning_color : foreground);
  }

  void draw_gimbal(const GuiSnapshot & s)
  {
    card(canvas_, 196, 168, "GIMBAL & TRACKING", command_color);
    const auto & live = history_.back();
    const std::array<int, 4> columns{1069, 1198, 1327, 1456};
    const std::array<std::string, 4> headers{"RX(deg)", "CMD(deg)", "ERR(deg)", "VEL(d/s)"};
    text(canvas_, "AXIS", 994, 242, muted, 0.43);
    for (int i = 0; i < 4; ++i)
      label(canvas_, headers[i], columns[i], 242, 118, muted, 0.43, 1);
    cv::line(canvas_, {994, 249}, {1575, 249}, card_border);
    const auto row = [&](bool yaw, int y) {
      text(canvas_, yaw ? "YAW" : "PITCH", 994, y, foreground, 0.49);
      const auto cell = [&](int col, double value, const cv::Scalar & color) {
        label(canvas_, std::isfinite(value) ? fmt::format("{:+.2f}", value) : "--",
          columns[col], y, 118, color, 0.52, 1);
      };
      cell(0, live.has_rx ? (yaw ? s.feedback->state.yaw : s.feedback->state.pitch) * degrees : NAN,
        feedback_color);
      cell(1, live.has_cmd ? (yaw ? s.view.plan.yaw : s.view.plan.pitch) * degrees : NAN,
        command_color);
      cell(2, live.has_cmd && live.has_rx ? live.error(yaw) : NAN, foreground);
      cell(3, live.has_rx ? (yaw ? s.feedback->state.yaw_vel : s.feedback->state.pitch_vel) * degrees :
        NAN, feedback_color);
    };
    row(true, 270);
    row(false, 294);
    cv::line(canvas_, {994, 303}, {1575, 303}, card_border);
    label(canvas_, fmt::format("Offsets Y/P: {:+.2f} / {:+.2f} deg", yaw_offset_, pitch_offset_),
      994, 325, 269, muted);
    label(canvas_, s.pose_valid ? "Pipe Pose: YES" : "Pipe Pose: NO", 1280, 325, 139,
      s.pose_valid ? tracked_color : warning_color);
    label(canvas_, fmt::format("Detections: {}", s.detections.size()), 1432, 325, 144, foreground, 0.46, 1);
    if (details_) {
      const auto raw = s.feedback ? fmt::format("{:+.5f}   {:+.5f}   {:+.5f}   {:+.5f}",
        s.feedback->q.w(), s.feedback->q.x(), s.feedback->q.y(), s.feedback->q.z()) : "--";
      label(canvas_, "RAW q (wxyz)   " + raw, 994, 351, 580, feedback_color, 0.45);
    }
  }

  void draw_target(const GuiSnapshot & s)
  {
    card(canvas_, 374, 170, "TARGET EKF STATE", tracked_color);
    if (!s.target) {
      label(canvas_, "NO TARGET", 1320, 395, 255, muted, 0.48, 1);
      label(canvas_, s.view.status, 996, 468, 578, muted, 0.5, 0.5);
      return;
    }
    label(canvas_, fmt::format("TARGET: {}", auto_aim::ARMOR_NAMES.at(s.target->name)),
      1320, 395, 255, tracked_color, 0.48, 1);
    const auto state = s.target->ekf_x();
    const auto pair = [&](int y, const std::string & name, const std::string & value,
                          const std::string & other, const std::string & number) {
      text(canvas_, name, 994, y, muted, 0.44);
      label(canvas_, value, 1093, y, 228, foreground, 0.47);
      text(canvas_, other, 1345, y, muted, 0.44);
      label(canvas_, number, 1424, y, 151, foreground, 0.47, 1);
    };
    if (state.size() >= 10) {
      pair(426, "Center XYZ", fmt::format("{:+.2f} / {:+.2f} / {:+.2f} m", state[0], state[2], state[4]),
        "Dist", fmt::format("{:.2f} m", std::hypot(state[0], state[2], state[4])));
      pair(454, "Vel Vxy", fmt::format("{:+.2f} / {:+.2f} m/s", state[1], state[3]),
        "Spin w", fmt::format("{:+.2f} rad/s", state[7]));
      pair(482, "Radius r", fmt::format("{:.3f} m (dr {:+.3f})", state[8], state[9]),
        "Heading", fmt::format("{:+.1f} deg", state[6] * degrees));
    }
    cv::line(canvas_, {994, 495}, {1575, 495}, card_border);
    text(canvas_, "EKF Health", 994, 524, muted, 0.44);
    const auto health = !s.nis_fail_rate ? muted : *s.nis_fail_rate < 0.2 ? tracked_color :
      *s.nis_fail_rate < 0.35 ? reference_color : error_color;
    pill(canvas_, {1093, 505, 218, 27}, fmt::format("NIS {} | Fail {}",
      s.nis ? fmt::format("{:.2f}", *s.nis) : "--",
      s.nis_fail_rate ? fmt::format("{:.0f}%", *s.nis_fail_rate * 100) : "--"), health, 0.46);
    label(canvas_, fmt::format("Res Y/P: {} / {} deg",
      s.res_yaw_deg ? fmt::format("{:+.2f}", *s.res_yaw_deg) : "--",
      s.res_pitch_deg ? fmt::format("{:+.2f}", *s.res_pitch_deg) : "--"),
      1322, 524, 253, foreground, 0.45, 1);
  }

  void draw_orientation(const GuiSnapshot & s)
  {
    card(canvas_, 554, 436, "ORIENTATION MONITOR", reference_color);
    pill(canvas_, {1263, 560, 65, 22}, "RX", feedback_color);
    pill(canvas_, {1336, 560, 68, 22}, "CMD", command_color);
    pill(canvas_, {1412, 560, 164, 22}, "ARMOR NORMAL", tracked_color);
    cv::line(canvas_, {1285, 599}, {1285, 935}, card_border);
    label(canvas_, "YAW  /  TOP VIEW", 992, 613, 281, foreground, 0.48, 0.5);
    label(canvas_, "PITCH  /  SIDE VIEW", 1296, 613, 281, foreground, 0.48, 0.5);

    // OpenCV angles start on the right and increase clockwise in image coordinates.
    const auto polar = [](cv::Point origin, double angle, int length) {
      return origin + cv::Point(cvRound(length * std::cos(angle / degrees)),
        cvRound(length * std::sin(angle / degrees)));
    };
    const auto arrow = [&](cv::Point origin, double angle, int length, const cv::Scalar & color) {
      cv::arrowedLine(canvas_, origin, polar(origin, angle, length), color, 3, cv::LINE_AA, 0, 0.13);
    };
    const auto & live = history_.back();
    const cv::Point compass(1132, 752);
    const auto azimuth = [](double yaw) { return -90.0 - std::remainder(yaw, 360.0); };
    cv::circle(canvas_, compass, 101, card_border, 1, cv::LINE_AA);
    for (int a = 0; a < 360; a += 45) {
      if (a % 90 == 0) cv::line(canvas_, compass, polar(compass, a, 91), grid_color);
      cv::line(canvas_, polar(compass, a, 92), polar(compass, a, 101), muted, 1, cv::LINE_AA);
    }
    text(canvas_, "+X", 1121, 641, muted, 0.45);
    text(canvas_, "+Y", 1001, 757, muted, 0.45);
    text(canvas_, "-X", 1121, 874, muted, 0.45);
    text(canvas_, "-Y", 1241, 757, muted, 0.45);
    const auto normal = s.armor_q ? eulers(*s.armor_q) : std::nullopt;
    if (normal) arrow(compass, azimuth((*normal)[0] * degrees), 62, tracked_color);
    if (live.has_rx && live.has_cmd) {
      const double start = azimuth(live.rx_yaw_deg);
      cv::ellipse(canvas_, compass, {47, 47}, 0, start, start - live.error(true),
        reference_color, 2, cv::LINE_AA);
    }
    if (live.has_cmd) arrow(compass, azimuth(live.cmd_yaw_deg), 99, command_color);
    if (live.has_rx) arrow(compass, azimuth(live.rx_yaw_deg), 81, feedback_color);
    cv::circle(canvas_, compass, 4, foreground, cv::FILLED, cv::LINE_AA);

    // Positive rotation around world +Y takes the forward (+X) vector toward -Z.
    const cv::Point pivot(1352, 752);
    cv::ellipse(canvas_, pivot, {167, 167}, 0, -40, 40, card_border, 1, cv::LINE_AA);
    cv::line(canvas_, {1310, pivot.y}, {1530, pivot.y}, muted, 1, cv::LINE_AA);
    for (int a = -30; a <= 30; a += 10) {
      if (std::abs(a) == 30) cv::line(canvas_, pivot, polar(pivot, a, 157), grid_color, 1, cv::LINE_AA);
      cv::line(canvas_, polar(pivot, a, 159), polar(pivot, a, 171), muted, 1, cv::LINE_AA);
      if (a % 30 == 0) {
        const auto pt = polar(pivot, a, 181);
        text(canvas_, a == 0 ? "0" : fmt::format("{:+d}", a), pt.x, pt.y + 5, muted, 0.45);
      }
    }
    text(canvas_, "UP", 1338, 660, muted, 0.44);
    text(canvas_, "DOWN", 1329, 854, muted, 0.44);
    if (live.has_cmd) arrow(pivot, live.cmd_pitch_deg, 154, command_color);
    if (live.has_rx) arrow(pivot, live.rx_pitch_deg, 126, feedback_color);
    cv::circle(canvas_, pivot, 4, foreground, cv::FILLED, cv::LINE_AA);

    const auto readout = [&](int x, bool yaw) {
      const auto value = [yaw](double angle) {
        return fmt::format("{:+.2f} deg", yaw ? std::remainder(angle, 360.0) : angle);
      };
      const auto rx = live.has_rx ? value(yaw ? live.rx_yaw_deg : live.rx_pitch_deg) : "--";
      const auto cmd = live.has_cmd ? value(yaw ? live.cmd_yaw_deg : live.cmd_pitch_deg) : "--";
      label(canvas_, "RX  " + rx, x, 905, 137, feedback_color, 0.44, 0.5);
      label(canvas_, "CMD  " + cmd, x + 142, 905, 140, command_color, 0.44, 0.5);
      label(canvas_, live.has_rx && live.has_cmd ? fmt::format("GAP  {:+.2f} deg", live.error(yaw)) :
        "GAP  --", x, 929, 282, muted, 0.44, 0.5);
    };
    readout(992, true);
    readout(1296, false);
    cv::line(canvas_, {993, 949}, {1576, 949}, card_border);
    label(canvas_, "[H] History/Horizon  [D] Quat Details  [T] Timing  [R] Reset  [q/Esc] Quit",
      993, 975, 583, foreground, 0.46, 0.5);
  }

  void render(const GuiSnapshot & snapshot)
  {
    if (snapshot.pose_valid && snapshot.image_q) solver_.set_R_gimbal2world(*snapshot.image_q);
    canvas_.create(1000, 1600, CV_8UC3);
    canvas_.setTo(cv::Scalar(24, 25, 30));
    cv::rectangle(canvas_, {0, 0, 1600, 38}, card_background, cv::FILLED);
    text(canvas_, "AUTO AIM   /   MPC DIAGNOSTICS", 16, 26, foreground, 0.62);
    text(canvas_, enable_control_ ? "CONTROL ENABLED" : "RX ONLY", 452, 25, feedback_color, 0.49);
    label(canvas_, snapshot.view.status, 680, 25, 641, muted, 0.46, 1);
    pill(canvas_, {1344, 6, 235, 26}, horizon_ ? "MPC HORIZON" : "LIVE TRACKING  /  4s",
      horizon_ ? reference_color : feedback_color, 0.48);

    const cv::Mat & image = snapshot.image;
    const double scale = std::min(960.0 / image.cols, 720.0 / image.rows);
    const cv::Size preview_size(
      std::max(1, cvRound(image.cols * scale)), std::max(1, cvRound(image.rows * scale)));
    const cv::Rect preview_area(10 + (960 - preview_size.width) / 2,
      44 + (720 - preview_size.height) / 2, preview_size.width, preview_size.height);
    cv::Mat preview = canvas_(preview_area);
    cv::resize(image, preview, preview_size, 0, 0, cv::INTER_LINEAR);
    draw_camera(preview, image.size(), snapshot.detections, snapshot.target, solver_, projection_,
      snapshot.view, snapshot.pose_valid);

    cv::rectangle(canvas_, {10, 768, 960, 24}, card_background, cv::FILLED);
    const auto legend = [&](int x, const std::string & name, const cv::Scalar & color) {
      cv::line(canvas_, {x, 780}, {x + 20, 780}, color, 2, cv::LINE_AA);
      text(canvas_, name, x + 30, 785, color, 0.45);
    };
    legend(28, "Detection", detection_color);
    legend(227, "Tracked panel", tracked_color);
    legend(462, "Reference path", reference_color);
    legend(725, "MPC command", command_color);

    const auto horizon = horizon_ ? horizon_samples(snapshot.view) : std::deque<HistorySample>{};
    const auto & samples = horizon_ ? horizon : history_;
    draw_curve({10, 796, 476, 194}, samples, true);
    draw_curve({494, 796, 476, 194}, samples, false);
    draw_system(snapshot);
    draw_gimbal(snapshot);
    draw_target(snapshot);
    draw_orientation(snapshot);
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
  const std::string export_csv_path_;
  const std::string window_;
  Projection projection_;
  auto_aim::Solver solver_;
  DetectionTimingPanel timing_panel_;
  double yaw_offset_ = 0;
  double pitch_offset_ = 0;

  std::deque<HistorySample> history_;
  std::array<PlotScale, 2> scales_{};
  bool horizon_ = false;
  bool details_ = false;
  cv::Mat canvas_;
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
        bool omniscope, bool allow_unlit, bool record, double record_fps, double target_fps,
        const std::string & export_csv_path, const std::string & summary_json_path, int max_frames)
{
  const auto yaml = YAML::LoadFile(config_path);
  const double default_speed = yaml["default_bullet_speed"].as<double>();
  if (!std::isfinite(default_speed) || default_speed < 10 || default_speed > 25)
    throw std::runtime_error("default_bullet_speed must be within 10..25 m/s for this MPC planner");
  const auto config_value = [&](const char * key) { return yaml[key].as<double>(-1.0); };
  tools::logger()->info(
    "[AutoAimDebugMPC] config_path={} enemy_color={} ekf_v1={} ekf_v1_moving_max={} "
    "ekf_v1_z={} ekf_accel_lead_gain={} default_bullet_speed={} score_threshold={}",
    config_path, yaml["enemy_color"].as<std::string>("unknown"),
    config_value("ekf_v1"), config_value("ekf_v1_moving_max"), config_value("ekf_v1_z"),
    config_value("ekf_accel_lead_gain"), config_value("default_bullet_speed"),
    config_value("score_threshold"));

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
  io::Camera camera(config_path, io::CameraFramePolicy::keep_latest);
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
    tools::logger()->info("detect 分段计时已开启：T 显示/隐藏计时窗口，R 清除计时统计和波形历史");

  std::unique_ptr<GuiWorker> gui;
  std::optional<DetectionTimingPanel> headless_timing_panel;
  if (!headless) {
    gui = std::make_unique<GuiWorker>(
      config_path, enable_control, detect_timing, target_fps, export_csv_path);
  } else if (!export_csv_path.empty()) {
    headless_timing_panel.emplace(false);
    headless_timing_panel->set_target_fps(target_fps);
  }

  cv::Mat image;
  Clock::time_point image_time;
  int frame_count = 0;
  int empty_detect_frames = 0;
  int temp_lost_entries = 0;
  int temp_lost_recoveries = 0;
  int full_lost_entries = 0;
  int tracking_frames = 0;
  std::string prev_tracker_state = tracker->state();
  int fps_frames = 0;
  auto fps_window_start = Clock::now();
  bool had_pose = false;
  int invalid_pose_streak = 0;
  std::string exit_reason = "SIGINT / Ctrl+C";
  auto previous_frame = Clock::now();
  double smoothed_fps = 0.0;
  auto last_omni_markers = Clock::time_point{};
  std::string last_omni_tracker_state;

  while (!exiter.exit() && (!gui || !gui->should_exit())) {
    if (max_frames > 0 && frame_count >= max_frames) {
      exit_reason = "--max-frames";
      break;
    }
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
    std::list<auto_aim::Armor> armors;
    if (pose_valid) {
      invalid_pose_streak = 0;
      solver.set_R_gimbal2world(*image_q);
      armors = detections;
      // An untouched detector result has no tracker pose to reuse.
      for (auto & armor : armors) armor.xyz_in_gimbal.setZero();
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
      had_pose = true;
    } else {
      ++invalid_pose_streak;
      if (invalid_pose_streak == 1 && had_pose) {
        tools::logger()->warn(
          "[AutoAim GUI] Pose invalid gap (image_q={} feedback={})",
          image_q.has_value(), feedback.has_value());
      }
      if (had_pose && invalid_pose_streak >= 10) {
        tools::logger()->warn(
          "[AutoAim GUI] Reset tracker after {} consecutive invalid-pose frames",
          invalid_pose_streak);
        tracker = std::make_unique<auto_aim::Tracker>(config_path, solver);
        tracker->set_allow_unlit(allow_unlit);
        had_pose = false;
      }
    }
    const double board_speed = feedback ? feedback->state.bullet_speed : 0;
    const bool use_default = !std::isfinite(board_speed) || board_speed < 10 || board_speed > 25;
    const double speed = use_default ? default_speed : board_speed;
    const std::string tracker_state = tracker->state();
    const bool tracking_ready = tracker_state == "tracking" || tracker_state == "temp_lost";
    worker.submit(target, image_time, pose_valid, tracking_ready, speed,
      feedback ? feedback->generation : 0);
    const auto tracking_finish = Clock::now();
    const auto snapshot_time = Clock::now();
    if (detections.empty()) ++empty_detect_frames;
    if (tracker_state == "tracking") ++tracking_frames;
    if (prev_tracker_state == "tracking" && tracker_state == "temp_lost") ++temp_lost_entries;
    if (prev_tracker_state == "temp_lost" && tracker_state == "tracking") ++temp_lost_recoveries;
    if (prev_tracker_state != "lost" && tracker_state == "lost") ++full_lost_entries;
    prev_tracker_state = tracker_state;

    const double frame_seconds = std::chrono::duration<double>(snapshot_time - previous_frame).count();
    previous_frame = snapshot_time;
    const double inst_fps = frame_seconds > 0 ? 1 / frame_seconds : 0;
    if (inst_fps > 0.0 && std::isfinite(inst_fps)) {
      smoothed_fps = (smoothed_fps > 0.0) ? (0.85 * smoothed_fps + 0.15 * inst_fps) : inst_fps;
    }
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
      data["tracker_state"] = tracker_state;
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
        data["target_speed_ema"] = target->motion_speed_ema();
        data["target_v1_xy"] = target->effective_v1_xy();
        const Eigen::Vector2d accel_ema = target->accel_xy_ema();
        data["target_ax_ema"] = accel_ema.x();
        data["target_ay_ema"] = accel_ema.y();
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
          // Tracking can reorder or filter its copy. Keep all original detections in telemetry.
          const auto matched = std::find_if(armors.begin(), armors.end(), [&](const auto & a) {
            return a.center == armor.center && a.name == armor.name && a.type == armor.type;
          });
          std::optional<Eigen::Vector3d> xyz_in_gimbal;
          if (matched != armors.end() && matched->xyz_in_gimbal.allFinite() &&
              matched->xyz_in_gimbal.squaredNorm() > 1e-6)
            xyz_in_gimbal = matched->xyz_in_gimbal;
          else
            xyz_in_gimbal = solver.solve_gimbal_xyz(armor);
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
      const auto upload_time = Clock::now();
      if (upload_time - last_omni_markers >= 50ms) {
        tools::omni::image(image, "camera_feed");
        publish_omni_markers(target, view ? *view : PlanView{}, pose_valid,
          solver.R_gimbal2world());
        last_omni_markers = upload_time;
      }
      if (tracker_state != last_omni_tracker_state) {
        tools::omni::log("INFO", fmt::format("tracker -> {}", tracker_state));
        last_omni_tracker_state = tracker_state;
      }
    }

    if (headless) {
      if (headless_timing_panel && detect_timing && yolo.timing().valid)
        headless_timing_panel->add(yolo.timing());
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
    if (target) {
      const auto & data = target->ekf().data;
      const auto metric = [&](const char * key, double factor = 1.0) -> std::optional<double> {
        const auto it = data.find(key);
        if (it == data.end() || !std::isfinite(it->second)) return std::nullopt;
        return it->second * factor;
      };
      snapshot.nis = metric("nis");
      snapshot.nis_fail_rate = metric("recent_nis_failures");
      snapshot.res_yaw_deg = metric("residual_yaw", degrees);
      snapshot.res_pitch_deg = metric("residual_pitch", degrees);
    }
    snapshot.target = std::move(target);
    snapshot.view = std::move(*view);
    snapshot.feedback = feedback;
    snapshot.image_q = image_q;
    snapshot.armor_q = armor_q;
    snapshot.pose_valid = pose_valid;
    snapshot.speed = speed;
    snapshot.use_default = use_default;
    snapshot.fps = smoothed_fps;
    snapshot.detection_ms = detection_ms;
    snapshot.tracker_ms = tracker_ms;
    snapshot.image_age = image_age;
    snapshot.tracker_state = tracker_state;
    if (detect_timing) snapshot.detect_profile = yolo.timing();
    snapshot.snapshot_time = snapshot_time;
    gui->publish(std::move(snapshot));
  }
  if (gui) {
    gui->stop();
    if (gui->should_exit()) exit_reason = gui->exit_reason();
  } else if (headless_timing_panel) {
    export_timing_csv(*headless_timing_panel, export_csv_path);
  }
  worker.stop();
  tools::logger()->info("自瞄可视化正常退出：{}，已处理 {} 帧", exit_reason, frame_count);
  tools::logger()->info(
    "跟踪统计：空检测 {} 帧{} | tracking {} 帧 | tracking -> temp_lost {} 次 | "
    "temp_lost -> tracking {} 次 | 非 lost -> lost {} 次",
    empty_detect_frames, frame_count > 0 ? fmt::format(" ({:.1f}%)", 100.0 * empty_detect_frames / frame_count) : "",
    tracking_frames, temp_lost_entries, temp_lost_recoveries, full_lost_entries);
  if (!summary_json_path.empty()) {
    const nlohmann::json summary = {
      {"frames", frame_count},
      {"empty_detect_frames", empty_detect_frames},
      {"empty_detect_rate", frame_count > 0 ? double(empty_detect_frames) / frame_count : 0.0},
      {"tracking_frames", tracking_frames},
      {"temp_lost_entries", temp_lost_entries},
      {"temp_lost_recoveries", temp_lost_recoveries},
      {"full_lost_entries", full_lost_entries},
      {"exit_reason", exit_reason}
    };
    const auto parent = std::filesystem::path(summary_json_path).parent_path();
    std::error_code ec;
    if (!parent.empty()) std::filesystem::create_directories(parent, ec);
    if (ec) {
      tools::logger()->warn("无法创建 JSON 目录 {}：{}", parent.string(), ec.message());
    } else {
      std::ofstream output(summary_json_path);
      output << summary.dump(2) << '\n';
      output.close();
      if (!output) tools::logger()->warn("跟踪统计摘要写入失败：{}", summary_json_path);
    }
  }
  return 0;
}
}  // namespace

int main(int argc, char * argv[])
{
  if (cv::getNumThreads() > 2) cv::setNumThreads(2);

  // OpenCV expects --key=value. Also accept a separate value for these options.
  int max_frames = 0;
  std::vector<std::string> options(argv, argv + argc);
  std::vector<const char *> args{argv[0]};
  for (int i = 1; i < argc; ++i) {
    auto & option = options[i];
    if (option == "--max-frames" || option == "--export-csv" || option == "--summary-json") {
      if (i + 1 == argc || options[i + 1].rfind("--", 0) == 0) {
        if (option == "--max-frames") {
          tools::logger()->error("--max-frames 需要指定正整数 N");
        } else {
          tools::logger()->error("{} 需要指定 {} 路径", option, option == "--export-csv" ? "CSV" : "JSON");
        }
        return 1;
      }
      option += "=" + options[++i];
    }
    if (option.rfind("--max-frames=", 0) == 0) {
      const auto value = option.substr(option.find('=') + 1);
      const auto end = value.data() + value.size();
      const auto result = std::from_chars(value.data(), end, max_frames);
      if (result.ec != std::errc{} || result.ptr != end || max_frames <= 0) {
        tools::logger()->error("--max-frames N 必须为正整数，当前为 '{}'", value);
        return 1;
      }
    } else if ((option.rfind("--export-csv=", 0) == 0 || option.rfind("--summary-json=", 0) == 0) &&
               option.find_first_not_of(" \t", option.find('=') + 1) == std::string::npos) {
      const auto key = option.substr(0, option.find('='));
      tools::logger()->error("{} 需要指定 {} 路径", key, key == "--export-csv" ? "CSV" : "JSON");
      return 1;
    }
    args.push_back(option.c_str());
  }
  cv::CommandLineParser cli(static_cast<int>(args.size()), args.data(), keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto config_path = cli.get<std::string>(0);
  const auto enable_control = cli.get<bool>("enable-control");
  const auto detect_timing = cli.get<bool>("detect-timing");
  const auto export_csv_path = cli.has("export-csv") ? cli.get<std::string>("export-csv") : "";
  const auto summary_json_path = cli.has("summary-json") ? cli.get<std::string>("summary-json") : "";
  const auto headless = cli.get<bool>("headless");
  const auto omniscope = cli.get<bool>("omniscope");
  const auto allow_unlit = cli.get<bool>("allow-unlit");
  const auto record = cli.get<bool>("record");
  const auto record_fps = cli.get<double>("record-fps");
  const auto target_fps = cli.get<double>("target-fps");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }
  if (!std::isfinite(record_fps) || record_fps <= 0) {
    tools::logger()->error("record-fps 必须为正数，当前为 {}", record_fps);
    return 1;
  }
  if (!std::isfinite(target_fps) || target_fps <= 0) {
    tools::logger()->error("target-fps 必须为有限正数，当前为 {}", target_fps);
    return 1;
  }
  try {
    return run(config_path, enable_control, detect_timing, headless, omniscope, allow_unlit, record,
      record_fps, target_fps, export_csv_path, summary_json_path, max_frames);
  } catch (const std::exception & e) {
    tools::logger()->error("自瞄可视化退出：{}", e.what());
    return 1;
  }
}
