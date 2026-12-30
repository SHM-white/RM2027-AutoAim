#include <fmt/format.h>
#include <nlohmann/json.hpp>

#include <charconv>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_buff/buff_aimer.hpp"
#include "tasks/auto_buff/buff_detector.hpp"
#include "tasks/auto_buff/buff_solver.hpp"
#include "tasks/auto_buff/buff_target.hpp"
#include "tasks/auto_buff/buff_type.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

// 定义命令行参数
const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   |       | yaml 配置文件路径 }"
  "{max-frames     |       | 处理 N 帧后退出（正整数，默认不限） }"
  "{export-csv     |       | 退出时将逐帧数据导出为 CSV 的路径 }"
  "{summary-json | | 退出时将检测统计摘要写入 JSON 文件}"
  "{headless       | false | 无头模式：不绘图，不创建窗口 }";

namespace
{
struct FrameSummary
{
  double elapsed_ms;
  bool detected;
  double gimbal_yaw_rad;
  double gimbal_pitch_rad;
};

bool export_frames_csv(const std::string & path, const std::vector<FrameSummary> & frames)
{
  const auto parent = std::filesystem::path(path).parent_path();
  std::error_code ec;
  if (!parent.empty()) std::filesystem::create_directories(parent, ec);
  if (ec) {
    tools::logger()->error("无法创建 CSV 目录 {}：{}", parent.string(), ec.message());
    return false;
  }

  std::ofstream csv(path);
  if (!csv) {
    tools::logger()->error("无法打开 CSV 文件：{}", path);
    return false;
  }
  csv << "frame_index,elapsed_ms,detected,gimbal_yaw_rad,gimbal_pitch_rad\n";
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const auto & frame = frames[i];
    csv << fmt::format("{},{:.3f},{},{},{}\n", i, frame.elapsed_ms, frame.detected ? 1 : 0,
                       frame.gimbal_yaw_rad, frame.gimbal_pitch_rad);
  }
  csv.close();
  if (!csv) {
    tools::logger()->error("CSV 写入失败：{}", path);
    return false;
  }
  tools::logger()->info("已导出 {} 帧数据至 {}", frames.size(), path);
  return true;
}
}  // namespace

int main(int argc, char * argv[])
{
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
    } else if (option.rfind("--export-csv=", 0) == 0 &&
               option.find_first_not_of(" \t", option.find('=') + 1) == std::string::npos) {
      tools::logger()->error("--export-csv 需要指定 CSV 路径");
      return 1;
    } else if (option.rfind("--summary-json=", 0) == 0 &&
               option.find_first_not_of(" \t\r\n", option.find('=') + 1) == std::string::npos) {
      tools::logger()->error("--summary-json 需要指定 JSON 路径");
      return 1;
    }
    args.push_back(option.c_str());
  }
  cv::CommandLineParser cli(static_cast<int>(args.size()), args.data(), keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  const auto export_csv_path = cli.has("export-csv") ? cli.get<std::string>("export-csv") : "";
  const auto summary_json_path = cli.has("summary-json") ? cli.get<std::string>("summary-json") : "";
  const auto headless = cli.get<bool>("headless");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }

  const auto yaml = tools::load(config_path);
  const auto config_value = [&](const char * key) { return yaml[key].as<double>(-1.0); };
  tools::logger()->info(
    "[AutoBuffDebugMPC] config_path={} enemy_color={} default_bullet_speed={} "
    "fire_thresh={} max_yaw_acc={} score_threshold={}",
    config_path, yaml["enemy_color"].as<std::string>("unknown"),
    config_value("default_bullet_speed"), config_value("fire_thresh"),
    config_value("max_yaw_acc"), config_value("score_threshold"));

  // 初始化绘图器、录制器、退出器
  std::optional<tools::Plotter> plotter;
  if (!headless) plotter.emplace();
  tools::Recorder recorder;
  tools::Exiter exiter;

  // 初始化云台、相机
  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  // 初始化识别器、解算器、追踪器、瞄准器
  auto_buff::Buff_Detector detector(config_path);
  auto_buff::Solver solver(config_path);
  auto_buff::SmallTarget target;
  // auto_buff::BigTarget target;
  auto_buff::Aimer aimer(config_path);

  cv::Mat img;
  Eigen::Quaterniond q;
  std::chrono::steady_clock::time_point t;

  std::vector<FrameSummary> frames;
  std::chrono::steady_clock::time_point first_frame_time;
  int frame_count = 0;
  int empty_detect_frames = 0;
  const auto session_start = std::chrono::steady_clock::now();
  while (!exiter.exit() && (max_frames == 0 || frame_count < max_frames)) {
    camera.read(img, t);
    if (img.empty()) continue;
    q = gimbal.q(t);
    auto gs = gimbal.state();
    // recorder.record(img, q, t);

    // -------------- 打符核心逻辑 --------------

    solver.set_R_gimbal2world(q);

    auto power_runes = detector.detect(img);
    if (!power_runes.has_value()) ++empty_detect_frames;

    solver.solve(power_runes);

    target.get_target(power_runes, t);

    auto target_copy = target;

    auto plan = aimer.mpc_aim(target_copy, t, gs, true);

    gimbal.send(
      plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
      plan.pitch_acc);
    ++frame_count;
    if (!export_csv_path.empty()) {
      if (frames.empty()) first_frame_time = t;
      const double elapsed_ms = std::chrono::duration<double, std::milli>(t - first_frame_time).count();
      frames.push_back({elapsed_ms, power_runes.has_value(), gs.yaw, gs.pitch});
    }
    if (headless) continue;

    // -------------- 调试输出 --------------

    nlohmann::json data;

    // buff原始观测数据
    if (power_runes.has_value()) {
      const auto & p = power_runes.value();
      data["buff_R_yaw"] = p.ypd_in_world[0];
      data["buff_R_pitch"] = p.ypd_in_world[1];
      data["buff_R_dis"] = p.ypd_in_world[2];
      data["buff_yaw"] = p.ypr_in_world[0] * 57.3;
      data["buff_pitch"] = p.ypr_in_world[1] * 57.3;
      data["buff_roll"] = p.ypr_in_world[2] * 57.3;
    }

    if (power_runes.has_value() && !target.is_unsolve()) {
      auto & p = power_runes.value();

      // 显示
      for (int i = 0; i < 4; i++) tools::draw_point(img, p.target().points[i]);
      tools::draw_point(img, p.target().center, {0, 0, 255}, 3);
      tools::draw_point(img, p.r_center, {0, 0, 255}, 3);

      // 当前帧target更新后buff
      auto Rxyz_in_world_now = target.point_buff2world(Eigen::Vector3d(0.0, 0.0, 0.0));
      auto image_points =
        solver.reproject_buff(Rxyz_in_world_now, target.ekf_x()[4], target.ekf_x()[5]);
      tools::draw_points(
        img, std::vector<cv::Point2f>(image_points.begin(), image_points.begin() + 4), {0, 255, 0});
      tools::draw_points(
        img, std::vector<cv::Point2f>(image_points.begin() + 4, image_points.end()), {0, 255, 0});

      // buff瞄准位置(预测)
      auto Rxyz_in_world_pre = target.point_buff2world(Eigen::Vector3d(0.0, 0.0, 0.0));
      image_points =
        solver.reproject_buff(Rxyz_in_world_pre, target_copy.ekf_x()[4], target_copy.ekf_x()[5]);
      tools::draw_points(
        img, std::vector<cv::Point2f>(image_points.begin(), image_points.begin() + 4), {255, 0, 0});
      tools::draw_points(
        img, std::vector<cv::Point2f>(image_points.begin() + 4, image_points.end()), {255, 0, 0});

      // 观测器内部数据
      Eigen::VectorXd x = target.ekf_x();
      data["R_yaw"] = x[0];
      data["R_V_yaw"] = x[1];
      data["R_pitch"] = x[2];
      data["R_dis"] = x[3];
      data["yaw"] = x[4] * 57.3;

      data["angle"] = x[5] * 57.3;
      data["spd"] = x[6] * 57.3;
      if (x.size() >= 10) {
        data["spd"] = x[6];
        data["a"] = x[7];
        data["w"] = x[8];
        data["fi"] = x[9];
        data["spd0"] = target.spd;
      }
    }

    // 云台响应情况
    data["gimbal_yaw"] = gs.yaw * 57.3;
    data["gimbal_pitch"] = gs.pitch * 57.3;
    data["gimbal_yaw_vel"] = gs.yaw_vel * 57.3;
    data["gimbal_pitch_vel"] = gs.pitch_vel * 57.3;

    if (plan.control) {
      data["plan_yaw"] = plan.yaw * 57.3;
      data["plan_pitch"] = plan.pitch * 57.3;
      data["plan_yaw_vel"] = plan.yaw_vel * 57.3;
      data["plan_pitch_vel"] = plan.pitch_vel * 57.3;
      data["plan_yaw_acc"] = plan.yaw_acc * 57.3;
      data["plan_pitch_acc"] = plan.pitch_acc * 57.3;
      data["shoot"] = plan.fire ? 1 : 0;
    }

    plotter->plot(data);

    cv::resize(img, img, {}, 0.5, 0.5);
    cv::imshow("result", img);

    auto key = cv::waitKey(1);
    if (key == 'q') break;
  }

  if (!export_csv_path.empty() && !export_frames_csv(export_csv_path, frames)) return 1;
  const double elapsed_seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - session_start).count();
  const double avg_fps = elapsed_seconds > 0.0 ? frame_count / elapsed_seconds : 0.0;
  tools::logger()->info(
    "[AutoBuffDebugMPC] frames={} avg_fps={:.2f} empty_detect_frames={}",
    frame_count, avg_fps, empty_detect_frames);
  if (!summary_json_path.empty()) {
    try {
      const std::filesystem::path path(summary_json_path);
      if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
      const nlohmann::json summary = {
        {"frames", frame_count}, {"avg_fps", avg_fps}, {"empty_detect_frames", empty_detect_frames}};
      std::ofstream output;
      output.exceptions(std::ios::failbit | std::ios::badbit);
      output.open(path);
      output << summary.dump(2) << '\n';
      output.close();
    } catch (const std::exception & e) {
      tools::logger()->warn("[AutoBuffDebugMPC] 写入 JSON 摘要失败 {}：{}", summary_json_path, e.what());
    }
  }
  return 0;
}