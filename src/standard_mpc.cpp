#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <optional>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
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
#include "tools/thread_safe_queue.hpp"
#include "tools/yaml.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{summary-json | | 退出时将跟踪统计摘要写入 JSON 文件}"
  "{@config-path   | | yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  // OpenCV expects named values as --key=value. Also accept --summary-json <path>.
  std::vector<const char *> args(argv, argv + argc);
  std::string summary_arg;
  const auto option = std::find(args.begin() + 1, args.end(), std::string("--summary-json"));
  if (option != args.end() && option + 1 != args.end()) {
    summary_arg = std::string("--summary-json=") + *(option + 1);
    *option = summary_arg.c_str();
    args.erase(option + 1);
  }
  cv::CommandLineParser cli(static_cast<int>(args.size()), args.data(), keys);
  auto config_path = cli.get<std::string>("@config-path");
  const auto summary_json_path = cli.get<std::string>("summary-json");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  const auto yaml = tools::load(config_path);
  const auto config_value = [&](const char * key) { return yaml[key].as<double>(-1.0); };
  tools::logger()->info(
    "[StandardMPC] config_path={} enemy_color={} ekf_v1={} ekf_v1_moving_max={} "
    "ekf_v1_z={} ekf_accel_lead_gain={} default_bullet_speed={} score_threshold={}",
    config_path, yaml["enemy_color"].as<std::string>("unknown"),
    config_value("ekf_v1"), config_value("ekf_v1_moving_max"), config_value("ekf_v1_z"),
    config_value("ekf_accel_lead_gain"), config_value("default_bullet_speed"),
    config_value("score_threshold"));

  tools::Exiter exiter;
  tools::Plotter plotter;
  tools::Recorder recorder;

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  auto_buff::Buff_Detector buff_detector(config_path);
  auto_buff::Solver buff_solver(config_path);
  auto_buff::SmallTarget buff_small_target;
  auto_buff::BigTarget buff_big_target;
  auto_buff::Aimer buff_aimer(config_path);

  cv::Mat img;
  Eigen::Quaterniond q;
  std::chrono::steady_clock::time_point t;

  std::atomic<bool> quit = false;

  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  auto last_mode{io::GimbalMode::IDLE};

  auto plan_thread = std::thread([&]() {
    auto t0 = std::chrono::steady_clock::now();
    uint16_t last_bullet_count = 0;

    while (!quit) {
      if (!target_queue.empty() && mode == io::GimbalMode::AUTO_AIM) {
        auto target = target_queue.front();
        auto gs = gimbal.state();
        auto plan = planner.plan(target, gs.bullet_speed);

        gimbal.send(
          plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
          plan.pitch_acc);

        std::this_thread::sleep_for(10ms);
      } else
        std::this_thread::sleep_for(200ms);
    }
  });

  std::uint32_t frame_count = 0;
  std::uint32_t empty_detect_frames = 0;
  std::uint32_t tracking_frames = 0;
  std::uint32_t lost_frames = 0;
  std::uint32_t temp_lost_entries = 0;
  std::uint32_t temp_lost_recoveries = 0;
  std::uint32_t full_lost_entries = 0;
  std::string prev_state = "lost";
  const auto session_start = std::chrono::steady_clock::now();

  while (!exiter.exit()) {
    mode = gimbal.mode();

    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", gimbal.str(mode));
      last_mode = mode.load();
    }

    camera.read(img, t);
    auto q = gimbal.q(t);
    auto gs = gimbal.state();
    recorder.record(img, q, t);
    solver.set_R_gimbal2world(q);

    /// 自瞄
    if (mode.load() == io::GimbalMode::AUTO_AIM) {
      auto armors = yolo.detect(img);
      ++frame_count;
      if (armors.empty()) ++empty_detect_frames;

      auto targets = tracker.track(armors, t);
      const auto & state = tracker.state();
      if (state == "tracking") ++tracking_frames;
      if (state == "lost") ++lost_frames;
      if (state != prev_state) {
        if (state == "temp_lost") ++temp_lost_entries;
        if (prev_state == "temp_lost" && state == "tracking") ++temp_lost_recoveries;
        if (state == "lost") ++full_lost_entries;
        prev_state = state;
      }

      if (!targets.empty())
        target_queue.push(targets.front());
      else
        target_queue.push(std::nullopt);
    }

    /// 打符
    else if (mode.load() == io::GimbalMode::SMALL_BUFF || mode.load() == io::GimbalMode::BIG_BUFF) {
      buff_solver.set_R_gimbal2world(q);

      auto power_runes = buff_detector.detect(img);

      buff_solver.solve(power_runes);

      auto_aim::Plan buff_plan;
      if (mode.load() == io::GimbalMode::SMALL_BUFF) {
        buff_small_target.get_target(power_runes, t);
        auto target_copy = buff_small_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      } else if (mode.load() == io::GimbalMode::BIG_BUFF) {
        buff_big_target.get_target(power_runes, t);
        auto target_copy = buff_big_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      }
      gimbal.send(
        buff_plan.control, buff_plan.fire, buff_plan.yaw, buff_plan.yaw_vel, buff_plan.yaw_acc,
        buff_plan.pitch, buff_plan.pitch_vel, buff_plan.pitch_acc);

    } else
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  const double elapsed_seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - session_start).count();
  const double avg_fps = elapsed_seconds > 0.0 ? frame_count / elapsed_seconds : 0.0;
  tools::logger()->info(
    "[StandardMPC] frames={} avg_fps={:.2f} empty_detect_frames={} tracking_frames={} lost_frames={}",
    frame_count, avg_fps, empty_detect_frames, tracking_frames, lost_frames);

  if (!summary_json_path.empty()) {
    try {
      const std::filesystem::path path(summary_json_path);
      if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
      const nlohmann::json summary = {
        {"frames", frame_count},
        {"avg_fps", avg_fps},
        {"empty_detect_frames", empty_detect_frames},
        {"tracking_frames", tracking_frames},
        {"lost_frames", lost_frames},
        {"temp_lost_entries", temp_lost_entries},
        {"temp_lost_recoveries", temp_lost_recoveries},
        {"full_lost_entries", full_lost_entries}};
      std::ofstream output;
      output.exceptions(std::ios::failbit | std::ios::badbit);
      output.open(path);
      output << summary.dump(2) << '\n';
      output.close();
    } catch (const std::exception & e) {
      tools::logger()->warn(
        "[StandardMPC] Failed to write summary JSON '{}': {}", summary_json_path, e.what());
    }
  }

  return 0;
}
