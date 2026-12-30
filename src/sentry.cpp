#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <list>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/uds/messages.hpp"
#include "io/uds/uds_server.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/yaml.hpp"

namespace {

auto_aim::Color enemy_color_from(const YAML::Node & yaml)
{
  if (yaml["enemy_color"] && yaml["enemy_color"].as<std::string>() == "red")
    return auto_aim::Color::red;
  return auto_aim::Color::blue;
}

uint8_t tracker_state_code(const std::string & state)
{
  if (state == "tracking") return static_cast<uint8_t>(io::uds::TargetStateCode::Tracking);
  if (state == "temp_lost") return static_cast<uint8_t>(io::uds::TargetStateCode::TempLost);
  if (state == "switching") return static_cast<uint8_t>(io::uds::TargetStateCode::Switching);
  if (state == "detecting") return static_cast<uint8_t>(io::uds::TargetStateCode::Detecting);
  return static_cast<uint8_t>(io::uds::TargetStateCode::Lost);
}

void filter_armors(
  std::list<auto_aim::Armor> & armors, auto_aim::Color enemy_color,
  const io::uds::InvincibleList & invincible, const io::uds::TargetSelection & selection)
{
  armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color; });
  armors.remove_if([&](const auto_aim::Armor & a) { return a.name == auto_aim::ArmorName::five; });
  armors.remove_if(
    [&](const auto_aim::Armor & a) { return a.name == auto_aim::ArmorName::outpost; });

  const int inv_count = static_cast<int>(invincible.count);
  for (int i = 0; i < inv_count && i < 16; ++i) {
    const int id = invincible.ids[i];
    if (id < 1 || id > 8) continue;
    const auto name = static_cast<auto_aim::ArmorName>(id - 1);
    armors.remove_if([&](const auto_aim::Armor & a) { return a.name == name; });
  }

  if (!selection.enabled || selection.count == 0) return;

  std::vector<auto_aim::ArmorName> allowed;
  const int sel_count = static_cast<int>(selection.count);
  for (int i = 0; i < sel_count && i < 16; ++i) {
    const int id = selection.ids[i];
    if (id >= 1 && id <= 8) allowed.push_back(static_cast<auto_aim::ArmorName>(id - 1));
  }
  if (allowed.empty()) return;

  armors.remove_if([&](const auto_aim::Armor & a) {
    return std::find(allowed.begin(), allowed.end(), a.name) == allowed.end();
  });
}

io::uds::TargetState make_target_state(
  const std::list<auto_aim::Target> & targets, const std::list<auto_aim::Armor> & armors,
  const io::GimbalState & gimbal_state, const std::string & tracker_state)
{
  io::uds::TargetState ts{};
  ts.state = tracker_state_code(tracker_state);
  ts.gimbal_yaw = gimbal_state.yaw;
  ts.gimbal_pitch = gimbal_state.pitch;
  ts.frame = static_cast<uint8_t>(io::uds::Frame::World);

  if (targets.empty()) {
    ts.valid = 0;
    ts.state = static_cast<uint8_t>(io::uds::TargetStateCode::Lost);
    ts.target_id = 0;
    return ts;
  }

  const auto & target = targets.front();
  const auto x = target.ekf_x();
  ts.valid = 1;
  ts.target_id = static_cast<uint8_t>(target.name) + 1;
  ts.world_x = static_cast<float>(x[0]);
  ts.world_y = static_cast<float>(x[2]);
  ts.world_z = static_cast<float>(x[4]);
  ts.vx = static_cast<float>(x[1]);
  ts.vy = static_cast<float>(x[3]);
  ts.yaw = static_cast<float>(x[6]);
  ts.x = ts.world_x;
  ts.y = ts.world_y;
  ts.z = ts.world_z;
  ts.distance = std::sqrt(ts.x * ts.x + ts.y * ts.y + ts.z * ts.z);

  for (const auto & armor : armors) {
    if (armor.name != target.name) continue;
    ts.gimbal_x = static_cast<float>(armor.xyz_in_gimbal[0]);
    ts.gimbal_y = static_cast<float>(armor.xyz_in_gimbal[1]);
    ts.gimbal_z = static_cast<float>(armor.xyz_in_gimbal[2]);
    ts.frame = static_cast<uint8_t>(io::uds::Frame::Gimbal);
    ts.x = ts.gimbal_x;
    ts.y = ts.gimbal_y;
    ts.z = ts.gimbal_z;
    ts.distance = std::sqrt(ts.x * ts.x + ts.y * ts.y + ts.z * ts.z);
    break;
  }

  return ts;
}

}  // namespace

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{summary-json | | 退出时将跟踪统计摘要写入 JSON 文件}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  tools::Exiter exiter;
  tools::Plotter plotter;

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
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto config_path = cli.get<std::string>(0);
  const auto summary_json_path = cli.get<std::string>("summary-json");
  const auto yaml = tools::load(config_path);
  const auto enemy_color = enemy_color_from(yaml);
  const bool use_mpc_planner = yaml["use_mpc_planner"]
    ? yaml["use_mpc_planner"].as<bool>() : (yaml["Q_yaw"] && yaml["max_yaw_acc"]);
  const auto config_value = [&](const char * key) { return yaml[key].as<double>(-1.0); };
  tools::logger()->info(
    "[Sentry] config_path={} enemy_color={} use_mpc_planner={} ekf_v1={} ekf_v1_moving_max={} "
    "ekf_v1_z={} ekf_accel_lead_gain={} default_bullet_speed={} score_threshold={}",
    config_path, enemy_color == auto_aim::Color::red ? "red" : "blue", use_mpc_planner,
    config_value("ekf_v1"), config_value("ekf_v1_moving_max"), config_value("ekf_v1_z"),
    config_value("ekf_accel_lead_gain"), config_value("default_bullet_speed"),
    config_value("score_threshold"));

  std::atomic<uint8_t> game_progress{0};

  io::UdsServer ipc(config_path);
  ipc.start();

  io::Gimbal gimbal(
    config_path, nullptr, nullptr,
    [&](uint16_t cmd_id, const std::vector<uint8_t> & data) {
      ipc.send_referee(cmd_id, data.data(), static_cast<uint16_t>(data.size()));
      if (cmd_id == 0x0001 && data.size() >= 11) {
        game_progress.store(static_cast<uint8_t>((data[0] >> 4) & 0x0F));
      }
    });

  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  std::optional<auto_aim::Planner> planner;
  std::optional<auto_aim::Aimer> aimer;
  std::optional<auto_aim::Shooter> shooter;
  if (use_mpc_planner) {
    planner.emplace(config_path);
  } else {
    aimer.emplace(config_path);
    shooter.emplace(config_path);
  }

  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  auto last_seen_time = std::chrono::steady_clock::now();
  auto last_target_send = std::chrono::steady_clock::now();
  auto last_status_send = std::chrono::steady_clock::now();
  uint32_t frame_count = 0;
  uint32_t empty_detect_frames = 0;
  uint32_t tracking_frames = 0;
  uint32_t lost_frames = 0;
  uint32_t temp_lost_entries = 0;
  uint32_t temp_lost_recoveries = 0;
  uint32_t full_lost_entries = 0;
  std::string prev_state = "lost";
  const auto session_start = std::chrono::steady_clock::now();

  while (!exiter.exit()) {
    camera.read(img, timestamp);

    const auto q = gimbal.q(timestamp);
    solver.set_R_gimbal2world(q);
    const auto gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    auto armors = yolo.detect(img);
    filter_armors(armors, enemy_color, ipc.invincible(), ipc.target_selection());
    if (armors.empty()) ++empty_detect_frames;  // Count after filtering.

    auto targets = tracker.track(armors, timestamp);
    const auto & state = tracker.state();
    const bool lost = state == "lost";
    if (state == "tracking") ++tracking_frames;
    if (lost) ++lost_frames;
    if (state != prev_state) {
      if (state == "temp_lost") ++temp_lost_entries;
      if (prev_state == "temp_lost" && state == "tracking") ++temp_lost_recoveries;
      if (lost) ++full_lost_entries;
      prev_state = state;
    }
    if (!lost) last_seen_time = timestamp;

    io::Command command{false, false, 0, 0};
    auto_aim::Plan plan{};
    if (lost) {
      if (std::chrono::duration<double>(timestamp - last_seen_time).count() > 1.0) {
        static auto t0 = timestamp;
        const double t = std::chrono::duration<double>(timestamp - t0).count();
        command.control = true;
        command.yaw = 0.5 * std::sin(t * 0.6) * M_PI;
        command.pitch = 15.0 / 57.3 * std::sin(t * 5.0) + 7.5 / 57.3;
      }
    } else if (planner) {
      std::optional<auto_aim::Target> opt_target;
      if (!targets.empty()) opt_target.emplace(targets.front());
      plan = planner->plan(
        std::move(opt_target), gimbal.state().bullet_speed,
        Eigen::Vector2d(gimbal_pos[0], gimbal_pos[1]));
    } else {
      command = aimer->aim(targets, timestamp, gimbal.state().bullet_speed);
    }

    const auto dec = ipc.command();
    const bool allow_fire =
      dec.fire_enable != 0 && dec.mode != static_cast<uint8_t>(io::uds::Mode::Retreat);
    if (!lost && planner) {
      command = {plan.control, plan.fire && allow_fire, plan.yaw, plan.pitch};
      gimbal.send(
        plan.control, command.shoot, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch,
        plan.pitch_vel, plan.pitch_acc);
    } else {
      if (!lost) {
        command.shoot = shooter->shoot(command, *aimer, targets, gimbal_pos) && allow_fire;
      }
      gimbal.send(command);
    }

    const auto now = std::chrono::steady_clock::now();
    if (now - last_target_send >= std::chrono::milliseconds(20)) {
      ipc.send_target(make_target_state(targets, armors, gimbal.state(), tracker.state()));
      last_target_send = now;
    }
    if (now - last_status_send >= std::chrono::milliseconds(100)) {
      io::uds::VisionStatus status{};
      status.tracking_state = tracker_state_code(tracker.state());
      status.game_progress = game_progress.load();
      status.camera_ok = img.empty() ? 0 : 1;
      status.gimbal_ok = gimbal.feedback().has_value() ? 1 : 0;
      status.frame_count = frame_count;
      status.target_id =
        targets.empty() ? 0 : static_cast<uint8_t>(targets.front().name) + 1;
      ipc.send_status(status);
      last_status_send = now;
    }
    ++frame_count;

#ifndef NDEBUG
    nlohmann::json json;
    json["timestamp"] =
      std::chrono::duration_cast<std::chrono::milliseconds>(timestamp.time_since_epoch()).count();
    json["command"] = {
      {"control", command.control}, {"shoot", command.shoot},
      {"yaw", command.yaw},         {"pitch", command.pitch}};
    json["game_progress"] = game_progress.load();
    json["fire_enable"] = dec.fire_enable;
    plotter.plot(json);
#endif
  }

  const double elapsed_seconds =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - session_start).count();
  const double avg_fps = elapsed_seconds > 0.0 ? frame_count / elapsed_seconds : 0.0;
  tools::logger()->info(
    "[Sentry] frame_count={} avg_fps={:.2f} empty_detect_frames={} tracking_frames={} lost_frames={}",
    frame_count, avg_fps, empty_detect_frames, tracking_frames, lost_frames);

  ipc.stop();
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
      tools::logger()->warn("[Sentry] Failed to write summary JSON '{}': {}", summary_json_path, e.what());
    }
  }
  return 0;
}
