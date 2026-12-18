#include <fmt/core.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>
#include <vector>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/omni.hpp"
#include "tools/plotter.hpp"

const std::string keys =
  "{help h usage ? |                   | 输出命令行参数说明 }"
  "{config-path c  | configs/demo.yaml | yaml配置文件的路径}"
  "{start-index s  | 0                 | 视频起始帧下标    }"
  "{end-index e    | 0                 | 视频结束帧下标    }"
  "{omniscope      | true              | 启用 OmniScope 网页 3D / 曲线 / 图像流遥测 }"
  "{headless       | false             | 无头模式：不创建本地 OpenCV 窗口 }"
  "{speed          | 1.0               | 回放倍速（按录像时间戳节流，0 表示不限速） }"
  "{loop           | false             | 到达末尾后循环回放 }"
  "{allow-unlit    | false             | 允许灯条未亮（extinguish）的装甲板参与跟踪 }"
  "{@input-path    | assets/demo/demo  | avi和txt文件的路径}";

namespace
{
struct OmniGuard
{
  ~OmniGuard() { tools::omni::shutdown(); }
};

void publish_omni_scene(
  const Eigen::Matrix3d & R_gimbal2world,
  const std::vector<Eigen::Vector3d> & obs_armors_world,
  const std::list<auto_aim::Target> & targets,
  const auto_aim::AimPoint & aim_point,
  const std::deque<Eigen::Vector3d> & center_trail)
{
  using omniscope::ColorRGBA;
  using omniscope::Marker;
  using omniscope::TransformStamped;
  using omniscope::Vector3;

  const ColorRGBA cyan{0.0f, 0.9f, 1.0f, 1.0f};
  const ColorRGBA yellow{1.0f, 0.85f, 0.2f, 1.0f};
  const ColorRGBA green{0.35f, 0.92f, 0.45f, 1.0f};
  const ColorRGBA orange{1.0f, 0.55f, 0.15f, 1.0f};
  const ColorRGBA trail_color{1.0f, 0.45f, 0.2f, 0.85f};
  const ColorRGBA magenta{1.0f, 0.35f, 1.0f, 1.0f};

  std::vector<Marker> markers;

  const Eigen::Vector3d dir = R_gimbal2world * Eigen::Vector3d::UnitX();
  if (dir.allFinite()) {
    Marker arrow = Marker::make_arrow(
      {0.0f, 0.0f, 0.0f},
      {1.2f * static_cast<float>(dir.x()), 1.2f * static_cast<float>(dir.y()),
       1.2f * static_cast<float>(dir.z())},
      cyan, 0.025f, 0.06f);
    arrow.set_ns("gimbal").set_id(0).set_frame("world").set_lifetime(0.4f);
    markers.push_back(std::move(arrow));
  }

  for (std::size_t i = 0; i < obs_armors_world.size(); ++i) {
    const auto & p = obs_armors_world[i];
    if (!p.allFinite()) continue;
    Marker sphere = Marker::make_sphere(
      {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())}, 0.045f,
      yellow);
    sphere.set_ns("obs_armor").set_id(static_cast<int32_t>(i)).set_frame("world").set_lifetime(0.3f);
    markers.push_back(std::move(sphere));
  }

  if (!targets.empty()) {
    const auto & target = targets.front();
    const auto armors = target.armor_xyza_list();
    for (std::size_t i = 0; i < armors.size(); ++i) {
      const auto & p = armors[i];
      if (!p.allFinite()) continue;
      Marker sphere = Marker::make_sphere(
        {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())}, 0.055f,
        green);
      sphere.set_ns("target_armor")
        .set_id(static_cast<int32_t>(i))
        .set_frame("world")
        .set_lifetime(0.35f);
      markers.push_back(std::move(sphere));
    }

    const Eigen::VectorXd state = target.ekf_x();
    if (state.size() >= 8 && state.allFinite()) {
      Marker center = Marker::make_sphere(
        {static_cast<float>(state[0]), static_cast<float>(state[2]), static_cast<float>(state[4])},
        0.045f, orange);
      center.set_ns("target").set_id(0).set_frame("world").set_lifetime(0.35f);
      markers.push_back(std::move(center));
    }

    if (aim_point.valid && aim_point.xyza.allFinite()) {
      const auto & p = aim_point.xyza;
      Marker aim_marker = Marker::make_sphere(
        {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())}, 0.04f,
        magenta);
      aim_marker.set_ns("aim_point").set_id(0).set_frame("world").set_lifetime(0.35f);
      markers.push_back(std::move(aim_marker));
    }
  }

  if (center_trail.size() >= 2) {
    std::vector<Vector3> pts;
    pts.reserve(center_trail.size());
    for (const auto & p : center_trail) {
      if (!p.allFinite()) continue;
      pts.push_back({static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())});
    }
    if (pts.size() >= 2) {
      Marker trail = Marker::make_line_strip(pts, trail_color, 0.015f);
      trail.set_ns("target_trail").set_id(0).set_frame("world").set_lifetime(0.5f);
      markers.push_back(std::move(trail));
    }
  }

  tools::omni::markers(markers);
  TransformStamped tf;
  tf.parent = "world";
  tf.child = "base_link";
  tools::omni::tf(tf);
}
}  // namespace

int main(int argc, char * argv[])
{
  // 读取命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto input_path = cli.get<std::string>(0);
  auto config_path = cli.get<std::string>("config-path");
  auto start_index = cli.get<int>("start-index");
  auto end_index = cli.get<int>("end-index");
  auto enable_omni = cli.get<bool>("omniscope");
  auto headless = cli.get<bool>("headless");
  auto replay_speed = cli.get<double>("speed");
  auto loop_replay = cli.get<bool>("loop");
  auto allow_unlit = cli.get<bool>("allow-unlit");

  if (!std::isfinite(replay_speed) || replay_speed < 0.0) {
    tools::logger()->error("speed 必须为非负数，当前为 {}", replay_speed);
    return 1;
  }

  OmniGuard omni_guard;
  const bool omni_enabled = enable_omni && tools::omni::init(config_path, "auto_aim_replay");
  if (omni_enabled) {
    tools::omni::log(
      "INFO",
      fmt::format("auto_aim_test replay started: {} [{}..{}] speed={}x", input_path, start_index,
                  end_index, replay_speed));
  }

  tools::Plotter plotter;
  tools::Exiter exiter;

  auto video_path = fmt::format("{}.avi", input_path);
  auto text_path = fmt::format("{}.txt", input_path);

  auto_aim::YOLO yolo(config_path);
  auto_aim::Solver solver(config_path);
  auto_aim::Aimer aimer(config_path);

  constexpr double degrees = 180.0 / CV_PI;
  constexpr std::size_t max_trail_points = 80;

  while (!exiter.exit()) {
    cv::VideoCapture video(video_path);
    std::ifstream text(text_path);
    if (!video.isOpened() || !text.is_open()) {
      tools::logger()->error("无法打开录像文件 {} 或 {}", video_path, text_path);
      return 1;
    }

    auto_aim::Tracker tracker(config_path, solver);
    tracker.set_allow_unlit(allow_unlit);

    cv::Mat img;
    auto t0 = std::chrono::steady_clock::now();
    io::Command last_command{};
    double prev_record_t = -1.0;
    auto prev_wall_t = std::chrono::steady_clock::now();
    std::deque<Eigen::Vector3d> center_trail;
    std::string last_tracker_state;

    video.set(cv::CAP_PROP_POS_FRAMES, start_index);
    for (int i = 0; i < start_index; i++) {
      double t, w, x, y, z;
      if (!(text >> t >> w >> x >> y >> z)) break;
    }

    bool user_quit = false;
    bool paused = false;

    for (int frame_count = start_index; !exiter.exit(); frame_count++) {
      if (end_index > 0 && frame_count > end_index) break;

      video.read(img);
      if (img.empty()) break;

      double t, w, x, y, z;
      if (!(text >> t >> w >> x >> y >> z)) break;
      auto timestamp = t0 + std::chrono::microseconds(static_cast<int64_t>(t * 1e6));

      /// 自瞄核心逻辑
      solver.set_R_gimbal2world({w, x, y, z});

      auto yolo_start = std::chrono::steady_clock::now();
      auto armors = yolo.detect(img, frame_count);

      auto tracker_start = std::chrono::steady_clock::now();
      auto targets = tracker.track(armors, timestamp);

      auto aimer_start = std::chrono::steady_clock::now();
      auto command = aimer.aim(targets, timestamp, 27, false);

      if (
        !targets.empty() && aimer.debug_aim_point.valid &&
        std::abs(command.yaw - last_command.yaw) * degrees < 2)
        command.shoot = true;

      if (command.control) last_command = command;

      /// 调试输出
      auto finish = std::chrono::steady_clock::now();
      tools::logger()->info(
        "[{}] t={:.2f}s state={} yolo: {:.1f}ms, tracker: {:.1f}ms, aimer: {:.1f}ms", frame_count,
        t, tracker.state(), tools::delta_time(tracker_start, yolo_start) * 1e3,
        tools::delta_time(aimer_start, tracker_start) * 1e3,
        tools::delta_time(finish, aimer_start) * 1e3);

      tools::draw_text(
        img,
        fmt::format(
          "frame {} | t {:.2f}s | state {} | cmd {},{:.2f},{:.2f}", frame_count, t, tracker.state(),
          command.control, command.yaw * degrees, command.pitch * degrees),
        {10, 60}, {154, 50, 205});

      Eigen::Quaterniond gimbal_q{w, x, y, z};
      auto yaw = tools::eulers(gimbal_q, 2, 1, 0)[0];
      tools::draw_text(
        img, fmt::format("gimbal yaw {:.2f} deg", yaw * degrees), {10, 90}, {255, 255, 255});

      // 计算所有敌方颜色检测装甲板的原始 PnP 世界坐标，用于在 3D 场景中与 EKF 对比
      std::vector<Eigen::Vector3d> obs_armors_world;
      obs_armors_world.reserve(armors.size());
      for (const auto & armor : armors) {
        tools::draw_points(img, armor.points, {255, 180, 70});
        const auto xyz_in_gimbal = solver.solve_gimbal_xyz(armor);
        if (!xyz_in_gimbal) continue;
        const Eigen::Vector3d xyz_in_world = solver.R_gimbal2world() * (*xyz_in_gimbal);
        if (xyz_in_world.allFinite()) obs_armors_world.push_back(xyz_in_world);
      }

      nlohmann::json data;
      data["frame"] = frame_count;
      data["record_t"] = t;
      data["armor_num"] = armors.size();
      data["obs_armor_count"] = obs_armors_world.size();
      if (!obs_armors_world.empty()) {
        data["obs_armor_x"] = obs_armors_world.front()[0];
        data["obs_armor_y"] = obs_armors_world.front()[1];
        data["obs_armor_z"] = obs_armors_world.front()[2];
      }
      if (!armors.empty()) {
        const auto & armor = armors.front();
        data["armor_x"] = armor.xyz_in_world[0];
        data["armor_y"] = armor.xyz_in_world[1];
        data["armor_z"] = armor.xyz_in_world[2];
        data["armor_yaw"] = armor.ypr_in_world[0] * degrees;
        data["armor_yaw_raw"] = armor.yaw_raw * degrees;
        data["armor_center_x"] = armor.center_norm.x;
        data["armor_center_y"] = armor.center_norm.y;
      }

      data["gimbal_yaw"] = yaw * degrees;
      data["cmd_yaw"] = command.yaw * degrees;
      data["shoot"] = command.shoot ? 1 : 0;

      if (!targets.empty()) {
        const auto & target = targets.front();

        for (const Eigen::Vector4d & xyza : target.armor_xyza_list()) {
          auto image_points =
            solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
          tools::draw_points(img, image_points, {0, 255, 0});
        }

        auto aim_point = aimer.debug_aim_point;
        if (aim_point.valid) {
          Eigen::Vector4d aim_xyza = aim_point.xyza;
          auto image_points =
            solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
          tools::draw_points(img, image_points, {0, 0, 255});
        }

        // 观测器内部数据
        Eigen::VectorXd ekf_x = target.ekf_x();
        data["x"] = ekf_x[0];
        data["vx"] = ekf_x[1];
        data["y"] = ekf_x[2];
        data["vy"] = ekf_x[3];
        data["z"] = ekf_x[4];
        data["vz"] = ekf_x[5];
        data["a"] = ekf_x[6] * degrees;
        data["w"] = ekf_x[7];
        data["r"] = ekf_x[8];
        data["l"] = ekf_x[9];
        data["h"] = ekf_x[10];
        data["last_id"] = target.last_id;

        data["target_x"] = ekf_x[0];
        data["target_y"] = ekf_x[2];
        data["target_z"] = ekf_x[4];
        data["target_vx"] = ekf_x[1];
        data["target_vy"] = ekf_x[3];
        data["target_vz"] = ekf_x[5];
        data["target_yaw_deg"] = ekf_x[6] * degrees;
        data["target_spin_rad_s"] = ekf_x[7];
        data["target_radius_m"] = ekf_x[8];
        data["target_radius_offset_m"] = ekf_x[9];
        data["target_height_offset_m"] = ekf_x[10];
        data["target_distance_m"] =
          std::sqrt(ekf_x[0] * ekf_x[0] + ekf_x[2] * ekf_x[2] + ekf_x[4] * ekf_x[4]);

        center_trail.emplace_back(ekf_x[0], ekf_x[2], ekf_x[4]);
        while (center_trail.size() > max_trail_points) center_trail.pop_front();

        // 卡方检验数据
        const auto & ekf_data = target.ekf().data;
        data["residual_yaw"] = ekf_data.at("residual_yaw");
        data["residual_pitch"] = ekf_data.at("residual_pitch");
        data["residual_distance"] = ekf_data.at("residual_distance");
        data["residual_angle"] = ekf_data.at("residual_angle");
        data["nis"] = ekf_data.at("nis");
        data["nees"] = ekf_data.at("nees");
        data["nis_fail"] = ekf_data.at("nis_fail");
        data["nees_fail"] = ekf_data.at("nees_fail");
        data["recent_nis_failures"] = ekf_data.at("recent_nis_failures");

        data["ekf_residual_yaw_deg"] = ekf_data.at("residual_yaw") * degrees;
        data["ekf_residual_pitch_deg"] = ekf_data.at("residual_pitch") * degrees;
        data["ekf_residual_distance_m"] = ekf_data.at("residual_distance");
        data["ekf_residual_angle_deg"] = ekf_data.at("residual_angle") * degrees;
        data["ekf_nis"] = ekf_data.at("nis");
        data["ekf_nees"] = ekf_data.at("nees");
        data["ekf_recent_nis_failure_rate"] = ekf_data.at("recent_nis_failures");
      } else {
        center_trail.clear();
      }

      plotter.plot(data);

      if (omni_enabled) {
        tools::omni::plot(data);
        tools::omni::image(img, "reprojection");
        publish_omni_scene(
          solver.R_gimbal2world(), obs_armors_world, targets, aimer.debug_aim_point, center_trail);
        if (tracker.state() != last_tracker_state) {
          tools::omni::log(
            "INFO", fmt::format("[{}] t={:.2f}s tracker -> {}", frame_count, t, tracker.state()));
          last_tracker_state = tracker.state();
        }
      }

      // 按录像时间戳节流，便于在 3D 场景中按真实时间节奏观察
      if (replay_speed > 0.0 && prev_record_t >= 0.0) {
        const double dt_record = std::clamp(t - prev_record_t, 0.0, 0.5);
        const auto target_wall =
          prev_wall_t + std::chrono::duration<double>(dt_record / replay_speed);
        const auto now = std::chrono::steady_clock::now();
        if (target_wall > now) std::this_thread::sleep_until(target_wall);
      }
      prev_record_t = t;
      prev_wall_t = std::chrono::steady_clock::now();

      if (!headless) {
        cv::Mat resized;
        cv::resize(img, resized, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
        cv::imshow("reprojection", resized);
        do {
          auto key = cv::waitKey(paused ? 30 : 1);
          if (key == 'q' || key == 27) {
            user_quit = true;
            break;
          }
          if (key == ' ') paused = !paused;
        } while (paused && !exiter.exit());
        if (user_quit) break;
      }
    }

    if (user_quit || !loop_replay) break;
  }

  return 0;
}