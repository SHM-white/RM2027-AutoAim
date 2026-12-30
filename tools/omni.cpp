#include "omni.hpp"

#include <omniscope/omniscope.hpp>
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <exception>

#include "tools/logger.hpp"

namespace tools
{
namespace omni
{
namespace
{
std::atomic<bool> enabled_{false};
}

bool init(const std::string & config_path, const std::string & default_sender)
{
  try {
    if (enabled_.exchange(false)) ::omniscope::shutdown();

    const auto yaml = YAML::LoadFile(config_path);
    ::omniscope::RemoteLogger::Config cfg;
    cfg.sender_name = default_sender;
    cfg.enable_local = false;
    cfg.heartbeat_interval_ms = 500;

    const auto node = yaml["remote_logger"];
    if (node && node.IsMap()) {
      if (node["control_port"]) cfg.control_port = node["control_port"].as<uint16_t>();
      if (node["beacon_port"]) cfg.beacon_port = node["beacon_port"].as<uint16_t>();
      if (node["enable_remote"]) cfg.enable_remote = node["enable_remote"].as<bool>();
      if (node["enable_local"]) cfg.enable_local = node["enable_local"].as<bool>();
      if (node["log_dir"]) cfg.log_dir = node["log_dir"].as<std::string>();
      if (node["var_buffer_size"]) cfg.var_buffer_size = node["var_buffer_size"].as<size_t>();
      if (node["img_buffer_size"]) cfg.img_buffer_size = node["img_buffer_size"].as<size_t>();
      if (node["img_width"]) cfg.img_width = node["img_width"].as<int>();
      if (node["img_quality"]) cfg.img_quality = node["img_quality"].as<int>();
      if (node["heartbeat_interval_ms"])
        cfg.heartbeat_interval_ms = node["heartbeat_interval_ms"].as<uint32_t>();
      if (node["sender_name"]) cfg.sender_name = node["sender_name"].as<std::string>();
      if (node["app"]) cfg.app = node["app"].as<std::string>();
      if (node["beacon_interval_ms"])
        cfg.beacon_interval_ms = node["beacon_interval_ms"].as<uint32_t>();
      if (node["head_timeout_ms"])
        cfg.head_timeout_ms = node["head_timeout_ms"].as<uint32_t>();
    }

    ::omniscope::init(cfg);
    enabled_ = true;
    tools::logger()->info(
      "OmniScope 遥测已启用：sender={} remote={} local={} control={} beacon={} log_dir={}",
      cfg.sender_name, cfg.enable_remote, cfg.enable_local, cfg.control_port, cfg.beacon_port,
      cfg.log_dir);
    return true;
  } catch (const std::exception & e) {
    enabled_ = false;
    tools::logger()->warn("OmniScope 初始化失败，继续运行：{}", e.what());
    return false;
  }
}

void shutdown()
{
  if (enabled_.exchange(false)) ::omniscope::shutdown();
}

bool enabled() { return enabled_.load(); }

void plot(const nlohmann::json & data)
{
  if (enabled()) ::omniscope::plot(data);
}

void image(const cv::Mat & image, const std::string & stream)
{
  if (!enabled() || image.empty()) return;
  ::omniscope::plot_image(image, {{"name", stream}});
}

void log(const std::string & level, const std::string & message)
{
  if (enabled()) ::omniscope::log(level, message);
}

void marker(const ::omniscope::Marker & marker)
{
  if (enabled()) ::omniscope::plot_marker(marker);
}

void markers(const std::vector<::omniscope::Marker> & markers)
{
  if (enabled() && !markers.empty()) ::omniscope::plot_markers(markers);
}

void tf(const ::omniscope::TransformStamped & transform)
{
  if (enabled()) ::omniscope::plot_tf(transform);
}

}  // namespace omni
}  // namespace tools
