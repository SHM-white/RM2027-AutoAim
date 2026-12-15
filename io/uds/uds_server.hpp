#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "io/uds/messages.hpp"

namespace io {

class UdsServer {
public:
  explicit UdsServer(const std::string & config_path);
  ~UdsServer();

  UdsServer(const UdsServer &) = delete;
  UdsServer & operator=(const UdsServer &) = delete;

  void start();
  void stop();

  bool send_target(const uds::TargetState & target);
  bool send_referee(uint16_t cmd_id, const uint8_t * data, size_t len);
  bool send_status(const uds::VisionStatus & status);

  uds::DecisionCommand command() const;
  uds::TargetSelection target_selection() const;
  uds::InvincibleList invincible() const;
  uds::DecisionPose pose() const;
  bool connected() const;
  bool fresh(std::chrono::milliseconds max_age = std::chrono::milliseconds(500)) const;

private:
  void read_loop();
  void accept_client();
  void close_client(int fd);
  void dispatch(uint16_t type, const uint8_t * payload, uint32_t size);
  bool send_packet(uds::MsgType type, const void * payload, size_t size);
  bool setup_socket();

  std::string path_;
  int listen_fd_ = -1;
  int client_fd_ = -1;
  std::atomic<bool> running_{false};
  std::thread thread_;

  std::mutex lifecycle_mutex_;
  mutable std::mutex fd_mutex_;
  mutable std::mutex state_mutex_;
  uint32_t seq_ = 0;
  bool connected_ = false;
  std::chrono::steady_clock::time_point last_rx_{};
  std::chrono::steady_clock::time_point last_command_rx_{};

  uds::DecisionCommand command_{};
  uds::TargetSelection selection_{};
  uds::InvincibleList invincible_{};
  uds::DecisionPose pose_{};
};

}  // namespace io
