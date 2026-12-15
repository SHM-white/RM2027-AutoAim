#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "io/uds/uds_server.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace io {

UdsServer::UdsServer(const std::string & config_path)
: path_("/tmp/rm_sentry/vision.sock")
{
  try {
    const auto yaml = tools::load(config_path);
    if (yaml["ipc_socket_path"]) path_ = yaml["ipc_socket_path"].as<std::string>();
  } catch (const std::exception & e) {
    tools::logger()->error("[UDS] Failed to read configuration: {}", e.what());
  }
}

UdsServer::~UdsServer()
{
  stop();
}

bool UdsServer::setup_socket()
{
  int fd = -1;
  bool bound = false;
  const auto fail = [&](const char * operation, int error) {
    tools::logger()->error("[UDS] {} ({}): {}", operation, path_, std::strerror(error));
    if (fd >= 0) ::close(fd);
    if (bound) ::unlink(path_.c_str());
    return false;
  };

  try {
    const auto parent = std::filesystem::path(path_).parent_path();
    if (!parent.empty()) {
      std::error_code error;
      const bool exists = std::filesystem::exists(parent, error);
      if (error) return fail("inspect parent directory", error.value());
      if (!exists) {
        const bool created = std::filesystem::create_directories(parent, error);
        if (error) return fail("create parent directory", error.value());
        if (created && ::chmod(parent.c_str(), 0700) < 0) return fail("chmod parent", errno);
      }
    }

    if (::unlink(path_.c_str()) < 0 && errno != ENOENT) return fail("unlink", errno);
    fd = ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (fd < 0) return fail("socket", errno);

    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    const int length = std::snprintf(address.sun_path, sizeof(address.sun_path), "%s", path_.c_str());
    if (length <= 0 || static_cast<size_t>(length) >= sizeof(address.sun_path) ||
        path_.find('\0') != std::string::npos) {
      return fail("invalid socket path", ENAMETOOLONG);
    }
    if (::bind(fd, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
      return fail("bind", errno);
    }
    bound = true;
    if (::chmod(path_.c_str(), 0660) < 0) return fail("chmod socket", errno);
    if (::listen(fd, 4) < 0) return fail("listen", errno);
    listen_fd_ = fd;
    return true;
  } catch (const std::exception & e) {
    tools::logger()->error("[UDS] Socket setup failed ({}): {}", path_, e.what());
    if (fd >= 0) ::close(fd);
    if (bound) ::unlink(path_.c_str());
    return false;
  }
}

void UdsServer::start()
{
  std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
  if (running_) return;
  if (!setup_socket()) return;
  running_ = true;
  try {
    thread_ = std::thread(&UdsServer::read_loop, this);
  } catch (const std::exception & e) {
    running_ = false;
    ::close(listen_fd_);
    listen_fd_ = -1;
    ::unlink(path_.c_str());
    tools::logger()->error("[UDS] Failed to start thread: {}", e.what());
    return;
  }
  tools::logger()->info("[UDS] Listening on {}", path_);
}

void UdsServer::stop()
{
  std::lock_guard<std::mutex> lifecycle_lock(lifecycle_mutex_);
  running_ = false;
  if (thread_.joinable()) thread_.join();
  std::lock_guard<std::mutex> fd_lock(fd_mutex_);
  const bool had_socket = listen_fd_ >= 0;
  if (client_fd_ >= 0) {
    ::close(client_fd_);
    client_fd_ = -1;
    tools::logger()->info("[UDS] Client disconnected");
  }
  if (listen_fd_ >= 0) {
    ::close(listen_fd_);
    listen_fd_ = -1;
  }
  if (had_socket) ::unlink(path_.c_str());
  std::lock_guard<std::mutex> state_lock(state_mutex_);
  connected_ = false;
  last_rx_ = {};
  last_command_rx_ = {};
}

void UdsServer::accept_client()
{
  const int fd = ::accept4(listen_fd_, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
  if (fd < 0) {
    if (errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK) {
      tools::logger()->error("[UDS] accept4: {}", std::strerror(errno));
    }
    return;
  }
  struct ucred cred{};
  socklen_t length = sizeof(cred);
  if (::getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &cred, &length) < 0) {
    tools::logger()->error("[UDS] SO_PEERCRED: {}", std::strerror(errno));
    ::close(fd);
    return;
  }
  if (cred.uid != ::getuid()) {
    ::close(fd);
    return;
  }

  std::lock_guard<std::mutex> fd_lock(fd_mutex_);
  if (client_fd_ >= 0) {
    ::close(client_fd_);
    tools::logger()->info("[UDS] Previous client disconnected");
  }
  client_fd_ = fd;
  std::lock_guard<std::mutex> state_lock(state_mutex_);
  command_ = {};
  selection_ = {};
  invincible_ = {};
  pose_ = {};
  connected_ = true;
  last_rx_ = std::chrono::steady_clock::now();
  last_command_rx_ = {};
  tools::logger()->info("[UDS] Client accepted (pid {})", cred.pid);
}

void UdsServer::close_client(int fd)
{
  std::lock_guard<std::mutex> fd_lock(fd_mutex_);
  if (fd < 0 || client_fd_ != fd) return;
  ::close(client_fd_);
  client_fd_ = -1;
  std::lock_guard<std::mutex> state_lock(state_mutex_);
  connected_ = false;
  last_rx_ = {};
  last_command_rx_ = {};
  tools::logger()->info("[UDS] Client disconnected");
}

void UdsServer::read_loop()
{
  while (running_) {
    int client;
    {
      std::lock_guard<std::mutex> lock(fd_mutex_);
      client = client_fd_;
    }
    pollfd fds[2]{{listen_fd_, POLLIN, 0}, {client, POLLIN, 0}};
    const int result = ::poll(fds, 2, 50);
    if (!running_) break;
    if (result < 0) {
      if (errno != EINTR) tools::logger()->error("[UDS] poll: {}", std::strerror(errno));
      continue;
    }
    if (result == 0) continue;
    if (fds[0].revents & POLLIN) accept_client();
    if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
      tools::logger()->error("[UDS] Listening socket poll error");
      break;
    }
    if (client < 0 || !(fds[1].revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL))) continue;

    bool disconnect = false;
    {
      // Keep the descriptor stable through recv and state updates.
      std::lock_guard<std::mutex> fd_lock(fd_mutex_);
      if (client_fd_ != client) continue;
      uint8_t buffer[2048];
      const ssize_t n = ::recv(client, buffer, sizeof(buffer), 0);
      if (n < 0) {
        const int error = errno;
        if (error == EAGAIN || error == EWOULDBLOCK) continue;
        tools::logger()->error("[UDS] recv: {}", std::strerror(error));
        disconnect = true;
      } else if (n == 0) {
        disconnect = true;
      } else if (static_cast<size_t>(n) >= sizeof(uds::Header)) {
        uds::Header header;
        std::memcpy(&header, buffer, sizeof(header));
        if (header.magic != uds::kMagic || header.version != uds::kVersion ||
            header.payload_size > uds::kMaxPayload ||
            sizeof(header) + header.payload_size != static_cast<size_t>(n)) continue;
        const uint16_t expected_crc = header.crc16;
        header.crc16 = 0;
        std::memcpy(buffer, &header, sizeof(header));
        if (uds::crc16(buffer, static_cast<size_t>(n)) != expected_crc) continue;
        header.crc16 = expected_crc;
        std::memcpy(buffer, &header, sizeof(header));
        dispatch(header.type, buffer + sizeof(header), header.payload_size);
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        last_rx_ = std::chrono::steady_clock::now();
      }
      if (fds[1].revents & (POLLHUP | POLLERR | POLLNVAL)) disconnect = true;
    }
    if (disconnect) close_client(client);
  }
}

void UdsServer::dispatch(uint16_t type, const uint8_t * payload, uint32_t size)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  switch (static_cast<uds::MsgType>(type)) {
    case uds::MsgType::DecisionCommand:
      if (size == sizeof(command_)) {
        std::memcpy(&command_, payload, size);
        last_command_rx_ = std::chrono::steady_clock::now();
      }
      break;
    case uds::MsgType::DecisionTargetSelection: {
      if (size != sizeof(selection_)) break;
      uds::TargetSelection selection;
      std::memcpy(&selection, payload, size);
      if (selection.count <= 16) selection_ = selection;
      break;
    }
    case uds::MsgType::DecisionInvincible: {
      if (size != sizeof(invincible_)) break;
      uds::InvincibleList invincible;
      std::memcpy(&invincible, payload, size);
      if (invincible.count <= 16) invincible_ = invincible;
      break;
    }
    case uds::MsgType::DecisionPose:
      if (size == sizeof(pose_)) std::memcpy(&pose_, payload, size);
      break;
    case uds::MsgType::DecisionHeartbeat:
      last_rx_ = std::chrono::steady_clock::now();
      break;
    default:
      break;
  }
}

uds::DecisionCommand UdsServer::command() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (
    !connected_ ||
    std::chrono::steady_clock::now() - last_command_rx_ > std::chrono::milliseconds(500)) {
    return uds::DecisionCommand{};
  }
  return command_;
}

uds::TargetSelection UdsServer::target_selection() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!connected_ || std::chrono::steady_clock::now() - last_rx_ > std::chrono::milliseconds(500)) {
    return uds::TargetSelection{};
  }
  return selection_;
}

uds::InvincibleList UdsServer::invincible() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!connected_ || std::chrono::steady_clock::now() - last_rx_ > std::chrono::milliseconds(500)) {
    return uds::InvincibleList{};
  }
  return invincible_;
}

uds::DecisionPose UdsServer::pose() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!connected_ || std::chrono::steady_clock::now() - last_rx_ > std::chrono::milliseconds(500)) {
    return uds::DecisionPose{};
  }
  return pose_;
}

bool UdsServer::connected() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return connected_;
}

bool UdsServer::fresh(std::chrono::milliseconds max_age) const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return connected_ && std::chrono::steady_clock::now() - last_rx_ <= max_age;
}

bool UdsServer::send_packet(uds::MsgType type, const void * payload, size_t size)
{
  if (size > uds::kMaxPayload || (size != 0 && payload == nullptr)) return false;
  int fd;
  int error = 0;
  {
    std::lock_guard<std::mutex> lock(fd_mutex_);
    fd = client_fd_;
    if (fd < 0) return false;
    uint8_t buffer[sizeof(uds::Header) + uds::kMaxPayload]{};
    uds::Header header{};
    header.magic = uds::kMagic;
    header.version = uds::kVersion;
    header.type = static_cast<uint16_t>(type);
    header.seq = ++seq_;
    timespec stamp{};
    if (::clock_gettime(CLOCK_MONOTONIC, &stamp) < 0) {
      tools::logger()->error("[UDS] clock_gettime: {}", std::strerror(errno));
      return false;
    }
    header.stamp_ns = static_cast<uint64_t>(stamp.tv_sec) * 1000000000ULL + stamp.tv_nsec;
    header.payload_size = static_cast<uint32_t>(size);
    std::memcpy(buffer, &header, sizeof(header));
    if (size != 0) std::memcpy(buffer + sizeof(header), payload, size);
    header.crc16 = uds::crc16(buffer, sizeof(header) + size);
    std::memcpy(buffer, &header, sizeof(header));
    const ssize_t sent = ::send(fd, buffer, sizeof(header) + size, MSG_NOSIGNAL | MSG_DONTWAIT);
    if (sent == static_cast<ssize_t>(sizeof(header) + size)) return true;
    if (sent >= 0) return false;
    error = errno;
  }
  if (error == EAGAIN || error == EWOULDBLOCK || error == ENOBUFS) return false;
  tools::logger()->error("[UDS] send: {}", std::strerror(error));
  if (error == EPIPE || error == ECONNRESET || error == EBADF) close_client(fd);
  return false;
}

bool UdsServer::send_target(const uds::TargetState & target)
{
  return send_packet(uds::MsgType::VisionTarget, &target, sizeof(target));
}

bool UdsServer::send_referee(uint16_t cmd_id, const uint8_t * data, size_t len)
{
  uds::RefereeFrame frame{};
  frame.cmd_id = cmd_id;
  frame.len = static_cast<uint16_t>(std::min(len, sizeof(frame.data)));
  if (frame.len != 0) {
    if (data == nullptr) return false;
    std::memcpy(frame.data, data, frame.len);
  }
  return send_packet(uds::MsgType::VisionReferee, &frame, sizeof(frame));
}

bool UdsServer::send_status(const uds::VisionStatus & status)
{
  return send_packet(uds::MsgType::VisionStatus, &status, sizeof(status));
}

}  // namespace io
