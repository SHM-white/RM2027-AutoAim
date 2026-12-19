#include "sim_camera.hpp"

#include <endian.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <utility>

namespace io
{
namespace
{
#pragma pack(push, 1)
struct SimFrameHeader
{
  uint32_t magic;
  uint32_t width;
  uint32_t height;
  uint32_t channels;
  uint64_t seq;
  uint64_t capture_monotonic_ns;
};
#pragma pack(pop)
static_assert(sizeof(SimFrameHeader) == 32);

bool receive_exact(int fd, void * buffer, std::size_t remaining)
{
  auto data = static_cast<unsigned char *>(buffer);
  while (remaining > 0) {
    const auto count = ::recv(fd, data, remaining, 0);
    if (count < 0 && errno == EINTR) continue;
    if (count <= 0) return false;
    data += count;
    remaining -= count;
  }
  return true;
}
}  // namespace

SimCamera::SimCamera(const std::string & socket_path, CameraFramePolicy policy)
: capacity_(policy == CameraFramePolicy::keep_latest ? 1 : 2)
{
  sockaddr_un address{};
  address.sun_family = AF_UNIX;
  if (socket_path.empty() || socket_path.size() >= sizeof(address.sun_path)) {
    throw std::invalid_argument("Invalid sim_camera_socket path length");
  }
  std::memcpy(address.sun_path, socket_path.c_str(), socket_path.size() + 1);
  reader_ = std::thread(&SimCamera::run, this, address);
}

SimCamera::~SimCamera()
{
  {
    std::unique_lock<std::mutex> lock(mutex_);
    quit_ = true;
    if (socket_fd_ >= 0) ::shutdown(socket_fd_, SHUT_RDWR);
    cv_.notify_all();
    cv_.wait(lock, [this] { return waiting_readers_ == 0; });
  }
  reader_.join();
}

void SimCamera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  std::unique_lock<std::mutex> lock(mutex_);
  ++waiting_readers_;
  const bool ready = cv_.wait_for(
    lock, std::chrono::milliseconds(100), [this] { return quit_ || !frames_.empty(); });
  --waiting_readers_;
  if (quit_ || !ready) {
    img.release();
    if (quit_) cv_.notify_all();
    return;
  }
  img = std::move(frames_.front().img);
  timestamp = frames_.front().timestamp;
  frames_.pop_front();
}

void SimCamera::run(sockaddr_un address)
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (!quit_) {
    // A full Unix socket backlog must not block shutdown during connect.
    socket_fd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (socket_fd_ >= 0) {
      if (
        ::connect(socket_fd_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) == 0 &&
        ::fcntl(socket_fd_, F_SETFL, 0) == 0) {
        lock.unlock();
        receive_frames(socket_fd_);
        lock.lock();
      }
      ::close(socket_fd_);
      socket_fd_ = -1;
    }
    cv_.wait_for(lock, std::chrono::milliseconds(50), [this] { return quit_; });
  }
}

void SimCamera::receive_frames(int fd)
{
  using Clock = std::chrono::steady_clock;
  SimFrameHeader header{};
  while (receive_exact(fd, &header, sizeof(header))) {
    const auto width = le32toh(header.width);
    const auto height = le32toh(header.height);
    if (
      le32toh(header.magic) != 0x524D4341 || le32toh(header.channels) != 3 || width == 0 ||
      height == 0 || width > 4096 || height > 4096) {
      return;
    }

    cv::Mat img(static_cast<int>(height), static_cast<int>(width), CV_8UC3);
    if (!receive_exact(fd, img.data, img.total() * img.elemSize())) return;
    const auto ns = le64toh(header.capture_monotonic_ns);
    const auto timestamp = ns ? Clock::time_point(std::chrono::nanoseconds(ns)) : Clock::now();

    std::lock_guard<std::mutex> lock(mutex_);
    if (quit_) return;
    if (frames_.size() == capacity_) frames_.pop_front();
    frames_.push_back({std::move(img), timestamp});
    cv_.notify_one();
  }
}
}  // namespace io
