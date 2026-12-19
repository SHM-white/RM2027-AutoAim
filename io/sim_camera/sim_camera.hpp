#pragma once

#include <sys/un.h>

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include "../camera.hpp"

namespace io
{
class SimCamera : public CameraBase
{
public:
  SimCamera(
    const std::string & socket_path, CameraFramePolicy policy = CameraFramePolicy::keep_queued);
  ~SimCamera();

  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;

private:
  struct Frame
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
  };

  void run(sockaddr_un address);
  void receive_frames(int fd);

  const std::size_t capacity_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<Frame> frames_;
  std::size_t waiting_readers_ = 0;
  bool quit_ = false;
  int socket_fd_ = -1;
  std::thread reader_;
};
}  // namespace io
