#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <optional>

#include "io/reconnecting_serial.hpp"
#include "tools/thread_safe_queue.hpp"
#include "io/command.hpp"
#include "io/vision_protocol.hpp"
#include "io/dm_imu/dm_imu.hpp"


namespace io
{
enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

struct GimbalState
{
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
};

struct GimbalFeedback
{
  // Original AB payload, wxyz, body -> world; invalid data stays invalid.
  Eigen::Quaterniond q{0, 0, 0, 0};
  GimbalState state{};
  GimbalMode mode = GimbalMode::IDLE;
  std::chrono::steady_clock::time_point received{};
  uint64_t generation = 0;
};

class Gimbal
{
public:
  Gimbal(const std::string & config_path);
  Gimbal(const std::string & config_path, const std::string & com_port_override);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  std::optional<GimbalFeedback> feedback() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);
  // Calibration must distinguish valid zero rotation from missing telemetry.
  // Samples outside the requested time window are not usable for image pairing.
  std::optional<Eigen::Quaterniond> try_q(
    std::chrono::steady_clock::time_point t,
    std::chrono::milliseconds max_delta = std::chrono::milliseconds(50));

  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

  void send(const io::Command & cmd);
  void send(io::VisionToGimbal VisionToGimbal);
  void send_imu_forward(const DM_IMU & imu);

private:
  ReconnectingSerial serial_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  VisionToGimbal tx_data_gimbal;

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_{};
  std::optional<GimbalFeedback> feedback_;
  std::chrono::steady_clock::time_point last_feedback_{};
  uint64_t last_feedback_generation_ = 0;
  std::chrono::nanoseconds imu_rx_delay_{0};
  mutable std::mutex q_mutex_;
  bool feedback_fresh() const;
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>, true>
    queue_{1000};

  bool read(uint8_t * buffer, size_t size);
  void read_thread();
  void send_gimbal_data();
};

}  // namespace io

#endif  // IO__GIMBAL_HPP
