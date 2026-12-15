#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace io::uds {

inline constexpr uint32_t kMagic = 0x31564D52;  // bytes 'R','M','V','1'
inline constexpr uint16_t kVersion = 1;
inline constexpr std::size_t kMaxPayload = 1024;

enum class MsgType : uint16_t {
  VisionTarget = 1,
  VisionReferee = 2,
  VisionStatus = 3,
  DecisionCommand = 16,
  DecisionTargetSelection = 17,
  DecisionInvincible = 18,
  DecisionHeartbeat = 19,
  DecisionPose = 20,
};

enum class TargetStateCode : uint8_t {
  Lost = 0,
  Detecting = 1,
  Tracking = 2,
  TempLost = 3,
  Switching = 4,
};

enum class Frame : uint8_t {
  Gimbal = 0,
  Chassis = 1,
  World = 2,
  Field = 3,
};

enum class Mode : uint8_t {
  Idle = 0,
  Patrol = 1,
  Pursue = 2,
  Retreat = 3,
  Recover = 4,
  Buff = 5,
};

#pragma pack(push, 1)
struct Header {
  uint32_t magic;
  uint16_t version;
  uint16_t type;
  uint32_t seq;
  uint64_t stamp_ns;
  uint32_t payload_size;
  uint16_t crc16;
  uint16_t reserved;
};
static_assert(sizeof(Header) == 28, "UDS header changed");

struct TargetState {
  uint8_t valid;
  uint8_t state;
  uint8_t target_id;
  uint8_t frame;
  float x, y, z;
  float vx, vy;
  float world_x, world_y, world_z;
  float gimbal_x, gimbal_y, gimbal_z;
  float distance;
  float yaw;
  float gimbal_yaw;
  float gimbal_pitch;
};
static_assert(sizeof(TargetState) == 64, "TargetState changed");

struct RefereeFrame {
  uint16_t cmd_id;
  uint16_t len;
  uint8_t data[256];
};
static_assert(sizeof(RefereeFrame) == 260, "RefereeFrame changed");

struct VisionStatus {
  uint8_t tracking_state;
  uint8_t game_progress;
  uint8_t camera_ok;
  uint8_t gimbal_ok;
  uint32_t frame_count;
  uint8_t target_id;
  uint8_t reserved[3];
};
static_assert(sizeof(VisionStatus) == 12, "VisionStatus changed");

struct DecisionCommand {
  uint8_t mode;
  uint8_t fire_enable;
  uint8_t target_id;
  uint8_t reserved;
};
static_assert(sizeof(DecisionCommand) == 4, "DecisionCommand changed");

struct TargetSelection {
  uint8_t enabled;
  uint8_t count;
  int8_t ids[16];
};
static_assert(sizeof(TargetSelection) == 18, "TargetSelection changed");

struct InvincibleList {
  uint8_t count;
  int8_t ids[16];
};
static_assert(sizeof(InvincibleList) == 17, "InvincibleList changed");

struct DecisionPose {
  float x, y, yaw;
  float vx, vy, wz;
  uint8_t localization_state;
  uint8_t reserved[3];
};
static_assert(sizeof(DecisionPose) == 28, "DecisionPose changed");
#pragma pack(pop)

// CRC16: reflected poly 0x8408, init 0xFFFF, no final xor.
inline uint16_t crc16(const uint8_t * data, std::size_t len)
{
  uint16_t crc = 0xFFFF;
  while (len--) {
    crc ^= *data++;
    for (int i = 0; i < 8; ++i)
      crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0x8408)
                      : static_cast<uint16_t>(crc >> 1);
  }
  return crc;
}

}  // namespace io::uds
