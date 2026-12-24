// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__PACKET_HPP_
#define RM_SERIAL_DRIVER__PACKET_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

namespace rm_serial_driver
{

// RM Sentry 上下位机通信协议（USB CDC，帧头 0x5A，DJI CRC8 + CRC16）
constexpr uint8_t kSentrySof = 0x5A;
constexpr uint8_t kSentryCmdId = 0x01;          // 下行：上位机 -> 下位机
constexpr uint8_t kSentryImuId = 0x02;          // 上行：下位机 -> 上位机
constexpr uint8_t kSentryImuPayloadLen = 28;    // 0x1C = time_stamp(4) + data(24)
constexpr uint8_t kSentryCmdPayloadLen = 43;    // 0x2B = time_stamp(4) + data(39)

/// @brief 哨兵通用帧头（4 字节）
struct SentryFrameHeader
{
  uint8_t sof = kSentrySof;  // 0x5A
  uint8_t len = 0;           // time_stamp + data 字节数
  uint8_t id = 0;            // 数据包 ID (0x01 / 0x02)
  uint8_t crc = 0;           // [0..2] CRC8
} __attribute__((packed));

/// @brief 哨兵上行 IMU 数据包（下位机 -> 上位机，SendDataImu_s，34 字节）
struct SentryReceivePacket
{
  SentryFrameHeader frame_header{kSentrySof, kSentryImuPayloadLen, kSentryImuId, 0};
  uint32_t time_stamp = 0;  // ms
  struct
  {
    float yaw = 0.0f;        // rad
    float pitch = 0.0f;      // rad
    float roll = 0.0f;       // rad
    float yaw_vel = 0.0f;    // rad/s
    float pitch_vel = 0.0f;  // rad/s
    float roll_vel = 0.0f;   // rad/s
  } __attribute__((packed)) data;
  uint16_t crc = 0;  // [0..31] CRC16（小端）
} __attribute__((packed));

/// @brief 哨兵下行机器人控制指令数据包（上位机 -> 下位机，ReceiveDataRobotCmd_s，49 字节）
struct SentrySendPacket
{
  SentryFrameHeader frame_header{kSentrySof, kSentryCmdPayloadLen, kSentryCmdId, 0};
  uint32_t time_stamp = 0;  // ms
  struct
  {
    struct
    {
      float vx = 0.0f;  // m/s
      float vy = 0.0f;  // m/s
      float wz = 0.0f;  // rad/s
    } __attribute__((packed)) speed_vector;

    struct
    {
      float roll = 0.0f;       // 预留，填 0.0f
      float pitch = 0.0f;      // 预留，填 0.0f
      float yaw = 0.0f;        // 预留，填 0.0f
      float leg_lenth = 0.0f;  // 预留，填 0.0f
    } __attribute__((packed)) chassis;

    struct
    {
      float pitch = 0.0f;  // rad
      float yaw = 0.0f;    // rad
    } __attribute__((packed)) gimbal;

    struct
    {
      uint8_t fire = 0;     // 0 停发，1 发射
      uint8_t fric_on = 0;  // 0 关，1 开
    } __attribute__((packed)) shoot;

    struct
    {
      bool tracking = false;  // 1 byte，0 未锁定，1 锁定追踪
    } __attribute__((packed)) tracking;
  } __attribute__((packed)) data;
  uint16_t checksum = 0;  // [0..46] CRC16（小端）
} __attribute__((packed));

using FrameHeader_t = SentryFrameHeader;
using SendDataImu_s = SentryReceivePacket;
using ReceiveDataRobotCmd_s = SentrySendPacket;

static_assert(sizeof(FrameHeader_t) == 4, "FrameHeader_t must be 4 bytes");
static_assert(sizeof(SendDataImu_s) == 34, "SendDataImu_s must be 34 bytes");
static_assert(sizeof(ReceiveDataRobotCmd_s) == 49, "ReceiveDataRobotCmd_s must be 49 bytes");
static_assert(offsetof(SendDataImu_s, time_stamp) == 4, "IMU time_stamp offset must be 4");
static_assert(offsetof(SendDataImu_s, data) == 8, "IMU data offset must be 8");
static_assert(offsetof(SendDataImu_s, crc) == 32, "IMU crc offset must be 32");
static_assert(offsetof(ReceiveDataRobotCmd_s, time_stamp) == 4, "CMD time_stamp offset must be 4");
static_assert(offsetof(ReceiveDataRobotCmd_s, data) == 8, "CMD data offset must be 8");
static_assert(offsetof(ReceiveDataRobotCmd_s, checksum) == 47, "CMD checksum offset must be 47");
static_assert(sizeof(bool) == 1, "bool must be 1 byte");

/// @brief 步兵收发数据结构体
struct InfantryReceivePacket
{
  uint8_t header = 0xBE;
  float pitch;
  float yaw;
  float roll;
  float shoot_speed;
  uint8_t current_color;
  uint8_t mode;//AUTO_AIM: 0, SMALL_BUFF: 1, BIG_BUFF: 2
  uint8_t game_state; // 0: 未开始 1: 准备阶段 2: 裁判系统自检 3: 5秒倒计时 4: 比赛中 5: 比赛结算中
  uint8_t on_shoot;
  float shoot_frequency;
  uint16_t checksum = 0;
} __attribute__((packed));//27字节

struct InfantrySendPacket
{
  uint8_t header = 0xBE;  
  float pitch;
  float yaw; 
  uint8_t enable_shoot;
  uint8_t state;//自瞄在线: 1,自瞄锁定：2
  float buff_shoot_delay;
  uint16_t checksum = 0;
  uint8_t tail = 0xED;
} __attribute__((packed));

/// @brief 英雄收发数据结构体
struct HeroReceivePacket
{
  uint8_t header = 0xBE;
  float pitch;
  float yaw;
  float roll;
  float shoot_speed;
  uint8_t current_color;
  uint8_t mode;//AUTO_AIM: 0, SMALL_BUFF: 1, BIG_BUFF: 2
  uint8_t game_state; // 0: 未开始 1: 准备阶段 2: 裁判系统自检 3: 5秒倒计时 4: 比赛中 5: 比赛结算中
  uint8_t on_shoot;
  uint16_t checksum = 0;
} __attribute__((packed));//23字节

struct HeroSendPacket
{
  uint8_t header = 0xBE;  
  float pitch;
  float yaw; 
  uint8_t enable_shoot;
  uint8_t state;//自瞄在线: 1,自瞄锁定：2
  uint8_t enemy_number;//追踪的车辆编号
  uint8_t edgemode;
  uint16_t checksum = 0;
  uint8_t tail = 0xED;
} __attribute__((packed));

// std::vector<uint8_t> ===> ReceivePacket
template <typename PacketType>
inline PacketType fromVector(const std::vector<uint8_t> & data)
{
  static_assert(std::is_trivially_copyable<PacketType>::value, "PacketType must be trivially copyable");
  PacketType packet{};
  const size_t copy_size = std::min(data.size(), sizeof(PacketType));
  if (copy_size > 0) {
    std::memcpy(&packet, data.data(), copy_size);
  }
  return packet;
}
// SendPacket ===> std::vector<uint8_t>
template <typename PacketType>
inline std::vector<uint8_t> toVector(const PacketType & data)
{
  static_assert(std::is_trivially_copyable<PacketType>::value, "PacketType must be trivially copyable");
  std::vector<uint8_t> packet(sizeof(PacketType));
  std::memcpy(packet.data(), &data, sizeof(PacketType));
  return packet;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__PACKET_HPP_
