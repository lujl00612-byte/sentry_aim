// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <serial_driver/serial_driver.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// C++ system
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include <iostream>
#include <iomanip>
#include <fstream>
#include <filesystem>
#include <chrono>
#include <ctime>

#include "rm_serial_driver/crc.hpp"
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/rm_serial_driver.hpp"

namespace rm_serial_driver
{
namespace
{
uint32_t currentUnixTimeMs()
{
  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch());
  return static_cast<uint32_t>(now_ms.count());
}
}  // namespace

RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions & options)
: Node("rm_serial_driver", options),
  owned_ctx_{new IoContext(2)},
  serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
{
  RCLCPP_INFO(get_logger(), "Start RMSerialDriver!");

  getParams();

  program_mode = this->declare_parameter("program_mode", 0);
  default_shoot_speed_ = this->declare_parameter("default_shoot_speed", 21.0);
  sentry_default_color_ = this->declare_parameter("sentry_default_color", 1);
  sentry_fric_on_mode_ = this->declare_parameter<std::string>("sentry_fric_on_mode", "control");
  const double fric_spinup_delay_s =
    std::clamp(this->declare_parameter("sentry_fric_spinup_delay", 0.45), 0.0, 3.0);
  sentry_fric_spinup_delay_ns_ =
    static_cast<std::int64_t>(std::llround(fric_spinup_delay_s * 1e9));
  sentry_always_tracking_hold_ = this->declare_parameter("sentry_always_tracking_hold", true);
  sentry_send_rate_hz_ = std::clamp(this->declare_parameter("sentry_send_rate_hz", 100.0), 20.0, 500.0);

  // TF broadcaster
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Create Publisher
  latency_pub_ = this->create_publisher<std_msgs::msg::Float64>("/latency", 10);
  recieve_pub_ = this->create_publisher<auto_aim_interfaces::msg::RecieveData>(
        "/recieve_pack", rclcpp::SensorDataQoS()
    );

  try {
    serial_driver_->init_port(device_name_, *device_config_);
    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
      if(program_mode == INFANTRY_MODE){
        receive_thread_ = std::thread(&RMSerialDriver::infantryReceiveData, this);
      }else if(program_mode == HERO_MODE){
        receive_thread_ = std::thread(&RMSerialDriver::heroReceiveData, this);
      }else{
        receive_thread_ = std::thread(&RMSerialDriver::sentryReceiveData, this);
      }
      
      RCLCPP_INFO(get_logger(), "Start receive pack!");
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      get_logger(), "Error creating serial port: %s - %s", device_name_.c_str(), ex.what());
    throw ex;
  } 

  // 定时监测是否发送数据
  check_frequency = declare_parameter<double>("check_frequency", 0.5);
  // 设置超时阈值
  heartbeat_timeout_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / check_frequency));
  markSendActive();// 初始化发送数据的时间戳
  markReceiveActive();// 初始化接收数据的时间戳
  status_checker = this->create_wall_timer(
      std::chrono::milliseconds(int(1000/check_frequency)), 
      [this](){
          const auto now_ns = this->now().nanoseconds();
          const auto receive_age_ns = now_ns - last_receive_time_ns_.load(std::memory_order_relaxed);
          if (receive_age_ns > heartbeat_timeout_.count()) {
              RCLCPP_ERROR(this->get_logger(), "Long time not recieve data!");
          }
      }
  );

  // Create Subscription
  if(program_mode == INFANTRY_MODE){
    target_sub_ = this->create_subscription<auto_aim_interfaces::msg::SendData>(
    "/send_pack", rclcpp::SensorDataQoS(),
    std::bind(&RMSerialDriver::infantrySendData, this, std::placeholders::_1));
  }else if(program_mode == HERO_MODE){
    target_sub_ = this->create_subscription<auto_aim_interfaces::msg::SendData>(
    "/send_pack", rclcpp::SensorDataQoS(),
    std::bind(&RMSerialDriver::heroSendData, this, std::placeholders::_1));
  }else{
    target_sub_ = this->create_subscription<auto_aim_interfaces::msg::SendData>(
    "/send_pack", rclcpp::SensorDataQoS(),
    std::bind(&RMSerialDriver::sentrySendData, this, std::placeholders::_1));

    // 下行保底心跳定时器：满足协议文档 >=20Hz(推荐 50~200Hz) 与 120ms 超时约定
    // 仅在上行 IMU 有效且距离上次发送超过 1.5 倍周期时补发保持帧（无锁敌，保持当前角）
    const auto period_ms = std::max<int64_t>(2, static_cast<int64_t>(std::llround(1000.0 / sentry_send_rate_hz_)));
    // Keepalive only fires when vision TX stalls >55ms (well below MCU 120ms timeout, avoids interrupting 30ms frames)
    const int64_t stale_tx_ns = std::max<int64_t>(static_cast<int64_t>(period_ms * 1500000LL), 55000000LL);
    sentry_keepalive_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(period_ms),
      [this, stale_tx_ns]() {
        if (!has_received_imu_.load(std::memory_order_acquire) || !hasRecentReceiveData()) {
          return;
        }
        const auto now_ns = this->now().nanoseconds();
        const auto tx_age_ns = now_ns - last_send_time_ns_.load(std::memory_order_relaxed);
        if (tx_age_ns >= stale_tx_ns) {
          sendSentryPacket(false, 0.0f, 0.0f, false);
        }
      });
  }

  RCLCPP_INFO(get_logger(), "Start send pack!");
}

RMSerialDriver::~RMSerialDriver()
{
  if (sentry_keepalive_timer_) {
    sentry_keepalive_timer_->cancel();
  }
  if (status_checker) {
    status_checker->cancel();
  }

  // 先关闭串口，确保线程安全
  if (serial_driver_->port()->is_open()) {
    serial_driver_->port()->close();
  }

  if(send_thread_.joinable()){
    send_thread_.join();
  }
  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  if (owned_ctx_) {
    owned_ctx_->waitForExit();
  }
}

void RMSerialDriver::markSendActive()
{
  last_send_time_ns_.store(this->now().nanoseconds(), std::memory_order_relaxed);
}

void RMSerialDriver::markReceiveActive()
{
  last_receive_time_ns_.store(this->now().nanoseconds(), std::memory_order_relaxed);
}

bool RMSerialDriver::hasRecentReceiveData() const
{
  const auto now_ns = this->now().nanoseconds();
  const auto receive_age_ns = now_ns - last_receive_time_ns_.load(std::memory_order_relaxed);
  return receive_age_ns <= heartbeat_timeout_.count();
}

uint8_t RMSerialDriver::currentReceiveStatusCode() const
{
  return hasRecentReceiveData() ? kReceiveOkCode : kReceiveTimeoutCode;
}

// 哨兵 0x5A 协议上行接收线程：SendDataImu_s (SOF=0x5A, LEN=28, ID=0x02, 34B, CRC8+CRC16)
void RMSerialDriver::sentryReceiveData()
{
  RCLCPP_INFO(
    get_logger(), "sentryReceiveData (0x5A protocol, SendDataImu_s=%zuB, ReceiveDataRobotCmd_s=%zuB)!",
    sizeof(SentryReceivePacket), sizeof(SentrySendPacket));
  constexpr size_t kHeaderSize = sizeof(SentryFrameHeader);
  constexpr size_t kCrc16Size = 2;
  constexpr size_t kMaxFrameSize = 260;
  constexpr size_t kMaxBufferSize = 512;

  std::vector<uint8_t> rx_chunk(64);
  std::vector<uint8_t> rx_buffer;
  rx_buffer.reserve(kMaxBufferSize);

  while (rclcpp::ok()) {
    try {
      if (reopening_.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }

      rx_chunk.resize(64);
      const size_t bytes_read = serial_driver_->port()->receive(rx_chunk);
      if (bytes_read == 0) {
        continue;
      }

      rx_buffer.insert(
        rx_buffer.end(),
        rx_chunk.begin(),
        rx_chunk.begin() + static_cast<std::ptrdiff_t>(bytes_read));

      if (rx_buffer.size() > kMaxBufferSize) {
        rx_buffer.erase(
          rx_buffer.begin(),
          rx_buffer.end() - static_cast<std::ptrdiff_t>(sizeof(SentryReceivePacket) * 2));
      }

      // 滑窗帧同步：SOF(0x5A) -> 帧头 CRC8 -> LEN 检查 -> 整包 CRC16
      while (rx_buffer.size() >= kHeaderSize) {
        auto sof_it = std::find(rx_buffer.begin(), rx_buffer.end(), kSentrySof);
        if (sof_it == rx_buffer.end()) {
          rx_buffer.clear();
          break;
        }
        if (sof_it != rx_buffer.begin()) {
          rx_buffer.erase(rx_buffer.begin(), sof_it);
        }
        if (rx_buffer.size() < kHeaderSize) {
          break;
        }

        if (!crc8::Verify_CRC8_Check_Sum(rx_buffer.data(), kHeaderSize)) {
          rx_buffer.erase(rx_buffer.begin());
          continue;
        }

        const uint8_t payload_len = rx_buffer[1];
        const uint8_t packet_id = rx_buffer[2];

        if ((packet_id == kSentryImuId && payload_len != kSentryImuPayloadLen) ||
            (packet_id == kSentryCmdId && payload_len != kSentryCmdPayloadLen)) {
          rx_buffer.erase(rx_buffer.begin());
          continue;
        }

        const size_t total_len = kHeaderSize + static_cast<size_t>(payload_len) + kCrc16Size;
        if (total_len > kMaxFrameSize) {
          rx_buffer.erase(rx_buffer.begin());
          continue;
        }
        if (rx_buffer.size() < total_len) {
          break;
        }

        if (!crc16::Verify_CRC16_Check_Sum(rx_buffer.data(), static_cast<uint32_t>(total_len))) {
          rx_buffer.erase(rx_buffer.begin());
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000, "Sentry 0x5A RX CRC16 mismatch, sliding window to resync");
          continue;
        }

        if (packet_id == kSentryImuId && total_len == sizeof(SentryReceivePacket)) {
          std::vector<uint8_t> frame(
            rx_buffer.begin(), rx_buffer.begin() + static_cast<std::ptrdiff_t>(total_len));
          const SentryReceivePacket packet = fromVector<SentryReceivePacket>(frame);
          rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + static_cast<std::ptrdiff_t>(total_len));

          if (!std::isfinite(packet.data.yaw) || !std::isfinite(packet.data.pitch) ||
              !std::isfinite(packet.data.roll)) {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 1000, "Received non-finite Sentry IMU values, skipping");
            continue;
          }

          last_imu_yaw_rad_.store(packet.data.yaw, std::memory_order_release);
          last_imu_pitch_rad_.store(packet.data.pitch, std::memory_order_release);
          has_received_imu_.store(true, std::memory_order_release);
          markReceiveActive();
          invaild_count = 0;

          timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
          rclcpp::Time now_time =
            rclcpp::Clock().now() + rclcpp::Duration::from_seconds(timestamp_offset_);

          // 0x5A 上行 IMU 单位为 rad，且 pitch 遵循 ROS 右手系（抬头为负、低头为正）；
          // auto_aim_rps26 内部 /recieve_pack 与 /send_pack 使用角度制且 pitch 抬头为正，
          // 因此 pitch 需取反并转角度制，TF 旋转则直接使用原始 (roll, pitch, yaw) 弧度。
          constexpr double kRad2Deg = 180.0 / M_PI;
          auto_aim_interfaces::msg::RecieveData pub_pack;
          pub_pack.header.stamp = now_time;
          pub_pack.yaw = static_cast<float>(packet.data.yaw * kRad2Deg);
          pub_pack.pitch = static_cast<float>(-packet.data.pitch * kRad2Deg);
          pub_pack.roll = static_cast<float>(packet.data.roll * kRad2Deg);
          pub_pack.big_yaw = 0.0f;
          pub_pack.shoot_speed = static_cast<float>(default_shoot_speed_);
          pub_pack.current_color = sentry_default_color_;
          pub_pack.game_progress = 0;
          pub_pack.game_state = 0;
          pub_pack.game_type = 0;
          pub_pack.on_shoot = 0;
          pub_pack.shoot_frequency = 0.0f;
          pub_pack.mode = 0;  // AUTO_AIM
          recieve_pub_->publish(pub_pack);

          geometry_msgs::msg::TransformStamped tf_odom_aim_small_gimbal;
          tf_odom_aim_small_gimbal.header.stamp = now_time;
          tf_odom_aim_small_gimbal.header.frame_id = "odom_aim";
          tf_odom_aim_small_gimbal.child_frame_id = "gimbal_link";
          tf2::Quaternion q_1;
          q_1.setRPY(packet.data.roll, packet.data.pitch, packet.data.yaw);
          tf_odom_aim_small_gimbal.transform.rotation = tf2::toMsg(q_1);
          tf_broadcaster_->sendTransform(tf_odom_aim_small_gimbal);

          geometry_msgs::msg::TransformStamped tf_odom_aim_big_gimbal;
          tf_odom_aim_big_gimbal.header.stamp = now_time;
          tf_odom_aim_big_gimbal.header.frame_id = "odom_aim";
          tf_odom_aim_big_gimbal.child_frame_id = "big_gimbal_link";
          tf2::Quaternion q_2;
          q_2.setRPY(0.0, 0.0, 0.0);
          tf_odom_aim_big_gimbal.transform.rotation = tf2::toMsg(q_2);
          tf_broadcaster_->sendTransform(tf_odom_aim_big_gimbal);
        } else {
          // 跳过其它合法 ID 帧
          rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + static_cast<std::ptrdiff_t>(total_len));
        }
      }
    } catch (const std::exception & ex) {
      if (rclcpp::ok()) {
        rx_buffer.clear();
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 500, "Error while receiving Sentry data: %s", ex.what());
        reopenPort();
      }
    }
  }
}

void RMSerialDriver::sendSentryPacket(
  bool control, float target_pitch_deg, float target_yaw_deg, bool fire)
{
  if (reopening_.load(std::memory_order_acquire)) {
    return;
  }

  // 上行从未收到或已超时期间不发下行控制帧，由下位机 120ms 超时兜底
  if (!has_received_imu_.load(std::memory_order_acquire) || !hasRecentReceiveData()) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *get_clock(), 1000,
      "Sentry 0x5A uplink inactive/timed out, suppressing 0x01 TX");
    return;
  }

  try {
    constexpr double kDeg2Rad = M_PI / 180.0;
    SentrySendPacket packet{};
    packet.frame_header.sof = kSentrySof;
    packet.frame_header.len = kSentryCmdPayloadLen;
    packet.frame_header.id = kSentryCmdId;
    crc8::Append_CRC8_Check_Sum(
      reinterpret_cast<uint8_t *>(&packet.frame_header), sizeof(SentryFrameHeader));

    packet.time_stamp = currentUnixTimeMs();

    // 底盘速度与预留字段全填 0.0f
    packet.data.speed_vector.vx = 0.0f;
    packet.data.speed_vector.vy = 0.0f;
    packet.data.speed_vector.wz = 0.0f;
    packet.data.chassis.roll = 0.0f;
    packet.data.chassis.pitch = 0.0f;
    packet.data.chassis.yaw = 0.0f;
    packet.data.chassis.leg_lenth = 0.0f;

    if (control) {
      // 角度制(抬头为正) -> 0x5A 弧度制(低头为正)
      packet.data.gimbal.pitch = static_cast<float>(-target_pitch_deg * kDeg2Rad);
      packet.data.gimbal.yaw = static_cast<float>(target_yaw_deg * kDeg2Rad);
      packet.data.shoot.fire = fire ? 1 : 0;
    } else {
      // 无锁定目标时保持最近一次上行实际角，防止下位机回零
      packet.data.gimbal.pitch = last_imu_pitch_rad_.load(std::memory_order_acquire);
      packet.data.gimbal.yaw = last_imu_yaw_rad_.load(std::memory_order_acquire);
      packet.data.shoot.fire = 0;
    }

    if (sentry_fric_on_mode_ == "always") {
      packet.data.shoot.fric_on = 1;
    } else if (sentry_fric_on_mode_ == "never") {
      packet.data.shoot.fric_on = 0;
    } else {
      packet.data.shoot.fric_on = control ? 1 : 0;
    }

    packet.data.tracking.tracking = sentry_always_tracking_hold_ ? true : control;

    {
      std::lock_guard<std::mutex> lock(port_mutex_);
      const std::int64_t now_ns = this->now().nanoseconds();
      if (packet.data.shoot.fric_on == 0) {
        fric_was_on_ = false;
        packet.data.shoot.fire = 0;
      } else {
        if (!fric_was_on_) {
          fric_was_on_ = true;
          fric_on_start_time_ns_ = now_ns;
        }
        if ((now_ns - fric_on_start_time_ns_) < sentry_fric_spinup_delay_ns_) {
          packet.data.shoot.fire = 0;
        }
      }

      crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));
      const std::vector<uint8_t> data = toVector(packet);
      if (serial_driver_->port()->is_open()) {
        serial_driver_->port()->send(data);
        markSendActive();
      }
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 500, "Error while sending Sentry data: %s", ex.what());
    reopenPort();
  }
}

// 哨兵下行发送回调函数：ReceiveDataRobotCmd_s (SOF=0x5A, LEN=43, ID=0x01, 49B)
void RMSerialDriver::sentrySendData(const auto_aim_interfaces::msg::SendData::SharedPtr msg)
{
  constexpr int kAimStateAttack = 2;  // ProgramStatus::ATTACK
  const bool control =
    (msg != nullptr && msg->aim_state == kAimStateAttack &&
     std::isfinite(msg->pitch) && std::isfinite(msg->yaw));

  sendSentryPacket(
    control,
    msg != nullptr ? msg->pitch : 0.0f,
    msg != nullptr ? msg->yaw : 0.0f,
    msg != nullptr && msg->enable_shoot != 0);

  if (msg != nullptr) {
    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
    latency_pub_->publish(latency);
  }
}

void RMSerialDriver::infantryReceiveData()
{
  RCLCPP_INFO(get_logger(), "infantryReceiveData!");
  std::vector<uint8_t> header(1);
  std::vector<uint8_t> data;
  data.reserve(sizeof(InfantryReceivePacket));
  std::cout<<"infantryReceiveData!"<<std::endl;
  while (rclcpp::ok()) {
    try {
      serial_driver_->port()->receive(header);
      if (header[0] == 0xBE) {
        data.resize(sizeof(InfantryReceivePacket)-1);
        serial_driver_->port()->receive(data);
        data.insert(data.begin(), header[0]);
        markReceiveActive();

        InfantryReceivePacket packet = fromVector<InfantryReceivePacket>(data);

        bool crc_ok =
          crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
        if (crc_ok) {
        timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
        rclcpp::Time now_time = rclcpp::Clock().now() + rclcpp::Duration::from_seconds(timestamp_offset_);
        auto_aim_interfaces::msg::RecieveData pub_pack;
        pub_pack.header.stamp = now_time;
        pub_pack.pitch = packet.pitch;
        pub_pack.yaw = packet.yaw;
        pub_pack.roll = packet.roll;
        pub_pack.shoot_speed = packet.shoot_speed;
        pub_pack.current_color = packet.current_color;
        pub_pack.game_state = packet.game_state;
        pub_pack.mode = packet.mode;
        pub_pack.on_shoot = packet.on_shoot;
        pub_pack.shoot_frequency = packet.shoot_frequency;
        recieve_pub_->publish(pub_pack);

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = now_time;
        t.header.frame_id = "odom_aim";
        t.child_frame_id = "gimbal_link";
        tf2::Quaternion q;
        double roll = packet.roll*M_PI/180;
        double pitch = packet.pitch*M_PI/180;
        double yaw = packet.yaw*M_PI/180;
        q.setRPY(roll, -pitch, yaw);
        t.transform.rotation = tf2::toMsg(q);
        tf_broadcaster_->sendTransform(t);

        invaild_count = 0;
        } else {
          RCLCPP_ERROR(get_logger(), "CRC error!");
        }
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "Invalid header: %02X", header[0]);
        invaild_count++;
        if(invaild_count > 10){
          reopenPort();
        }
      }
    } catch (const std::exception & ex) {
      if (rclcpp::ok()) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
        reopenPort();
      }
    }
  }
}

void RMSerialDriver::infantrySendData(const auto_aim_interfaces::msg::SendData::SharedPtr msg)
{
  markSendActive();
  try {
    InfantrySendPacket packet;
    if(hasRecentReceiveData()){
    packet.pitch = msg->pitch;
    packet.yaw = msg->yaw;
    packet.enable_shoot = msg->enable_shoot;
    packet.state = msg->aim_state;
    packet.buff_shoot_delay = msg->buff_shoot_delay;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet)-1);
    std::vector<uint8_t> data = toVector(packet);
    serial_driver_->port()->send(data);
    }else{
    packet.pitch = 0;
    packet.yaw = 0;
    packet.enable_shoot = 0;
    packet.state = 0;
    packet.buff_shoot_delay = 0;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet)-1);
    std::vector<uint8_t> data = toVector(packet);

    serial_driver_->port()->send(data);
    RCLCPP_ERROR(this->get_logger(), "Long time not recieve data!");
    }

    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
    latency_pub_->publish(latency);

  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::heroReceiveData()
{
  RCLCPP_INFO(get_logger(), "heroReceiveData!");
  constexpr size_t kPacketSize = sizeof(HeroReceivePacket);
  constexpr uint8_t kHeaderByte = 0xBE;
  constexpr size_t kMaxBufferSize = 512;

  std::vector<uint8_t> rx_chunk(64);
  std::vector<uint8_t> rx_buffer;
  rx_buffer.reserve(kMaxBufferSize);

  while (rclcpp::ok()) {
    try {
      if (reopening_.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        continue;
      }

      rx_chunk.resize(64);
      const size_t bytes_read = serial_driver_->port()->receive(rx_chunk);
      if (bytes_read == 0) {
        continue;
      }

      rx_buffer.insert(
        rx_buffer.end(),
        rx_chunk.begin(),
        rx_chunk.begin() + static_cast<std::ptrdiff_t>(bytes_read));

      if (rx_buffer.size() > kMaxBufferSize) {
        rx_buffer.erase(rx_buffer.begin(), rx_buffer.end() - static_cast<std::ptrdiff_t>(kPacketSize * 2));
      }

      while (rx_buffer.size() >= kPacketSize) {
        auto header_it = std::find(rx_buffer.begin(), rx_buffer.end(), kHeaderByte);
        if (header_it == rx_buffer.end()) {
          rx_buffer.clear();
          break;
        }
        if (header_it != rx_buffer.begin()) {
          rx_buffer.erase(rx_buffer.begin(), header_it);
        }
        if (rx_buffer.size() < kPacketSize) {
          break;
        }

        std::vector<uint8_t> frame(rx_buffer.begin(), rx_buffer.begin() + static_cast<std::ptrdiff_t>(kPacketSize));
        HeroReceivePacket packet = fromVector<HeroReceivePacket>(frame);

        const bool crc_ok =
          crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
        if (crc_ok) {
          rx_buffer.erase(rx_buffer.begin(), rx_buffer.begin() + static_cast<std::ptrdiff_t>(kPacketSize));
          markReceiveActive();
          invaild_count = 0;

          if (!std::isfinite(packet.pitch) || !std::isfinite(packet.yaw) ||
              !std::isfinite(packet.roll) || !std::isfinite(packet.shoot_speed)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Received non-finite Hero packet values, skipping");
            continue;
          }

          timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
          rclcpp::Time now_time = rclcpp::Clock().now() + rclcpp::Duration::from_seconds(timestamp_offset_);
          auto_aim_interfaces::msg::RecieveData pub_pack;
          pub_pack.header.stamp = now_time;
          pub_pack.pitch = packet.pitch;
          pub_pack.yaw = packet.yaw;
          pub_pack.roll = packet.roll;
          pub_pack.shoot_speed = packet.shoot_speed;
          pub_pack.current_color = packet.current_color;
          pub_pack.game_state = packet.game_state;
          pub_pack.mode = packet.mode;
          pub_pack.on_shoot = packet.on_shoot;
          recieve_pub_->publish(pub_pack);

          geometry_msgs::msg::TransformStamped t;
          t.header.stamp = now_time;
          t.header.frame_id = "odom_aim";
          t.child_frame_id = "gimbal_link";
          tf2::Quaternion q;
          const double roll = packet.roll * M_PI / 180.0;
          const double pitch = packet.pitch * M_PI / 180.0;
          const double yaw = packet.yaw * M_PI / 180.0;
          q.setRPY(roll, -pitch, yaw);
          t.transform.rotation = tf2::toMsg(q);
          tf_broadcaster_->sendTransform(t);
        } else {
          rx_buffer.erase(rx_buffer.begin());
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Hero RX CRC mismatch, sliding window to resync");
        }
      }
    } catch (const std::exception & ex) {
      if (rclcpp::ok()) {
        rx_buffer.clear();
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 500, "Error while receiving data: %s", ex.what());
        reopenPort();
      }
    }
  }
}

void RMSerialDriver::heroSendData(const auto_aim_interfaces::msg::SendData::SharedPtr msg)
{
  markSendActive();
  if (reopening_.load(std::memory_order_acquire)) {
    return;
  }

  try {
    HeroSendPacket packet;
    if (hasRecentReceiveData() && msg != nullptr &&
        std::isfinite(msg->pitch) && std::isfinite(msg->yaw)) {
      packet.pitch = msg->pitch;
      packet.yaw = msg->yaw;
      packet.enable_shoot = msg->enable_shoot;
      packet.state = msg->aim_state;
      packet.enemy_number = msg->enemy_number;
      packet.edgemode = msg->edgemode;
    } else {
      packet.pitch = 0;
      packet.yaw = 0;
      packet.enable_shoot = 0;
      packet.state = 0;
      packet.enemy_number = 66;
      packet.edgemode = 0;
      if (!hasRecentReceiveData()) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *get_clock(), 1000, "Long time not recieve data!");
      }
    }

    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet) - 1);
    std::vector<uint8_t> data = toVector(packet);
    {
      std::lock_guard<std::mutex> lock(port_mutex_);
      if (serial_driver_->port()->is_open()) {
        serial_driver_->port()->send(data);
      }
    }

    if (msg != nullptr) {
      std_msgs::msg::Float64 latency;
      latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
      RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
      latency_pub_->publish(latency);
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 500, "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::getParams()
{
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  uint32_t baud_rate{};
  auto fc = FlowControl::NONE;
  auto pt = Parity::NONE;
  auto sb = StopBits::ONE;

  try {
    device_name_ = declare_parameter<std::string>("device_name", "/dev/ttyACM0");
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
    throw ex;
  }

  try {
    baud_rate = declare_parameter<int>("baud_rate", 115200);
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
    throw ex;
  }

  try {
    const auto fc_string = declare_parameter<std::string>("flow_control", "none");

    if (fc_string == "none") {
      fc = FlowControl::NONE;
    } else if (fc_string == "hardware") {
      fc = FlowControl::HARDWARE;
    } else if (fc_string == "software") {
      fc = FlowControl::SOFTWARE;
    } else {
      throw std::invalid_argument{
        "The flow_control parameter must be one of: none, software, or hardware."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
    throw ex;
  }

  try {
    const auto pt_string = declare_parameter<std::string>("parity", "none");

    if (pt_string == "none") {
      pt = Parity::NONE;
    } else if (pt_string == "odd") {
      pt = Parity::ODD;
    } else if (pt_string == "even") {
      pt = Parity::EVEN;
    } else {
      throw std::invalid_argument{"The parity parameter must be one of: none, odd, or even."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
    throw ex;
  }

  try {
    const auto sb_string = declare_parameter<std::string>("stop_bits", "1");

    if (sb_string == "1" || sb_string == "1.0") {
      sb = StopBits::ONE;
    } else if (sb_string == "1.5") {
      sb = StopBits::ONE_POINT_FIVE;
    } else if (sb_string == "2" || sb_string == "2.0") {
      sb = StopBits::TWO;
    } else {
      throw std::invalid_argument{"The stop_bits parameter must be one of: 1, 1.5, or 2."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  device_config_ =
    std::make_unique<drivers::serial_driver::SerialPortConfig>(baud_rate, fc, pt, sb);
}

void RMSerialDriver::reopenPort()
{
  bool expected = false;
  if (!reopening_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
    return;
  }

  while (rclcpp::ok()) {
    RCLCPP_WARN(get_logger(), "Attempting to reopen port");
    try {
      std::lock_guard<std::mutex> lock(port_mutex_);
      if (serial_driver_->port()->is_open()) {
        serial_driver_->port()->close();
      }
      serial_driver_->port()->open();
      invaild_count = 0;
      reopening_.store(false, std::memory_order_release);
      RCLCPP_INFO(get_logger(), "Successfully reopened port");
      return;
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(get_logger(), "Error while reopening port: %s", ex.what());
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }
  reopening_.store(false, std::memory_order_release);
}

void RMSerialDriver::printSerialPortContent(const std::vector<uint8_t> & data)
{
  for(long unsigned int i=0;i<data.size();i++){
    std::cout<< std::hex<<std::setw(2)<<std::setfill('0') <<(unsigned int) (unsigned char)(data[i]) <<"  ";
  }
  std::cout<<std::endl;
}

void RMSerialDriver::verifySerialPortTransmission(){
  RCLCPP_WARN(get_logger(), "Verify serial port transmission");
  auto msg = std::make_shared<auto_aim_interfaces::msg::SendData>();
  try{
    if(program_mode == INFANTRY_MODE){
      send_thread_ = std::thread(&RMSerialDriver::infantrySendData,this,msg);
    }else if(program_mode == HERO_MODE){
      send_thread_ = std::thread(&RMSerialDriver::heroSendData,this,msg);
    }else{
      send_thread_ = std::thread(&RMSerialDriver::sentrySendData,this,msg);
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Failed to create send thread: %s", ex.what());
    throw ex;
  }
}

}  // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
