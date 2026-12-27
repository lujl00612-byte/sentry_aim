// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
#define RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_

#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <serial_driver/serial_driver.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>

// C++ system
#include <future>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "auto_aim_interfaces/msg/send_data.hpp"
#include "auto_aim_interfaces/msg/recieve_data.hpp"


namespace rm_serial_driver
{
  enum MODE
{
  SENTRY_MODE,
  INFANTRY_MODE,
  HERO_MODE
};
class RMSerialDriver : public rclcpp::Node
{
public:
  explicit RMSerialDriver(const rclcpp::NodeOptions & options);

  ~RMSerialDriver() override;

private:
  void getParams();

  void sentryReceiveData();

  void sentrySendData(const auto_aim_interfaces::msg::SendData::SharedPtr msg);

  void sendSentryPacket(bool control, float target_pitch_deg, float target_yaw_deg, bool fire);

  void infantryReceiveData();

  void infantrySendData(const auto_aim_interfaces::msg::SendData::SharedPtr msg);

  void heroReceiveData();

  void heroSendData(const auto_aim_interfaces::msg::SendData::SharedPtr msg);

  void reopenPort();

  void printSerialPortContent(const std::vector<uint8_t> & data);

  void verifySerialPortTransmission();

  void markSendActive();

  void markReceiveActive();

  bool hasRecentReceiveData() const;

  uint8_t currentReceiveStatusCode() const;

  // Serial port
  std::unique_ptr<IoContext> owned_ctx_;
  std::string device_name_;
  std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;

  // Param client to set detect_colr
  using ResultFuturePtr = std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>>;
  bool initial_set_param_ = false;
  uint8_t previous_receive_color_ = 0;
  rclcpp::AsyncParametersClient::SharedPtr detector_param_client_;
  ResultFuturePtr set_param_future_;

  // Service client to reset tracker
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_tracker_client_;

  // Aimimg point receiving from serial port for visualization
  visualization_msgs::msg::Marker aiming_point_;

  // Broadcast tf from odom_aim to gimbal_link
  double timestamp_offset_ = 0;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<auto_aim_interfaces::msg::SendData>::SharedPtr target_sub_;

  // For debug usage
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latency_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::RecieveData>::SharedPtr recieve_pub_;


  std::thread receive_thread_;
  std::thread send_thread_;

  std::atomic<std::int64_t> last_send_time_ns_{0};
  std::atomic<std::int64_t> last_receive_time_ns_{0};
  double check_frequency;
  rclcpp::TimerBase::SharedPtr status_checker;
  rclcpp::TimerBase::SharedPtr sentry_keepalive_timer_;
  std::chrono::nanoseconds heartbeat_timeout_{0};
  int program_mode;
  int invaild_count = 0;
  std::mutex port_mutex_;
  std::atomic<bool> reopening_{false};

  // Sentry 0x5A protocol state & parameters
  std::atomic<bool> has_received_imu_{false};
  std::atomic<float> last_imu_yaw_rad_{0.0f};
  std::atomic<float> last_imu_pitch_rad_{0.0f};
  double default_shoot_speed_{21.0};
  int sentry_default_color_{1};
  std::string sentry_fric_on_mode_{"control"};
  bool sentry_always_tracking_hold_{true};
  double sentry_send_rate_hz_{100.0};
  std::int64_t sentry_fric_spinup_delay_ns_{450000000LL};
  bool fric_was_on_{false};
  std::int64_t fric_on_start_time_ns_{0};

  static constexpr uint8_t kReceiveOkCode = 66;
  static constexpr uint8_t kReceiveTimeoutCode = 100;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
