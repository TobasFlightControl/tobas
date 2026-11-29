// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <chrono>
#include <cstdint>
#include <expected>
#include <string>

#include <tobas_mcu_driver/tobas_t2/pwm_batt_imu.hpp>
#include <tobas_node/node.hpp>
#include <tobas_tools/imu_sampling_time_publisher.hpp>

#include <tobas_msgs/msg/battery.hpp>
#include <tobas_msgs/msg/pwm_array.hpp>
#include <tobas_msgs/srv/configure_imu_low_pass_filter.hpp>
#include <tobas_msgs/srv/configure_imu_rpm_filter.hpp>
#include <tobas_msgs_adapter/imu.hpp>

namespace tobas::hardware
{
/** Forward PWM commands and publish battery and IMU measurements from Tobas T2. */
class T2PwmBattImuDriverNode : public BaseNode
{
  using self = T2PwmBattImuDriverNode;
  using super = BaseNode;

  using clock = std::chrono::steady_clock;

public:
  explicit T2PwmBattImuDriverNode(
    const std::string& _name,
    const std::string& _spi_device,
    const rclcpp::NodeOptions& _options);

private:
  bool initialize();
  std::expected<void, std::string> transfer();

  void pwmsCb(const tobas_msgs::msg::PwmArray::ConstSharedPtr& _pwms);

  void configureImuLowPassFilterCb(
    const tobas_msgs::srv::ConfigureImuLowPassFilter::Request::ConstSharedPtr& _req,
    const tobas_msgs::srv::ConfigureImuLowPassFilter::Response::SharedPtr& _res);
  void configureImuRpmFilter(
    const tobas_msgs::srv::ConfigureImuRpmFilter::Request::ConstSharedPtr& _req,
    const tobas_msgs::srv::ConfigureImuRpmFilter::Response::SharedPtr& _res);

  void initializeTimerCb();
  void mainTimerCb();

  const std::string spi_device_;

  t2::PwmBattImu driver_;
  uint16_t pwm_periods_[t2::PwmBattImu::kPwmChannels] = {};
  clock::time_point last_comm_time_;

  ros2::PublisherPtr<tobas_msgs::msg::Battery> batt_pub_;
  ros2::PublisherPtr<tobas_msgs::Imu> imu_raw_pub_;
  ros2::PublisherPtr<tobas_msgs::Imu> imu_filt_pub_;
  ImuSamplingTimePublisher sampling_time_pub_;

  ros2::SubscriberPtr<tobas_msgs::msg::PwmArray> pwms_sub_;

  ros2::ServiceServerPtr<tobas_msgs::srv::ConfigureImuLowPassFilter> config_lowpass_filter_ss_;
  ros2::ServiceServerPtr<tobas_msgs::srv::ConfigureImuRpmFilter> config_rpm_filter_ss_;

  ros2::TimerPtr initialize_timer_, main_timer_;
};
}  // namespace tobas::hardware
