// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <string>

#include <tobas_dsp/low_pass_filter.hpp>
#include <tobas_ic_drivers/stmicro/ism330dlc.hpp>
#include <tobas_kdl/rotation.hpp>
#include <tobas_kdl/vector.hpp>
#include <tobas_tools/imu_sampling_time_publisher.hpp>

#include <tobas_msgs/srv/configure_imu_low_pass_filter.hpp>
#include <tobas_msgs_adapter/imu.hpp>

#include "tobas_hardware_common/base_sensor_node.hpp"

namespace tobas::hardware
{
/** Publish raw and filtered ISM330DLC measurements from the given SPI device. */
class ISM330DLCDriverNode : public BaseSensorNode
{
  using self = ISM330DLCDriverNode;
  using super = BaseSensorNode;

public:
  /** `_sensor_to_body` rotates accelerometer and gyroscope readings from the sensor frame into the body frame. */
  explicit ISM330DLCDriverNode(
    const std::string& _name,
    const std::string& _spi_device,
    const kdl::Rotation& _sensor_to_body,
    const rclcpp::NodeOptions& _options);

private:
  bool initialize();
  bool initializeImuDriver();

  void configureImuLowPassFilterCb(
    const tobas_msgs::srv::ConfigureImuLowPassFilter::Request::ConstSharedPtr& _req,
    const tobas_msgs::srv::ConfigureImuLowPassFilter::Response::SharedPtr& _res);

  void initializeTimerCb();
  void mainTimerCb();

  const std::string spi_device_;
  const kdl::Rotation sensor_to_body_;

  stm::ISM330DLC imu_;
  rclcpp::Time t_prev_;
  kdl::Vector acc_raw_, gyro_raw_, prev_gyro_raw_;
  dsp::LowPassFilter<kdl::Vector> acc_lpf_, gyro_lpf_, dgyro_lpf_;
  bool lpf_initialized_ = false;

  ros2::PublisherPtr<tobas_msgs::Imu> imu_raw_pub_;
  ros2::PublisherPtr<tobas_msgs::Imu> imu_filt_pub_;
  ImuSamplingTimePublisher sampling_time_pub_;
  ros2::ServiceServerPtr<tobas_msgs::srv::ConfigureImuLowPassFilter> config_ss_;
  ros2::TimerPtr initialize_timer_;
};
}  // namespace tobas::hardware
