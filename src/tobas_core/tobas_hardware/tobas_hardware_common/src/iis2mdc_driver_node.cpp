// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_common/iis2mdc_driver_node.hpp"

#include <chrono>
#include <memory>
#include <utility>

#include <tobas_real_common/ros_interface.hpp>

#include "tobas_hardware_common/constants.hpp"

using namespace std::chrono_literals;

namespace tobas::hardware
{
IIS2MDCDriverNode::IIS2MDCDriverNode(
  const std::string& _name,
  const std::string& _i2c_device,
  const kdl::Rotation& _sensor_to_body,
  const rclcpp::NodeOptions& _options)
  : super(_name, nodeOptions_Default(_options)), i2c_device_(_i2c_device), sensor_to_body_(_sensor_to_body)
{
  if (!initialize()) {
    initialize_timer_ = createWallTimer(kRetryInitializationInterval, &self::initializeTimerCb, this);
  }
}

bool IIS2MDCDriverNode::initialize()
{
  if (!mag_.initialize(i2c_device_.c_str())) {
    TOBAS_ERROR("Failed to initialize Magnetometer. Retrying...");
    return false;
  }

  mag_pub_ = createPublisher<tobas_msgs::MagneticField>(real::topic::kMagneticField);

  constexpr auto kSamplingPeriod = 10ms;
  main_timer_ = createWallTimer(kSamplingPeriod, &self::mainTimerCb, this);

  return true;
}

void IIS2MDCDriverNode::initializeTimerCb()
{
  if (initialize()) {
    initialize_timer_->cancel();
  }
}

void IIS2MDCDriverNode::mainTimerCb()
{
  // Read sensor.
  if (!mag_.readMag(data_.x(), data_.y(), data_.z())) {
    TOBAS_FATAL("Failed to read magnetometer.");
    return;
  }

  // Create a message.
  auto msg = std::make_unique<tobas_msgs::MagneticField>();
  msg->header.stamp = now();

  // Apply the common sensor-axis sign convention, then rotate into the body frame.
  data_.y(-data_.y());
  msg->mag = sensor_to_body_ * data_;

  // Publish the message.
  mag_pub_->publish(std::move(msg));
}
}  // namespace tobas::hardware
