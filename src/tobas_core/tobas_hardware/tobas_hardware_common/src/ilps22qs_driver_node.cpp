// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_common/ilps22qs_driver_node.hpp"

#include <chrono>
#include <memory>
#include <utility>

#include <tobas_constants/ros.hpp>

#include "tobas_hardware_common/constants.hpp"

using namespace std::chrono_literals;

namespace tobas::hardware
{
ILPS22QSDriverNode::ILPS22QSDriverNode(
  const std::string& _name,
  const std::string& _i2c_device,
  const rclcpp::NodeOptions& _options)
  : super(_name, nodeOptions_Default(_options)), i2c_device_(_i2c_device)
{
  if (!initialize()) {
    initialize_timer_ = createWallTimer(kRetryInitializationInterval, &self::initializeTimerCb, this);
  }
}

bool ILPS22QSDriverNode::initialize()
{
  if (!baro_.initialize(i2c_device_.c_str())) {
    TOBAS_ERROR("Failed to initialize Barometer. Retrying...");
    return false;
  }

  baro_pub_ = createPublisher<tobas_msgs::msg::FluidPressure>(topic::kAirPressure);

  constexpr auto kSamplingPeriod = 20ms;
  main_timer_ = createWallTimer(kSamplingPeriod, &self::mainTimerCb, this);

  return true;
}

void ILPS22QSDriverNode::initializeTimerCb()
{
  if (initialize()) {
    initialize_timer_->cancel();
  }
}

void ILPS22QSDriverNode::mainTimerCb()
{
  // Create messages.
  auto msg = std::make_unique<tobas_msgs::msg::FluidPressure>();

  // Fill headers.
  msg->header.stamp = now();

  // Read sensor.
  if (!baro_.readPressure(msg->pressure)) {
    TOBAS_FATAL("Failed to read barometer.");
    return;
  }

  // Publish message.
  baro_pub_->publish(std::move(msg));
}
}  // namespace tobas::hardware
