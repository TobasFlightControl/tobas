// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_common/t1_battery_driver_node.hpp"

#include <chrono>
#include <memory>
#include <utility>

#include <tobas_constants/ros.hpp>
#include <tobas_constants/time.hpp>

#include "tobas_hardware_common/constants.hpp"

using namespace std::chrono_literals;

namespace tobas::hardware
{
T1BatteryDriverNode::T1BatteryDriverNode(
  const std::string& _name,
  const std::string& _spi_device,
  const rclcpp::NodeOptions& _options)
  : super(_name, nodeOptions_Default(_options)), spi_device_(_spi_device)
{
  initialize_timer_ = createWallTimer(kRetryInitializationInterval, &self::initialize, this);
}

void T1BatteryDriverNode::initialize()
{
  if (!battery_.initialize(spi_device_.c_str())) {
    TOBAS_ERROR("Failed to initialize battery driver. Retrying...");
    return;
  }

  battery_pub_ = createPublisher<tobas_msgs::msg::Battery>(topic::kBattery);

  initialize_timer_->cancel();

  constexpr auto kSamplingPeriod = 100ms;  // TODO: Increase this after properly separating SPI devices.
  main_timer_ = createWallTimer(kSamplingPeriod, &self::mainTimerCb, this);
}

void T1BatteryDriverNode::mainTimerCb()
{
  // Read data.
  if (!battery_.read(voltage_, current_)) {
    TOBAS_ERROR("Failed to read battery state.");
    return;
  }

  // Check data.
  if (voltage_ <= 0.0) {
    TOBAS_WARN_THROTTLE(kTypicalWarnPeriod, "Battery state is unavailable.");
    return;
  }

  // Publish message.
  auto msg = std::make_unique<tobas_msgs::msg::Battery>();
  msg->header.stamp = now();
  msg->voltage = static_cast<double>(voltage_);
  msg->current = static_cast<double>(current_);
  battery_pub_->publish(std::move(msg));
}
}  // namespace tobas::hardware
