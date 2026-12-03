// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_common/t1_pwm_driver_node.hpp"

#include <tobas_constants/ros.hpp>

#include "tobas_hardware_common/constants.hpp"

namespace tobas::hardware
{
T1PwmDriverNode::T1PwmDriverNode(
  const std::string& _name,
  const std::string& _spi_device,
  const rclcpp::NodeOptions& _options)
  : super(_name, nodeOptions_Default(_options)), spi_device_(_spi_device)
{
  initialize_timer_ = createWallTimer(kRetryInitializationInterval, &self::initialize, this);
}

void T1PwmDriverNode::initialize()
{
  if (!pwm_.initialize(spi_device_.c_str())) {
    TOBAS_ERROR("Failed to initialize PWM driver. Retrying...");
    return;
  }

  pwms_sub_ = createSubscriber(topic::kPwmCmd, &self::pwmsCb, this);

  initialize_timer_->cancel();
}

void T1PwmDriverNode::pwmsCb(const tobas_msgs::msg::PwmArray::ConstSharedPtr& _pwms)
{
  // Set PWM periods of each channel.
  for (const auto& elem : _pwms->pwms) {
    if (elem.channel >= t1::PWM::kChannelSize) {
      TOBAS_ERROR("PWM channel ", elem.channel, " does not exist.");
      continue;
    }
    pwm_.setPeriod(elem.channel, elem.period);
  }

  // Send PWM pwms.
  if (!pwm_.transfer()) {
    TOBAS_ERROR("Failed to send PWM command.");
  }
}
}  // namespace tobas::hardware
