// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <string>

#include <tobas_mcu_driver/tobas_t1/pwm.hpp>
#include <tobas_node/node.hpp>

#include <tobas_msgs/msg/pwm_array.hpp>

namespace tobas::hardware
{
/** Forward PWM commands to the Tobas T1 PWM interface. */
class T1PwmDriverNode : public BaseNode
{
  using self = T1PwmDriverNode;
  using super = BaseNode;

public:
  explicit T1PwmDriverNode(const std::string& _name, const std::string& _spi_device, const rclcpp::NodeOptions& _options);

private:
  void initialize();
  void pwmsCb(const tobas_msgs::msg::PwmArray::ConstSharedPtr& _pwms);

  const std::string spi_device_;

  t1::PWM pwm_;
  ros2::SubscriberPtr<tobas_msgs::msg::PwmArray> pwms_sub_;
  ros2::TimerPtr initialize_timer_;
};
}  // namespace tobas::hardware
