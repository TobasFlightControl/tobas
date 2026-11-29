// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <string>

#include <tobas_mcu_driver/tobas_t1/battery.hpp>
#include <tobas_node/node.hpp>

#include <tobas_msgs/msg/battery.hpp>

namespace tobas::hardware
{
/** Publish battery measurements from the Tobas T1 battery interface. */
class T1BatteryDriverNode : public BaseNode
{
  using self = T1BatteryDriverNode;
  using super = BaseNode;

public:
  explicit T1BatteryDriverNode(
    const std::string& _name,
    const std::string& _spi_device,
    const rclcpp::NodeOptions& _options);

private:
  void initialize();
  void mainTimerCb();

  const std::string spi_device_;

  t1::Battery battery_;
  float voltage_, current_;

  ros2::PublisherPtr<tobas_msgs::msg::Battery> battery_pub_;
  ros2::TimerPtr initialize_timer_, main_timer_;
};
}  // namespace tobas::hardware
