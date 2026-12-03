// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <string>

#include <tobas_ic_drivers/stmicro/ilps22qs.hpp>
#include <tobas_node/node.hpp>

#include <tobas_msgs/msg/fluid_pressure.hpp>

namespace tobas::hardware
{
/** Publish pressure measurements from an ILPS22QS on the given I2C device. */
class ILPS22QSDriverNode : public BaseNode
{
  using self = ILPS22QSDriverNode;
  using super = BaseNode;

public:
  explicit ILPS22QSDriverNode(
    const std::string& _name,
    const std::string& _i2c_device,
    const rclcpp::NodeOptions& _options);

private:
  bool initialize();

  void initializeTimerCb();
  void mainTimerCb();

  const std::string i2c_device_;

  stm::ILPS22QS baro_;

  ros2::PublisherPtr<tobas_msgs::msg::FluidPressure> baro_pub_;
  ros2::TimerPtr initialize_timer_, main_timer_;
};
}  // namespace tobas::hardware
