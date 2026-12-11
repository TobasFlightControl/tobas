// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <QPushButton>

#include <tobas_ros2_tools/register.hpp>

#include "../base.hpp"
#include "./level_indicator.hpp"
#include "./thread.hpp"

namespace tobas::gui::hws
{
class AccelCalibrationWidget : public BaseWidget
{
  Q_OBJECT

  using self = AccelCalibrationWidget;

public:
  explicit AccelCalibrationWidget(const rqt::RosQtBridge& _bridge);

  const char* title() const override;
  void reset() override;
  void updateInternalDataStructures() override;
  void initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation) override;
  void clearRosInterfaces() override;

private:
  QPushButton* start_button_;
  LevelIndicatorWidget* level_indicator_;

  AccelCalibrationThread thread_;

  bool ros_initialized_ = false;
  bool simulation_ = false;
  tobas_msgs::msg::Arming::ConstSharedPtr arming_;
  tobas_msgs::Imu::ConstSharedPtr imu_raw_, imu_calib_;

private Q_SLOTS:
  void onStartButtonClicked();

  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
  void rawImuCb(const tobas_msgs::Imu::ConstSharedPtr& _imu_raw);
  void calibratedImuCb(const tobas_msgs::Imu::ConstSharedPtr& _imu_calib);
};
}  // namespace tobas::gui::hws
