// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <QPushButton>

#include <tobas_rqt_bridge/bridge.hpp>

#include "../base.hpp"
#include "./thread.hpp"

namespace tobas::gui::hws
{
class LargeVehicleMagCalibWidget : public BaseMagCalibWidget
{
  Q_OBJECT

  using self = LargeVehicleMagCalibWidget;

public:
  explicit LargeVehicleMagCalibWidget(const rqt::RosQtBridge& _bridge);

  void reset() override;
  void initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation) override;
  void clearRosInterfaces() override;

private:
  QPushButton* start_button_;
  LargeVehicleMagCalibThread thread_;

  bool ros_initialized_ = false;
  bool simulation_ = false;
  tobas_msgs::msg::Arming::ConstSharedPtr arming_;

private Q_SLOTS:
  void onStartButtonClicked();

  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
};
}  // namespace tobas::gui::hws
