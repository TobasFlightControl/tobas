// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include "../base.hpp"
#include "./ntrip_config.hpp"
#include "./rtcm_status_viewer.hpp"

namespace tobas::gui::hws
{
class NetworkRtkWidget : public BaseWidget
{
  Q_OBJECT

public:
  explicit NetworkRtkWidget(const rqt::RosQtBridge& _bridge);

  const char* title() const override;
  void reset() override;
  void updateInternalDataStructures() override;
  void initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation) override;
  void clearRosInterfaces() override;

private:
  NtripConfigWidget* const config_;
  RtcmStatusViewer* const status_viewer_;
};
}  // namespace tobas::gui::hws
